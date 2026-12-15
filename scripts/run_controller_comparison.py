"""Run one isolated native Town05 comparison trial with a passive observer."""

import argparse
from datetime import datetime, timezone
import fcntl
import hashlib
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import time

import carla
import yaml
from nmpc_source_identity import source_identity
from project_support.parking_scene import snapshot_ready

ROOT = Path(__file__).resolve().parents[1]


def launch(args, log, environ):
    with log.open("x") as stream:
        return subprocess.Popen(
            args,
            cwd=ROOT,
            env=environ,
            stdout=stream,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )


def wait_for(child, check, timeout):
    end = time.monotonic() + timeout
    while child.poll() is None and time.monotonic() < end:
        if check():
            return
        time.sleep(0.5)
    raise RuntimeError(
        f"Readiness timeout or child exit {child.poll()}, PID {child.pid}"
    )


def interrupt(child, timeout):
    if child and child.poll() is None:
        child.send_signal(signal.SIGINT)
        child.wait(timeout=timeout)


def paths(log, prefix):
    return (
        [
            Path(line[len(prefix) :])
            for line in log.read_text(errors="replace").splitlines()
            if line.startswith(prefix)
        ]
        if log.is_file()
        else []
    )


def converters():
    args = {}
    for proc in Path("/proc").glob("[0-9]*/cmdline"):
        try:
            argv = proc.read_bytes().decode(errors="replace").rstrip("\0").split("\0")
        except (FileNotFoundError, PermissionError, ProcessLookupError):
            continue
        if argv and Path(argv[0]).name == "autoware_raw_vehicle_cmd_converter_node":
            args[int(proc.parent.name)] = argv
    return args


def collect_links(folder, mode, record):
    log = folder / "mission.log"
    if mode == "stock":
        dirs = paths(log, "MAIN EVIDENCE ")
    else:
        contexts = paths(log, "CONTEXT EVIDENCE ")
        if len(contexts) != 1:
            return
        context = contexts[0]
        record["context"] = str(context)
        full = paths(context / "full.log", "ACTIVE EVIDENCE ")
        if len(full) != 1:
            return
        record["full"] = str(full[0])
        dirs = paths(full[0] / "main.log", "MAIN EVIDENCE ")
    if len(dirs) == 1:
        record["mission"] = str(dirs[0])


def trial(campaign, mode, block):
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S_%fZ")
    folder = campaign / (f"{block:02d}-{mode}-" + stamp)
    folder.mkdir(parents=True, exist_ok=False)
    env = dict(
        os.environ,
        ROS_LOG_DIR=str(folder / "ros_logs"),
        OPENBLAS_NUM_THREADS="1",
        MKL_NUM_THREADS="1",
        OMP_NUM_THREADS="1",
        NMPC_WEIGHT_MODE="fixed",
        NMPC_ADAPTIVE_SHADOW="0",
    )
    record = dict(
        mode=mode,
        block=block,
        run_id=folder.name,
        status="INCOMPLETE",
        head=subprocess.check_output(
            ["git", "rev-parse", "HEAD"], cwd=ROOT, text=True
        ).strip(),
    )

    def save():
        tmp = folder / "trial.tmp"
        tmp.write_text(json.dumps(record, indent=2))
        tmp.replace(folder / "trial.json")

    def owned(name, argv, log):
        child = launch(argv, folder / log, env)
        record.setdefault("processes", {})[name] = child.pid
        save()
        return child

    save()
    print("TRIAL", folder, flush=True)
    server = stack = observer = drive = None
    stack_ready = False
    try:
        record["source_identities"] = {
            scope: source_identity(ROOT, scope) for scope in ("parking", "road", "full")
        }
        record["instrumentation_sha256"] = {
            name: hashlib.sha256((ROOT / "scripts" / name).read_bytes()).hexdigest()
            for name in ("run_controller_comparison.py", "comparison_observer.py")
        }
        save()
        if converters():
            raise RuntimeError(
                "Pre-existing raw vehicle converter; existing owner must clean"
            )
        with socket.socket() as sock:
            if sock.connect_ex(("127.0.0.1", 2000)) == 0:
                raise RuntimeError("CARLA port already occupied")
        engine = (
            Path(os.getenv("CARLA_ROOT", str(Path.home() / "carla")))
            / "CarlaUE4/Binaries/Linux/CarlaUE4-Linux-Shipping"
        )
        server = owned(
            "server",
            [
                str(engine),
                "CarlaUE4",
                "-quality-level=Epic",
                "-windowed",
                "-ResX=1280",
                "-ResY=720",
                "-abslog=" + str(folder / "epic.log"),
            ],
            "server.log",
        )

        def server_ready():
            client = carla.Client("127.0.0.1", 2000)
            client.set_timeout(1.0)
            try:
                world = client.get_world()
                snapshot_ready(world)
            except RuntimeError:
                return False
            if client.get_server_version() != "0.9.16" or len(
                world.get_actors().filter("vehicle.*")
            ):
                raise ValueError("Fresh unoccupied CARLA 0.9.16 required")
            return True

        wait_for(server, server_ready, 100)
        main = ["bash", "scripts/run_full_mission_main.sh"]
        stack = owned(
            "stack",
            main
            + [
                "stack",
                "--controller-mode",
                "stock" if mode == "stock" else "nmpc_active",
                "--rviz",
                "false",
            ],
            "stack.log",
        )

        def initialized():
            dirs = paths(folder / "stack.log", "STACK EVIDENCE ")
            if len(dirs) != 1 or not (dirs[0] / "stack.log").is_file():
                return False
            record["stack"] = str(dirs[0])
            log = (dirs[0] / "stack.log").read_text(errors="replace")
            return all(
                mark in log
                for mark in (
                    "Loaded node '/trajectory_follower'",
                    "behavior_planning/behavior_path_planner' in container",
                    "Loaded node '/planning/planning_validator'",
                    "Registered sensor: imu",
                )
            )

        wait_for(stack, initialized, 150)
        stack_ready = True
        observer = owned(
            "observer",
            [sys.executable, "scripts/comparison_observer.py", str(folder / "capture")],
            "observer.log",
        )
        wait_for(observer, lambda: (folder / "capture/ready").exists(), 20)
        command = (
            main + ["mission"]
            if mode == "stock"
            else [
                "bash",
                "scripts/run_context_adaptive_nmpc.sh",
                "mission",
                "--weight-mode",
                mode,
            ]
        )
        record.update(command=command, mission_started=True)
        save()
        drive = owned("drive", command, "mission.log")
        deadline = time.monotonic() + 600
        while drive.poll() is None:
            if (
                time.monotonic() > deadline
                or observer.poll() is not None
                or stack.poll() is not None
            ):
                raise RuntimeError("Mission timeout or observer/stack exited")
            time.sleep(0.25)
        record["returncode"] = drive.returncode
        record["status"] = "SUCCESS" if drive.returncode == 0 else "FAILED"
    except KeyboardInterrupt:
        record.update(status="ABORTED", error="KeyboardInterrupt")
    except Exception as exc:
        record.update(status="FAILED", error=str(exc))
    finally:
        issues = []

        def cleanup(name, fn):
            try:
                fn()
            except Exception as exc:
                issues.append(name + ": " + str(exc))

        cleanup("mission stop", lambda: interrupt(drive, 100))
        collect_links(folder, mode, record)
        if observer and observer.poll() is None:
            (folder / "capture/stop").touch()
            cleanup("observer exit", lambda: observer.wait(timeout=10))
            cleanup("observer stop", lambda: interrupt(observer, 10))
        if (
            stack_ready
            and stack.poll() is None
            and (drive is None or drive.poll() is not None)
        ):

            def clean():
                proc = launch(
                    ["bash", "scripts/run_full_mission_main.sh", "clean"],
                    folder / "clean.log",
                    env,
                )
                if proc.wait(timeout=90):
                    raise RuntimeError("Main clean failed")

            cleanup("Main clean", clean)
        cleanup("stack stop", lambda: interrupt(stack, 100))
        if "full" in record and stack and stack.poll() is not None:
            ledger = Path(record["full"]) / "controller_ownership.yaml"
            if ledger.is_file():
                for e in yaml.safe_load(ledger.read_text()).get("events", []):
                    if e.get("label") == "restored" and converters().get(
                        e["pid"]
                    ) == e.get("command"):
                        cleanup(
                            "restored converter",
                            lambda: os.kill(e["pid"], signal.SIGINT),
                        )
                        record["restored_converter_pid"] = e["pid"]
        if server:
            try:
                interrupt(server, 10)
            except subprocess.TimeoutExpired:
                server.terminate()
                cleanup("owned server exit", lambda: server.wait(timeout=60))
        if issues:
            record.update(status="FAILED", cleanup_errors=issues)
        save()
    print(record["status"], folder, flush=True)
    return 0 if record["status"] == "SUCCESS" else 2


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("campaign", type=Path)
    parser.add_argument("mode", choices=("stock", "fixed", "adaptive"))
    parser.add_argument("--block", required=True, type=int)
    args = parser.parse_args()

    def request_stop(signum, frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, request_stop)
    signal.signal(signal.SIGHUP, request_stop)
    if (
        os.environ.get("RMW_IMPLEMENTATION") != "rmw_cyclonedds_cpp"
        or os.environ.get("ROS_DOMAIN_ID") != "42"
    ):
        parser.error("Source scripts/midterm_demo_env.sh in this shell first")
    with (ROOT / "results/.controller_comparison.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        return trial(args.campaign.resolve(), args.mode, args.block)


if __name__ == "__main__":
    raise SystemExit(main())
