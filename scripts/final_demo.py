"""Supervise one fresh presentation session. Only a separate start request can drive."""

import argparse
import csv
from datetime import datetime, timezone
import fcntl
import hashlib
import json
import os
from pathlib import Path
import shutil
import signal
import socket
import subprocess
import sys
import time

import psutil
import yaml

ROOT = Path(__file__).resolve().parents[1]
BASE = ROOT / "results/final_demo"
MAIN = ["bash", "scripts/run_full_mission_main.sh"]
PYTHON = sys.executable
TERMINAL = {"SUCCESS", "FAILED", "STOPPED", "ABORTED"}


def utc():
    return datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S_%fZ")


def save(path, data):
    temp = path.with_suffix(".tmp")
    temp.write_text(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False))
    temp.replace(path)


def port_busy():
    with socket.socket() as sock:
        sock.settimeout(1)
        return sock.connect_ex(("127.0.0.1", 2000)) == 0


def tail(path, limit=12000):
    if not path.is_file():
        return []
    with path.open("rb") as f:
        f.seek(max(0, f.seek(0, 2) - limit))
        return f.read().decode(errors="replace").splitlines()


def scene_inventory():
    """Read the owned world's vehicles, sensors and spawned props without ticking."""
    import carla
    from project_support.parking_scene import snapshot_ready

    client = carla.Client("127.0.0.1", 2000)
    client.set_timeout(3)
    world = client.get_world()
    snapshot_ready(world)
    return {
        "world": world.id,
        "actors": {
            str(a.id): [a.type_id, a.attributes.get("role_name", "")]
            for a in world.get_actors()
            if a.type_id.startswith(("vehicle.", "sensor.", "static.prop."))
        },
    }


def state_of(folder):
    state = json.loads((folder / "state.json").read_text())
    if state["state"] not in TERMINAL:
        try:
            proc = psutil.Process(state["pid"])
            alive = (
                proc.create_time() == state["created"]
                and proc.status() != psutil.STATUS_ZOMBIE
            )
        except psutil.NoSuchProcess:
            alive = False
        if not alive:
            state.update(
                state="FAILED", error="Supervisor exited without a cleanup receipt"
            )
    return state


def request(folder, action):
    state = state_of(folder)
    if state["state"] in TERMINAL:
        if action == "stop" and state.get("cleanup_ok"):
            return
        raise ValueError(f"{action}: session is {state['state']}")
    if action == "start" and state["state"] != "READY":
        raise ValueError("Start requires a stationary READY session")
    if action == "hud-off" and not state.get("hud_active"):
        raise ValueError("No active HUD in this session")
    with (folder / (action + ".request")).open("x") as f:
        f.write(utc())
    print(f"{action} requested for {folder.name}", flush=True)


def await_request(folder, action):
    deadline = time.monotonic() + (300 if action == "stop" else 110)
    while time.monotonic() < deadline:
        state = state_of(folder)
        if action == "start" and state.get("mission_started"):
            print("Native Adaptive mission started:", folder.name)
            return
        if action == "hud-off" and not state.get("hud_active"):
            print("HUD closed:", folder.name)
            return
        if state["state"] in TERMINAL:
            if action == "stop" and state.get("cleanup_ok"):
                print("Cleanup complete:", state["state"], folder.name)
                return
            raise RuntimeError(
                state.get("error") or str(state.get("cleanup_errors")) or state["state"]
            )
        time.sleep(0.25)
    raise RuntimeError("Request not confirmed; inspect status and session logs")


def print_status(folder):
    state = state_of(folder)
    print(f"{state['state']} · {folder.name}")
    if state["state"] == "FAILED" and state.get("full"):
        try:
            diagnosis = first_road_failure(Path(state["full"]) / "control.csv")
        except (OSError, UnicodeError, csv.Error):
            diagnosis = None
        if diagnosis and diagnosis[0].get("phase"):
            state = dict(state, phase=diagnosis[0]["phase"],
                         last_reported_phase=state.get("phase"))
    for key in (
        "phase",
        "last_reported_phase",
        "hud_active",
        "mission_started",
        "result",
        "error",
        "cleanup_ok",
        "cleanup_errors",
    ):
        if key in state:
            print(f"{key} = {json.dumps(state[key], ensure_ascii=False)}")
    print("Evidence", folder / "state.json")
    return 2 if state["state"] in ("FAILED", "ABORTED") else 0


class Session:
    def __init__(self, folder, hud):
        self.folder = folder
        self.hud = hud
        self.children = {}
        self.stopping = False
        self.env = dict(
            os.environ,
            ROS_LOG_DIR=str(folder / "ros"),
            NMPC_WEIGHT_MODE="fixed",
            NMPC_ADAPTIVE_SHADOW="0",
            FINAL_DEMO_HUD_HEARTBEAT="1",
            MALLOC_ARENA_MAX="2",
        )
        self.data = dict(
            id=folder.name,
            pid=os.getpid(),
            created=psutil.Process().create_time(),
            hud_requested=hud,
            hud_active=False,
            mission_started=False,
            processes={},
            head=subprocess.check_output(
                ["git", "rev-parse", "HEAD"], text=True
            ).strip(),
            space_at_start=shutil.disk_usage(folder).free,
            ros_allocator_arenas=2,
            server_allocator_arenas=self.env["MALLOC_ARENA_MAX"],
            server_window_px=[960, 540],
        )
        self.stack_ready = False
        files = (
            "scripts/final_demo.sh",
            "scripts/final_demo.py",
            "scripts/final_demo_route.py",
            "scripts/final_demo_readiness.py",
            "configs/midterm_demo_adaptive.yaml",
            "ros2_ws/src/project_support/project_support/demo_hud.py",
        )
        self.data["presentation_sha256"] = {
            name: hashlib.sha256((ROOT / name).read_bytes()).hexdigest()
            for name in files
            if (ROOT / name).is_file()
        }

    def update(self, state=None, **fields):
        self.data.update(fields)
        if state is not None:
            self.data["state"] = state
            print(state, self.data.get("error", ""), flush=True)
        self.data["updated_utc"] = utc()
        save(self.folder / "state.json", self.data)

    def launch(self, name, cmd):
        from run_controller_comparison import launch

        child = launch(cmd, self.folder / (name + ".log"), self.env)
        self.children[name] = child
        self.data["processes"][name] = child.pid
        self.update()
        return child

    def guard(self):
        if self.stopping or (self.folder / "stop.request").exists():
            raise InterruptedError("Presenter requested stop")
        for name in ("server", "stack"):
            child = self.children.get(name)
            if child is not None and child.poll() is not None:
                raise RuntimeError(f"{name} exited ({child.returncode})")

    def wait(self, predicate, seconds, description):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.guard()
            if predicate():
                return
            time.sleep(0.25)
        raise RuntimeError("Timeout: " + description)

    def tool(self, name, cmd, timeout):
        from run_controller_comparison import interrupt

        child = self.launch(name, cmd)
        try:
            self.wait(lambda: child.poll() is not None, timeout, name)
        finally:
            interrupt(child, 12)
        if child.returncode:
            raise RuntimeError(
                f"{name} failed ({child.returncode}): "
                + " ".join(tail(self.folder / (name + ".log"))[-2:])[-800:]
            )

    def probe(self, phase):
        key = "check-" + phase + "-" + utc()
        self.update(last_probe=key + ".json")
        preview = (
            ["--preview-receipt", str(self.folder / "preview.json")]
            if phase == "ready"
            else []
        )
        self.tool(
            key,
            [
                PYTHON,
                "scripts/final_demo_readiness.py",
                "--phase",
                phase,
                *preview,
                "--output",
                str(self.folder / (key + ".json")),
            ],
            50,
        )

    def wait_for_probe(self, phase):
        """Keep individual failed startup observations while components settle."""
        deadline = time.monotonic() + 65
        while True:
            try:
                self.probe(phase)
                return
            except RuntimeError:
                self.guard()
                receipt = self.folder / self.data["last_probe"]
                if not receipt.is_file() or time.monotonic() >= deadline:
                    raise
                time.sleep(1)

    def prepare(self):
        import carla
        from run_controller_comparison import converters, paths, snapshot_ready

        if port_busy() or converters():
            raise RuntimeError(
                "Existing CARLA port or raw converter; close its owning session"
            )
        server = (
            Path(os.getenv("CARLA_ROOT", str(Path.home() / "carla")))
            / "CarlaUE4/Binaries/Linux/CarlaUE4-Linux-Shipping"
        )
        self.launch(
            "server",
            [
                str(server),
                "CarlaUE4",
                "-quality-level=Epic",
                "-windowed",
                "-ResX=960",
                "-ResY=540",
                "-abslog=" + str(self.folder / "epic.log"),
            ],
        )

        def server_ready():
            client = carla.Client("127.0.0.1", 2000)
            client.set_timeout(1)
            try:
                world = client.get_world()
                snapshot_ready(world)
            except RuntimeError:
                return False
            if client.get_server_version() != "0.9.16" or world.get_actors().filter(
                "vehicle.*"
            ):
                raise ValueError("Expected a fresh CARLA 0.9.16 world without vehicles")
            return True

        self.wait(server_ready, 100, "CARLA RPC")
        self.tool(
            "preflight",
            [
                PYTHON,
                "scripts/midterm_rehearsal_probe.py",
                "preflight",
                "--output",
                str(self.folder),
            ],
            30,
        )
        self.launch(
            "stack",
            MAIN + ["stack", "--controller-mode", "nmpc_active", "--rviz", "false"],
        )

        def loaded():
            links = paths(self.folder / "stack.log", "STACK EVIDENCE ")
            if len(links) != 1 or not (links[0] / "stack.log").exists():
                return False
            self.data["stack"] = str(links[0])
            log = (links[0] / "stack.log").read_text(errors="replace")
            return all(
                s in log
                for s in (
                    "Loaded node '/trajectory_follower'",
                    "behavior_planning/behavior_path_planner' in container",
                    "Loaded node '/planning/planning_validator'",
                    "Registered sensor: imu",
                )
            )

        self.wait(loaded, 150, "Autoware components and CARLA interface")
        self.wait_for_probe("pre-route")
        self.data["initial_scene"] = scene_inventory()
        self.stack_processes = psutil.Process(self.children["stack"].pid).children(
            recursive=True
        )
        self.data["stack_child_pids"] = [p.pid for p in self.stack_processes]
        self.stack_ready = True
        self.tool(
            "route-set",
            [
                PYTHON,
                "scripts/final_demo_route.py",
                "set",
                str(self.folder / "preview.json"),
            ],
            45,
        )
        if self.hud:
            self.launch(
                "hud",
                [
                    "ros2",
                    "launch",
                    "project_support",
                    "demo_hud.launch.py",
                    "project_root:=" + str(ROOT),
                    "config_file:=" + str(ROOT / "configs/midterm_demo_adaptive.yaml"),
                ],
            )
            self.update(hud_active=True)
            self.wait(
                self.hud_ready, 45, "10 seconds of advancing displayed camera frames"
            )
        self.wait_for_probe("ready")
        self.update(
            "READY", phase="STATIONARY_PREVIEW", ready_monotonic=time.monotonic()
        )
        print("정차 대기 · 다른 터미널에서 scripts/final_demo.sh start", flush=True)

    def hud_ready(self):
        if self.children["hud"].poll() is not None:
            raise RuntimeError(
                "HUD exited before readiness; see hud.log or prepare without --hud"
            )
        samples = [
            json.loads(line.split("HUD_FRAME ", 1)[1])
            for line in tail(self.folder / "hud.log")
            if "HUD_FRAME {" in line
        ][-11:]
        return (
            len(samples) == 11
            and time.monotonic() - samples[-1]["monotonic"] < 2
            and all(r["frame"] and 0 <= r["age_s"] < 1 for r in samples)
            and all(a["frame"] < b["frame"] for a, b in zip(samples, samples[1:]))
        )

    def monitor_hud(self):
        if not self.data.get("hud_active"):
            return
        child = self.children["hud"]
        if (
            (self.folder / "hud-off.request").exists()
            and not self.data.get("hud_stop_sent")
            and child.poll() is None
        ):
            child.send_signal(signal.SIGINT)
            self.update(hud_stop_sent=True)
        if child.poll() is not None:
            self.update(
                hud_active=False,
                hud_exit=child.returncode,
                hud_exit_monotonic=time.monotonic(),
                hud_exit_wall_time=time.time(),
            )
            print(
                "HUD 종료 · 미션 상태는 네이티브 실행기가 계속 판정합니다.", flush=True
            )

    def drive(self):
        from run_controller_comparison import collect_links

        check_at = time.monotonic() + 20
        while not (self.folder / "start.request").exists():
            self.guard()
            self.monitor_hud()
            if time.monotonic() >= check_at:
                self.update("CHECKING")
                self.probe("ready")
                self.update("READY")
                check_at = time.monotonic() + 20
            time.sleep(0.2)
        self.guard()
        self.update("START_CHECK")
        self.probe("ready")
        self.tool(
            "route-clear",
            [
                PYTHON,
                "scripts/final_demo_route.py",
                "clear",
                str(self.folder / "preview.json"),
            ],
            45,
        )
        self.guard()
        child = self.launch(
            "mission",
            [
                "bash",
                "scripts/run_context_adaptive_nmpc.sh",
                "mission",
                "--weight-mode",
                "adaptive",
            ],
        )
        self.update(
            "RUNNING",
            mission_started=True,
            phase="NATIVE_ROUTE_SETUP",
            mission_monotonic=time.monotonic(),
        )
        deadline = time.monotonic() + 600
        while child.poll() is None:
            self.guard()
            self.monitor_hud()
            if time.monotonic() > deadline:
                raise RuntimeError("Native mission timeout")
            if "mission" not in self.data:
                collect_links(self.folder, "adaptive", self.data)
            if "mission" in self.data:
                root = Path(self.data["mission"])
                parking = tail(root / "mission/parking.log", 2000)
                phase = next(
                    (
                        s
                        for s in reversed(parking)
                        if s.startswith(
                            (
                                "ROAD_DRIVING",
                                "PARKING",
                                "PLANNING",
                                "FOLLOW",
                                "SHIFT",
                                "BRAKE",
                                "PARKED",
                            )
                        )
                    ),
                    None,
                )
                if phase == "ROAD_DRIVING":
                    signals = tail(root / "mission/signals.log", 1500)
                    if signals:
                        phase += " | " + signals[-1][-170:]
                if phase and phase != self.data["phase"]:
                    self.update(phase=phase)
                    print(phase, flush=True)
            time.sleep(0.5)
        collect_links(self.folder, "adaptive", self.data)
        if child.returncode:
            failure = Path(self.data.get("context", self.folder)) / "failure.yaml"
            info = yaml.safe_load(failure.read_text()) if failure.is_file() else {}
            try:
                details = native_failure(self.data)
            except (OSError, yaml.YAMLError) as exc:
                details = [info.get("error", "Native mission aborted"), str(exc)]
            self.update(native_failure=details)
            raise RuntimeError(
                f"Native mission failed ({child.returncode}): "
                + (" | ".join(details) or info.get("error", "see mission.log"))
            )
        result = read_result(self.data)
        self.update(result=result, mission_end_monotonic=time.monotonic())
        print(json.dumps(result, ensure_ascii=False), flush=True)

    def release_converter(self, converters):
        ledger = Path(self.data["full"]) / "controller_ownership.yaml"
        if not ledger.is_file():
            return
        for event in yaml.safe_load(ledger.read_text())["events"]:
            if (
                event.get("label") != "restored"
                or converters().get(event["pid"]) != event["command"]
            ):
                continue
            try:
                proc = psutil.Process(event["pid"])
                if self.data["created"] <= proc.create_time() <= event["wall_time"]:
                    proc.send_signal(signal.SIGINT)
                    self.data["restored_converter_pid"] = proc.pid
                    proc.wait(timeout=5)
            except psutil.NoSuchProcess:
                continue

    def cleanup(self):
        from run_controller_comparison import collect_links, converters, interrupt

        issues = []

        def stop(name, timeout):
            try:
                interrupt(self.children.get(name), timeout)
                return True
            except subprocess.TimeoutExpired:
                issues.append(name + " shutdown timed out")
                return False

        if not stop("mission", 120):
            return issues  # Keep the gate/interface alive for the native stop path.
        collect_links(self.folder, "adaptive", self.data)
        stop("hud", 20)
        self.data["hud_active"] = False
        stack = self.children.get("stack")
        # The native mission owns and cleans its own parking scene. Inspect what
        # remains before releasing the interface, without sweeping other ledgers.
        if self.stack_ready and stack.poll() is None:
            try:
                baseline = self.data["initial_scene"]
                until = time.monotonic() + 5
                while True:
                    final = scene_inventory()
                    if final == baseline or time.monotonic() >= until:
                        break
                    time.sleep(0.25)
                self.data["final_scene"] = final
                if final != baseline:
                    issues.append(
                        "Vehicle/sensor/prop inventory differs from prepared world"
                    )
            except Exception as exc:
                issues.append("Final scene inspection: " + str(exc))
        if not stop("stack", 100):
            return issues
        if self.data.get("full"):
            try:
                self.release_converter(converters)
            except (OSError, ValueError, KeyError, psutil.Error, yaml.YAMLError) as exc:
                issues.append("Converter cleanup: " + str(exc))
        server = self.children.get("server")
        if server:
            for sig, period in (
                (signal.SIGINT, 15),
                (signal.SIGTERM, 15),
                (signal.SIGKILL, 8),
            ):
                if server.poll() is not None:
                    break
                server.send_signal(sig)
                try:
                    server.wait(period)
                except subprocess.TimeoutExpired:
                    pass
            if server.poll() is None or port_busy():
                issues.append("CARLA port/server still active")
        if stack and converters():
            issues.append("Raw converter still active")
        remaining = []
        for proc in getattr(self, "stack_processes", []):
            try:
                if proc.is_running() and proc.status() != psutil.STATUS_ZOMBIE:
                    remaining.append(proc.pid)
            except psutil.NoSuchProcess:
                pass
        self.data["remaining_stack_pids"] = remaining
        if remaining:
            issues.append("Stack descendants still active: " + str(remaining))
        if self.data.get("stack"):
            lines = tail(Path(self.data["stack"]) / "stack.log", 150000)
            self.data["stack_crashes"] = [s for s in lines if "exit code -11" in s]
        return issues


def first_road_failure(control):
    """Return the first failed cycle and its predecessor from native evidence."""
    if control.is_file():
        previous = None
        with control.open(newline="") as handle:
            for row in csv.DictReader(handle):
                if row.get("failure"):
                    return row, previous
                previous = row
    return None


def native_failure(record):
    details = []
    if record.get("full"):
        validation = Path(record["full"]) / "validation.yaml"
        if validation.is_file():
            cause = (yaml.safe_load(validation.read_text()) or {}).get("nmpc") or {}
            if cause.get("failure"):
                details.append(str(cause["failure"])[:240])
        diagnosis = first_road_failure(validation.with_name("control.csv"))
        if diagnosis and "STALE_APPLIED_COMMAND" in diagnosis[0]["failure"]:
            row, previous = diagnosis
            age = row.get("applied_receipt_age_s") or "unknown"
            details.append(f"Road gate output last received {age} s ago "
                           "(limit 0.300 s); stopped before the next solve")
            if previous and previous.get("solve_time_ms"):
                details.append("Previous solve duration: " + previous["solve_time_ms"] + " ms")
    if record.get("mission"):
        root = Path(record["mission"])
        for path in (root / "signal").glob("*/traffic_signal_validation.yaml"):
            signal_result = yaml.safe_load(path.read_text()) or {}
            if signal_result.get("status") == "FAILED" and signal_result.get("reason"):
                details.append(str(signal_result["reason"]))
        result = root / "result.yaml"
        if result.is_file():
            reason = (yaml.safe_load(result.read_text()) or {}).get("error")
            if reason:
                details.append(str(reason)[:240])
    return details


def read_result(record):
    summary = yaml.safe_load((Path(record["context"]) / "summary.yaml").read_text())
    main = yaml.safe_load((Path(record["mission"]) / "result.yaml").read_text())
    parking = main["parking"]
    full = yaml.safe_load((Path(record["full"]) / "validation.yaml").read_text())
    road = full["nmpc"]
    handoff = summary["strict_handoff"]
    result = dict(
        mission=main["status"],
        parking=parking["state"],
        approval=summary["status"],
        signal=summary["signals"],
        final_parking=summary["final_parking"],
        gear_changes=len(parking["actual_gear_transitions"]),
        measured_gears=[row["to_gear"] for row in parking["actual_gear_transitions"]],
        release_speed_mps=handoff["road_release_speed_mps"],
        handoff_stop_s=handoff["stable_stop_duration_sim_s"],
        solver=summary["actual_solver"],
        overlap=handoff["command_overlap_count"],
        road_collisions=len(full["collisions"]),
        road_safe_stop=full["safe_stop"],
        road_failure=road["failure"],
        period_overruns=road["period_overruns"],
        missed_cycles=road["missed_cycles"],
        road_period_ms=road["cycle_period_ms"],
    )
    if not (
        result["mission"] == "SUCCESS"
        and result["parking"] == "PARKED"
        and summary["status"] == "PASS"
        and summary["evidence_kind"] == "live"
        and summary["weight_mode"] == "adaptive"
        and summary["adaptive_shadow"] is False
        and summary["checks"]
        and all(v is True for v in summary["checks"].values())
    ):
        raise RuntimeError("Native live Adaptive acceptance incomplete")
    return result


def supervise(hud):
    # This stable, read-only inode is shared with repository pytest sessions.
    with (ROOT / "scripts/final_demo.sh").open() as rehearsal:
        try:
            fcntl.flock(rehearsal, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise RuntimeError("A rehearsal or repository test session is active") from exc
        return run_session(hud)


def run_session(hud):
    BASE.mkdir(parents=True, exist_ok=True)
    with (ROOT / "results/.controller_comparison.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        folder = BASE / utc()
        folder.mkdir()
        session = Session(folder, hud)

        def halt(*_):
            session.stopping = True

        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            signal.signal(sig, halt)
        session.update("PREPARING")
        save(BASE / "current.json", {"id": folder.name})
        print("DEMO EVIDENCE", folder, flush=True)
        verdict = "FAILED"
        try:
            session.prepare()
            session.drive()
            verdict = "SUCCESS"
        except InterruptedError as exc:
            verdict = "ABORTED" if session.data["mission_started"] else "STOPPED"
            session.update(error=str(exc))
        except Exception as exc:
            session.update(error=str(exc))
        finally:
            session.update("CLEANING", mission_verdict=verdict)
            try:
                errors = session.cleanup()
            except Exception as exc:
                errors = [str(exc)]
            session.update(
                "FAILED" if errors else verdict,
                cleanup_ok=not errors,
                cleanup_errors=errors,
                space_at_end=shutil.disk_usage(folder).free,
            )
            if errors:
                print("Cleanup:", errors, flush=True)
        return 0 if session.data["state"] in {"SUCCESS", "STOPPED"} else 2


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "action", choices=("prepare", "start", "status", "stop", "reset", "hud-off")
    )
    parser.add_argument(
        "--hud", action="store_true", help="display the live camera during this session"
    )
    args = parser.parse_args()
    if args.hud and args.action not in ("prepare", "reset"):
        parser.error("--hud is a preparation option")
    try:
        if args.action in ("prepare", "reset"):
            return supervise(args.hud)
        folder = BASE / json.loads((BASE / "current.json").read_text())["id"]
        if args.action != "status":
            request(folder, args.action)
            await_request(folder, args.action)
            return 0
        return print_status(folder)
    except (OSError, ValueError, RuntimeError) as exc:
        print(f"{args.action} failed: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
