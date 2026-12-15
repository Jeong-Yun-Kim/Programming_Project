"""Drive the factorial study only through private current-source Full Mission admissions."""

import argparse
import hashlib
import fcntl
import json
from pathlib import Path
import shutil
import signal
import subprocess
import sys

import yaml

from final_demo import ROOT, Session, native_failure, utc
from run_controller_comparison import collect_links, paths

STUDY = ROOT / "experiments/nmpc_ablation"
sys.path.insert(0, str(STUDY))
from build_study import build


class ParkingStudySession(Session):
    """Open the measured town directly, retaining the native server and readiness checks."""

    def launch(self, name, cmd):
        if name == "server":
            cmd = [*cmd[:2], "/Game/Carla/Maps/Town05", *cmd[2:]]
            self.data["server_argv"] = cmd
        return super().launch(name, cmd)


def receipt_links(tree, base, stage, paths_in):
    dest = tree / "results" / base / stage
    dest.mkdir(parents=True, exist_ok=True)
    for path in paths_in:
        # Only link a single immutable receipt, never a writable producer directory.
        item = dest / path.parent.name / path.name
        if item.exists():
            continue
        item.parent.mkdir(exist_ok=True)
        item.symlink_to(path.resolve())


def prepare_tree(base, scenario, arm):
    tree = base / "inputs" / f"{scenario}-{arm}"
    if not tree.exists():
        build(tree, scenario, arm)
    manifest = json.loads((tree / "study.json").read_text())
    from hashlib import sha256

    for name, expected in manifest["sha256"].items():
        src = (STUDY / name) if (STUDY / name).is_file() else tree / "scripts" / name
        if sha256(src.read_bytes()).hexdigest() != expected:
            raise ValueError("Study input changed: " + str(src))
    # Native gate rechecks stage, identity, calibration and evidence_kind itself.
    receipt_links(
        tree,
        "nmpc_active",
        "E",
        sorted((ROOT / "results/nmpc_active/E").glob("*/validation.yaml")),
    )
    for path in sorted(
        (base / "inputs").glob("*/results/nmpc_parking/*/*/validation.yaml")
    ):
        if not path.is_symlink() and tree not in path.parents:
            receipt_links(tree, "nmpc_parking", path.parents[1].name, [path])
    return tree


def native_query(tree):
    script = """from pathlib import Path
import sys,json
sys.path.insert(0,'scripts')
from nmpc_source_identity import source_identity
from run_context_adaptive_nmpc import latest_proof, require_shadow_proof
r=Path.cwd()
ids={s:source_identity(r,s) for s in ('parking','road','full')}
park=latest_proof('active_full')
try:
    shadow=str(require_shadow_proof(r/'results/context_adaptive_nmpc',ids['full']))
except RuntimeError:
    shadow=None
print(json.dumps(dict(identity=ids,parking=str(park) if park else None,shadow=shadow)))"""
    return json.loads(
        subprocess.check_output([sys.executable, "-c", script], cwd=tree, text=True)
    )


def attempt(base, tree, stage, block):
    case = json.loads((tree / "study.json").read_text())
    folder = (
        base
        / "attempts"
        / f"{block:02}-{case['scenario']}-{case['arm']}-{stage}-{utc()}"
    )
    folder.mkdir(parents=True, exist_ok=False)
    session = ParkingStudySession(folder, False)
    session.data.update(
        scenario=case["scenario"],
        mode=case["arm"],
        study=str(tree),
        study_manifest=case,
        runner_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        stage=stage,
        block=block,
        prerequisites=native_query(tree),
    )
    session.data["host_before"] = {
        f: Path("/proc/" + f).read_text()
        for f in ("meminfo", "pressure/memory", "pressure/io")
    }
    session.update("PREPARING")
    old = {
        s: signal.signal(s, lambda *_: setattr(session, "stopping", True))
        for s in (signal.SIGINT, signal.SIGTERM)
    }
    verdict = "FAILED"
    try:
        session.prepare()
        session.tool(
            "route-clear",
            [
                sys.executable,
                "scripts/final_demo_route.py",
                "clear",
                str(folder / "preview.json"),
            ],
            45,
        )
        child = session.launch(
            "mission",
            ["bash", str(tree / "scripts/run_context_adaptive_nmpc.sh"), stage],
        )
        session.update("RUNNING", mission_started=True)
        session.wait(
            lambda: child.poll() is not None, 1800 if stage == "prepare" else 600, stage
        )
        collect_links(folder, "adaptive", session.data)
        (context,) = paths(folder / "mission.log", "CONTEXT EVIDENCE ")
        session.data["context"] = str(context)
        if child.returncode:
            failure = context / "failure.yaml"
            raise RuntimeError(
                failure.read_text()
                if failure.is_file()
                else f"Child exit {child.returncode}"
            )
        receipt = context / (
            "preparation.yaml" if stage == "prepare" else "summary.yaml"
        )
        result = yaml.safe_load(receipt.read_text())
        if result.get("status") != "PASS":
            raise RuntimeError("Native acceptance failed")
        session.data["receipt"] = str(receipt)
        verdict = "SUCCESS"
    except (Exception, KeyboardInterrupt) as err:
        session.update(error=str(err))
    finally:
        cleanup = session.cleanup()
        if verdict != "SUCCESS" and session.data.get("full"):
            try:
                session.data["failure_details"] = native_failure(session.data)
            except (ValueError, OSError, KeyError) as e:
                session.data["failure_details"] = [str(e)]
        for s, handler in old.items():
            signal.signal(s, handler)
        session.update(
            "FAILED" if cleanup else verdict,
            cleanup_errors=cleanup,
            cleanup_ok=not cleanup,
        )
    return session.data


def campaign(base, blocks):
    order = [
        ("P1", "F"),
        ("P2", "AB"),
        ("P1", "A"),
        ("P2", "B"),
        ("P1", "B"),
        ("P2", "A"),
        ("P1", "AB"),
        ("P2", "F"),
    ]
    failures = 0
    for block in range(1, blocks + 1):
        for scenario, arm in order if block % 2 else reversed(order):
            previous = [
                json.loads(path.read_text())
                for path in (base / "attempts").glob(
                    f"{block:02}-{scenario}-{arm}-mission-*/state.json"
                )
            ]
            if previous:
                if any(run["state"] not in ("FAILED", "SUCCESS") for run in previous):
                    raise RuntimeError(
                        "An earlier attempt lacks terminal cleanup evidence"
                    )
                continue
            tree = prepare_tree(base, scenario, arm)
            proof = native_query(tree)
            stages = (
                ([] if proof["parking"] else ["prepare"])
                + ([] if proof["shadow"] else ["shadow"])
                + ["mission"]
            )
            for stage in stages:
                if shutil.disk_usage(base).free < 3 * 1024**3:
                    raise RuntimeError("Insufficient evidence storage")
                result = attempt(base, tree, stage, block)
                if result["state"] != "SUCCESS":
                    failures += 1
                    if (
                        not result["cleanup_ok"]
                        or failures >= 2
                        or result.get("error") == "Presenter requested stop"
                        or result.get("error") == "server exited (-11)"
                    ):
                        return 2
                    break
    return int(bool(failures))


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--campaign", required=True, type=Path)
    p.add_argument("--blocks", type=int, choices=(1, 2, 3), default=2)
    a = p.parse_args()
    with (
        (ROOT / "scripts/final_demo.sh").open() as demo,
        (ROOT / "results/.controller_comparison.lock").open("a") as lock,
    ):
        for f in (demo, lock):
            fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
        raise SystemExit(campaign(a.campaign.resolve(), a.blocks))
