"""Repeat two independently reset Town05 road segments using native C/D guards."""

import argparse
import fcntl
import hashlib
import os
from pathlib import Path
import signal
import time

import yaml

from final_demo import ROOT, Session, utc
from final_demo_readiness import collect_identity, collect_proofs
from run_controller_comparison import paths

STAGES = {"R1": "C", "R2": "D"}


def trial(root, block, scenario, mode):
    folder = root / f"{block:02d}-{scenario}-{mode}-{utc()}"
    folder.mkdir(parents=True, exist_ok=False)
    session = Session(folder, False)
    identity, errors = collect_identity()
    session.data.update(scenario=scenario, mode=mode, block=block, identity=identity,
                        approval=collect_proofs(identity),
                        runner_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest())
    session.update("PREPARING")
    old = {sig: signal.signal(sig, lambda *_: setattr(session, "stopping", True))
           for sig in (signal.SIGTERM, signal.SIGINT)}
    verdict = "FAILED"
    try:
        if errors:
            raise RuntimeError(str(errors))
        session.prepare()
        session.tool("route-clear", [os.sys.executable, "scripts/final_demo_route.py", "clear",
                                    str(folder / "preview.json")], 45)
        child = session.launch("mission", ["bash", "scripts/run_nmpc_active.sh", "--stage",
                               STAGES[scenario], "--weight-mode", {"F":"fixed","A":"adaptive"}[mode]])
        session.update("RUNNING", mission_started=True)
        session.wait(lambda: child.poll() is not None, 600, "Road stage completion")
        directory, = paths(folder / "mission.log", "ACTIVE EVIDENCE ")
        report = yaml.safe_load((directory / "validation.yaml").read_text())
        session.data.update(full=str(directory), native_status=report["status"],
                            native_reason=report.get("error") or report["nmpc"].get("failure"))
        if child.returncode or report["status"] != "PASS":
            raise RuntimeError(str(session.data["native_reason"] or report["status"]))
        verdict = "SUCCESS"
    except (Exception, KeyboardInterrupt) as exc:
        session.update(error=str(exc))
    finally:
        links = paths(folder / "mission.log", "ACTIVE EVIDENCE ")
        if len(links) == 1:
            session.data["full"] = str(links[0])
        cleanup = session.cleanup()
        for sig, handler in old.items():
            signal.signal(sig, handler)
        session.update("FAILED" if cleanup else verdict, cleanup_errors=cleanup,
                       cleanup_ok=not cleanup)
    return session.data


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--campaign", required=True, type=Path)
    parser.add_argument("--blocks", type=int, choices=(1, 2, 3), default=2)
    args = parser.parse_args()
    order = [("R1", "F"), ("R2", "A"), ("R1", "A"), ("R2", "F")]
    with (ROOT/"scripts/final_demo.sh").open() as demo, (ROOT/"results/.controller_comparison.lock").open("a") as lock:
        for handle in (demo, lock):
            fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
        failures = 0
        for block in range(1, args.blocks+1):
            for scenario, mode in order if block % 2 else reversed(order):
                data = trial(args.campaign.resolve(), block, scenario, mode)
                failures += data["state"] != "SUCCESS"
                if not data["cleanup_ok"] or failures >= 2 or data.get("error") == "Presenter requested stop":
                    return 2
                time.sleep(2)
    return int(bool(failures))


if __name__ == "__main__":
    raise SystemExit(main())
