"""Materialize a private study checkout. Native proof directories are never writable aliases."""

import argparse
import difflib
import hashlib
import json
from pathlib import Path
import shutil
import subprocess

import yaml

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]


def edit(path, before, after):
    source = path.read_text()
    if source.count(before) != 1:
        raise ValueError(f"Native source layout changed: {path.name} {before!r}")
    path.write_text(source.replace(before, after))


def build(target, scenario, arm):
    cases = yaml.safe_load((HERE / "scenarios.yaml").read_text())
    if scenario not in ("P1", "P2", "P3") or arm not in cases[scenario]["arms"]:
        raise ValueError("Unknown parking experiment")
    offset = tuple(
        cases[scenario][k]
        for k in ("offset_map_x_m", "offset_map_y_m", "offset_yaw_rad")
    )
    target.mkdir(parents=True, exist_ok=False)
    # Only source files that the integration actually edits need private copies.
    for name in ("configs", "build", ".venv", "ros2_ws"):
        (target / name).symlink_to(ROOT / name, target_is_directory=True)
    scripts = target / "scripts"
    shutil.copytree(
        ROOT / "scripts", scripts, ignore=shutil.ignore_patterns("__pycache__", "*.pyc")
    )
    ctx = scripts / "run_context_adaptive_nmpc.py"
    # The full-scope fingerprint binds the arm and start pose for both shadow and actual.
    with ctx.open("a") as out:
        out.write(f"\nSTUDY_ARM = {arm!r}\nSTUDY_OFFSET = {offset!r}\n")
    runtime = scripts / "nmpc_parking_runtime.py"
    edit(
        runtime,
        "max_wheel_angle, front_track, planner):",
        "max_wheel_angle, front_track, planner, *, study_arm=None):",
    )
    edit(
        runtime,
        "self.context_runtime = ContextRuntime(",
        "context_type = ContextRuntime if study_arm is None else StudyContext\n"
        "        self.context_runtime = context_type(",
    )
    edit(
        runtime,
        "os.environ.get('NMPC_ADAPTIVE_SHADOW', '0') == '1')",
        "os.environ.get('NMPC_ADAPTIVE_SHADOW', '0') == '1', "
        "**({'study_mode': study_arm} if study_arm is not None else {}))",
    )
    # Keep the adapter bytes inside the existing parking/full source manifest.
    with runtime.open("a") as out:
        out.write("\n" + (HERE / "policy.py").read_text())
    prep = scripts / "run_nmpc_parking.py"
    edit(
        prep,
        "def prepare(folder):",
        "def prepare(folder, owner=None, offset=(0.0,0.0,0.0)):",
    )
    edit(
        prep,
        "    owner = RosOwner()",
        "    created_owner = owner is None\n    owner = RosOwner() if created_owner else owner",
    )
    edit(
        prep,
        "p = fixture['handoff_actual']",
        "p = list(fixture['handoff_actual'])\n        p[:3] = [a+b for a,b in zip(p[:3],offset)]",
    )
    edit(
        prep,
        "        owner.close()",
        "        if created_owner:\n            owner.close()",
    )
    drive = scripts / "run_parking.py"
    edit(
        drive,
        "                                              planner)",
        "                                              planner, study_arm=STUDY_ARM if args.mode == 'handoff' else None)",
    )
    edit(
        drive,
        "            owner.request(True)",
        """            if args.mode == 'handoff':
                from run_context_adaptive_nmpc import STUDY_ARM, STUDY_OFFSET
                from run_nmpc_parking import prepare
                prepare(folder, owner=owner, offset=STUDY_OFFSET)
                settled = pose(ego)
                nominal = yaml.safe_load((ROOT/'configs/parking/reverse_collision_map_20261011.yaml').read_text())['handoff_actual']
                desired = [a+b for a,b in zip(nominal[:3],STUDY_OFFSET)]
                report['study_start'] = dict(requested=desired, measured=settled, frame=world.get_snapshot().frame)
                if (math.dist(settled[:2], desired[:2]) > .02 or abs(wrap(settled[2]-desired[2])) > .01
                        or ego.get_velocity().length() >= .05 or not owner.road_cleaned_up()
                        or owner.gate or time.monotonic()-owner.gate_wall >= .5):
                    raise RuntimeError('Controlled stopped parking initialization failed')
            owner.request(True)""",
    )
    edit(
        drive,
        "        metadata = path_metadata(path)",
        """        metadata = path_metadata(path)
        if args.mode == 'handoff' and metadata['directions'] != [1,-1,1,-1]:
            raise RuntimeError('Study path lacks required forward/reverse maneuver')""",
    )
    analyzer = scripts / "analyze_context_adaptive_nmpc.py"
    edit(
        analyzer,
        "    for rows in streams:",
        "    for stream_index, rows in enumerate(streams):",
    )
    edit(
        analyzer,
        "expected_weights = provider.weights(alpha) if active else provider.fixed",
        """from run_context_adaptive_nmpc import STUDY_ARM
            arm = STUDY_ARM if stream_index == 1 else 'AB'
            stage_active = active and arm in ('A', 'AB')
            goal_active = active and arm in ('B', 'AB')
            if stream_index == 1:
                counts['active_injection_mismatch'] += int(row['study_arm'] != arm or row['study_actual_arm'] != (arm if active else 'F'))
                counts['active_injection_mismatch'] += int(abs(float(row['actual_alpha']) - (alpha if stage_active else .5)) > 1e-12)
                cost = float(row['actual_goal_cost'])
                counts['active_injection_mismatch'] += int(cost < 0 or ((not goal_active or beta == 0) and cost != 0))
                counts['active_injection_mismatch'] += int(abs(float(row['candidate_beta']) - (beta if arm in ('B','AB') else 0.0)) > 1e-12)
                for key in provider.names:
                    desired = provider.weights(alpha) if arm in ('A','AB') else provider.fixed
                    counts['active_injection_mismatch'] += int(abs(float(row['candidate_'+key]) - getattr(desired,key)) > 1e-12)
            expected_weights = provider.weights(alpha) if stage_active else provider.fixed""",
    )
    edit(analyzer, "(beta if active else 0.0)", "(beta if goal_active else 0.0)")
    manifest = {
        p.name: hashlib.sha256(p.read_bytes()).hexdigest()
        for p in (
            runtime,
            prep,
            drive,
            ctx,
            analyzer,
            HERE / "policy.py",
            HERE / "scenarios.yaml",
            Path(__file__),
        )
    }
    with (target / "study.patch").open("x") as diff:
        for derived in (runtime, prep, drive, ctx, analyzer):
            name = "scripts/" + derived.name
            diff.writelines(
                difflib.unified_diff(
                    (ROOT / name).read_text().splitlines(True),
                    derived.read_text().splitlines(True),
                    fromfile="a/" + name,
                    tofile="b/" + name,
                )
            )
    (target / "study.json").write_text(
        json.dumps(
            dict(
                scenario=scenario,
                arm=arm,
                sha256=manifest,
                head=subprocess.check_output(
                    ["git", "rev-parse", "HEAD"], cwd=ROOT, text=True
                ).strip(),
            ),
            indent=2,
        )
    )
    return target


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("target", type=Path)
    p.add_argument("scenario", choices=["P1", "P2", "P3"])
    p.add_argument("arm", choices=["F", "A", "B", "AB"])
    a = p.parse_args()
    build(a.target, a.scenario, a.arm)
