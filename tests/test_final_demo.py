"""Presentation controls must fail closed, including after a stale session."""

import json
import os
from pathlib import Path
import sys

import psutil
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import final_demo as demo


def session(folder, state="READY", **fields):
    data = dict(state=state, pid=os.getpid(), created=psutil.Process().create_time())
    demo.save(folder / "state.json", dict(data, **fields))


def test_start_is_one_explicit_request(tmp_path):
    session(tmp_path)
    assert not (tmp_path / "start.request").exists()
    demo.request(tmp_path, "start")
    with pytest.raises(FileExistsError):
        demo.request(tmp_path, "start")


@pytest.mark.parametrize(
    "state", ["PREPARING", "START_CHECK", "RUNNING", "CLEANING", "FAILED"]
)
def test_no_start_outside_ready(tmp_path, state):
    session(tmp_path, state)
    with pytest.raises(ValueError):
        demo.request(tmp_path, "start")
    assert not (tmp_path / "start.request").exists()


def test_reused_pid_is_not_ready(tmp_path):
    session(tmp_path, created=0)
    assert demo.state_of(tmp_path)["state"] == "FAILED"
    with pytest.raises(ValueError):
        demo.request(tmp_path, "start")


def test_stop_clean_session_is_idempotent(tmp_path):
    session(tmp_path, "SUCCESS", cleanup_ok=True)
    demo.request(tmp_path, "stop")
    assert not (tmp_path / "stop.request").exists()


def test_hud_requires_advancing_displayed_frames(tmp_path, monkeypatch):
    from types import SimpleNamespace

    viewer = demo.Session(tmp_path, True)
    viewer.children["hud"] = SimpleNamespace(poll=lambda: None)
    monkeypatch.setattr(demo.time, "monotonic", lambda: 11)
    path = tmp_path / "hud.log"

    def fill(frames):
        path.write_text(
            "".join(
                "HUD_FRAME " + json.dumps(dict(frame=n, age_s=0.05, monotonic=i)) + "\n"
                for i, n in enumerate(frames, 1)
            )
        )

    fill([1] * 11)
    assert not viewer.hud_ready()
    fill(range(1, 12))
    assert viewer.hud_ready()


def test_reset_does_not_share_requests_between_sessions(tmp_path):
    first, second = tmp_path / "first", tmp_path / "second"
    first.mkdir()
    second.mkdir()
    session(first)
    session(second)
    demo.request(first, "start")
    assert not (second / "start.request").exists()
    demo.request(second, "start")


def test_absent_or_foreign_converter_is_never_signalled(tmp_path, monkeypatch):
    import yaml

    supervisor = demo.Session(tmp_path, False)
    supervisor.data["full"] = str(tmp_path)
    (tmp_path / "controller_ownership.yaml").write_text(
        yaml.safe_dump(
            {"events": [{"label": "restored", "pid": 123, "command": ["owned"]}]}
        )
    )

    def unexpected_lookup(*_):
        pytest.fail("Foreign PID must not be used")

    monkeypatch.setattr(psutil, "Process", unexpected_lookup)
    supervisor.release_converter(lambda: {123: ["foreign"]})
    supervisor.release_converter(lambda: {})


def test_prepare_rejects_concurrent_repository_tests():
    # The repository conftest holds a shared rehearsal lock throughout this test.
    with pytest.raises(RuntimeError, match="test session is active"):
        demo.supervise(False)


def test_stale_applied_failure_explains_which_cycle_stopped(tmp_path):
    (tmp_path / "control.csv").write_text(
        "failure,solve_time_ms,applied_receipt_age_s\n,5.9,0.088\n"
        "ValueError: STALE_APPLIED_COMMAND,,0.428\n")
    details = demo.native_failure({"full": str(tmp_path)})
    assert "0.428 s ago" in details[0] and "before the next solve" in details[0]
    assert "5.9 ms" in details[1]



def test_status_displays_first_road_failure_separately_from_shutdown(tmp_path, capsys):
    session(tmp_path, state="FAILED", phase="PARKING_FAILED", full=str(tmp_path))
    (tmp_path / "control.csv").write_text(
        "phase,failure\nROAD_DRIVING,STALE_APPLIED_COMMAND\nPARKING,STOPPING\n")
    assert demo.print_status(tmp_path) == 2
    output = capsys.readouterr().out
    assert 'phase = "ROAD_DRIVING"' in output
    assert 'last_reported_phase = "PARKING_FAILED"' in output
    assert demo.state_of(tmp_path)["phase"] == "PARKING_FAILED"
