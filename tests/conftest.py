"""Keep repository regression workloads out of fresh presentation sessions."""
import fcntl
from pathlib import Path

import pytest


def pytest_configure(config):
    launch = Path(__file__).resolve().parents[1] / 'scripts/final_demo.sh'
    handle = launch.open()
    try:
        fcntl.flock(handle, fcntl.LOCK_SH | fcntl.LOCK_NB)
    except BlockingIOError:
        handle.close()
        raise pytest.UsageError('Final demo is active; run repository tests after cleanup.')
    config.add_cleanup(handle.close)
