"""End-to-end checks against the on-device diagnostic JSON interface.

These tests prove the firmware's diag surface is actually reachable over
USB-serial-JTAG — i.e. that `diag_start()` ran, the task is reading stdin,
and the responses obey the documented contract.

Skipped automatically when no board is attached (see test/conftest.py).
"""
from __future__ import annotations

import os
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))

from board_control import send_command  # noqa: E402

pytestmark = pytest.mark.hardware

PORT = os.environ.get("SESAME_SERIAL_PORT", "/dev/ttyACM0")


def _call(cmd: str, args: dict | None = None, timeout: float = 5.0) -> dict:
    return send_command(PORT, cmd, args, timeout=timeout)


def test_ping_round_trip():
    reply = _call("ping")
    assert reply["status"] == "PASS"
    assert reply["test"] == "ping"
    assert isinstance(reply.get("uptime_ms"), int)
    assert reply["uptime_ms"] >= 0
    assert "duration_ms" in reply


def test_status_reports_build_metadata():
    reply = _call("status")
    assert reply["status"] == "PASS"
    assert reply["test"] == "status"
    # Firmware version + build id must be populated — both come from the
    # build system, so an empty string signals a mis-wired CMakeLists.
    assert reply.get("firmware"), "firmware version missing"
    assert reply.get("build"), "build id missing"
    assert isinstance(reply.get("commands"), int) and reply["commands"] >= 1


def test_self_test_passes():
    reply = _call("system.self_test", timeout=10.0)
    assert reply["status"] == "PASS"
    assert reply["test"] == "system.self_test"
    assert reply["total_commands"] >= 1
