"""QEMU layer — run the diag-only firmware under qemu-system-xtensa and
prove the diag JSON protocol end-to-end with no board attached.

Skipped (not failed) when QEMU or the QEMU image isn't present, so the
rest of the runner stays green on fresh hosts.
"""
from __future__ import annotations

import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))

from qemu_control import QemuSession, SesameQemuMissing, preflight  # noqa: E402

pytestmark = pytest.mark.qemu


@pytest.fixture(scope="module")
def qemu():
    try:
        preflight()
    except SesameQemuMissing as e:
        pytest.skip(str(e))
    with QemuSession(boot_timeout=15.0) as s:
        yield s


def test_boot_emits_ready_banner(qemu):
    # QemuSession __enter__ already waited for the banner, so if we got
    # here the banner arrived. Sanity-check a ping while we're here.
    reply = qemu.send("ping")
    assert reply["status"] == "PASS"
    assert reply["test"] == "ping"
    assert isinstance(reply.get("uptime_ms"), int)


def test_status_reports_build_metadata(qemu):
    reply = qemu.send("status")
    assert reply["status"] == "PASS"
    assert reply.get("firmware"), f"firmware missing: {reply}"
    assert reply.get("build"), f"build id missing: {reply}"
    assert isinstance(reply.get("commands"), int) and reply["commands"] >= 1


def test_self_test_passes_without_peripherals(qemu):
    reply = qemu.send("system.self_test", timeout=5.0)
    assert reply["status"] == "PASS"
    # Diag-only build: zero peripheral commands registered — that IS
    # the expected outcome under QEMU, where we can't model the camera
    # or codec. The point is proving the dispatch + response pipeline.
    assert reply.get("peripheral_commands") == 0
    assert reply.get("total_commands", 0) >= 4


def test_unknown_command_returns_error(qemu):
    reply = qemu.send("not.a.real.command", timeout=2.0)
    assert reply["status"] == "ERROR"
    assert reply.get("reason") == "unknown_command"


def test_command_fields_include_duration(qemu):
    reply = qemu.send("ping")
    assert "duration_ms" in reply
    assert isinstance(reply["duration_ms"], int)
    assert reply["duration_ms"] >= 0
