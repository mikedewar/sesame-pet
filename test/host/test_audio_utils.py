"""Phase 2b: host-side unit tests for the pure-C components.

Compiles a small C runner on the Pi and asserts every sub-test it emits
passed. Keeps the firmware's source files as the single source of truth.
"""
import json
import pathlib
import subprocess

import pytest

ROOT = pathlib.Path(__file__).resolve().parents[2]
C_DIR = ROOT / "test" / "host" / "c"
BIN = ROOT / "test-results" / "host-c" / "test_runner"


def _build_and_run():
    subprocess.check_call(["make", "-s", "-C", str(C_DIR), str(BIN)])
    proc = subprocess.run([str(BIN)], capture_output=True, text=True, timeout=30)
    cases = []
    for line in proc.stdout.strip().splitlines():
        line = line.strip()
        if not line:
            continue
        cases.append(json.loads(line))
    return proc.returncode, cases


@pytest.mark.host
def test_c_components_all_pass():
    rc, cases = _build_and_run()
    assert cases, "host test binary produced no output"
    failures = [c for c in cases if c["status"] != "PASS"]
    assert not failures, f"{len(failures)}/{len(cases)} host checks failed: {failures}"
    assert rc == 0, f"test binary exit={rc}"


@pytest.mark.host
def test_host_coverage_includes_critical_names():
    """Early-warning: if someone removes a check, this test tells us."""
    _, cases = _build_and_run()
    names = {c["test"] for c in cases}
    required = {
        "wav_header.riff_marker",
        "wav_header.data_size_32000",
        "peak.spike_abs",
        "rms.square_wave",
        "dbfs.full_scale_near_zero",
        "clip.detects_positive_full_scale",
        "diag.parse_status",
        "diag.parse_with_args",
        "diag.parse_rejects_garbage",
        "diag.escape_quote_backslash_newline",
    }
    missing = required - names
    assert not missing, f"host test runner missing required checks: {missing}"
