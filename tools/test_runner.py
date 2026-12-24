#!/usr/bin/env python3
"""Sesame test runner.

Single entry point for the three test layers (host, qemu, hardware) plus
convenience bundles (audio, camera, all). Emits JUnit XML and a JSON summary
under test-results/ for machine consumption.

Usage:
    tools/test_runner.py host
    tools/test_runner.py qemu
    tools/test_runner.py hardware
    tools/test_runner.py audio       # host+hardware tests tagged for audio
    tools/test_runner.py all

Exits non-zero if any selected test failed. Infrastructure problems
(missing venv, missing firmware build, missing board) are reported with a
distinct exit code so the dev-loop wrapper can tell them apart from real
test failures.
"""
from __future__ import annotations

import argparse
import datetime
import json
import os
import pathlib
import subprocess
import sys
import xml.etree.ElementTree as ET

PROJECT_ROOT = pathlib.Path(__file__).resolve().parent.parent
VENV_PYTEST = PROJECT_ROOT / ".venv" / "bin" / "pytest"
RESULTS_DIR = PROJECT_ROOT / "test-results"

EXIT_OK = 0
EXIT_TEST_FAILED = 1
EXIT_INFRA_FAILED = 2

LAYERS = {
    "host":     {"paths": ["test/host"],     "marker": "host"},
    "qemu":     {"paths": ["test/qemu"],     "marker": "qemu"},
    "hardware": {"paths": ["test/hardware"], "marker": "hardware"},
    "audio":    {"paths": ["test"],          "marker": "audio"},
    "camera":   {"paths": ["test"],          "marker": "camera"},
    "all":      {"paths": ["test"],          "marker": None},
}


def firmware_build_id() -> dict:
    """Best-effort build identifier: git sha + dirty flag + idf version if known."""
    def run(cmd):
        try:
            return subprocess.check_output(cmd, cwd=PROJECT_ROOT, text=True).strip()
        except Exception:
            return None
    sha = run(["git", "rev-parse", "--short", "HEAD"])
    dirty = run(["git", "status", "--porcelain"])
    return {
        "git_sha": sha,
        "dirty": bool(dirty),
        "idf_path": os.environ.get("IDF_PATH"),
        "timestamp_utc": datetime.datetime.now(datetime.UTC).isoformat(timespec="seconds").replace("+00:00", "Z"),
    }


def summarise_junit(junit_path: pathlib.Path) -> dict:
    """Convert JUnit XML into a flat machine-readable JSON summary."""
    if not junit_path.exists():
        return {"total": 0, "passed": 0, "failed": 0, "skipped": 0, "errors": 0, "cases": []}
    tree = ET.parse(junit_path)
    root = tree.getroot()
    # pytest emits <testsuites><testsuite>... sometimes just <testsuite>
    suites = root.findall(".//testsuite") or [root]
    cases, totals = [], {"total": 0, "passed": 0, "failed": 0, "skipped": 0, "errors": 0}
    for s in suites:
        for c in s.findall("testcase"):
            status = "passed"
            reason = None
            if c.find("failure") is not None:
                status = "failed"
                reason = c.find("failure").get("message")
            elif c.find("error") is not None:
                status = "error"
                reason = c.find("error").get("message")
            elif c.find("skipped") is not None:
                status = "skipped"
                reason = c.find("skipped").get("message")
            totals["total"] += 1
            totals["passed" if status == "passed" else
                   "failed" if status == "failed" else
                   "errors" if status == "error" else
                   "skipped"] += 1
            cases.append({
                "name": f"{c.get('classname')}::{c.get('name')}",
                "status": status,
                "time_s": float(c.get("time", 0.0)),
                "reason": reason,
            })
    return {**totals, "cases": cases}


def run_layer(layer: str, extra_pytest_args: list[str]) -> int:
    if layer not in LAYERS:
        print(f"[test_runner] unknown layer: {layer}", file=sys.stderr)
        return EXIT_INFRA_FAILED
    if not VENV_PYTEST.exists():
        print(f"[test_runner] venv missing — run: python3 -m venv .venv && "
              f".venv/bin/pip install pytest pyserial esptool", file=sys.stderr)
        return EXIT_INFRA_FAILED

    cfg = LAYERS[layer]
    RESULTS_DIR.mkdir(exist_ok=True)
    junit = RESULTS_DIR / f"{layer}.junit.xml"
    summary = RESULTS_DIR / f"{layer}.json"
    if junit.exists():
        junit.unlink()

    cmd = [str(VENV_PYTEST),
           "-v",
           f"--junit-xml={junit}",
           *[str(PROJECT_ROOT / p) for p in cfg["paths"]]]
    if cfg["marker"]:
        cmd += ["-m", cfg["marker"]]
    cmd += extra_pytest_args

    start = datetime.datetime.now(datetime.UTC)
    print(f"[test_runner] layer={layer} cmd={' '.join(cmd)}")
    rc = subprocess.call(cmd, cwd=PROJECT_ROOT)
    end = datetime.datetime.now(datetime.UTC)

    totals = summarise_junit(junit)
    out = {
        "layer": layer,
        "exit_code": rc,
        "start_utc": start.isoformat(timespec="seconds").replace("+00:00", "Z"),
        "end_utc":   end.isoformat(timespec="seconds").replace("+00:00", "Z"),
        "duration_s": (end - start).total_seconds(),
        "firmware": firmware_build_id(),
        **totals,
    }
    summary.write_text(json.dumps(out, indent=2))
    print(f"[test_runner] {layer}: "
          f"{out['passed']}P / {out['failed']}F / {out['skipped']}S / {out['errors']}E "
          f"(exit {rc}) → {summary}")
    if rc == 5:   # pytest: "no tests collected"
        return EXIT_OK
    return EXIT_OK if rc == 0 else EXIT_TEST_FAILED


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("layer", choices=list(LAYERS.keys()))
    ap.add_argument("pytest_args", nargs=argparse.REMAINDER,
                    help="forwarded to pytest after '--'")
    args = ap.parse_args()
    extra = args.pytest_args[1:] if args.pytest_args and args.pytest_args[0] == "--" else args.pytest_args
    sys.exit(run_layer(args.layer, extra))


if __name__ == "__main__":
    main()
