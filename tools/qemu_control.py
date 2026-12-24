"""Drive a diag-only firmware image under qemu-system-xtensa.

Phase-4 helper: spawn QEMU, read its serial, send line-delimited JSON
commands, and return parsed replies. No board required.

Looks for:
  - QEMU binary at $SESAME_QEMU_XTENSA or the default idf_tools install path
  - Flash image at firmware/build-qemu/flash_image.bin

Raises SesameQemuMissing when either is absent so the pytest layer can
skip cleanly on hosts that haven't installed the toolchain.
"""
from __future__ import annotations

import json
import os
import pathlib
import re
import signal
import subprocess
import threading
import time
from queue import Empty, Queue
from typing import Iterable, Iterator

PROJECT_ROOT = pathlib.Path(__file__).resolve().parent.parent
FLASH_IMAGE = PROJECT_ROOT / "firmware" / "build-qemu" / "flash_image.bin"
DEFAULT_QEMU = pathlib.Path.home() / ".espressif" / "tools" / "qemu-xtensa" \
    / "esp_develop_9.0.0_20240606" / "qemu" / "bin" / "qemu-system-xtensa"

# Match a single JSON diag frame on a line (ignores all ESP_LOG chatter).
# A frame starts with `{"test":"<name>"` and ends with `}`; the fields
# in between may be strings OR numbers OR booleans, so don't require a
# trailing `"` before the closing brace.
_JSON_LINE_RE = re.compile(r'^\s*(\{"test":".*\})\s*$')


class SesameQemuMissing(RuntimeError):
    """Raised when QEMU or the QEMU-targeted firmware image isn't available."""


def qemu_path() -> pathlib.Path:
    custom = os.environ.get("SESAME_QEMU_XTENSA")
    if custom:
        return pathlib.Path(custom)
    return DEFAULT_QEMU


def preflight() -> None:
    """Raise SesameQemuMissing with a precise reason if we can't run."""
    qp = qemu_path()
    if not qp.exists():
        raise SesameQemuMissing(
            f"qemu-system-xtensa not found at {qp}. "
            f"Install with `idf_tools.py install qemu-xtensa` or set "
            f"$SESAME_QEMU_XTENSA.")
    if not FLASH_IMAGE.exists():
        raise SesameQemuMissing(
            f"Flash image missing at {FLASH_IMAGE}. "
            f"Build with: cd firmware && idf.py -B build-qemu "
            f"-DSDKCONFIG_DEFAULTS='sdkconfig.defaults;sdkconfig.qemu' "
            f"build && merge_bin → flash_image.bin "
            f"(see tools/build_qemu_image.sh).")


class QemuSession:
    """Context manager wrapping a single QEMU run."""

    def __init__(self, boot_timeout: float = 10.0) -> None:
        self.boot_timeout = boot_timeout
        self.proc: subprocess.Popen[bytes] | None = None
        self._q: Queue[str] = Queue()
        self._reader: threading.Thread | None = None
        self._raw_lines: list[str] = []

    def __enter__(self) -> "QemuSession":
        preflight()
        argv = [
            str(qemu_path()),
            "-nographic", "-no-reboot",
            "-machine", "esp32s3",
            "-drive", f"file={FLASH_IMAGE},if=mtd,format=raw",
            "-serial", "mon:stdio",
        ]
        self.proc = subprocess.Popen(
            argv,
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            bufsize=0,
        )
        self._reader = threading.Thread(target=self._pump, daemon=True)
        self._reader.start()
        self._wait_for_banner()
        return self

    def __exit__(self, *exc: object) -> None:
        if self.proc and self.proc.poll() is None:
            try:
                self.proc.send_signal(signal.SIGTERM)
                self.proc.wait(timeout=2)
            except subprocess.TimeoutExpired:
                self.proc.kill()
        self.proc = None

    def _pump(self) -> None:
        assert self.proc and self.proc.stdout
        for raw in iter(self.proc.stdout.readline, b""):
            line = raw.decode("utf-8", errors="replace").rstrip("\r\n")
            self._raw_lines.append(line)
            self._q.put(line)

    def _wait_for_banner(self) -> None:
        deadline = time.time() + self.boot_timeout
        while time.time() < deadline:
            try:
                line = self._q.get(timeout=max(0.05, deadline - time.time()))
            except Empty:
                break
            m = _JSON_LINE_RE.match(line)
            if m:
                frame = json.loads(m.group(1))
                if frame.get("test") == "diag.ready":
                    return
        raise TimeoutError(
            "did not see diag.ready banner within "
            f"{self.boot_timeout:.1f}s. Raw tail:\n  "
            + "\n  ".join(self._raw_lines[-20:]))

    def send(self, command: str, args: dict | None = None,
             timeout: float = 5.0) -> dict:
        assert self.proc and self.proc.stdin
        req = {"command": command}
        if args:
            req["args"] = args
        payload = (json.dumps(req) + "\n").encode()
        self.proc.stdin.write(payload)
        self.proc.stdin.flush()

        deadline = time.time() + timeout
        while time.time() < deadline:
            try:
                line = self._q.get(timeout=max(0.05, deadline - time.time()))
            except Empty:
                continue
            m = _JSON_LINE_RE.match(line)
            if not m:
                continue
            frame = json.loads(m.group(1))
            if frame.get("test") == command:
                return frame
        raise TimeoutError(
            f"no reply for command={command!r} within {timeout:.1f}s. "
            f"Raw tail:\n  " + "\n  ".join(self._raw_lines[-20:]))

    def raw_log(self) -> Iterable[str]:
        return list(self._raw_lines)


def iter_all_frames(session: QemuSession) -> Iterator[dict]:
    for line in session.raw_log():
        m = _JSON_LINE_RE.match(line)
        if m:
            yield json.loads(m.group(1))
