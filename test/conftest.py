"""Shared test fixtures.

Keep hardware/qemu dependencies out of host collection so a minimal
`pytest -m host` works on a Pi without the board attached.
"""
import os
import pathlib

PROJECT_ROOT = pathlib.Path(__file__).resolve().parent.parent
FIRMWARE_DIR = PROJECT_ROOT / "firmware"
BUILD_DIR = FIRMWARE_DIR / "build"


def pytest_collection_modifyitems(config, items):
    """Auto-skip hardware tests when the board isn't visible."""
    port = os.environ.get("SESAME_SERIAL_PORT", "/dev/ttyACM0")
    hw_available = os.path.exists(port)
    skip_hw = None
    if not hw_available:
        import pytest
        skip_hw = pytest.mark.skip(reason=f"no board at {port}")
    for item in items:
        if skip_hw and "hardware" in item.keywords:
            item.add_marker(skip_hw)


def pytest_configure(config):
    """Wait for the board to answer ping once before hardware tests start.

    A flash reflash puts the board in a mid-boot state; the diag task needs
    ~5 s to come up after the camera + Wi-Fi init. Without this wait the
    first hardware test times out even though everything is fine.
    """
    import os
    import sys
    port = os.environ.get("SESAME_SERIAL_PORT", "/dev/ttyACM0")
    if not os.path.exists(port):
        return
    # Only wait if the user is actually running a layer that includes
    # hardware tests (keyword expression check).
    if "hardware" not in (config.option.markexpr or "") and \
       "audio" not in (config.option.markexpr or "") and \
       "camera" not in (config.option.markexpr or "") and \
       config.option.markexpr not in ("", None):
        return
    sys.path.insert(0, str(PROJECT_ROOT / "tools"))
    try:
        from board_control import send_command  # type: ignore
    except Exception:
        return
    import time
    deadline = time.time() + 15.0
    while time.time() < deadline:
        try:
            reply = send_command(port, "ping", timeout=1.5)
            if reply.get("status") == "PASS":
                return
        except Exception:
            pass
        time.sleep(0.5)
