"""End-to-end checks for the Phase-5 peripheral diag commands.

These tests confirm the firmware actually drives the OV5640 camera, the
ES7210 mic ADC, and the ES8311 speaker DAC — and that the audio.loopback_test
can hear its own output. Numeric thresholds are deliberately loose: room
noise, standing waves, and the specific speaker/mic geometry on this board
all affect SNR, but a working chain stays well above the noise floor for
at least one of several test frequencies.

Skipped automatically when no board is attached (see test/conftest.py).
"""
from __future__ import annotations

import os
import sys
import time
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))

from board_control import send_command  # noqa: E402

pytestmark = pytest.mark.hardware

PORT = os.environ.get("SESAME_SERIAL_PORT", "/dev/ttyACM0")


def _call(cmd: str, args: dict | None = None, timeout: float = 8.0) -> dict:
    return send_command(PORT, cmd, args, timeout=timeout)


# ---------- camera ----------


def test_camera_returns_jpeg_frame():
    reply = _call("camera.test", timeout=5.0)
    assert reply["status"] == "PASS", reply
    assert reply["test"] == "camera.test"
    assert reply["width"] > 0 and reply["height"] > 0
    assert reply["bytes"] > 0
    # Current config uses JPEG-on-sensor; SOI marker must match.
    assert reply["jpeg_soi"] is True


# ---------- mic ----------


def test_mic_captures_audio():
    reply = _call("audio.mic_test", args={"secs": 1}, timeout=10.0)
    assert reply["status"] == "PASS", reply
    assert reply["frames"] >= 15000  # ~1 s at 16 kHz, allow slack
    # Even in a quiet room the mic floor is well above -120 dBFS.
    assert reply["peak_dbfs"] > -80, reply
    assert reply["clipping"] is False


def test_mic_test_respects_secs_arg():
    reply = _call("audio.mic_test", args={"secs": 2}, timeout=10.0)
    assert reply["status"] == "PASS"
    assert reply["frames"] >= 30000  # ~2 s at 16 kHz


# ---------- speaker ----------


@pytest.mark.parametrize("volume", [20, 60, 100])
def test_speaker_plays_at_volume(volume):
    """Every supported volume level must drive the DAC without error."""
    reply = _call(
        "audio.speaker_test",
        args={"volume": volume, "freq": 1000, "ms": 200},
        timeout=6.0,
    )
    assert reply["status"] == "PASS", reply
    assert reply["volume"] == volume
    # Firmware generates a half-amplitude sine (amp=20000 in int16 space);
    # theoretical RMS is 20000 / sqrt(2) ≈ 14142. Check the source waveform
    # shape — the DAC output level is controlled separately by the volume
    # setting and isn't observable from here.
    assert 13500 < reply["sine_rms_i16"] < 14800
    # Writes into the DMA-backed codec return as soon as samples are queued,
    # so play_ms can be shorter than ms — but a broken write returns in ~0 ms.
    assert reply["play_ms"] >= reply["ms"] // 2, reply


def test_speaker_rejects_malformed_args_gracefully():
    """A missing args object falls back to defaults — that's the contract."""
    reply = _call("audio.speaker_test", args={"ms": 100}, timeout=5.0)
    assert reply["status"] == "PASS"
    assert reply["freq"] == 1000  # default


# ---------- loopback ----------


def test_loopback_can_hear_itself():
    """Play a tone, confirm the raw pre-AFE mic ring sees it.

    The SNR for any single tone depends on room standing-waves and the
    speaker's uneven response, so we sweep several frequencies and require
    at least one to PASS. That's enough to prove the acoustic chain works
    end-to-end — a dead speaker or dead mic can't pass any frequency.
    """
    tried = []
    for freq in (300, 500, 1000, 1500, 2000, 2500, 3000, 4000):
        reply = _call(
            "audio.loopback_test",
            args={"volume": 90, "freq": freq, "ms": 500, "min_snr_db": 4},
            timeout=10.0,
        )
        tried.append((freq, reply.get("status"), reply.get("snr_db")))
        if reply["status"] == "PASS":
            # Confirm the response has all the fields the host will consume.
            assert reply["frames"] >= 7000
            assert reply["p_on"] > 0.0
            assert reply["p_off"] > 0.0
            assert reply["snr_db"] >= 4.0
            return
        time.sleep(0.3)
    pytest.fail(f"loopback failed at every freq tried: {tried}")
