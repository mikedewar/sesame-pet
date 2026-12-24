import pytest


@pytest.mark.hardware
def test_board_visible(request):
    """Confirm the board the harness is targeting actually enumerated."""
    import os
    port = os.environ.get("SESAME_SERIAL_PORT", "/dev/ttyACM0")
    assert os.path.exists(port), f"board not at {port}"
