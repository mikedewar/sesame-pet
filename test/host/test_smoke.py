import pytest


@pytest.mark.host
def test_scaffold_green():
    """Phase 2a smoke test: pytest + the host marker are wired up."""
    assert True
