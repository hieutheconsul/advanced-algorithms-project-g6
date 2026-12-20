import pytest
from src.fpp import solve

@pytest.mark.xfail(
    reason="FPP core implementation belongs to Thư and is pending",
    strict=True,
)
def test_fpp_pending():
    solve({"bounds": [0, 0, 1, 1],
           "start": [0, 0], "goal": [1, 1], "obstacles": []})
