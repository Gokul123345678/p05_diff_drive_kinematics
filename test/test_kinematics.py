import math
import pytest
from p05_diff_drive_kinematics.kinematics import forward, integrate, inverse


def test_forward_undoes_inverse():
    left, right = inverse(0.3, 0.7, 0.05, 0.24)
    assert forward(left, right, 0.05, 0.24) == pytest.approx((0.3, 0.7))


def test_spin_on_the_spot_uses_opposite_wheels():
    left, right = inverse(0.0, 1.0, 0.05, 0.24)
    assert left == pytest.approx(-right)


def test_quarter_circle():
    pose = (0.0, 0.0, 0.0)
    for _ in range(1000):
        pose = integrate(pose, math.pi / 2, math.pi / 2, 0.001)
    assert pose == pytest.approx((1.0, 1.0, math.pi / 2), abs=1e-3)
