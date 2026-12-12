import math

from base_control.base_controller import twist_to_base

MAX_V = 0.15
MAX_W = 0.50


def test_forward():
    assert twist_to_base(0.1, 0.0, MAX_V, MAX_W) == [0.1, 0.0, 0.0]


def test_reverse():
    assert twist_to_base(-0.1, 0.0, MAX_V, MAX_W) == [-0.1, 0.0, 0.0]


def test_left_is_deg_per_second():
    out = twist_to_base(0.0, 0.25, MAX_V, MAX_W)
    assert out[0] == 0.0
    assert math.isclose(out[2], math.degrees(0.25), rel_tol=1e-9)


def test_right():
    out = twist_to_base(0.0, -0.25, MAX_V, MAX_W)
    assert math.isclose(out[2], -math.degrees(0.25), rel_tol=1e-9)


def test_linear_clamped():
    assert twist_to_base(1.0, 0.0, MAX_V, MAX_W)[0] == MAX_V


def test_angular_clamped():
    assert math.isclose(twist_to_base(0.0, 9.0, MAX_V, MAX_W)[2],
                        math.degrees(MAX_W), rel_tol=1e-9)


def test_nan_is_stop():
    assert twist_to_base(float("nan"), 0.0, MAX_V, MAX_W) == [0.0, 0.0, 0.0]


def test_inf_is_stop():
    assert twist_to_base(0.0, float("inf"), MAX_V, MAX_W) == [0.0, 0.0, 0.0]


def test_zero_is_stop():
    assert twist_to_base(0.0, 0.0, MAX_V, MAX_W) == [0.0, 0.0, 0.0]
