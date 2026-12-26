import math

from beast_navigation.gyro_bias_node import GyroBias

BIAS = 0.02


def _run(seconds, v, rate, f, t):
    heading = 0.0
    for _ in range(int(seconds * 50)):
        t += 0.02
        f.wheels(v, 0.0, t)
        heading += f.correct(rate, t) * 0.02
    return heading, t


def test_heading_holds_while_still():
    heading, _ = _run(600, 0.0, BIAS, GyroBias(), 0.0)
    assert abs(math.degrees(heading)) < 1.0


def test_learned_bias_is_removed_while_driving():
    f = GyroBias()
    _, t = _run(10, 0.0, BIAS, f, 0.0)
    heading, _ = _run(10, 0.2, 0.3 + BIAS, f, t)
    assert math.isclose(heading, 3.0, abs_tol=0.01)


def test_a_real_turn_with_still_wheels_is_kept():
    f = GyroBias()
    _, t = _run(10, 0.0, BIAS, f, 0.0)
    heading, _ = _run(2, 0.0, 1.0 + BIAS, f, t)  # lifted and turned by hand
    assert math.isclose(heading, 2.0, abs_tol=0.01)
