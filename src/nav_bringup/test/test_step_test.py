from nav_bringup.step_test import measure
import numpy as np
import pytest


def test_measures_a_known_chassis():
    # 0.1 s of delay, then 2 m/s^2 up to 0.95 m/s. The stop command goes out at 2 s: 0.2 s of delay, 3 m/s^2.
    t = np.arange(-0.3, 4, 0.005)
    v = np.clip((t - 0.1) * 2, 0, 0.95) - np.clip((t - 2.2) * 3, 0, 0.95)
    r = measure(t, v, np.cumsum(v) * 0.005, 2.0, 1.0)
    assert r['steady'] == pytest.approx(0.95) and r['gain'] == pytest.approx(0.95)
    assert (r['t10'], r['t50'], r['t90']) == pytest.approx((0.1475, 0.3375, 0.5275), abs=0.006)
    assert r['brake_delay'] == pytest.approx(0.2 + 0.095 / 3, abs=0.006)
    assert r['deceleration'] == pytest.approx(3, abs=0.01)
    assert r['stop_time'] == pytest.approx(0.2 + 0.9 / 3, abs=0.006)
    assert r['stop_distance'] == pytest.approx(0.95 * 0.2 + 0.95 ** 2 / 6, abs=0.01)
