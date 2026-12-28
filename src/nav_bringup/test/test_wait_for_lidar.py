"""When the LiDAR counts as steady."""
import pytest

pytest.importorskip('livox_ros_driver2')
from nav_bringup.wait_for_lidar import Stream  # noqa: E402


def test_a_gap_starts_the_wait_again():
    stream = Stream()
    stamps = [i * 0.025 for i in range(140)]                    # 3.5 s
    stamps += [stamps[-1] + 4.4 + i * 0.025 for i in range(190)]    # a gap, then 4.7 s
    for stamp in stamps:
        stream.add(stamp)
        assert not stream.steady()
    for i in range(1, 20):
        stream.add(stamps[-1] + i * 0.025)
    assert stream.steady()
