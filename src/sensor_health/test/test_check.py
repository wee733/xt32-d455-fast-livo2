import math

import pytest
from sensor_msgs.msg import Imu

from sensor_health.check import evaluate, sample


def test_valid_point_rate():
    stamps = [1 + n / 10 for n in range(10)]
    stats, ok = evaluate('points', stamps, [120000], 1.0, 2.0)
    assert ok and stats['hz'] == 10


@pytest.mark.parametrize('stamps,now', [
    ([], 2.0), ([1.0], 2.0), ([1 + n / 10 for n in range(10)], 3.0),
    ([1.0] * 10, 1.1), ([2 - n / 10 for n in range(10)], 1.2),
])
def test_missing_stale_and_nonmonotonic_data(stamps, now):
    assert not evaluate('points', stamps, [120000], 1.0, now)[1]


def test_nan_imu():
    msg = Imu()
    msg.angular_velocity.x = math.nan
    with pytest.raises(ValueError, match='Nonfinite IMU'):
        sample('imu', msg)
