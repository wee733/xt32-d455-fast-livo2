from types import SimpleNamespace

import numpy as np
import pytest

from rig_calibration.capture import check_time, scan
from rig_calibration.export import extrinsics, transform


@pytest.mark.parametrize('pose', [[0]*7, [0]*6, [np.nan, 0, 0, 0, 0, 0, 1]])
def test_invalid_transform(pose):
    with pytest.raises(ValueError):
        transform(pose)


def test_direction_and_imu_composition():
    h = 0.5**0.5
    result = extrinsics([1, 0, 0, 0, 0, h, h], [0, 0, 2, 0, 0, 0, 1])
    np.testing.assert_allclose(result['Pcl'], [0, 1, 0], atol=1e-9)
    np.testing.assert_allclose(result['extrinsic_T'], [0, 1, 2], atol=1e-9)
    np.testing.assert_allclose(result['Rcl'], [0, 1, 0, -1, 0, 0, 0, 0, 1], atol=1e-9)


@pytest.mark.parametrize('t', [0, 1_000_000_000, 3_000_000_000])
def test_bad_stamp(t):
    with pytest.raises(ValueError):
        check_time(t, 2_000_000_000)


def test_xt32(monkeypatch):
    fields = [(a, 'f4') for a in ['x', 'y', 'z', 'intensity']]
    pts = np.ones(3200, dtype=fields + [('ring', 'u2'), ('timestamp', 'f8')])
    pts['ring'] = np.arange(3200) % 32
    pts['timestamp'] = 1 + np.repeat(np.arange(100) * 0.001, 32)
    monkeypatch.setattr('rig_calibration.capture.read_points', lambda msg: pts)
    msg = SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=1, nanosec=0)))
    assert scan(msg)[:2] == [3200, 100]
    pts['timestamp'][42] = np.nan
    with pytest.raises(ValueError, match='Invalid XT32'):
        scan(msg)
    pts = pts[['x', 'y', 'z', 'ring', 'intensity']]
    with pytest.raises(ValueError, match='timestamp'):
        scan(msg)
