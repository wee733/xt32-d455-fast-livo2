"""Validate launch contracts without opening either device."""
import runpy
from pathlib import Path

import pytest
import yaml
from launch import LaunchContext

SHARE = Path(__file__).resolve().parents[1]
LAUNCH = runpy.run_path(str(SHARE / 'launch' / 'sensors.launch.py'))


@pytest.mark.parametrize('xt32,d455,rviz,count', [
    ('true', 'true', 'false', 2), ('true', 'false', 'false', 1),
    ('false', 'true', 'false', 1), ('false', 'false', 'true', 1),
    ('true', 'true', 'true', 3),
])
def test_selection(monkeypatch, xt32, d455, rviz, count):
    start = LAUNCH['launch_nodes']
    monkeypatch.setitem(start.__globals__, 'get_package_share_path', lambda _: SHARE)
    context = LaunchContext()
    context.launch_configurations.update(
        use_xt32=xt32, use_d455=d455, rviz=rviz,
        xt32_config=str(SHARE / 'config/xt32.yaml'),
        d455_config=str(SHARE / 'config/d455.yaml'))
    assert len(start(context)) == count


def test_camera_requires_depth_key(tmp_path):
    config = yaml.safe_load((SHARE / 'config/d455.yaml').read_text())
    del config['/camera/camera']['ros__parameters']['enable_depth']
    target = tmp_path / 'd455.yaml'
    target.write_text(yaml.safe_dump(config))
    with pytest.raises(KeyError, match='enable_depth'):
        LAUNCH['validate_camera'](target)


def test_lidar_requires_firetime(tmp_path):
    with pytest.raises(FileNotFoundError):
        LAUNCH['validate_lidar'](SHARE / 'config/xt32.yaml', tmp_path)


def test_bad_udp_port(tmp_path):
    config = yaml.safe_load((SHARE / 'config/xt32.yaml').read_text())
    config['lidar'][0]['driver']['lidar_udp_type']['udp_port'] = 65536
    target = tmp_path / 'xt32.yaml'
    target.write_text(yaml.safe_dump(config))
    with pytest.raises(ValueError, match='UDP'):
        LAUNCH['validate_lidar'](target, SHARE)
