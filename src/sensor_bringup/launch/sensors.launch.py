"""Start real sensors from the installed package, with optional RViz."""
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def driver_exit(event, context):
    if context.is_shutdown:
        return []
    raise RuntimeError(f'{event.process_name} exited unexpectedly ({event.returncode})')


def validate_lidar(path, share):
    entry, = yaml.safe_load(path.read_text())['lidar']
    driver = entry['driver']
    udp = driver['lidar_udp_type']
    if driver['source_type'] != 1 or not udp['device_ip_address']:
        raise ValueError('Expected one physical LiDAR with a device IP')
    if not all(0 < udp[key] <= 65535 for key in ('udp_port', 'ptc_port')):
        raise ValueError('Invalid UDP or PTC port')
    firetime = share / udp['firetimes_path']
    if not firetime.is_file():
        raise FileNotFoundError(firetime)


def validate_camera(path):
    params = yaml.safe_load(path.read_text())['/camera/camera']['ros__parameters']
    if params['device_type'] != 'D455':
        raise ValueError('Expected a D455 parameter file')
    for key in ('enable_depth', 'enable_color', 'enable_gyro', 'enable_accel'):
        if type(params[key]) is not bool:
            raise TypeError(key)


def launch_nodes(context):
    share = get_package_share_path('sensor_bringup')
    actions = []
    if LaunchConfiguration('use_xt32').perform(context) == 'true':
        config = Path(LaunchConfiguration('xt32_config').perform(context)).resolve()
        validate_lidar(config, share)
        # The Hesai SDK interprets the firing-time CSV relative to process cwd.
        actions.append(Node(
            package='hesai_ros_driver', executable='hesai_ros_driver_node',
            cwd=str(share), parameters=[{'config_path': str(config)}],
            output='screen', on_exit=driver_exit))
    if LaunchConfiguration('use_d455').perform(context) == 'true':
        config = Path(LaunchConfiguration('d455_config').perform(context)).resolve()
        validate_camera(config)
        actions.append(Node(
            package='realsense2_camera', executable='realsense2_camera_node',
            namespace='camera', name='camera', parameters=[str(config)],
            output='screen', on_exit=driver_exit))
    if LaunchConfiguration('rviz').perform(context) == 'true':
        actions.append(Node(
            package='rviz2', executable='rviz2', name='rviz',
            arguments=['-d', str(share / 'rviz' / 'sensors.rviz')], output='screen'))
    if not actions:
        raise ValueError('Enable at least one sensor or RViz')
    return actions


def generate_launch_description():
    config = get_package_share_path('sensor_bringup') / 'config'
    return LaunchDescription([
        DeclareLaunchArgument('use_xt32', default_value='true', choices=['true', 'false'],
                              description='Start the Hesai Ethernet driver'),
        DeclareLaunchArgument('use_d455', default_value='true', choices=['true', 'false'],
                              description='Start the RealSense USB driver'),
        DeclareLaunchArgument('rviz', default_value='false', choices=['true', 'false'],
                              description='Display point cloud, RGB and depth'),
        DeclareLaunchArgument('xt32_config', default_value=str(config / 'xt32.yaml'),
                              description='Hesai SDK YAML configuration'),
        DeclareLaunchArgument('d455_config', default_value=str(config / 'd455.yaml'),
                              description='ROS 2 parameter file for /camera/camera'),
        OpaqueFunction(function=launch_nodes),
    ])
