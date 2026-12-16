"""RGB, interpolated IMU and XT32 for calibration."""
from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    bringup = get_package_share_path('sensor_bringup')
    config = get_package_share_path('rig_calibration') / 'config/d455_rgb_imu.yaml'
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(bringup / 'launch/sensors.launch.py')),
            launch_arguments={'d455_config': str(config)}.items()),
    ])
