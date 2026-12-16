"""Run the XT32 and D455 pipeline with isolated FAST-LIVO2 outputs."""

from ament_index_python.packages import get_package_share_path
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, Shutdown
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from launch import LaunchDescription


def generate_launch_description():
    package = get_package_share_path("fast_livo")
    drivers = get_package_share_path("sensor_bringup") / "launch/sensors.launch.py"
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "sensors", default_value="true", choices=["true", "false"]
            ),
            DeclareLaunchArgument(
                "view", default_value="false", choices=["true", "false"]
            ),
            DeclareLaunchArgument(
                "params", default_value=str(package / "config/xt32_d455.yaml")
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(drivers)),
                condition=IfCondition(LaunchConfiguration("sensors")),
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                name="fast_livo_view",
                condition=IfCondition(LaunchConfiguration("view")),
                arguments=["-d", str(package / "config/xt32_d455.rviz")],
                on_exit=Shutdown(reason="RViz closed"),
            ),
            Node(
                package="fast_livo",
                executable="fastlivo_mapping",
                namespace="fast_livo",
                name="mapping",
                parameters=[LaunchConfiguration("params")],
                remappings=[("aft_mapped_to_init", "odom")],
                additional_env={"OMP_NUM_THREADS": "4", "OPENBLAS_NUM_THREADS": "1"},
                output="screen",
                on_exit=Shutdown(reason="FAST-LIVO2 exited"),
            ),
        ]
    )
