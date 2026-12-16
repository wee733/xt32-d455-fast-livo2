"""Replay a single motion bag into the isolated XT32 LI-Init build."""
from pathlib import Path
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration


def run(context):
    dataset = Path(LaunchConfiguration('bag').perform(context)).expanduser().resolve(strict=True)
    install = Path(LaunchConfiguration('overlay').perform(context)).expanduser().resolve(strict=True)
    if not (dataset / 'metadata.yaml').is_file():
        raise FileNotFoundError('Pass the ROS 2 motion bag directory')
    if not (install / 'lidar_imu_init/lib/lidar_imu_init/li_init').is_file():
        raise FileNotFoundError('Missing offline LI-Init installation')
    output = dataset.with_name(dataset.name + '_li_init')
    output.mkdir()
    (output / 'Log').mkdir()
    (output / 'result').mkdir()
    command = [
        'docker', 'run', '--rm', '--network', 'none', '--cap-drop=ALL',
        '--security-opt=no-new-privileges', '--user', f'{os.getuid()}:{os.getgid()}',
        '-v', f'{dataset}:/motion:ro', '-v', f'{output}:/output',
        '-v', f'{install}:/work/install:ro', 'nx/rig-calibration:jazzy', 'bash', '-ec',
        'source /work/install/local_setup.bash; exec ros2 run lidar_imu_init li_init '
        '--ros-args --params-file /work/install/lidar_imu_init/share/lidar_imu_init/config/xt32_d455.yaml '
        '-p bag_path:=/motion',
    ]

    def finished(event, context):
        if not context.is_shutdown:
            if event.returncode:
                raise RuntimeError(f'No validated LI-Init completion (exit {event.returncode})')
            result = output / 'result/Initialization_result.txt'
            if 'Refinement result:' not in result.read_text():
                raise RuntimeError('Missing refinement result')
            print(f'Candidate result: {result}')

    return [ExecuteProcess(cmd=command, output='screen', on_exit=finished)]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('bag', description='ROS 2 recording of the moving rigid rig'),
        DeclareLaunchArgument('overlay', default_value='imu_ws/install',
                              description='Workstation LI-Init install directory'),
        OpaqueFunction(function=run),
    ])
