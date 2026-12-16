"""Offline ROS 2 Jazzy solver on the x86 workstation, isolated from live sensors."""
import json
import os
from pathlib import Path
import socket

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration

from rig_calibration.export import transform


def start(context):
    root = Path(LaunchConfiguration('directory').perform(context)).expanduser().resolve(strict=True)
    stage = LaunchConfiguration('stage').perform(context)
    bags, processed = root / 'bags', root / 'processed'
    args = ['docker', 'run', '--rm', '--network', 'none', '--cap-drop=ALL',
            '--security-opt=no-new-privileges', '--user', f'{os.getuid()}:{os.getgid()}']
    if stage == 'preprocess':
        if not any(bags.glob('*/metadata.yaml')):
            raise FileNotFoundError(f'No scenes in {bags}')
        if processed.exists() and any(processed.iterdir()):
            raise FileExistsError(f'Use a fresh output directory: {processed}')
        processed.mkdir(exist_ok=True)
        args += ['-v', f'{bags}:/bags:ro']
        options = ['/bags', '/processed', '--points_topic', '/lidar_points',
                   '--image_topic', '/camera/camera/color/image_raw',
                   '--camera_info_topic', '/camera/camera/color/camera_info',
                   '--intensity_channel', 'intensity']
    else:
        config = json.loads((processed / 'calib.json').read_text())
        if stage == 'calibrate':
            transform(config['results']['init_T_lidar_camera'])
        if stage == 'viewer':
            transform(config['results']['T_lidar_camera'])
        auth = Path(os.environ['XAUTHORITY']).resolve(strict=True)
        args += ['--hostname', socket.gethostname(), '--gpus', 'all',
                 '-e', 'NVIDIA_DRIVER_CAPABILITIES=graphics,display,utility,compute',
                 '-e', 'DISPLAY', '-e', 'XAUTHORITY=/tmp/xauth',
                 '-v', f'{auth}:/tmp/xauth:ro', '-v', '/tmp/.X11-unix:/tmp/.X11-unix:ro']
        options = ['/processed']
        if stage == 'calibrate':
            options.extend(['--auto_quit', '--background'])
    args += ['-v', f'{processed}:/processed', 'nx/rig-calibration:jazzy',
             'ros2', 'run', 'direct_visual_lidar_calibration', stage, *options]

    def on_exit(event, context):
        if not context.is_shutdown:
            if event.returncode:
                raise RuntimeError(f'{stage} failed with code {event.returncode}')
            if stage == 'calibrate':
                result = json.loads((processed / 'calib.json').read_text())
                transform(result['results']['T_lidar_camera'])
            if stage == 'preprocess':
                data = json.loads((processed / 'calib.json').read_text())
                if set(data['meta']['bag_names']) != {f.parent.name for f in bags.glob('*/metadata.yaml')}:
                    raise RuntimeError('Solver did not process every scene')
        return []

    return [ExecuteProcess(cmd=args, output='screen', on_exit=on_exit)]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('directory', description='Dataset root containing bags and reports'),
        DeclareLaunchArgument('stage', choices=['preprocess', 'initial_guess_manual',
                                                'calibrate', 'viewer']),
        OpaqueFunction(function=start),
    ])
