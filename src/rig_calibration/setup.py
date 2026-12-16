from glob import glob
from setuptools import setup

setup(
    name='rig_calibration',
    version='0.1.0',
    packages=['rig_calibration'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/rig_calibration']),
        ('share/rig_calibration', ['package.xml']),
        ('share/rig_calibration/launch', glob('launch/*.launch.py')),
        ('share/rig_calibration/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    extras_require={'test': ['pytest']},
    maintainer='wee733',
    maintainer_email='85959727+wee733@users.noreply.github.com',
    description='PandarXT-32 and D455 calibration acquisition and offline processing.',
    license='GPL-2.0-only',
    entry_points={'console_scripts': [
        'capture = rig_calibration.capture:main',
        'export_candidate = rig_calibration.export:main',
    ]},
)
