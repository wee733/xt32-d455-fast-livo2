from setuptools import setup

setup(
    name='sensor_health',
    version='0.1.0',
    packages=['sensor_health'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/sensor_health']),
        ('share/sensor_health', ['package.xml']),
    ],
    install_requires=['setuptools'],
    extras_require={'test': ['pytest']},
    maintainer='wee733',
    maintainer_email='85959727+wee733@users.noreply.github.com',
    description='Bounded ROS 2 live data checks for the XT32 and D455.',
    license='GPL-2.0-only',
    entry_points={'console_scripts': ['check = sensor_health.check:main']},
)
