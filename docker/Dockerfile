# Build context: an ARM64 librealsense installation, not the repository.
FROM ros:lyrical-ros-base
RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
    build-essential cmake libboost-thread-dev libeigen3-dev libfmt-dev libjsoncpp-dev \
    libopencv-dev libpcap-dev libpcl-dev libssl-dev libusb-1.0-0 libyaml-cpp-dev \
    python3-colcon-common-extensions python3-numpy python3-opencv python3-scipy python3-pytest python3-yaml \
    ros-lyrical-desktop ros-lyrical-diagnostic-updater ros-lyrical-xacro \
    ros-lyrical-pcl-conversions ros-lyrical-cv-bridge ros-lyrical-sensor-msgs-py \
    ros-lyrical-rosbag2-storage-mcap && apt-get clean && rm -rf /var/lib/apt/lists/*
COPY include/ /opt/librealsense-2.56.3/include/
COPY lib/ /opt/librealsense-2.56.3/lib/
RUN echo /opt/librealsense-2.56.3/lib > /etc/ld.so.conf.d/realsense2.conf && ldconfig
WORKDIR /home/ubuntu/ros2_ws
CMD ["bash"]
