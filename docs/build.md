# 构建与部署

参考平台是 Jetson Orin NX 16 GB、JetPack 7.2.2、达妙 V2 载板。ROS 2 Lyrical 在 Ubuntu 26.04 ARM64 容器运行。已有相同依赖的 ROS 环境可直接进入[工作区构建](../README.md)。安装脚本只获取源码，运行前需要 Git、Bash、Python 3 和 PyYAML。

## 1. 准备 RealSense SDK

在 Jetson 宿主机安装 [librealsense 2.56.3](https://github.com/realsenseai/librealsense/tree/v2.56.3)，使用 USB 用户态后端。以下命令在当前用户有 sudo 权限、目标路径尚未安装此 SDK 时使用。传感器接入前先安装 udev 规则。若已有同一版本，检查安装目录即可。

```bash
sudo apt-get update
sudo apt-get install -y build-essential cmake git libusb-1.0-0-dev libssl-dev libudev-dev pkg-config python3-yaml
git clone --branch v2.56.3 --depth 1 https://github.com/realsenseai/librealsense.git ~/librealsense-2.56.3
cd ~/librealsense-2.56.3
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INSTALL_PREFIX=/opt/librealsense-2.56.3 \
  -DFORCE_RSUSB_BACKEND=ON -DBUILD_WITH_CUDA=OFF \
  -DBUILD_EXAMPLES=OFF -DBUILD_GRAPHICAL_EXAMPLES=OFF
cmake --build build --parallel 2
sudo cmake --install build
sudo install -m 0644 config/99-realsense-libusb.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules
```

重新接入 D455，使用 USB 3 端口。将连接雷达的有线网卡设置为雷达同网段中的一个未使用地址，不要为该接口设置默认网关。接收缓冲不足时可在宿主机检查 `sysctl net.core.rmem_max`，参考机上限为 26214400 字节。

## 2. 构建容器

宿主机需有 Docker。图形模式还需要可用的 X11 会话、Xauthority 和 NVIDIA 容器运行时。构建上下文仅使用 SDK 安装目录。镜像名称为本地示例标签。参考机验证的是预先准备的 Lyrical 环境，以下 Dockerfile 为复建配方，未在全新刷机系统上验证。

```bash
cd ~/ros2_ws
sudo docker build -t xt32-d455:lyrical -f docker/Dockerfile /opt/librealsense-2.56.3
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
./docker/lyrical
```

[辅助脚本](../docker/lyrical) 将本仓库挂载为容器内的工作区，使用宿主机用户的 UID/GID。它共享主机网络和 IPC，映射 D455 的 USB 节点和 RViz 用户设置。有 DISPLAY 时也会挂载 X11 授权文件。无图形会话用 `env -u DISPLAY ./docker/lyrical`。更换 USB 端口或重连相机后，退出并重新启动容器。

## 3. 编译与验证

第一次从新仓库构建前，在宿主机仓库根目录执行一次 `bash tools/fetch_dependencies.sh`。已有目标目录时脚本会停止，避免覆盖正在修改的依赖。随后在容器内执行以下命令。16 GB 机器建议限制并发，避免同时运行其他高负载任务。

```bash
source /opt/ros/lyrical/setup.bash
colcon list
MAKEFLAGS=-j2 CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --parallel-workers 2
source install/setup.bash
colcon test --packages-select fast_livo sensor_bringup sensor_health rig_calibration --return-code-on-test-failure
colcon test-result --all
ros2 launch fast_livo xt32_d455.launch.py --show-args
```

主目录下的 `colcon.meta` 将 RealSense 前缀设为 `/opt/librealsense-2.56.3`。其他布局要同步调整。后续终端进入容器后重新加载 `source install/setup.bash`。传感器只启动一套。主机上的 `build/`、`install/`、`log/` 属于当前 ABI 和路径，不能在不同 ROS 发行版间共用。

## 4. 数据与标定

[静态采集与时间标定](calibration.md) 解释离线求解的外部依赖。验证脚本只生成合成场景，使用 [validation](../validation) 中的示例相机和仓库内的外参。真实设备始终从 CameraInfo 加载内参。

在安装了 NumPy、SciPy、PyYAML、OpenCV Python 和 rosbag2_py 的 ROS 2 环境中执行。建议每个场景使用新的空目录，预留约 700 MiB。

```bash
cd ~/ros2_ws
source install/setup.bash
repo="$PWD"
mkdir -p /tmp/xt32-test
cd /tmp/xt32-test
python3 "$repo/validation/livo_motion.py" --slow
```

去掉 `--slow` 可生成普通闭合轨迹，换成 `--stress` 可加入快速转动、时钟偏移和测距噪声。生成的 `motion/` 为 MCAP 录包，`truth.npz` 为真值。离线回放时在独立 ROS 域中关闭现场驱动并设置仿真时钟，容器需有足够的共享内存。在第一个终端运行：

```bash
export ROS_DOMAIN_ID=86
ros2 run fast_livo fastlivo_mapping --ros-args \
  --params-file "$(ros2 pkg prefix --share fast_livo)/config/xt32_d455.yaml" \
  -p use_sim_time:=true -r __ns:=/fast_livo -r aft_mapped_to_init:=odom
```

另开终端加载相同工作区，在相同 ROS 域和录包目录执行以下命令。

```bash
export ROS_DOMAIN_ID=86
repo="$HOME/ros2_ws"
python3 "$repo/validation/collect_poses.py" &
recorder=$!
ros2 bag play motion --clock 100 --delay 2 --rate 0.8
wait "$recorder"
python3 "$repo/validation/livo_score.py" truth.npz poses.txt
```

评分脚本读取按时间排列的 IMU 位姿文本，每行 `stamp x y z qx qy qz qw`，时间单位秒，平移单位米。须在播放前订阅 `/fast_livo/odom`。运行 `python3 "$repo/validation/livo_score.py" truth.npz poses.txt`。评分按第一帧对齐，评价 2.0 到 19.5 秒区间，缺帧、时间倒退或非有限值会导致失败。

一次参考回放使用 Jazzy 生成的 `--slow` 数据，在 Jetson Orin NX 的 Lyrical 容器内以 0.8 倍速播放。共收到 179 帧，评分窗口覆盖 175 帧，位置均方根误差 7.76 mm，最大误差 23.55 mm。该数据由模型生成，仅用于检查处理流程，不能推断实机运动精度。
