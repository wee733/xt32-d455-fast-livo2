# 更换支架后重新标定

工作区的几何参数是示例。相机、雷达或支架的相对姿态有变化时，请用自己的测量结果。下述离线求解使用另一台装有 ROS 2 Jazzy 和 Docker 的工作站。新参数不会自动写回设备。

## Jetson 上采集

停止其他驱动和融合实例。固定两台传感器，保证视场有重叠。在静态场景中采集有不同距离、不同朝向和明显边缘的物体，多换几组支架朝向。每次都要先放稳，场景名不可重复。第一终端启动采集用驱动，第二终端逐个采集。

```bash
ros2 launch rig_calibration sensors.launch.py
```

```bash
ros2 run rig_calibration capture --ros-args -p scene:=s01
```

时间标定单独录包。先静止再平稳移动整个支架，依次改变多轴角速度和线速度，最后放稳。不要改变传感器相对位置。采集环境、USB 配置或相机流改变可能影响时差。

```bash
cd ~/ros2_ws
ros2 bag record -s mcap -o calibration/motion01 --topics /lidar_points /camera/camera/imu
```

用 Ctrl+C 结束并等待录包写完。将 `calibration/` 下的 `bags/`、`reports/` 和 `motion01/` 放到工作站的 `offline/data/`。预留磁盘空间。录包和工作目录均不应提交到 Git。

## 在工作站准备工具

在仓库根执行。以下 Dockerfile 复用 [direct_visual_lidar_calibration](https://github.com/koide3/direct_visual_lidar_calibration) 的固定镜像。图形求解需要 X11、XAUTHORITY 与 NVIDIA 容器运行时。

```bash
source /opt/ros/jazzy/setup.bash
cd offline
docker build -t nx/rig-calibration:jazzy - < Dockerfile
mkdir workstation
(cd workstation && colcon build --base-paths ../../src/rig_calibration)
source workstation/install/local_setup.bash
```

仅需空间标定时可跳过 LI-Init。时间标定使用独立的 [ROS 2 LI-Init](https://github.com/dabossxinxin/LiDAR_IMU_Init_ROS2) 检出和 XT32 补丁。仍在 `offline/` 下执行。

```bash
git init li_init
git -C li_init fetch --depth=1 https://github.com/dabossxinxin/LiDAR_IMU_Init_ROS2.git a6fe98e762e34f2d2c017b128cd5a7c71604898b
git -C li_init checkout --detach FETCH_HEAD
git -C li_init apply ../li-init-xt32.patch
cp xt32_d455.yaml li_init/config/
mkdir imu_ws
docker run --rm --network none --user "$(id -u):$(id -g)" --cap-drop=ALL \
  -v "$PWD/imu_ws:/work" -v "$PWD/li_init:/src/lidar_imu_init:ro" -w /work \
  -e MAKEFLAGS=-j2 -e CMAKE_BUILD_PARALLEL_LEVEL=2 nx/rig-calibration:jazzy \
  colcon build --base-paths /src/lidar_imu_init --cmake-args -DCMAKE_CXX_FLAGS_RELEASE=-O1
```

## 求解与检查

在 `offline/` 执行。按工具提示选择匹配点并保存初值，再运行优化与查看器。为新的一批输入使用新的数据目录。

```bash
ros2 launch rig_calibration solve.launch.py directory:="$PWD/data" stage:=preprocess
ros2 launch rig_calibration solve.launch.py directory:="$PWD/data" stage:=initial_guess_manual
ros2 launch rig_calibration solve.launch.py directory:="$PWD/data" stage:=calibrate
ros2 launch rig_calibration solve.launch.py directory:="$PWD/data" stage:=viewer
ros2 run rig_calibration export_candidate --ros-args -p directory:="$PWD/data"
ros2 launch rig_calibration imu.launch.py bag:="$PWD/data/motion01"
```

导出的 `Rcl/Pcl` 表示雷达到彩色光学系，`extrinsic_R/extrinsic_T` 表示雷达到 IMU 系。旋转按行展开，平移以米计。应在未参与优化的场景中检查近远目标的投影。时间候选可从 `motion01_li_init/result/Initialization_result.txt` 查看，分段结果不一致时应继续检查。融合节点从 IMU 时间戳减去 `imu_time_offset`，单位秒，务必核对符号并避免重复补偿。

复制 [xt32_d455.yaml](../src/fast_livo/config/xt32_d455.yaml) 到独立文件，核实后只替换对应字段。使用 `ros2 launch fast_livo xt32_d455.launch.py params:=/absolute/path/rig.yaml` 载入。
