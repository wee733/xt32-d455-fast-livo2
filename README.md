# xt32-d455-fast-livo2

面向 Hesai PandarXT-32 与 Intel RealSense D455 的 ROS 2 Lyrical 传感器接入与 FAST-LIVO2 融合工作区。

> 社区适配，参考平台为 Jetson Orin NX 16 GB、达妙 V2 载板和 JetPack 7.2.2。仓库内置的外参、时差与参数仅作为示例起点，不保证零漂移，动态精度尚未验收，且不包含全局闭环或重定位。

## 工作区结构

| 包 | 说明 |
| --- | --- |
| [fast_livo](src/fast_livo) | FAST-LIVO2 视觉惯性激光里程计与局部彩色点云融合节点，详见 [src/fast_livo/README.md](src/fast_livo/README.md)。 |
| [sensor_bringup](src/sensor_bringup) | PandarXT-32 与 D455 的启动入口、参数模板、发射时序、Fast DDS 配置与 RViz 预设。 |
| [sensor_health](src/sensor_health) | 限时运行的健康检查节点，统计频率、时间戳单调性、丢包与图像/深度有效性，输出 JSON 并返回退出码。 |
| [rig_calibration](src/rig_calibration) | 静态多视角与运动数据采集入口，用于自行重新标定外参与时差。 |
| `hesai_ros_driver` | 通过脚本拉取的禾赛 ROS 2 驱动与 SDK 子模块。 |
| `realsense2_camera*` | 通过脚本拉取的 RealSense ROS 2 驱动、消息与模型包（含 Lyrical 适配补丁）。 |

## 获取源码与构建

### 1. 克隆仓库到新目录

请克隆到新目录，避免覆盖已有工作区。

```bash
git clone https://github.com/wee733/xt32-d455-fast-livo2.git ~/ros2_ws
cd ~/ros2_ws
```

### 2. 拉取固定版本依赖并应用补丁

在仓库根目录执行一次依赖拉取脚本，需要 Git、Bash 和 Python 3 的 PyYAML。

```bash
bash tools/fetch_dependencies.sh
```

### 3. 准备 ROS 2 Lyrical 环境

本工作区面向 ROS 2 Lyrical 环境，具体系统依赖与 `librealsense` 构建步骤见 [docs/build.md](docs/build.md)。仓库同时提供 [docker/Dockerfile](docker/Dockerfile) 与辅助脚本 [docker/lyrical](docker/lyrical) 供容器化构建与运行选用。

### 4. 编译与加载环境

仓库根目录的 [colcon.meta](colcon.meta) 已固定各驱动包的 Release 构建参数与测试开关。在已准备好的 ROS 2 Lyrical 终端内执行以下命令。

```bash
source /opt/ros/lyrical/setup.bash
MAKEFLAGS=-j2 colcon build --parallel-workers 2
source install/setup.bash
```

仅修改启动或参数配置后，可按需增量重建对应包（例如 `colcon build --packages-select sensor_bringup`）。

## 快速启动

启动时保持传感器支架静止约 3 秒，供节点采集 300 帧 IMU 样本完成初始化与重力对齐。

带 RViz 图形界面启动（桌面环境）。

```bash
source install/setup.bash
ros2 launch fast_livo xt32_d455.launch.py view:=true
```

无界面启动（例如 SSH 终端）。

```bash
source install/setup.bash
ros2 launch fast_livo xt32_d455.launch.py
```

若已通过 `sensor_bringup` 单独启动传感器驱动，仅启动融合节点（切勿对同一硬件重复启动多个驱动实例）。

```bash
ros2 launch fast_livo xt32_d455.launch.py sensors:=false
```

使用自定义标定参数文件启动。

```bash
ros2 launch fast_livo xt32_d455.launch.py params:=/path/to/your_xt32_d455.yaml
```

## 只启动传感器检查

排查硬件或首次接入时，建议先只启动双传感器驱动并运行健康检查。

```bash
source install/setup.bash
ros2 launch sensor_bringup sensors.launch.py
```

可选参数（完整列表可通过 `--show-args` 查看）。

- `rviz:=true` 可同时打开传感器预览 RViz。
- `use_d455:=false` 或 `use_xt32:=false` 可单独启动激光雷达或相机。
- `use_xt32:=false use_d455:=false rviz:=true` 仅打开 RViz 连接已在运行的驱动。

另开终端（加载相同 `install/setup.bash` 与 `ROS_DOMAIN_ID`）执行检查。`sensor_health` 仅计算实时统计量，不保存图像或点云到磁盘。

```bash
source install/setup.bash
ros2 node list
ros2 topic list -t
ros2 run sensor_health check --ros-args -p duration_s:=60
```

`sensor_health` 会在规定窗口（5–600 秒，默认 30 秒）内检查频率、时间戳单调性、帧间隔、雷达新增丢包、内参完整性及抽样有效点数/像素标准差。任一项异常或超时将返回非零退出码。

## 常用话题

### 传感器驱动话题

| 话题 | 消息类型 | 预期 |
| --- | --- | --- |
| `/lidar_points` | `sensor_msgs/msg/PointCloud2` | 约 10 Hz，坐标系 `hesai_lidar` |
| `/lidar_packets_loss` | `hesai_ros_driver/msg/LossPacket` | 累计收包与丢包计数 |
| `/camera/camera/color/image_raw` | `sensor_msgs/msg/Image` | `rgb8`，640×480，30 Hz |
| `/camera/camera/depth/image_rect_raw` | `sensor_msgs/msg/Image` | `16UC1`（毫米），640×480，30 Hz |
| `/camera/camera/infra1/image_rect_raw` | `sensor_msgs/msg/Image` | `mono8`，640×480，30 Hz |
| `/camera/camera/infra2/image_rect_raw` | `sensor_msgs/msg/Image` | `mono8`，640×480，30 Hz |
| `/camera/camera/imu` | `sensor_msgs/msg/Imu` | 100 Hz 加速度插值至 200 Hz 陀螺仪时间轴 |

四路图像各自发布同命名空间下的 `camera_info`。

### FAST-LIVO2 输出话题

| 话题 | 消息类型 | 说明 |
| --- | --- | --- |
| `/fast_livo/odom` | `nav_msgs/msg/Odometry` | 视觉更新后的 IMU 位姿（`camera_init` → `aft_mapped`）。速度与协方差未估计，默认零值不代表实测 |
| `/fast_livo/path` | `nav_msgs/msg/Path` | 最近轨迹（最多 2,000 个位姿） |
| `/fast_livo/cloud_registered` | `sensor_msgs/msg/PointCloud2` | 彩色相机视场内的单帧世界系 XYZRGB 点云 |
| `/fast_livo/rgb_img` | `sensor_msgs/msg/Image` | 特征跟踪调试图像 |

## 网络与硬件连接

- **PandarXT-32（以太网）**　驱动配置位于 [src/sensor_bringup/config/xt32.yaml](src/sensor_bringup/config/xt32.yaml)。雷达默认设备地址为 `192.168.1.201`，UDP 目标端口 `2368`（源端口 `10000`），PTC 端口 `9347`（用于读取出厂角度修正）。请将主机连接雷达的网卡配置在同一 `192.168.1.0/24` 网段且不设置默认网关，避免影响主网络路由。建议适当提高系统 UDP 接收缓冲上限（如 `net.core.rmem_max` 设为 25 MiB）以降低丢包风险。
- **时间戳说明**　`xt32.yaml` 默认设置 `use_timestamp_type: 1`（使用主机收包时间），尚未验证 PTP/PPS 硬件同步。
- **RealSense D455（USB 3）**　参数位于 [src/sensor_bringup/config/d455.yaml](src/sensor_bringup/config/d455.yaml)，需接入 USB 3 端口。`colcon.meta` 默认指向 `/opt/librealsense-2.56.3`（RSUSB 后端），详见 [docs/build.md](docs/build.md)。
- **DDS 与多终端**　加载 `install/setup.bash` 时，ament 环境钩子会在未显式设置 `FASTDDS_DEFAULT_PROFILES_FILE` 时自动加载 [src/sensor_bringup/config/fastdds.xml](src/sensor_bringup/config/fastdds.xml)。多终端协同检查时，请保持各终端的 `ROS_DOMAIN_ID` 与 `ROS_AUTOMATIC_DISCOVERY_RANGE` 一致。

## 标定注意

参见[离线标定流程](docs/calibration.md)和[合成数据验证](docs/build.md#4-数据与标定)。

- [src/fast_livo/config/xt32_d455.yaml](src/fast_livo/config/xt32_d455.yaml) 中的空间外参（`Rcl`、`Pcl`、`extrinsic_R`、`extrinsic_T`）与 IMU 时差（`imu_time_offset: 0.00554058`）**仅为示例值**，仅对应特定刚性支架安装，更换支架或重新拆装后必须重新标定。
- 相机内参在运行时直接读取 `/camera/camera/color/camera_info`（640×480 `plumb_bob` 模型）。
- 如需重新采集标定数据，可使用 `rig_calibration`。
  - 静态多视角采集用 `ros2 launch rig_calibration sensors.launch.py`，另开终端运行 `ros2 run rig_calibration capture --ros-args -p scene:=s01`（切换视角后更换 `scene` 名称）。
  - 运动时差录制用 `ros2 bag record -s mcap -o calibration/motion01 --topics /lidar_points /camera/camera/imu`。
  - `rig_calibration` 的轻量启动仅开启彩色相机与 IMU（关闭深度和红外），不能直接用面向完整配置的 `sensor_health` 进行全套检查。静态与动态标定数据应分开处理。

## 正常退出

- 使用 `view:=true` 启动 `fast_livo` 时，关闭 RViz 窗口会自动结束整组节点。
- 无界面模式或单独运行 `sensor_bringup` 时，在启动终端按 `Ctrl+C` 等待节点正常退出，以释放激光雷达 UDP 端口与 D455 USB 设备句柄。
- 重新启动前确认上一次实例已完全退出，避免双驱动争抢硬件。

## 测试与验证

### 离线单元测试

```bash
source install/setup.bash
colcon test --packages-select fast_livo sensor_bringup sensor_health rig_calibration --return-code-on-test-failure
colcon test-result --all
```

`realsense2_camera` 上游旧测试接口在 ROS 2 Lyrical 下不兼容，已在 [colcon.meta](colcon.meta) 中对该包关闭 `BUILD_TESTING`。

### 实机运行检查

在 `fast_livo` 运行期间，于同一 ROS 域的另一终端执行 60 秒实时检查（仅输出统计量，不保存图像）。

```bash
source install/setup.bash
python3 src/fast_livo/test/live_check.py --seconds 60
```

`max_position_delta_mm` 表示检查窗口内相对首帧的最大位移，仅适用于静置测试，不能用于衡量运动轨迹精度。

### 实机测试与限制

- **静置基线**　在实机静置 60 秒测试中，以约 10 Hz 输出 600 组同戳结果，窗口内最大位移为 7.37 mm。
- **已知限制**
  - 未完成动态运动轨迹精度、长距离建图与长时间连续运行的系统验收。
  - 当前无全局闭环检测与重定位功能，不宣称零漂移。静置约束仅用于抑制静止阶段的局部漂移，无法消除已累积误差。
  - 未验证 PTP/PPS 硬件时钟同步。

## 上游项目与许可

本工作区基于以下上游开源项目进行适配与集成。

- [HKU MARS FAST-LIVO2](https://github.com/hku-mars/FAST-LIVO2)
- [inkccc/fast_livo2_ros2](https://github.com/inkccc/fast_livo2_ros2/tree/5e81a902faec68a4bd87f4d5ca366d3df814cda7)（FAST-LIVO2 与 `vikit_common` ROS 2 移植）
- [Sophus 1.22.10](https://github.com/strasdat/Sophus/tree/de0f8d3d92bf776271e16de56d1803940ebccab9)
- [HesaiLidar_ROS_2.0](https://github.com/HesaiTechnology/HesaiLidar_ROS_2.0)
- [realsense-ros](https://github.com/realsenseai/realsense-ros)
- [librealsense 2.56.3](https://github.com/realsenseai/librealsense/releases/tag/v2.56.3)

仓库自有代码许可见 [LICENSE](LICENSE)，第三方组件版权与许可清单见 [THIRD_PARTY.md](THIRD_PARTY.md)。
