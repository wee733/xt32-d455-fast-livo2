# FAST-LIVO2 · XT32 与 D455

已在达妙 V2 载板、Orin NX 16 GB、ROS 2 Lyrical ARM64 上运行。当前配置供本支架室内建图与里程计实验使用。传感器之间的相对位置不能改变。

## 启动

在已加载工作区的桌面终端执行。先确认上一次运行已退出。启动时保持设备静止约 3 秒，等待 300 个 IMU 样本初始化和重力对齐完成。

```bash
ros2 launch fast_livo xt32_d455.launch.py view:=true
```

在 RViz 中查看彩色点云、视觉跟踪图、IMU 坐标轴与轨迹。关掉本次启动的 RViz 或在启动终端按 Ctrl+C 会停止整组节点。无界面启动省略 view:=true。SSH 无图形环境使用无界面模式。如果已有完整的 sensor_bringup 在运行，设置 sensors:=false，只启动融合节点。不要同时启动两个驱动实例。

| ROS 2 话题 | 类型 | 内容 |
| --- | --- | --- |
| /fast_livo/odom | nav_msgs/msg/Odometry | 视觉更新后的 IMU 位姿，父系 camera_init，子系 aft_mapped |
| /fast_livo/path | nav_msgs/msg/Path | 最近轨迹，最多 2,000 个位姿 |
| /fast_livo/cloud_registered | sensor_msgs/msg/PointCloud2 | 彩色相机视场内的单帧世界系 XYZRGB 点云 |
| /fast_livo/rgb_img | sensor_msgs/msg/Image | 特征跟踪画面 |

位姿时间采用融合测量时间。Odometry 的速度与协方差未提供估计，不应把默认零值当实测。未连接飞控、控制器或 MAVROS。此节点未实现全局闭环或重定位。默认不录包、不保存轨迹和 PCD。RViz 只叠加最近两秒点云。

## 现场配置

[参数](config/xt32_d455.yaml) 和 [入口](launch/xt32_d455.launch.py) 在本包内。读取实时 /camera/camera/color/camera_info 的 640×480 K 矩阵和 plumb_bob 全部五项畸变。没有使用实体标定板重测镜头。D455 RGB 30 Hz 每三帧选一帧，IMU 200 Hz，雷达约 10 Hz。完整启动配置与动态标定使用的 D455 配置一致。轻量模式曾观察到 IMU 时间戳比接收时刻晚约 16 ms，不适合直接套用这个时差。

雷达使用 /lidar_points 的 ring 与双精度秒 timestamp，每个点按相对首点时间转换为毫秒。使用非特征分支。雷达到 RGB 外参按 p_C = Rcl × p_L + Pcl。雷达到 IMU 按 p_I = extrinsic_R × p_L + extrinsic_T。两个矩阵均按行展开，平移单位为米。后者由前者与 D455 出厂 TF 合成。运行时外参只在本节点中使用。

节点内部从 IMU 消息时间减 0.00554058 秒，图像偏移为零。来源为前期四段直接点云估计的中位数，未经跨启动硬件同步验证。RGB 独立曝光延迟未知。不同空间求解方法相差约 2 至 6 cm，本次采用独立视角表现较好的五视角静态候选。没有更改驱动时间戳或设备时钟。重新求解见[标定流程](../../docs/calibration.md)。

控制台的 VIO patches 代表参与匹配的图像块数，EKF steps 代表计入的视觉更新迭代数，撤回的更新不计数。单帧可以为零。长时间无更新时检查画面遮挡、曝光、纹理和时间同步。当前配置按每 10 帧回收有超过 300 帧历史的视觉点，减少整图引用。长时间连续行走的资源消耗和精度尚未验收。

## 漂移排查

- 启动均值用于估计陀螺仪零偏。启动时平均角速度超过 0.05 rad/s，或平均加速度模长偏离重力超过 0.6 m/s² 会停止。把支架放稳后重新启动。
- 当 IMU 和固定参考扫描同时支持静止约 0.5 秒，日志出现 `Standstill constraint on`。此时在滤波器内加入零速度及相对位姿观测。扣除估计零偏后的角速度、加速度变化或雷达测距变化超限就解除，记录 `off`。每帧要求至少 1,000 个重合的角度采样，至少 80% 的距离差小于 12.1 mm。若估计速度达到 0.12 m/s，或近距离差样本沿射线的变化向量均值模长大于 3.5 mm，也解除。极慢匀速移动、单一平面、动态遮挡或振动可能误判。不能借此推断绝对坐标或消除已累积的漂移。
- 正常运行开启视觉融合，`vio.img_point_cov=900`。特征不足 15 块时跳过视觉求解。相对雷达惯性解的视觉修正超过 2° 或 5 cm 时回退该次更新。各尺度固定参与比较的图像块，试算后丢失任一图像块就撤回该步。撤回的迭代不再收缩协方差。仅在离线对照时设 `vio.enabled=false`，此时仍需要相机时间，且只输出里程计和轨迹。
- 若雷达匹配不足 50 点或低于 8%，或雷达相对 IMU 预测的修正超过 5° 或 20 cm，程序在写入地图前报错退出。阈值针对修正量。退出后需检查场景、遮挡和时间戳再重启。重新启动会重建局部坐标系，不能恢复原地图。

## 构建和验证

在加载 ROS 2 Lyrical 后的工作区根目录执行。测试使用独立本地 ROS 域 93。实际数据检查要求已有实例在运行，检查终端必须使用相同的 ROS 域。

```bash
env MAKEFLAGS=-j2 CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --packages-select fast_livo --cmake-args -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_FLAGS_RELEASE=-DNDEBUG
source install/setup.bash
colcon test --packages-select fast_livo --return-code-on-test-failure
python3 src/fast_livo/test/live_check.py --seconds 60
```

live_check 中 points、nonblack、latency_ms 和 rgb_std 依次列出第 5、50、95 百分位。max_position_delta_mm 是相对本次检查第一帧的最大位移，移动过程中不能用它表示漂移。输出为本地统计，不保存相机画面。

## 代码来源

基于 [HKU MARS FAST-LIVO2](https://github.com/hku-mars/FAST-LIVO2) 的 [inkccc ROS 2 移植](https://github.com/inkccc/fast_livo2_ros2/tree/5e81a902faec68a4bd87f4d5ca366d3df814cda7/src/slam/FAST-LIVO2) 与同一提交的 [vikit_common](https://github.com/inkccc/fast_livo2_ros2/tree/5e81a902faec68a4bd87f4d5ca366d3df814cda7/src/depd/rpg_vikit/vikit_common)，使用 [Sophus 1.22.10](https://github.com/strasdat/Sophus/tree/de0f8d3d92bf776271e16de56d1803940ebccab9)。本地适配包括 Lyrical 构建、实时内参、时间参数、输入校验、有限队列、内存回收与独立话题。组件信息见[第三方说明](../../THIRD_PARTY.md)。
