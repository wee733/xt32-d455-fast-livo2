# 来源与许可

本仓库新增的 ROS 2 集成、测试和文档采用 [GNU GPL v2](LICENSE)。第三方文件和外部依赖保留各自的作者声明和许可。仓库发布源代码与补丁，不发布预编译的组合程序、厂商固件、容器镜像或采集记录。

| 组件 | 来源及本仓库的变更 | 许可信息 |
| --- | --- | --- |
| FAST-LIVO2 | [HKU MARS](https://github.com/hku-mars/FAST-LIVO2) 的 [inkccc ROS 2 移植](https://github.com/inkccc/fast_livo2_ros2/tree/5e81a902faec68a4bd87f4d5ca366d3df814cda7/src/slam/FAST-LIVO2)。适配 XT32 点格式、CameraInfo、时序、滤波、静止检测、有限历史、ROS 2 生命周期与测试。 | 保留[上游 GPL v2 全文](src/fast_livo/LICENSE)和文件头。上游 package.xml 标注与随附许可证有差异，此处按随附文件列示。 |
| Sophus | [1.22.10](https://github.com/strasdat/Sophus/tree/de0f8d3d92bf776271e16de56d1803940ebccab9)，保留构建用头文件。 | [MIT](src/fast_livo/vendor/Sophus-LICENSE.txt) |
| vikit_common | [固定版本](https://github.com/inkccc/fast_livo2_ros2/tree/5e81a902faec68a4bd87f4d5ca366d3df814cda7/src/depd/rpg_vikit/vikit_common)，由脚本下载相机、数学和视觉工具源码。 | [package.xml](https://github.com/inkccc/fast_livo2_ros2/blob/5e81a902faec68a4bd87f4d5ca366d3df814cda7/src/depd/rpg_vikit/vikit_common/package.xml) 标注 GPLv3，部分源码另有声明。 |
| Hesai | [HesaiLidar_ROS_2.0](https://github.com/HesaiTechnology/HesaiLidar_ROS_2.0/tree/3d54078a3d770004ef30ec2cacc26673f4172b22) 及其 SDK 作为外部依赖。随工程提供 XT32 发射时序。 | [Hesai 原始许可与第三方声明](src/sensor_bringup/config/HESAI_LICENSE) |
| RealSense | [realsense-ros](https://github.com/realsenseai/realsense-ros/tree/d7b549d324f31906cfc7da29d0db88ec32487f16) 的 Lyrical 构建、tf2 与参数补丁。[librealsense](https://github.com/realsenseai/librealsense/tree/v2.56.3) 单独安装。 | [Apache 2.0](patches/LICENSE-2.0.txt) |
| LI-Init | [ROS 2 版本](https://github.com/dabossxinxin/LiDAR_IMU_Init_ROS2/tree/a6fe98e762e34f2d2c017b128cd5a7c71604898b)，仅提供离线 XT32 补丁与参数。 | 上游 README 标注 GPLv2，包元数据标注 BSD。按上游原文分别列示。 |
| direct_visual_lidar_calibration | [作者项目](https://github.com/koide3/direct_visual_lidar_calibration)，可选工作站求解镜像由使用者另行获取。 | 适用上游镜像及其组成部分的条款。 |

FAST-LIVO2 与 vikit 的许可声明存在版本差异。仓库根目录的许可不覆盖下载的依赖，也不代表已经取得组合程序的再分发授权。分发组合程序前请核实上游授权。联系方式见原始代码头。
