# VLP-LiDAR-DART：Livox MID360 数据采集

MID360 点云用于 ROS 话题录制和 FAST-LIO 参考轨迹生成。FAST-LIO 配合外接 Xsens MTi-G-710 IMU；统一采集入口见 [主 README](README.md)。

以下命令均从仓库根目录执行，终端需已配置 ROS 2 环境。上游驱动支持 Foxy、Humble 和 Jazzy；本项目目前仅在 ROS 2 Humble 版本上完成并通过下述编译及接口测试，其他 ROS 2 版本尚未验证。

测试环境：Ubuntu 22.04、aarch64、L4T R36.4.3、ROS 2 Humble。

安装验证（2026-09-17）：SDK 和 ROS 驱动编译成功；ROS 节点、CustomMsg 接口及 Python 类型支持可用；动态库依赖解析通过。尚未验证雷达点云和 IMU 实机数据。

官方源码：

- https://github.com/Livox-SDK/Livox-SDK2 ，提交 `08f523c930b2f0ba1e98a6afaa8d7476bf479908`
- https://github.com/Livox-SDK/livox_ros_driver2 ，提交 `4a1def929e5b59c7a8122d19fce6efba581ce9f7`

## 编译

系统依赖需在终端输入 sudo 密码安装：

依赖包名使用当前环境的 `ROS_DISTRO`。构建脚本目前默认 Humble，其他版本需按 [主 README 的版本说明](README.md)调整后使用。

```bash
sudo apt-get install -y libapr1-dev libpcl-dev ros-${ROS_DISTRO}-pcl-conversions
bash script/build_livox.sh
```

SDK 安装在工作空间 `.local/livox-sdk2`；ROS 驱动安装在 `install`。
构建脚本使用 4 个编译任务，可通过 `BUILD_JOBS=2 bash script/build_livox.sh` 调低。

## 网络与启动

当前 `config/MID360_config.json` 中的雷达 IP 为 `192.168.2.176`，本机通信 IP 为 `192.168.2.102`。先确认雷达实际地址，并为连接雷达的有线网口配置匹配的地址和路由。配置文件中的地址是本套设备的示例，迁移后需按实际情况修改。

完成网络配置后，按实际地址启动；本套配置的命令为：

```bash
bash script/start_mid360.sh 192.168.2.102 192.168.2.176
```

脚本检查本机网口地址、更新 `config/MID360_config.json` 中的通信 IP 并启动驱动，默认 CustomMsg、10 Hz、单雷达共用话题。它不会配置系统网卡或更改雷达的实际 IP。

本项目已集成在线及离线 FAST-LIO2，使用 `/livox/lidar`（`livox_ros_driver2/msg/CustomMsg`）和外接 Xsens `/imu/data` 生成参考轨迹；`/livox/imu` 为雷达内置 IMU，仍可录制用于检查。配置和入口见 [参考轨迹文档](README_FASTLIO.md)。

在另一终端检查实际数据：

```bash
source install/setup.bash
ros2 topic hz /livox/lidar
ros2 topic hz /livox/imu
```

Ctrl-C 结束频率检查。驱动完成编译不等于雷达连接成功，必须收到点云和 IMU 才能确认实机通信。
