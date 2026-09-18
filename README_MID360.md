# MID-360 驱动（Orin NX / ROS 2 Humble）

环境：Ubuntu 22.04、aarch64、L4T R36.4.3、ROS 2 Humble。

安装验证（2026-09-17）：SDK 和 ROS 驱动编译成功；ROS 节点、CustomMsg 接口及 Python 类型支持可用；动态库依赖解析通过。尚未验证雷达点云和 IMU 实机数据。

官方源码：
- https://github.com/Livox-SDK/Livox-SDK2 ，提交 `08f523c930b2f0ba1e98a6afaa8d7476bf479908`
- https://github.com/Livox-SDK/livox_ros_driver2 ，提交 `4a1def929e5b59c7a8122d19fce6efba581ce9f7`

## 编译

系统依赖需在终端输入 sudo 密码安装：

```bash
sudo apt-get install -y libapr1-dev libpcl-dev ros-humble-pcl-conversions
cd /home/nvidia/VLP_LiDAR
bash script/build_livox.sh
```

SDK 安装在工作空间 `.local/livox-sdk2`；ROS 驱动安装在 `install`。
构建脚本使用 4 个编译任务，可通过 `BUILD_JOBS=2 bash script/build_livox.sh` 调低。

## 网络与启动

用户提供 SN 末两位为 76，因此未修改过的雷达出厂 IP 应为 `192.168.1.176`，尚未实机确认。
检查时 eno1 为 `192.168.2.102/24`，Wi-Fi 为 `192.168.1.102/24`。
必须先配置连接雷达的有线网络；Wi-Fi 已占用雷达默认网段，配置时应处理路由选择。
当前没有修改网卡或雷达 IP。

完成网络配置后，将下面的占位内容替换为有线网口的实际 IPv4：

```bash
cd /home/nvidia/VLP_LiDAR
bash script/start_mid360.sh <有线网口IPv4> 192.168.1.176
```

脚本生成 `config/MID360_config.json` 并启动驱动，默认 CustomMsg、10 Hz、单雷达共用话题。
后续 FAST-LIO 可接收 `/livox/lidar`（`livox_ros_driver2/msg/CustomMsg`）及 `/livox/imu`（`sensor_msgs/msg/Imu`）。
当前只安装驱动，不包含 FAST-LIO。

在另一终端检查实际数据：

```bash
source /opt/ros/humble/setup.bash
source /home/nvidia/VLP_LiDAR/install/setup.bash
ros2 topic hz /livox/lidar
ros2 topic hz /livox/imu
```

Ctrl-C 结束频率检查。驱动完成编译不等于雷达连接成功，必须收到点云和 IMU 才能确认实机通信。
