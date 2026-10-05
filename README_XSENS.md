# VLP-LiDAR-DART：Xsens MTi-G-710 IMU

外接 Xsens IMU 为数据采集、FAST-LIO 参考轨迹及后续 VLP/INS 融合实验提供 `/imu/data`。统一入口与模块关系见 [主 README](README.md)。

以下命令均从仓库根目录执行，终端需已配置 ROS 2 环境。上游 ROS 2 分支声明兼容 Foxy、Humble 和 Jazzy；本项目的 Xsens 采集目前仅在 ROS 2 Humble 版本上测试通过，其他 ROS 2 版本尚未验证。

测试设备与环境：Jetson Orin NX，Ubuntu 22.04，ROS 2 Humble。
USB 序列号：`07782A2A`；内核串口驱动：`xsens_mt`。

ROS 驱动源码：
https://github.com/xsenssupport/Xsens_MTi_ROS_Driver_and_Ntrip_Client/tree/ros2

本次源码提交：`9a4fc41365ccbdc4e4410e82153a99291b829a3f`。
源码位于 `src/xsens_ros2/src/xsens_mti_ros2_driver`。
`mavros_msgs` 和 `geographic_msgs` 的 arm64 Debian 包下载自系统配置的 ROS 软件源，
解压到 `.local/xsens-deps`；原始包保留在 `third_party/xsens_debs`。
不需要运行 MAVROS 或 NTRIP 节点来读取 IMU。

## 实机验证结果（2026-09-18）

- 驱动编译成功；识别型号 `MTi-G-710-2A8G4`，固件 `1.16.0 build 4040 rev 109647`。
- 约 12 秒接收到 2400 条 `/imu/data`，接收频率约 199.96 Hz，采样时间戳频率 200 Hz。
- 全部消息包含加速度和角速度，无非有限数值，无时间戳倒退或重复。
- 测试时加速度模长均值约 9.78 m/s²；设备诊断报告错误数为 0。
- 保留设备已有的 200 Hz 输出配置，`enable_deviceConfig: false`。
  YAML 的 `output_data_rate` 本身不会在该开关关闭时改变实际频率。
- 上游 SDK 不接受本次设备的长串口别名；启动脚本每次先解析固定路径，
  再将真实 `/dev/ttyUSB*` 路径传给 SDK。

## 启动

```bash
cd VLP-LiDAR-DART
bash script/start_xsens.sh
```

启动后保持设备静止至少 6 秒：上游驱动会在开始测量时请求一次陀螺零偏估计。
Ctrl-C 可停止节点并释放串口。每次只启动一个驱动实例。
启动脚本加载工作空间和本地消息依赖。

## 查看数据

在另一个终端运行：

```bash
source script/xsens_env.sh
ros2 topic echo /imu/data --once
ros2 topic hz /imu/data
```

也可以自动检查约 12 秒的数据，输出频率、时间戳单调性、加速度和角速度字段完整性：

```bash
source script/xsens_env.sh
python3 script/check_xsens_imu.py
```

参数文件：`config/xsens_mti710.yaml`。
串口使用 `/dev/serial/by-id/usb-Xsens_MTi-G-700_GPS_INS_07782A2A-if01-port0`，
避免 `/dev/ttyUSB0` 因其他设备插入而变化。

## FAST-LIO 接入

- IMU 话题：`/imu/data`，类型 `sensor_msgs/msg/Imu`，frame_id 为 `imu_link`。
- 加速度单位为 m/s²，包含重力；角速度单位为 rad/s。
- 本项目的 `config/fastlio_mid360_mti710.yaml` 已将 `common.imu_topic` 设为 `/imu/data`，使用外接 Xsens IMU；MID360 内置 `/livox/imu` 可录制用于检查。
- `time_option: 1` 将 IMU 的 SampleTimeFine 采样计时在启动时对齐主机时间。
  这不是雷达与 IMU 的硬件同步，仍有初始传输延迟及长期时钟漂移。
  联调时需比较点云与 IMU 时间戳，确定硬件同步或实际时间偏差。
- 当前 FAST-LIO 外参采用用户提供的 IMU 原点到 LiDAR 中心位移 `[0.027, -0.122, 0.016]` m；两者安装角相同，旋转为单位阵，在线外参估计关闭。平移分量在 IMU 机体系中表达。
- 本项目的 FAST-LIO 输入为 Livox `CustomMsg`，请以 `start_mid360.sh` 的第三个参数 `1` 启动雷达；统一入口默认 `--xfer-format 1`，单独在线 FAST-LIO 入口强制使用该格式。
- 官方 FAST-LIO2 的安装、外接 IMU 配置及 rosbag 回放入口见 [FAST-LIO2 文档](README_FASTLIO.md)。

## rosbag IMU 导出

默认保留 `/imu/data` 中的机体系角速度和加速度，不进行四元数旋转或 `to_enu` 转换：

```bash
python3 script/export_rosbag_imu.py log/sessions/<session>/rosbag/rosbag_0.db3 \
  log/sessions/<session>/rosbag/imu_body.txt
```

只有显式指定 `--output-frame enu` 才使用姿态四元数旋转，并通过 `to_enu` 统一为 ENU：

```bash
python3 script/export_rosbag_imu.py log/sessions/<session>/rosbag/rosbag_0.db3 \
  log/sessions/<session>/rosbag/imu_enu.txt --output-frame enu
```

`--input-coordinates` 指定姿态的导航系约定（默认 `ENU`，也支持 `NED`、`NWU`），只在 ENU 输出模式下生效。
两种模式均输出七列：时间、三轴角速度（rad/s）、三轴加速度（m/s²）；默认采用消息 header 时间戳，保留 9 位小数。

## 重新编译

```bash
bash script/build_xsens.sh
```

默认使用 4 个编译任务；可通过 `BUILD_JOBS=2` 限制并行度。
