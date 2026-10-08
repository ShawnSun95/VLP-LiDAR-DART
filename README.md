# VLP-LiDAR-DART

DART 表示 **D**ata **A**cquisition and **R**eference **T**rajectories（数据采集与参考轨迹）。本项目面向后续可见光定位（VLP）与惯性导航（INS）融合实验，采集 VLP、LiDAR 和 IMU 数据，并通过 FAST-LIO2 生成算法对比与误差评估所需的参考轨迹。

当前分支增加了 [固定地图、自动重定位与离线回环](src/fastlio_localization/README.md)，支持把不同 session 的 FAST-LIO 轨迹统一到指定的地图坐标系，并持续匹配固定地图校正漂移。回放入口用 `--loop-closure` 保存关键帧，在回放结束后执行 Ceres 回环优化与地图重建。代码、配置与测试集中在 `src/fastlio_localization` ROS 2 混合包中。

本项目基于 Linux 和 ROS 2，可在适配依赖与脚本后迁移至其他 ROS 2 发行版（如 Jazzy）。**目前仅在 ROS 2 Humble 版本上测试通过，其他 ROS 2 版本尚未验证。** 测试硬件和系统为 Jetson Orin NX、Ubuntu 22.04。现有构建脚本和本地消息依赖仍按 Humble 配置；切换版本时需调整发行版参数、依赖包及 Python 路径，并重新编译验证。

统一入口为 `script/start_all.sh`，同时启动 MID360 雷达、Xsens MTi-G-710 IMU 和 VLP 串口节点，默认保存 VLP 原始串口数据及 RSS CSV。

## 下载完整工作空间

本仓库通过 Git 子模块固定 FAST-LIO、Livox ROS 驱动、Xsens ROS 2 驱动和 Livox SDK2 的版本。首次下载：

```bash
git clone --recurse-submodules https://github.com/ShawnSun95/VLP-LiDAR-DART.git
cd VLP-LiDAR-DART
```

如果已经克隆主仓库，或拉取了新的主仓库提交，执行：

```bash
git submodule update --init --recursive
```

直接下载主仓库 ZIP 不包含子模块源码。下载完成后，仍需按各设备说明安装依赖并编译。

本文命令均从仓库根目录执行，终端需已配置所用版本的 ROS 2 环境；另开终端时也先进入仓库根目录。入口脚本通过自身位置定位工作空间，已有本地目录可继续使用原名。

## 一键启动

在已经完成编译的当前工作空间执行：

```bash
bash script/start_all.sh
```

默认从 `config/MID360_config.json` 读取雷达和本机 IP。编写本文时分别为 `192.168.2.176` 和 `192.168.2.102`，使用前应与实际设备及有线网卡一致。脚本检查本机地址，但不会配置网卡或修改雷达 IP；启动雷达时会更新该 JSON 中的通信地址。

指定地址、VLP 串口，并同时保存 ROS 话题：

```bash
bash script/start_all.sh \
  --host-ip 192.168.2.102 \
  --lidar-ip 192.168.2.176 \
  --vlp-port /dev/serial/by-id/usb-1a86_USB_Serial-if00-port0 \
  --record-bag \
  --fastlio \
  --no-hamming
```

| 参数 | 默认值 / 作用 |
| --- | --- |
| `--host-ip` | 读取当前雷达 JSON；必须是本机连接雷达的网口地址 |
| `--lidar-ip` | 读取当前雷达 JSON；必须与雷达实际地址一致 |
| `--vlp-port` | 默认 `/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0`（CH340 稳定路径）；也可填 `auto` 自动查找 |
| `--no-hamming` | VLP FFT 不加窗，同时取消 Hamming 的 `1.852` 幅值补偿；不传则默认加 Hamming 窗 |
| `--xfer-format` | `1`：Livox CustomMsg；`0`：PointCloud2，便于 RViz 显示 |
| `--record-dir` | 工作空间 `log/sessions`；每次在此新建独立采集子目录 |
| `--record-bag` | 开启 ROS 话题录制，停止后自动导出 Xsens IMU 和 VLP；不传则只保存 VLP 原始数据和 RSS CSV |
| `--fastlio` | 同时启动在线 FAST-LIO 并自动打开 RViz，接入本次的 `/livox/lidar` 和 `/imu/data`，结果存到采集目录的 `fastlio/` |
| `--localize` | 同时启动 FAST-LIO 和实时自动重定位，加载 `log/fixed_maps/130152_start`，RViz 使用 `map` 坐标系 |
| `--fixed-map <目录>` | 使用其他固定地图进行实时定位，同时启用 FAST-LIO，无需再传 `--localize` |
| `--localization-config <yaml>` | 指定固定地图定位参数，配合 `--localize` 或 `--fixed-map` |
| `--no-rviz` | FAST-LIO/地图定位不打开图形窗口 |
| `--help` | 显示用法 |

`--fastlio` 需先执行 `bash script/build_fastlio.sh` 编译，复用 `start_fastlio.sh --existing-sensors`，不会重复启动驱动。

在当前固定地图中采集、实时定位并录包：

```bash
bash script/start_all.sh --localize --record-bag
```

`--localize` 自动启动 FAST-LIO 和定位后端，复用本入口启动的传感器。终端显示自动定位状态及首个地图位姿；无需手动填写初始位置或航向。地图坐标轨迹保存在本次采集目录的 `fastlio/localization/trajectory.tum`。无界面加 `--no-rviz`，地图文件和定位配置在设备启动前检查。用法与验证范围见 [固定地图定位说明](src/fastlio_localization/README.md#统一采集与实时定位)。

VLP 默认使用 Hamming 窗。若需要不加窗，运行 `bash script/start_all.sh --no-hamming`；可与 `--record-bag`、`--fastlio` 等选项一起使用。

保持终端运行，启动后让 IMU 静止至少 6 秒以进行零偏估计。按 **Ctrl+C** 会停止本次启动的进程并关闭记录文件。任一受管理进程提前退出，脚本会停止其余进程并返回失败。设备无数据但驱动仍在运行时不会自动停止，需要通过话题检查确认采集正常。不要同时运行其他占用同一设备的驱动或串口检查程序。

## 数据保存位置

终端会打印本次完整目录，例如：

```text
log/sessions/20260918_180000_xxxxxxxx/
├── vlp/
│   ├── <时间戳>_light.bin
│   └── <时间戳>_rss.csv
└── rosbag/                  # 仅 --record-bag 时生成
    ├── metadata.yaml
    ├── *.db3
    ├── imu_body.txt          # /imu/data，机体系角速度和加速度
    ├── vlp_position_rss_1hz.txt # VLP 位置、RSS 和固定误差值
    ├── ob_gins_vlp.yaml      # 共同时段、起始 VLP 位置及数据绝对路径
    └── ob_gins_output/       # 融合结果输出目录
```

- `*_light.bin`：串口实际收到的原始字节，内容协议为逗号分隔的 ASCII ADC 整数；不是浮点二进制数组，也没有逐样本硬件时间戳。
- `*_rss.csv`：`stamp_ns,mean,rss_1,...,rss_6`，时间为窗口处理时的 ROS 时间。
- `rosbag/`：ROS 消息记录。**录制 `/vlp/rss` 等话题不能替代原始 ADC 文件**，所以统一脚本始终开启 VLP 文件记录。

可通过 `--record-dir /你的数据盘/采集目录` 更换保存位置。正常用 Ctrl+C 收尾；采集前确认剩余空间，尤其是长时间录制点云时。

## 保存雷达和 IMU 的 ROS 话题

最方便的方法是在统一启动时加上 `--record-bag`：

```bash
bash script/start_all.sh --record-bag
```

按 Ctrl+C 后，脚本先等待录制进程退出、完成写盘，再自动调用 `export_rosbag_imu.py` 和 `export_rosbag_vlp.py`，请等待导出流程结束。导出使用两个脚本的默认参数：IMU 保留机体系和 header 时间戳，VLP 使用 1 秒 FFT 窗口中点修正、1 Hz 输出并保留录包中的 RSS（实时节点已除以 1.27）。若存在多个 `.db3` 分片，每片结果分别保存到 `rosbag/<分片文件名（不含扩展名）>/`，不合并分片。任一导出失败会报告错误、继续尝试其余导出，并返回非零状态；原始 rosbag 保留，可按 [IMU 文档](README_XSENS.md#rosbag-imu-导出)和 [VLP 文档](README_VLP.md#rosbag-导出)手动重试。

IMU 和 VLP 导出成功后，会在各自输出目录同时生成 `ob_gins_vlp.yaml` 和 `ob_gins_output/`。
配置基于 `config/ob_gins_vlp_template.yaml`，只更新数据路径、结果目录、实际共同时段和起始 VLP 位置，
其余参数保持不变。可通过 `--config-template /path/to/template.yaml` 更换模板。
默认模板采用当前 IMU→PD 杆臂：原始 xyz（ENU 轴向）为 `[3.2, 10.0, -0.5]` cm，
转换到融合内部机体系后 `antlever: [0.100, 0.032, 0.005]` m，安装角保持零。新导出配置自动继承模板；已有配置需同步更新或重新导出。
本次 IMU 导出失败时仍尝试单独导出 VLP，并跳过配置生成；配置校验失败时也会尝试保留 VLP 文本，整体返回非零状态。
字段更新及坐标约定见 [VLP 导出文档](README_VLP.md#rosbag-导出)。

该选项录制下面所有话题，使用当前已安装的 SQLite3 存储插件：

| 话题 | 内容 | 消息类型 |
| --- | --- | --- |
| `/livox/lidar` | MID360 点云 | 默认 `livox_ros_driver2/msg/CustomMsg`；格式 0 为 `sensor_msgs/msg/PointCloud2` |
| `/livox/imu` | MID360 内置 IMU | `sensor_msgs/msg/Imu` |
| `/imu/data` | 外接 Xsens IMU | `sensor_msgs/msg/Imu` |
| `/vlp/position` | VLP 三维位置 | `geometry_msgs/msg/PointStamped` |
| `/vlp/rss` | 六路 LED RSS | `std_msgs/msg/Float64MultiArray` |
| `/vlp/mean` | ADC 窗口均值 | `std_msgs/msg/Float64` |
| `/vlp/spectrum` | FFT 幅值谱 | `std_msgs/msg/Float64MultiArray` |

同时启用 `--localize` 或 `--fixed-map` 时，录包还包含 `/localization/odometry`、`/localization/status`、`/tf` 和 `/tf_static`（存在发布时）。地图位姿未确认前不发布定位里程计，后续按前端频率输出；定位计算默认每 0.5 秒更新地图校正。

也可以不加 `--record-bag`，在另一个终端单独录制雷达和 IMU：

```bash
source script/xsens_env.sh
mkdir -p log/bags
ros2 bag record -s sqlite3 \
  -o "log/bags/lidar_imu_$(date +%Y%m%d_%H%M%S_%N)" \
  /livox/lidar /livox/imu /imu/data
```

如果只需要雷达点云和外接 Xsens，可从命令中去掉 `/livox/imu`。录制终端按 Ctrl+C 完成保存；单独启动的录制需要单独停止。`-o` 必须指定尚不存在的输出目录。长时间录制可在命令中加入 `-d 300`，每 300 秒拆分一个数据库文件。

录制开始后观察订阅成功的提示。结束后查看录制内容，确认各话题的消息数量不是零：

```bash
source script/xsens_env.sh
# 将路径替换为本次真实的 rosbag 目录
ros2 bag info log/sessions/20260918_180000_xxxxxxxx/rosbag
ros2 bag play log/sessions/20260918_180000_xxxxxxxx/rosbag
```

回放前先停止实际传感器节点，避免同名话题混入实时数据。回放 CustomMsg 需要加载本工作空间环境；复制数据到其他机器时也需安装相应消息包，并完整复制 bag 目录。

### 在 RViz2 查看已录制的 CustomMsg 点云

默认录制的 `/livox/lidar` 为 Livox `CustomMsg`，RViz 的 PointCloud2 显示项不能直接显示它。`--clock` 只发布回放时钟，不转换消息。无需重新录制，运行附带的转换节点，将点云发布为 `/livox/points`：

终端 1：

```bash
source script/xsens_env.sh
python3 script/livox_to_pointcloud2.py --ros-args -p use_sim_time:=true
```

终端 2：

```bash
source script/xsens_env.sh
rviz2 -d config/livox_replay.rviz --ros-args -p use_sim_time:=true
```

终端 3（将路径替换为本次采集目录）：

```bash
source script/xsens_env.sh
ros2 bag play log/sessions/20260918_180144_jo16ak4x/rosbag --clock --loop
```

配置已设置 `Fixed Frame = livox_frame`、PointCloud2 话题 `/livox/points`、Reliability 为 `Best Effort`。转换保留原始消息的坐标系和时间戳，不添加 TF，也不修改 bag。若其他 bag 使用不同坐标系，应将 Fixed Frame 改为其实际 `header.frame_id`。先启动转换节点和 RViz，再开始回放；`--loop` 可以避免短 bag 在设置完成前已播完。

这是 Python 可视化转换节点，点数较多时可能跟不上原速回放。若显示卡顿，可在回放命令中加入 `-r 0.25`，以四分之一速度查看；可视化输出使用 Best Effort，不应把它当作无丢帧的数据转换存档。

转换输出包含 XYZ、反射强度 `intensity`、`tag`、`line` 和 `offset_time`，用于点云可视化；原始 CustomMsg 仍保留在 `/livox/lidar`，可供后续算法使用。

如果下一次采集只需标准点云显示，可运行 `bash script/start_all.sh --xfer-format 0 --record-bag`。这时 RViz 应直接选择 `/livox/lidar`，不启动 CustomMsg 转换节点。更改采集格式不会改变已经录好的 bag。

## 确认设备实际输出

另开终端加载环境，下面的频率检查命令逐条执行，每条按 Ctrl+C 退出：

```bash
source script/xsens_env.sh
ros2 topic list -t
ros2 topic hz /livox/lidar
ros2 topic hz /imu/data
ros2 topic hz /vlp/rss
```

雷达配置发布频率为 10 Hz；此前 Xsens 实机约 200 Hz，VLP RSS 约 10 Hz。实际以本次数据为准。VLP 首帧需要积累约 1 秒 ADC 数据，位置解算失败时不会发布位置。日志显示进程已启动并不代表硬件已连通。

## 首次构建与单独使用

当前工作空间已有构建结果。迁移机器或修改源码后，先按照各设备文档准备依赖，再执行：

```bash
bash script/build_livox.sh
bash script/build_xsens.sh
source script/xsens_env.sh
colcon build --packages-select vlp_serial --symlink-install
```

设备配置位于 `config/MID360_config.json`、`config/xsens_mti710.yaml` 和 `config/VLP_parameter.yaml`。详细依赖、单设备启动及排查方法见 [MID360 文档](README_MID360.md)、[Xsens 文档](README_XSENS.md)、[VLP 文档](README_VLP.md)。

`script/start_*.sh` 为启动入口，`build_*.sh` 用于编译，`xsens_env.sh` 加载环境，`real_time_main.py` 与 `utils.py` 为 VLP 核心源码，`check_*.py` 为可选诊断工具。

统一启动和 rosbag 录制不等于传感器硬件同步。本工作空间尚未完成雷达、IMU、VLP 的时间同步和外参标定；VLP 的 `map` 坐标系来自 LED 标定。

## FAST-LIO2 参考轨迹与建图

已接入官方 FAST_LIO 的 ROS2 分支，使用 MID360 点云和外接 MTi-G-710 IMU，生成后续 VLP/INS 融合实验的参考轨迹。编译执行 `bash script/build_fastlio.sh`，离线处理并显示点云/轨迹执行 `bash script/run_fastlio_bags.sh --rviz`。在线建图可在统一入口上加 `--fastlio`（自动打开 RViz）；也可单独执行 `bash script/start_fastlio.sh`，已有采集节点时加 `--existing-sensors`。保存结果可用 `bash script/view_fastlio.sh <结果目录>` 查看。配置、输出和验证说明见 [FAST-LIO2 文档](README_FASTLIO.md)。当前外参采用用户提供的安装位移及单位旋转，在线外参估计关闭。
