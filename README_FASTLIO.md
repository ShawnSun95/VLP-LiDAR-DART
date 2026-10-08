# VLP-LiDAR-DART：FAST-LIO2 参考轨迹与建图

本模块使用 MID360 点云与外接 MTi-G-710 IMU，在线或离线生成后续 VLP/INS 融合实验所需的参考轨迹，同时保存配准点云供检查和可视化。项目概览与统一采集入口见 [主 README](README.md)。

固定地图自动重定位使用 `bash script/start_all.sh --localize`，也可在现有 `start_fastlio.sh` 或回放入口传入 `--fixed-map`。代码集中在 `src/fastlio_localization` ROS 2 包中，地图坐标约定、跨 session 检查和用法见 [固定地图定位说明](src/fastlio_localization/README.md)。

统一采集时使用 `bash script/start_all.sh --localize --record-bag`，同时启动全部传感器、FAST-LIO 和实时定位，并保存地图坐标位姿；无界面加 `--no-rviz`。

地图定位默认稳定跟踪配准最高 1 Hz，初始定位和丢失恢复最高 2 Hz；地图位姿仍随 FAST-LIO 输出，校正超时为 3 秒。频率参数见 [`fixed_map_localization.yaml`](src/fastlio_localization/config/fixed_map_localization.yaml)。

以下命令均从仓库根目录执行，终端需已配置 ROS 2 环境。本项目的 FAST-LIO 构建、回放及在线入口目前仅在 ROS 2 Humble 版本上测试通过；其他 ROS 2 版本需适配依赖和回放接口后验证。

源码为 [hku-mars/FAST_LIO 的 ROS2 分支](https://github.com/hku-mars/FAST_LIO/tree/ROS2)，固定提交 `a4743b095409588842a5b30ddfa27e29d2f99164`，位于 `src/FAST_LIO`，包含官方 ikd-Tree 子模块。上游要求 ROS 2 Foxy 及以上，推荐 Humble。算法源码未修改，本项目测试环境为 Jetson Orin NX / Ubuntu 22.04 / ROS 2 Humble。

当前配置采用用户提供的安装外参：IMU 原点到 LiDAR 中心的位移为 `[2.7, -12.2, 1.6]` cm，按共同 xyz（ENU 轴向）换算为 `[0.027, -0.122, 0.016]` m。两者安装角相同，旋转矩阵为单位阵，关闭在线外参估计。FAST-LIO 使用 `p_imu = extrinsic_R * p_lidar + extrinsic_T`，平移分量须在 IMU 机体系中表达。

## 下载与编译

工作空间首次下载后初始化子模块，已下载时不必重复克隆：

```bash
cd VLP-LiDAR-DART
git submodule update --init --recursive
bash script/build_fastlio.sh
```

构建脚本加载工作空间与本地消息依赖，仅编译 `fast_lio`，默认使用两个编译任务，可用 `BUILD_JOBS=1 bash script/build_fastlio.sh` 降低内存占用。依赖包括本工作空间的 `livox_ros_driver2`、Eigen、PCL、`pcl_ros`、`pcl_conversions`；此次机器已有这些依赖。

## 离线：回放、点云与轨迹可视化

```bash
bash script/run_fastlio_bags.sh --rviz
```

`--rviz` 自动打开 RViz，在回放前等待点云与轨迹显示项建立订阅。最后一段结束后保留窗口供查看，关闭窗口或 Ctrl+C 退出；加 `--no-hold` 可自动关闭。不加 `--rviz` 保持无界面批量处理。

默认遍历 `log/sessions/*/rosbag`，每段独立启动算法，以 0.5 倍速完整回放 `/livox/lidar` 和 `/imu/data`。不使用 MID360 内置 `/livox/imu`，不修改原始 bag。回放发布 `/clock`，算法使用仿真时间。播放器退出后，入口继续推进 `/clock` 约 3 秒，让 FAST-LIO 和定位节点的仿真时间定时器处理完末尾队列；不增加传感器消息或修改 Header 时间戳。

只处理一段或指定输出目录：

```bash
bash script/run_fastlio_bags.sh \
  log/sessions/20260918_183025_lvic0m26/rosbag \
  --rviz --rate 0.5 --output log/fastlio/my_run
```

每次应使用新的输出目录。结果位于 `log/fastlio/<运行时间>/<session>/`：

- `trajectory.tum`：`timestamp x y z qx qy qz qw`，位姿来自 `/Odometry`，位置单位米，父坐标系 `camera_init`，子坐标系 `body`。
- `map.pcd`：累积 `/cloud_registered` 的 XYZI 二进制点云，坐标系 `camera_init`。它是各帧已配准点云的累积，不是额外降采样后的 ikd-Tree 地图。
- `summary.json`：输入/接收消息数、轨迹及点云数、时间范围、有效数值检查、是否到达最后一帧、进程退出码和源码提交。
- `mapping.log`、`playback.log`：算法和回放日志。
- `config.yaml`：输入配置副本。脚本额外关闭上游 `pcd_save.pcd_save_en` 和 `publish.map_en`，改由订阅器逐帧写 PCD，避免上游固定输出位置被不同 session 覆盖；覆盖项同时记录在 `summary.json`。

脚本等待 DDS 订阅建立后回放，结束后停止自己启动的进程；仅在输入消息数匹配、算法/回放正常退出、轨迹/点云非空且数值有限、轨迹时间单调且覆盖最后一帧点云时返回成功。初始化阶段的点云没有轨迹输出是正常现象。

需要回环优化时，先按 [离线回环建图说明](src/fastlio_localization/README.md#离线回环建图) 编译 Ceres 后端，再执行：

```bash
bash script/run_fastlio_bags.sh \
  log/sessions/20261006_130152_jy1tqs58/rosbag \
  --loop-closure --loop-reference-map log/fixed_maps/130152_start \
  --output log/fastlio/my_loop_run
```

回放期间只保存同步关键帧，回放结束后执行回环检测、Ceres 位姿图优化和地图重建。结果在 `<session>/loop_closure/`，可以单独重新后处理。`--loop-reference-map` 使结果沿用现有房间坐标系；实时采集入口不运行这些计算。

## 查看已经保存的离线或在线结果

无需重新运行算法，同时显示保存的点云和轨迹：

```bash
bash script/view_fastlio.sh \
  log/fastlio/verified_mid360_mti710_v2/20260918_183025_lvic0m26
```

参数是包含 `map.pcd` 和 `trajectory.tum` 的单个 session 目录。在线结果也能用此入口查看。拖动鼠标旋转、滚轮缩放；关闭窗口或 Ctrl+C 退出。

## 在线：一键启动传感器、FAST-LIO 和 RViz

先连接 MID360 网线和 MTi-G-710 USB，确认本机雷达网口 IP 与 `config/MID360_config.json` 一致，然后执行：

```bash
bash script/start_fastlio.sh
```

入口启动 MID360（强制 CustomMsg）、MTi-G-710、FAST-LIO 和 RViz。驱动启动后留出 6 秒用于初始静置，再启动算法；保持传感器静止直到初始化完成。在线强制 `use_sim_time=false`，不需要 `/clock`，使用外接 `/imu/data`。

可指定实际雷达网络地址：

```bash
bash script/start_fastlio.sh --host-ip 192.168.2.102 --lidar-ip 192.168.2.176
```

脚本检查网卡地址，不会自动更改系统网络。默认地址读取现有 JSON；驱动启动方式与 `start_mid360.sh` 相同。退出时停止本次启动的进程并保存 `trajectory.tum`、`map.pcd`、配置副本、各节点日志及 `summary.json`，默认路径为 `log/fastlio_online/<时间>/`。

如果已经通过 `start_all.sh` 或其他入口启动传感器，使用：

```bash
bash script/start_fastlio.sh --existing-sensors
```

此模式只启动算法与 RViz，退出时不会停止原有采集进程。点云话题必须是 `/livox/lidar`（`livox_ros_driver2/msg/CustomMsg`），IMU 为 `/imu/data`。例如一边采集 VLP/雷达/IMU，一边在线建图：

```bash
# 终端 1
bash script/start_all.sh --record-bag
# 终端 2：在相同 ROS_DOMAIN_ID 下
bash script/start_fastlio.sh --existing-sensors
```

| 在线参数 | 作用 |
| --- | --- |
| `--existing-sensors` | 接入已有传感器话题，不启动驱动 |
| `--no-rviz` | 无图形窗口运行，仍发布点云/轨迹显示话题 |
| `--output <新目录>` | 指定本次结果目录，拒绝覆盖已有目录 |
| `--config <yaml>` | 使用其他配置，输入话题仍须为上述两个话题 |
| `--duration <秒>` | 首次输出里程计后运行指定时长，然后自动保存退出 |
| `--startup-timeout <秒>` | 默认 30 秒，未产生有效建图则报告失败并退出 |
| `--data-timeout <秒>` | 默认 5 秒，雷达、IMU 或里程计停止更新则报告失败并退出 |

在线和离线入口默认均读取上述安装外参；修改配置后需重新启动 FAST-LIO 才会生效，无需重新编译。

## 在线实时性能检查

在 `start_all.sh --fastlio` 或在线入口运行期间，另开相同 ROS 域的终端执行：

```bash
source script/xsens_env.sh
python3 script/monitor_fastlio.py --duration 60
```

脚本以 `raw=True` 订阅 `/livox/lidar`、`/imu/data` 和 `/Odometry`，只读取序列化消息头，避免把 Livox 点云中的每个点转换成 Python 对象。`ros2 topic delay /livox/lidar` 的完整消息转换可能拖慢监测端，测得的延迟需用此轻量入口核实。退出只停止监测，不停止传感器或算法。

每两秒显示实际接收频率，以及最近十秒的 `age` 均值、P95、最大值和距离最后接收消息的时间。`age` 是监测端系统时间减消息时间戳，单位毫秒，包含时钟偏移、传输和调度开销。雷达 Header 标记扫描开始，里程计标记扫描结束，不能直接相减当作算法耗时；IMU `age` 接近零也不证明传感器已完成硬件同步。`--duration 0` 可持续监测，`--interval` 和 `--window` 调整输出间隔及统计窗口，单位秒。

10 Hz 输入时，每帧处理预算约 100 ms。应同时检查输出频率是否跟上输入、`age` 是否持续增长，以及长时间运行的耗时、内存和轨迹表现。监测端接收频率也可能受 DDS、QoS 和本机调度影响，单项指标不能确定瓶颈。

如需核心算法耗时，把算法 YAML 中的 `runtime_pos_log_enable` 设为 `true` 后重启。正常退出时写入 `src/FAST_LIO/Log/fast_lio_time_log.csv`，`total time` 单位为秒；该项不包含全部预处理、点云发布和显示开销。每次记录都会覆盖同一 CSV，比较不同配置时应先复制保存。

## 显示配置与资源占用

统一 RViz 配置为 `config/fastlio.rviz`，Fixed Frame 为 `camera_init`：

- `/fastlio/map`：累计配准点云，按高度着色；用于显示的 0.15 米体素地图最多保留 200,000 点，超过后逐出最旧体素。
- `/fastlio/path`：由每一帧 `/Odometry` 构造的橙色轨迹，最多保留最近 50,000 个位姿。
- `/cloud_registered`：当前配准扫描；`/Odometry`：当前位置箭头。静态结果查看器自动隐藏这两项，只显示保存的累计点云和轨迹。

显示地图和轨迹以最多 2 Hz 发布，支持 RViz 晚加入；体素降采样和容量限制只作用于显示，磁盘 PCD/TUM 保留全部接收到的有效结果。关闭窗口不删除保存文件。离线最后保留的窗口仍显示结果，重新打开时用 `view_fastlio.sh`。

离线回放默认 `ROS_DOMAIN_ID=81`，静态结果查看默认域为 82，均设置 `ROS_LOCALHOST_ONLY=1`，可用 `FASTLIO_ROS_DOMAIN_ID` 修改；在线保持当前终端的 ROS 域，与已有设备保持一致。若另开 RViz，需匹配相应域：

```bash
source script/xsens_env.sh
# 在线：保持与设备相同的 ROS_DOMAIN_ID
rviz2 -d config/fastlio.rviz
# 离线：在回放运行期间连接到域 81
ROS_DOMAIN_ID=81 ROS_LOCALHOST_ONLY=1 rviz2 -d config/fastlio.rviz --ros-args -p use_sim_time:=true
```

算法配置位于 `config/fastlio_mid360_mti710.yaml`：MID360 4 条扫描线、10 Hz；外接 IMU 使用机体系原始加速度（m/s²）和角速度（rad/s）。时间偏移暂设 0，不代表已经完成硬件同步标定。

## 本机实际验证结果（2026-09-29）

以下历史验证使用单位旋转、零平移的临时外参，仅验证处理流程；未使用当前安装外参重新回放。官方源码编译成功，两段 bag 完整回放，算法和播放器均以退出码 0 结束。初始化各使用 3 帧，其余各帧均产生轨迹和配准点云。

| Session | 点云帧 | 外接 IMU 消息 | 轨迹位姿 | 累计点云点数 | 检查 |
| --- | ---: | ---: | ---: | ---: | --- |
| `20260918_183025_lvic0m26` | 270 | 5825 | 267 | 164,088 | 通过 |
| `20260918_183146_zpgqba8j` | 59 | 5690 | 56 | 35,768 | 通过 |

验证结果目录：`log/fastlio/verified_mid360_mti710_v2/`。各 session 内另有 `preview.png`，展示轨迹和累计点云的 XY 投影。轨迹时间单调、数值有限，四元数为单位四元数；PCD 二进制数据长度与点数一致。两段均处理到最后一帧点云。

第一段点云时间跨度约 28.2 秒，其中存在一次约 1.4 秒的间隔；第二段 bag 总时长约 28.4 秒，但点云仅覆盖约 5.8 秒，后续只有其他传感器数据，无法继续提供雷达里程计。未补造或插值缺失点云。

回放使用暂停启动，待 DDS 端点建立后调用恢复服务，结束时等待可靠消息确认。原始两个 `.db3` 和 `metadata.yaml` 的 SHA-256 校验通过，校验清单位于 `log/fastlio_input_sha256.txt`。

## 可视化与在线入口验证

- `log/fastlio/visualization_verified/`：两段 bag 实际打开 RViz 回放，分别输出 267/56 个位姿，点云点数与上表一致，完整性检查均通过。
- 已保存结果查看器实测能向晚加入的订阅者发布累计点云及完整的 267 个位姿；图形窗口使用 OpenGL 4.5 正常启动。
- `log/fastlio_online/stream_verified/`：以现有 bag 作为实时话题输入验证 `--existing-sensors` 模式，确认 `use_sim_time=false`，产生 124 个位姿和 75,828 个点，正常保存退出；原有输入发布进程仍在运行。此项是在线软件入口验证，不是硬件实时采集验证。
- `log/fastlio_online/missing_data_verified/`：无输入时按时报告失败，算法进程正常清理。
- 当前机器缺少雷达所需的本机网口地址 `192.168.2.102`，硬件启动预检查已明确报告；尚未完成 MID360 + MTi-G-710 的实时硬件联调。接好网线并配置匹配的本机 IP 后可使用在线一键入口。
