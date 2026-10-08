# 固定地图、FAST-LIO 自动重定位与离线回环

当前入口在 FAST-LIO 前端之外增加固定地图定位后端：启动时自动搜索地图中的位姿，定位确认后持续匹配固定地图，校正前端的累计漂移。定位期间参考地图保持只读。

设计参考 [gisbi-kim/FAST_LIO_SLAM](https://github.com/gisbi-kim/FAST_LIO_SLAM) 的独立后端与 Scan Context 候选检索，采用本项目独立实现的 NumPy/SciPy 配准。固定地图定位使用 Python 节点；离线回环使用 Python 检索与配准、C++/Ceres 六自由度位姿图优化。回环和地图重建在 rosbag 回放结束、处理节点退出后执行。

具体参考内容：

| 上游内容 | 当前实现 |
| --- | --- |
| FAST-LIO 与 SC-PGO 独立运行，通过里程计和点云话题连接 | ROS 2 固定地图定位后端单独运行，订阅 `/Odometry` 和去畸变的 `/cloud_registered_body` |
| [`Scancontext.cpp`](https://github.com/gisbi-kim/FAST_LIO_SLAM/blob/main/SC-PGO/include/scancontext/Scancontext.cpp) 中 `makeScancontext`、`makeRingkeyFromScancontext`、`distanceBtnScanContext` | 极坐标格存最大高度；ring key 取行均值检索候选；循环移位和余弦相似度估计航向。当前用 20×60 格、15 m 半径，并增加重力对齐和固定地图虚拟视点 |
| [`laserPosegraphOptimization.cpp`](https://github.com/gisbi-kim/FAST_LIO_SLAM/blob/main/SC-PGO/src/laserPosegraphOptimization.cpp) 的 `doICPVirtualRelative` 候选几何验证 | 粗点与点、细点与面配准；额外检查重叠率、残差、退化、歧义和连续两次初始确认。配准参数按当前房间配置 |
| 关键帧、历史局部地图验证、里程计与回环约束、优化后的地图重建 | 离线保存精确同步的 body 点云与原始前端位姿，Scan Context 检索后双向配准，通过验证后使用 Ceres 优化并逐关键帧重建地图 |

上游的 ROS 1/GTSAM/iSAM2 实现未移植；本包独立实现离线回环链路。Ceres 相对位姿残差与首帧锚定参考其 [官方三维位姿图示例](https://github.com/ceres-solver/ceres-solver/tree/master/examples/slam/pose_graph_3d)。无需 GTSAM。

## 目录与入口

定位功能集中为独立 ROS 2 包，所有命令从仓库根目录执行：

```text
src/fastlio_localization/
├── fastlio_localization/
│   ├── localizer.py        # 在线定位节点
│   ├── build_map.py        # 离线固定地图构建
│   ├── audit_sessions.py   # 跨 session 坐标检查
│   ├── offline_loop_closure.py # 回放关键帧记录与离线后处理
│   ├── geometry.py         # 描述子与点云配准
│   └── io.py               # 点云、地图与 bag 读写
├── config/                 # 定位参数与 RViz 配置
├── test/                   # 算法行为测试
├── src/optimize_pose_graph.cpp # 离线 Ceres 优化器
├── CMakeLists.txt           # C++ / Python 混合包构建
└── README.md
```

`script/start_all.sh`、`script/start_fastlio.sh` 与回放入口直接加载本包的 Python 源码；离线回环的 Ceres 优化器需先编译。日常统一启动使用 `bash script/start_all.sh --localize --record-bag`；单独的 `start_localization.sh` 包装入口已移除。

在线定位默认在稳定跟踪时每 1 秒最多进行一次地图配准（`tracking_matching_interval_s: 1.0`）；初始搜索、连续确认与丢失恢复保持每 0.5 秒最多一次（`matching_interval_s: 0.5`）。间隔按传感器时间戳计算，配准由单个后台线程处理，只取最新同步帧；地图位姿仍随 FAST-LIO 里程计输出，通常约 10 Hz。最近一次成功配准超过 3 秒时暂停地图位姿输出，连续配准失败仍按原规则进入丢失状态。旧配置未包含 `tracking_matching_interval_s` 时继续使用其 `matching_interval_s` 作为所有状态的间隔。启动入口和回放入口均使用 [`config/fixed_map_localization.yaml`](config/fixed_map_localization.yaml)，可通过 `--localization-config` 更换。

本次降频通过 8 项配准与调度测试，并在 `141615` 原 bag 的 0.5 倍速完整回放中输出 232 个地图位姿、无定位丢失，正常跟踪配准从此前 41 次降至 21 次。1 倍速原 bag 和消息内容相同的播放调度副本均进行了开关定位对照；开启定位的 1 倍速完整性仍未通过，因此尚不能据此保证实机实时性能。详见 [跟踪降频验证](../../log/fixed_map_validation/tracking_rate_20261008/report.md)。

2026-10-08 目录整理后，包构建、7 项测试、地图重建、13 组坐标复算和默认 0.5 倍速完整回放通过；重建地图点数据与原地图一致。两次 1 倍速在线模拟联调均能进入 `TRACKING` 并录制地图位姿，但前端点云消息数不足，完整性检查未通过，原因尚未确定。详见 [目录整理验证记录](../../log/fixed_map_validation/package_reorganization/report.md)。

使用离线回环前先构建混合包。当前机器 `/usr/local` 的 Ceres 为 2.1，系统另有 2.0；下面明确选择 2.1，避免头文件与库混用：

```bash
source /opt/ros/humble/setup.bash
source script/xsens_env.sh
colcon build --packages-select fastlio_localization --symlink-install \
  --cmake-args -DCeres_DIR=/usr/local/lib/cmake/Ceres -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

包提供 `build_fixed_map`、`localize_fixed_map`、`audit_fixed_map_sessions`、`offline_loop_closure` 和 `optimize_pose_graph`。例如已有 FAST-LIO 前端时，`ros2 run fastlio_localization localize_fixed_map --map log/fixed_maps/130152_start` 只启动定位后端。

Python 工具也可用 `PYTHONPATH=src/fastlio_localization${PYTHONPATH:+:$PYTHONPATH} python3 -m fastlio_localization.build_map ...` 执行，另外几个模块同理。回环还需要已编译的 Ceres 优化器。源码运行默认识别所在工作空间；普通安装运行时默认使用当前目录，可用 `VLP_LIDAR_WORKSPACE` 显式指定工作空间。配置支持源码与 ROS 安装目录两种查找方式。

## 离线回环建图

在完成 FAST-LIO 和上述包构建后，回放时启用回环：

```bash
bash script/run_fastlio_bags.sh \
  log/sessions/20261006_130152_jy1tqs58/rosbag \
  --loop-closure \
  --loop-reference-map log/fixed_maps/130152_start \
  --rate 0.5 --output log/fastlio/my_loop_run
```

`--loop-reference-map` 通过前两个关键帧的几何配准与一致性确认，将结果对齐到现有 `[6.25, 2.23, 1.01]` 锚点定义的地图轴向；不强制其他 session 使用相同起点或 RPY。省略该参数时，输出 `map` 使用本次 FAST-LIO 的 `camera_init` 轴向与原点，并在元数据中标明未对齐参考地图。该坐标系不能直接当作已经统一的房间坐标系。

执行阶段为：

1. 回放原始 bag，保存 FAST-LIO 原始输出，并按相同纳秒时间戳配对 `/Odometry` 与 `/cloud_registered_body`。仅启用回环的离线入口保存关键帧；默认按移动 0.5 m、旋转 10° 或间隔 2 s 选帧，并保存首尾帧。
2. 回放成功且全部点云/位姿配对完成后，停止前端，再检测历史回环。候选需至少间隔 8 s，期间行程超过 3 m、离开原位置至少 0.75 m；Scan Context 提供候选，历史子地图 ICP、反向配准、残差、退化、歧义与位姿一致性检查确认约束。
3. Ceres 联合原始相邻里程计约束与已验证回环约束，固定首个关键帧，使用鲁棒损失优化六自由度位姿图。优化后不一致的回环被移除并重新求解。
4. 按每个关键帧的新位姿重新拼接 body 点云，生成地图与检索索引。完整频率轨迹通过插值关键帧的地图校正得到，保持原始纳秒时间戳；它没有重新运行 IMU/LIO 滤波。

定位与回环建图是两个入口模式，`--fixed-map` 和 `--loop-closure` 不同时使用。回环参数见 [`config/offline_loop_closure.yaml`](config/offline_loop_closure.yaml)，用 `--loop-config` 更换。优化器在回放开始前检查；`--loop-optimizer` 可指定二进制路径。已失败或缺帧的回放拒绝进入后处理；没有验证通过的回环时输出 `status: no_verified_loop`，保留前端轨迹，仅应用显式指定的坐标对齐。

每次使用新的输出根目录，原始前端结果与回环结果分开保存：

```text
<输出根目录>/<session>/
├── trajectory.tum              # 原始 camera_init -> body
├── map.pcd                     # 原始前端累计点云
├── summary.json                # 包含回放与关键帧配对完整性
├── keyframes/
│   ├── manifest.json           # 选帧参数、时间戳、计数、原始位姿
│   └── <stamp_ns>.npz          # body 点云与原始前端位姿
└── loop_closure/
    ├── trajectory.tum          # map -> body，完整频率
    ├── keyframes_before.tum
    ├── keyframes_optimized.tum
    ├── map.pcd / map.npz        # 优化后的地图；兼容现有定位节点
    ├── metadata.json           # 坐标对齐、外参、输入 SHA-256
    ├── graph.txt / optimized_poses.txt / solver.json / solver.log
    ├── loop_candidates.jsonl / loops.json / discarded_loops.json
    ├── diagnostics.png / diagnostics.pdf
    └── summary.json            # 是否实际应用回环、数量、修正量和耗时
```

对已经用 `--loop-closure` 保存关键帧的单个 session，可单独后处理，无需再次播放 bag：

```bash
ros2 run fastlio_localization offline_loop_closure \
  log/fastlio/my_loop_run/20261006_130152_jy1tqs58 \
  --reference-map log/fixed_maps/130152_start \
  --output log/fastlio/my_reoptimized_map
```

只有旧的累计 PCD 与轨迹无法恢复关键帧边界，需要重新回放保存关键帧。以前固定地图回放保存的 `localization/scans/*.npz` 可通过 `--scans <目录>` 使用；它们是稀疏匹配输入，关键帧时间范围之外的校正使用最近关键帧的变换，结果应按这种采样范围解释。

查看优化结果：

```bash
bash script/view_fastlio.sh log/fastlio/my_loop_run/20261006_130152_jy1tqs58/loop_closure
```

查看器读取元数据中的 `map` 坐标系。回放加 `--rviz` 时窗口显示原始前端结果；最终回环地图使用上述查看命令。新地图可直接用于 `bash script/start_all.sh --fixed-map <loop_closure目录> --record-bag`。在线采集入口不启动回环搜索或 Ceres 优化器。

回环权重是可配置的启发式权重，尚未标定为统计协方差；回环残差下降与地图重建成功不等同于绝对定位精度提高。当前验证范围为已有房间数据，回环拒绝规则与地图尺度需要在新区域验证。

2026-10-08 完整回放 `20261006_130152_jy1tqs58`：466 帧雷达、9,604 条 IMU 全部接收，463 组前端位姿/body 点云精确配对，生成 73 个关键帧、9 个已验证回环和 60,857 点地图。最大关键帧平移修正约 2.8 cm，离线处理约 15 s；使用另一组旧的稀疏扫描也得到 5 个回环。混合包编译及 7 项算法测试通过，输入校验值和完整轨迹的纳秒时间戳保持一致。详见 [离线回环验证记录](../../log/loop_closure_validation/report.md)，可直接使用其中的 [优化地图](../../log/loop_closure_validation/final_checked/)。

## 已生成的地图和坐标约定

当前地图位于 [`log/fixed_maps/130152_start/`](../../log/fixed_maps/130152_start/)，来源为 `20261006_130152_jy1tqs58` 的前 10 帧，实际约 1 秒，包含 30,881 个持久点。申请的起始 2 秒内遇到原始点云间隔，因此只使用间隔之前的连续扫描。

| 项目 | 约定 |
| --- | --- |
| 全局坐标系 | `map` |
| 起点位置 | `[6.25, 2.23, 1.01]` m |
| 起点 RPY | `[0, 0, 0]`°，按 xyz 固定轴顺序构造旋转 |
| 起点对应的物理原点 | Xsens IMU 原点，即 FAST-LIO 的 `body` 原点 |
| LiDAR → IMU | `p_body = R * p_lidar + T`；`R = I`，`T = [0.027, -0.122, 0.016]` m |
| IMU → PD 杆臂 | 原始 IMU 机体系 `[0.032, 0.100, -0.005]` m，仅用于独立 VLP 比较 |

`map` 轴向由指定的起始 RPY 定义，不能仅凭这个锚点证明它严格等同于测量级 ENU。地图中实测重力方向另存于 `metadata.json`。VLP 比较使用原始 ENU x/y/z；导出的 INS 配置 `initpos` 才转换为 NEU。

`map.pcd` 用于查看，`map.npz` 包含点云及 39 个虚拟视点的 Scan Context 检索索引，`metadata.json` 保存锚点、外参、构建时间段、静置检查、配准指标与源 bag 校验值。虚拟视点只提供初始候选，必须通过完整几何配准与质量检查才能用于定位。

地图和验证结果存放在现有 Git 忽略的 `log/` 中。换机器时需要复制地图目录，或按下面命令从原始 bag 重建。

## 重建地图

终端先加载 ROS 2 Humble 与已构建工作空间，并按上节构建定位包。Python 需有 NumPy、SciPy、PyYAML。当前工作机已有这些依赖。

```bash
source /opt/ros/humble/setup.bash
source script/xsens_env.sh
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 ros2 run fastlio_localization build_fixed_map \
  log/sessions/20261006_130152_jy1tqs58/rosbag \
  --anchor 6.25 2.23 1.01 0 0 0 \
  --seconds 2 \
  --output log/fixed_maps/new_static_map
```

输出目录必须不存在。构建脚本只读原始 SQLite bag，先使用原始点时间和外接 IMU 做旋转去畸变，再配准静置扫描，保留至少在两帧中出现的 5 cm 体素。静置条件或数据覆盖不满足时直接报错。它没有利用启动时加速度积分补造平移去畸变。

`--start-offset <秒>` 可选择稍后的静置段，但 `--anchor` 必须对应新段开始时的真实 IMU 位姿；不能对运动中的任意片段沿用旧锚点。

## 离线定位

完成常规 [FAST-LIO 构建](../../README_FASTLIO.md#下载与编译) 后执行：

```bash
bash script/run_fastlio_bags.sh \
  log/sessions/20261006_141528_8v68zsw0/rosbag \
  --fixed-map log/fixed_maps/130152_start \
  --rate 0.5 --rviz --no-hold \
  --output log/localization/my_replay
```

无图形界面时省略 `--rviz --no-hold`。每次使用新的输出目录。`--localization-config` 可指定其他定位参数，`--ros-domain-id` 可指定独立回放域；另开 RViz 必须使用相同域。

每组结果中，原有 `trajectory.tum`、`map.pcd` 仍属于本次 FAST-LIO 的 `camera_init`。固定地图下的结果单独保存：

```text
<session>/
├── trajectory.tum              # 原始 camera_init -> body
├── map.pcd                     # 本次前端累计点云，camera_init
├── summary.json                # 前端与定位完整性检查
├── localization.log
└── localization/
    ├── trajectory.tum          # map -> body；统一坐标系下的输出
    ├── matches.jsonl           # 每次匹配位姿、质量、模式和耗时
    ├── summary.json            # 最终变换、状态与计数
    ├── map_metadata.json       # 所用固定地图的元数据副本
    ├── config.yaml
    └── scans/                  # 离线入口保存的匹配输入，可独立复核
```

离线成功要求接收全部原始雷达/IMU 消息、前端和定位节点正常退出，并且前端与定位轨迹均覆盖最后一帧雷达。初始化和初始定位确认之前没有全局轨迹输出。

特殊数据 `20261006_141659_mt57dgle` 的原始播放调度存在起始突发；此次验证使用 `log/fastlio_replay_20261007/normalized_bags/20261006_141659_mt57dgle/rosbag`。该副本只修正播放调度，消息内容、Header 时间与原始点云缺口保留；原始文件未修改。详情见 [调度审计](../../log/fastlio_replay_20261007/normalized_schedule_audit.json)。

## 在线定位

### 统一采集与实时定位

一条命令启动 MID360、Xsens、VLP、FAST-LIO、固定地图定位和 RViz，并保存原始数据及地图位姿：

```bash
bash script/start_all.sh --localize --record-bag
```

默认地图为 `log/fixed_maps/130152_start`。更换地图可直接执行 `bash script/start_all.sh --fixed-map <地图目录> --record-bag`，无需再传 `--fastlio`；`--localization-config` 可更换定位参数。无界面加 `--no-rviz`。所有定位模式均要求 Livox CustomMsg（默认 `--xfer-format 1`）。

统一入口只启动一套传感器，FAST-LIO/定位接入已启动话题。终端会依次显示 `INITIALIZING`、首个地图位置/RPY 和 `TRACKING`；未确认地图位姿时仍处于启动等待，超过启动超时则报告失败。定位丢失时显示 `LOST` 并自动重新搜索。Ctrl+C 统一停止、保存轨迹、结束录包并运行原有 IMU/VLP 导出。

本次采集目录中 `fastlio/localization/trajectory.tum` 是 `map -> body` 轨迹，`fastlio/summary.json` 的 `localization_live` 保存在线接收的首末地图位姿、计数和最近状态。加 `--record-bag` 时还录制 `/localization/odometry`、`/localization/status`、`/tf` 和 `/tf_static`（存在发布时）；固定地图和显示路径不逐帧写入 bag。

地图匹配默认每 0.5 秒更新一次，两次匹配之间按前端频率输出位姿。初始确认延迟包含 IMU/前端初始化、全局候选检索和两帧确认，不等同于单次跟踪配准耗时。当前没有保证硬实时截止时间，Jetson 上仍需实测。

统一入口的软件联调已用三个独立模拟驱动发布 1 倍速、重打时间戳的录制数据验证，实际运行 FAST-LIO、定位、录包和导出。地图位姿约 10 Hz，100 个已发布位姿全部录入 bag，处理节点退出码均为 0；初始确认约 2.5 s，跟踪配准中位数约 20 ms。测试输入与 DDS 传输存在额外延迟，这些耗时不能作为实机端到端性能结论。报告见 [在线联调记录](../../log/fixed_map_validation/start_all_online_v6/report.md)。

固定地图模式只维护定位后端的地图/轨迹显示，避免重复构建前端显示地图；前端原始轨迹与点云仍写文件。退出时先完成处理节点的输出接收和保存，再停止录包，以保留最后的定位结果。按原始录包时间直接 1 倍速回放仍观察到少量输入丢帧，完整性检查会报告失败；离线完整性验证继续使用默认 0.5 倍速。

### 独立定位入口

启动传感器、FAST-LIO、定位后端和 RViz：

```bash
bash script/start_fastlio.sh --fixed-map log/fixed_maps/130152_start
```

若 `start_all.sh` 已经启动传感器，在同一 ROS 域执行：

```bash
bash script/start_fastlio.sh --existing-sensors --fixed-map log/fixed_maps/130152_start
```

无界面加 `--no-rviz`，更换地图加 `--fixed-map <地图目录>`。该入口沿用 `start_fastlio.sh` 的网络、串口、超时和输出参数。默认输出为 `log/fastlio_online/<时间>/`，其中 `localization/trajectory.tum` 是地图坐标系下的轨迹。Ctrl+C 只停止本入口启动的进程，已有采集进程继续运行。

初始位置和航向从点云自动估计，无需 `/initialpose`。仍需按原有要求静置至少 6 秒，让 IMU/前端初始化。状态通过 `/localization/status` 发布：`INITIALIZING` 搜索并确认；`TRACKING` 发布地图位姿；连续三次跟踪匹配失败进入 `LOST`，自动重新搜索。

固定地图匹配默认每 0.5 秒进行一次，使用独立工作线程。通过匹配后更新 `map -> camera_init`；两次匹配之间按 FAST-LIO 输出频率发布地图位姿：

```text
T_map_body(t) = T_map_camera_init(t) * T_camera_init_body(t)
```

地图校正超过 2 秒未更新时暂停发布新位姿。初始候选需两次一致的几何确认；匹配检查重叠率、点与点/点与面残差、几何退化与候选歧义，跟踪时还限制校正跳变量。参数见 [`config/fixed_map_localization.yaml`](config/fixed_map_localization.yaml)。

| 话题 / TF | 内容 |
| --- | --- |
| `/localization/map` | 固定参考点云，`map`；支持晚加入订阅 |
| `/localization/odometry` | 地图中的 IMU/body 位姿 |
| `/localization/path` | 地图中的轨迹 |
| `/localization/cloud` | 每次成功匹配的扫描，`map` |
| `/localization/status` | JSON 状态、质量与计数 |
| `map -> camera_init -> body` | 后端发布第一段，FAST-LIO 发布第二段 |

定位 RViz 配置为 [`config/fixed_map_localization.rviz`](config/fixed_map_localization.rviz)，Fixed Frame 为 `map`。里程计协方差采用旋转后的前端协方差加启发式配准下限，尚未标定为可靠的融合观测协方差。

## 跨数据坐标系检查结果

2026-10-08 对 1006 的八组非标定数据分别完整回放固定地图定位与离线回环，排除 `135830`、`140158`，主统计的 16 项结果全部通过完整性检查。与 OB_GINS_VLP 中已有 `ground_truth_ned.txt` 直接比较，共 2,579 个共同时间点：定位/回环三维位置差异 RMSE 为 2.92/2.14 cm，姿态差异 RMSE 为 0.980/0.975°，共检出 52 个回环。参考文件来自此前 FAST-LIO，且每组首帧姿态独立归零，不能作为独立绝对精度真值；仅首个共同时刻对齐的姿态诊断为 0.275/0.192°。逐组差异、原始前端基线、失败重跑和图表见 [八组处理对比报告](../../log/processing_comparison_20261008/report.md)。本次修复回放退出后仿真时钟冻结导致末帧定时器未触发的问题，原始输入校验值保持一致。

2026-10-07 验证 `log/sessions` 中本区域的 13 组数据，全部完整回放通过。固定地图后端累计接受 1,147 次配准，拒绝 1 次低重叠候选，没有跟踪丢失或工作线程错误。

13 组估计起点距指定锚点最远约 3.1 cm；各组起始航向约为 −0.75° 到 +1.07°，部分组俯仰约 +1.2° 到 +1.4°。各组都能变换到同一固定地图，原始 `camera_init` 不能直接当作已经统一的全局坐标系，也不能强制所有组初始 RPY 都为零。

逐组起点、姿态、完整变换、残差、独立 VLP 比较和图表见 [`coordinate_audit_v2/report.md`](../../log/fixed_map_validation/coordinate_audit_v2/report.md)。对应 `audit.json` 保存初始与最终 `map -> camera_init`；定位后端持续更新该变换，完整结果应读取 `localization/trajectory.tum`。

独立 VLP 检查中，`20261004_172802_5lc19dt3` 和 `20261004_173027_z4iutlxt` 与雷达定位的直接三维 RMSE 约 0.94 m、0.86 m；拟合单个航向和平移后仍约 0.88 m、0.80 m。这两组的一致性需要继续排查 VLP 动态误差与时间同步，不能直接用一个坐标变换消除。VLP 未参与地图构建和定位，也不能作为这里的绝对精度真值。

复算坐标审计，不重新回放：

```bash
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 ros2 run fastlio_localization audit_fixed_map_sessions \
  --output log/fixed_map_validation/my_coordinate_audit
```

默认读取上述 13 组验证结果。检查新的结果时用 `--results <一个或多个回放输出根目录>` 和 `--expected-sessions <组数>`，拒绝同一 session 的重复结果。绘图还需 Matplotlib。

算法行为测试：

```bash
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 -m unittest discover \
  -s src/fastlio_localization/test -p test_fixed_map_localization.py
```

未知位姿恢复、无关几何拒绝、退化平面拒绝均通过；真实中途扫描的未知坐标变换恢复也已单独验证。在线入口使用录制话题接入 `--existing-sensors`、`use_sim_time=false` 验证通过，节点正常退出，已有输入进程未被停止。尚未完成 Jetson 上真实传感器的实时性能验证；离线点云残差和合成坐标恢复误差均不能替代绝对轨迹精度评估。
