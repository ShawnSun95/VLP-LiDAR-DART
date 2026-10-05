# VLP-LiDAR-DART：VLP 数据采集、定位与导出

本模块采集可见光接收器原始 ADC，计算六路 LED 的 RSS 和实时位置，并准备后续 VLP/INS 融合实验的输入。统一采集入口与 LiDAR 参考轨迹见 [主 README](README.md)。本模块基于 ROS 2，目前仅在 ROS 2 Humble 版本上测试通过，其他 ROS 2 版本需适配并验证。

以下命令均从仓库根目录执行，终端需已配置 ROS 2 环境。

`script/real_time_main.py` 是 ROS2 节点，`script/utils.py` 负责串口分包、FFT、RSS 和定位。`src/vlp_serial` 将这两个文件安装为 ROS2 包，使用本工作区时请保留相对目录结构。

## 编译与启动

```bash
colcon build --packages-select vlp_serial --symlink-install
source install/setup.bash
ros2 launch vlp_serial vlp_serial.launch.py
```

默认使用 CH340 的稳定 by-id 路径 `/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0`，不会选到 Xsens；也可填 `auto` 自动选择唯一一个 `1a86:7523` CH340。内核 `ch341` 驱动下设备名为 `/dev/ttyUSB*`，WCH 厂商驱动下为 `/dev/ttyCH341USB*`，by-id 路径在两种情况下都有效。默认使用经过实测的 DTR 开、RTS 关、115200/8N1、关闭流控。可明确指定：

```bash
ros2 launch vlp_serial vlp_serial.launch.py \
  port:=/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0 \
  baud_rate:=115200
```

原始配置已保存到 `config/VLP_parameter.yaml`，保留全部三种标定，定位沿用原脚本的 `dynamic`。默认 2000 Hz ADC、2000 点 Hamming 窗、200 点步长，数据持续到达时输出 10 Hz；首帧需积累约 1 秒数据。实际频率也受发送速率和解算耗时影响。

RSS 直接取每个 LED 配置频率对应的单个 FFT 频点，不在邻域搜索峰值。零基索引为 `floor(fhz*N/fs + 0.5)`，与 MATLAB 的 `int32(fhz*N/fs)+1` 一基索引一致（正数四舍五入，半整数向上）。频谱幅值为 `abs(rfft(samples*hamming(N)))*2/N*1.852`；选定频点后实时 RSS 再除以 `1.27`，用于话题发布、RSS CSV 和定位解算，导出时直接保留录包中的 RSS。

默认 `use_hamming:=true`。通过统一入口 `bash script/start_all.sh --no-hamming`，或单独启动时传入 `ros2 launch vlp_serial vlp_serial.launch.py use_hamming:=false`，可以关闭加窗。不加窗时频谱为 `abs(rfft(samples))*2/N`，不使用 `1.852` 窗补偿，选定频点的 RSS 仍除以 `1.27`。

```bash
# 指定配置，并保存串口原始字节和带处理时间戳的 RSS CSV
ros2 launch vlp_serial vlp_serial.launch.py \
  config_file:=config/VLP_parameter.yaml \
  save_data:=true record_dir:=log/vlp

# 只计算 RSS，不解算坐标
ros2 launch vlp_serial vlp_serial.launch.py enable_position:=false
```

## 话题

| 话题 | 类型 | 内容 |
| --- | --- | --- |
| `/vlp/position` | `geometry_msgs/msg/PointStamped` | 三维位置，单位米，默认 frame_id=map |
| `/vlp/rss` | `std_msgs/msg/Float64MultiArray` | 六个 LED 的 RSS，顺序与 fhz 一致 |
| `/vlp/spectrum` | `std_msgs/msg/Float64MultiArray` | 单边 FFT 幅值，bin k 的频率为 k×fs/N，含直流项 |
| `/vlp/mean` | `std_msgs/msg/Float64` | 当前 ADC 窗口均值 |
| `/vlp/raw` | `std_msgs/msg/Float64MultiArray` | 当前窗口的完整 ADC 采样（N 个点，约 10 Hz） |

```bash
ros2 topic echo /vlp/position
ros2 topic echo /vlp/rss
ros2 topic hz /vlp/rss
```

不再弹出 Matplotlib 窗口，数据通过 ROS 话题供可视化和 rosbag 使用。位置时间戳为窗口处理时的 ROS 时间，串口协议没有硬件时间戳；重叠窗口不可视为独立测量。`map` 必须对应 LED 标定坐标系，节点不会自动与 LiDAR/IMU 做坐标对齐，也不发布 TF 或虚构姿态。求解失败时不发布旧位置。

串口协议沿用原脚本：ASCII 整数，以逗号分隔。连接时丢弃第一个可能不完整的数字；之后跨 read 保留半个数字，异常 token 清空尚未处理窗口。断线每 2 秒重连，关闭时释放串口和保存文件。参数在启动时读取，修改配置后重新启动。

`initial_position`、`lower_bounds`、`upper_bounds` 保留原脚本值，可通过 `ros2 run vlp_serial vlp_serial_node --ros-args -p ...` 覆盖。其他启动参数见 `ros2 launch vlp_serial vlp_serial.launch.py --show-args`。

## 依赖与检查

本机已安装用户级 pyserial 3.5。迁移机器可安装系统依赖：

```bash
sudo apt install python3-serial python3-numpy python3-scipy python3-yaml
python3 -m pytest tests -q
```

端口权限不足时将用户加入 dialout 组并注销重新登录。不要同时运行两个读取同一串口的程序。

本次验证：colcon 构建及 4 项解析/FFT/定位测试通过；伪终端经过真实 launch 发布 90 帧 RSS、89 帧位置，RSS 约 9.91 Hz，原始文件和 CSV 保存正常，退出正常。后续实机验证：切换 WCH 厂商驱动，节点改为 DTR 开、RTS 关并支持厂商端口自动发现后，通过真实 launch 收到 86 帧 RSS 和 85 帧位置，RSS 约 10 Hz；定位精度尚未做外部测量验证。串口持续 5 秒无字节时节点会输出提示。

## rosbag 导出

```bash
python3 script/export_rosbag_imu.py log/sessions/<session>/rosbag/rosbag_0.db3 \
  log/sessions/<session>/rosbag/imu_body.txt
python3 script/export_rosbag_vlp.py log/sessions/<session>/rosbag/rosbag_0.db3 \
  log/sessions/<session>/rosbag/vlp_position_rss_1hz.txt
```

先导出 IMU，再导出 VLP。VLP 导出默认同时生成同目录的 `ob_gins_vlp.yaml`，模板为
`config/ob_gins_vlp_template.yaml`（基于 `OB_GINS_VLP/config/260918.yaml`，安装参数已按当前实测值更新）。仅更新六项：
`imufile`、`vlpfile` 使用实际输出文件的绝对路径；`outputpath` 指向自动创建的同目录
`ob_gins_output/`；`starttime`、`endtime` 取 IMU 时间范围内实际存在的第一个和最后一个 VLP 整秒历元；
`initpos` 取共同起始历元对应的录包实时定位结果，按 `[y, x, z]` 从 ENU 写成 NEU，精度与 VLP 文件一致。
融合程序会自行对 Z 取负并应用杆臂补偿，导出时不重复处理。其余参数、注释和格式均保留模板内容。
当前 IMU→PD 杆臂按原始共同 xyz（ENU 轴向）测量为 `[3.2, 10.0, -0.5]` cm，即 `[0.032, 0.100, -0.005]` m。
OB_GINS_VLP 在 `imu_type: 2` 下将 IMU 分量按 `[y, x, -z]` 转为内部机体系，
因此模板中的 `antlever` 为 `[0.100, 0.032, 0.005]` m。IMU 与 PD 同向安装，`bodyangle` 保持 `[0.0, 0.0, 0.0]` 度；
`initatt` 表示采集开始时相对于导航系的初始姿态，不能用安装角替换。
后续导出会继承更新后的安装参数；已经导出的 YAML 是独立副本，需要同步更新或重新导出，融合结果需重新运行才会使用新杆臂。
时间来自实际导出数据：VLP 已做 FFT 窗口中点修正，不再修正；IMU 必须使用与 VLP 相同时间基准的绝对时间，
不能单独使用 `--relative-time`。共同历元少于两个、IMU 文件缺失或无效时返回非零状态，不覆盖已有输出。

用 `--imu-file /path/to/imu.txt` 指定已有 IMU 文件，`--config-template /path/to/template.yaml`
指定模板，`--config-output /path/to/config.yaml` 指定配置输出位置。模板中这六项须各自为单行顶层字段。
只需要 VLP 文件时，加 `--no-config`，无需 IMU 文件或配置模板。

导出列为：整秒时间、XYZ、六路 RSS、六个固定误差值。六路 RSS 直接使用录包值，`/1.27` 已在实时节点执行。旧版未缩放的录包使用新版导出脚本时也会原样输出。
实时节点在收齐并处理整个 FFT 窗口后发布，导出时用 `录包时间 - FFT窗口时长/2` 估计窗口中点时间，
再按修正后的时间选取整秒最近邻，默认最大偏差 `0.2` 秒。例如 1 秒窗口下，输出时刻 `t` 选取约在 `t+0.5` 秒录到的消息。
位置也由同一窗口已除以 `1.27` 的 RSS 求解，因此位置与 RSS 都采用这个时间修正；位置数值沿用录包中的解，导出时不重新定位。

`--fft-window-duration` 默认 `1.0` 秒，与当前 `config/VLP_parameter.yaml` 一致；处理其他窗口长度的录包时须显式传入录制时的长度。
传 `--fft-window-duration 0` 可关闭时间修正。导出始终从原始 bag 读取，直接保留 RSS 数值。
RSS 消息没有采样时间戳，这个修正不能消除串口缓冲、FFT 处理及录包延迟；实时滑动窗口的时序也不同于 MATLAB 离线函数的首尾窗口处理。

## 实时轨迹窗口

保持串口采集/录制节点运行，另开桌面终端：

```bash
source install/setup.bash
ros2 launch vlp_serial vlp_trajectory.launch.py
```

窗口只订阅话题，不会打开串口或重复启动采集节点：左侧为最近 60 秒的 XY 轨迹、LED 标定位置和最新 XYZ 数值；右侧自上而下为最近一个窗口的完整 ADC 原始采样 `/vlp/raw`、FFT 频谱 `/vlp/spectrum`（绿色虚线标出 LED 频点，绘制时去掉最前/最后各 5 个频点以避开 DC 分量）、6 个 LED 的 RSS 曲线 `/vlp/rss`。右侧三个子图每秒刷新一次。按 C 清空轨迹与曲线，关闭窗口退出。超过 2 秒没有新位置时显示断流提示。历史窗口按本机接收时间截取，最多保留 10000 点；丢帧长间隔或时间戳回退后重新绘制轨迹，避免跨断流连线。

采集节点会发布 `/vlp/raw`（每个窗口 2000 个 ADC 采样点，约 10 Hz），该话题数据量大，默认不参与 `--record-bag` 录制。

```bash
ros2 launch vlp_serial vlp_trajectory.launch.py history_seconds:=120.0
# 也可直接运行脚本（先 source 环境）
python3 script/plot_vlp_trajectory.py
```

话题名可用 `topic:=`、`raw_topic:=`、`spectrum_topic:=`、`rss_topic:=` 覆盖，默认分别为 `/vlp/position`、`/vlp/raw`、`/vlp/spectrum`、`/vlp/rss`。

默认只接收 `frame_id=map` 的位置，LED 坐标必须在同一坐标系；不同坐标系通过 `frame_id:=...` 指定，不做 TF 转换。需要桌面图形环境，纯 SSH 无图形转发时无法弹窗。
