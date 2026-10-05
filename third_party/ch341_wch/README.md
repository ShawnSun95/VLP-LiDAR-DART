# WCH CH340/CH341 对比测试驱动

本目录为 [VLP-LiDAR-DART](../../README.md) 的可选 VLP 串口驱动，数据采集说明见 [VLP 文档](../../README_VLP.md)。

以下命令均从仓库根目录执行。

源码来自 https://github.com/WCHSoftGroup/ch341ser_linux 的 main 分支，下载于 2026-09-18。
本次源码报告版本 `V1.9 On 2025.12`，已用本机 headers 编译，vermagic 为
`5.15.148-tegra SMP preempt mod_unload modversions aarch64`。已临时加载并验证真实数据接收及 ROS 话题发布。

源码 SHA256：

```
c42cba1341886de8717bf39a535e2fe97cddfee91698a4b558b938c510fa68da  ch341.c
53c48e29f4628b10c785aa01e3ad53c5768147b71fb231256a914f121991b78c  ch341.h
```

先停止占用 CH340 的 ROS 节点和串口工具。临时加载，不覆盖系统模块：

```bash
sudo modprobe -r ch341 && sudo insmod third_party/ch341_wch/ch341.ko
ls -l /dev/ttyCH341USB*
python3 script/check_vlp_serial.py --port /dev/ttyCH341USB0
```

厂商驱动端口名称为 `/dev/ttyCH341USB0`（以实际枚举为准），ROS 节点已支持该端口自动发现，也可显式传 `port:=/dev/ttyCH341USB0`。默认 DTR 开、RTS 关与成功的串口测试一致。

恢复原驱动（先关闭测试串口）：

```bash
sudo modprobe -r ch341 && sudo modprobe ch341
```

恢复后端口重新变为 `/dev/ttyUSB*`。由于未改系统文件，重启也会加载原来的驱动。
