# Xsens MT USB 串口驱动

本目录为 [VLP-LiDAR-DART](../../README.md) 的 Xsens USB 串口依赖，ROS 数据采集说明见 [Xsens 文档](../../README_XSENS.md)。

以下命令从仓库根目录执行，需要进入子目录的步骤单独标出。

源码来自 Linux v5.15（文件中保留 GPL-2.0 许可和 Xsens 版权声明）：
https://raw.githubusercontent.com/torvalds/linux/v5.15/drivers/usb/serial/xsens_mt.c

包含当前设备 USB ID `2639:0017`，绑定设备接口 1。
本目录模块已针对 Jetson 当前内核 `5.15.148-tegra` 编译。

安装并加载（需要本机 sudo 密码）：

```bash
sudo bash third_party/xsens_mt/install.sh
```

脚本安装模块、更新模块依赖及设备匹配索引，然后加载驱动并显示串口。
当前用户 nvidia 已属于 dialout 组，无需额外修改串口权限。
安装后尚需确认串口出现；生成串口不等同于验证 IMU 数据读取。

如果内核升级，安装新内核对应的头文件后重新编译并安装：

```bash
cd third_party/xsens_mt
make -C /lib/modules/$(uname -r)/build M="$PWD" clean
make -C /lib/modules/$(uname -r)/build M="$PWD" modules
sudo bash ./install.sh
```
