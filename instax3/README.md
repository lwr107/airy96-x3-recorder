# Insta360 X3 USB 采集驱动

C++17 用户态库，使用 Insta360 Desktop Camera SDK。默认采集 1920×960、30 fps 的双鱼眼预览编码流。支持按序列号选择相机，读包超时和队列溢出计数。可通过 CMake 的 `add_subdirectory` 引入并链接 `instax3::sdk`，公开接口为 `instax3/driver.hpp`。

## 在 Ubuntu 设备上构建

1. 用 `uname -m` 确认架构。输出 `aarch64` 选 Linux ARM64 包，输出 `x86_64` 选 Linux x86-64 包。从 [Insta360 官方申请入口](https://www.insta360.com/sdk/apply) 获取 Desktop Camera SDK，解压到一个包含 `include/`、`lib/` 的目录。
2. X3 开机后，进入「设置 → 通用」，将 USB 模式和 USB 驱动器模式设为 Android，再用 USB 数据线连接 Ubuntu 主机。用 `lsusb -d 2e1a:` 确认枚举。USB 设置和权限要求见 [官方 Camera SDK 文档](https://insta360develop.github.io/Insta360-Developer_Docs/en/x/desktop/camera/)。
3. 在本项目根目录执行以下命令。把 SDK 路径换成实际解压位置。

```bash
sudo apt install build-essential cmake usbutils libusb-1.0-0-dev libudev-dev
cmake -S instax3/sdk -B build/instax3 -DINSTA360_SDK_ROOT=/opt/insta360-camera-sdk
cmake --build build/instax3 -j
./build/instax3/instax3_sample x3_capture 10
```

如果能枚举但打不开相机，先排查 USB 设备权限。可按官方说明用 `sudo` 验证是否为权限问题。连接多台 X3 时，在命令末尾加相机序列号。采集路径必须尚未存在。

## 与 Airy96 一起启动

按 [Airy96 构建说明](../airy96/README.md) 构建 ROS 2 节点，并在当前终端加载 ROS 2 和 Airy96 的 `install/setup.bash`。从项目根目录运行以下命令，末尾可加相机序列号。

```bash
bash start_airy96_instax3.sh x3_capture 10
```

Airy96 按 `airy96/airy96_ros/config/airy96.yaml` 发布 ROS 2 话题，X3 将 10 秒的视频包和时间戳写入 `x3_capture`。相机采集结束时脚本停止雷达，按 Ctrl+C 可提前结束两路。需要保存雷达数据时，另开终端启动 ROS 2 录包。

## 采集数据

- `video.bin` 保存 SDK 回调的原始编码数据。控制台打印 SDK 编码 ID，对照所用 SDK 的头文件判断 H.264 或 H.265。
- `packets.csv` 每行记录一个 SDK 视频包，包括序号、相机原始时间戳、主机单调时间（纳秒）、流类型、流编号，以及包在二进制文件中的偏移和长度。
- `camera_timestamp` 原样保留，时间单位和起点按所用 SDK 核实。`host_monotonic_ns` 在视频回调入口采样，包含传输和调度延迟。与 Airy96 联合标定时需要建立两路时间基准的映射。当前交付覆盖 USB 采集和时间戳记录，解码、拼接、ROS 2 发布和点云上色留在上层。
- 队列溢出时丢弃最早的包，序号会有间隔，示例会报告丢包并返回失败。解码时可能需要等到下一组可独立解码的图像。
