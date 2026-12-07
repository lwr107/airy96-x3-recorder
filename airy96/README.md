# Airy96 SDK 与 ROS 2 驱动

适用于 RoboSense Airy 96 线雷达（`RSAIRY`），面向 Airy96 + D455 + 双热像仪采集。目标环境为 Ubuntu 22.04 / ROS 2 Humble 或 Ubuntu 24.04 / ROS 2 Jazzy。C++ SDK 可在没有 ROS 的 Linux 环境中单独构建。

## 数据流与接口

| 层 | 职责 |
| --- | --- |
| RoboSense `rs_driver` v1.5.20 | UDP/PCAP 输入，MSOP/DIFOP/IMU 解码，角度校正、逐点发射时间、分帧 |
| `airy96::Driver` | 配置输入和时钟，提供点云、IMU 和错误回调，将上游类型封装在实现内部 |
| `airy96_node` | 将 SDK 数据发布为标准 ROS 2 消息，使用 SensorDataQoS（best effort） |

- `points` 使用 `sensor_msgs/msg/PointCloud2`，默认坐标系 `airy96_link`。输出为非组织点云，只发布有效点。字段为 `x/y/z`（米）、`intensity`（原始反射强度）、`ring`（上游零基线号）和 `timestamp`（FLOAT64，所选时钟下的绝对秒）。消息头采用上游首点帧时间，可能早于过滤后保留的第一个点。可用逐点时间与帧时间之差实施去畸变。
- `imu` 使用 `sensor_msgs/msg/Imu`，默认坐标系 `airy96_imu_link`，包含角速度（rad/s）和线加速度（m/s²）。姿态标记为不可用。将 `imu_port` 设为 0 可关闭 IMU 流。
- 原始 LiDAR 和 IMU 坐标分别沿用厂商定义，由系统通过经过标定的 TF 连接至机体、D455 和热像仪。节点不发布外参。
- 默认 `clock: sensor` 保留设备绝对时间。PTP/GPS 同步需在采集系统上配置，跨传感器关联前应验证时钟纪元、锁定状态和偏移。 `clock: host` 使用上游基于接收时刻估算的时间，适合网络调试。PCAP 回放用于对齐原采集时间时选 `sensor`，循环回放会使时间戳回跳。

协议和默认端口参见 [Airy 官方手册](https://robosense-robotics.github.io/product-manual/en/Airy/) 与 [上游驱动](https://github.com/RoboSense-LiDAR/rs_driver/tree/v1.5.20)。

## 构建与使用 SDK

在本目录运行。首次配置需要 GitHub 网络访问，可用 `-DFETCHCONTENT_SOURCE_DIR_RS_DRIVER=/path/to/rs_driver` 提供同一版本的离线源码。构建需要 CMake 3.22+、C++17 编译器和 libpcap。

```bash
sudo apt install build-essential cmake git libpcap-dev
cmake -S sdk -B build-sdk -DCMAKE_BUILD_TYPE=Release -DAIRY96_BUILD_EXAMPLES=ON
cmake --build build-sdk --parallel
./build-sdk/airy96_sample                      # UDP，使用默认端口
./build-sdk/airy96_sample /path/to/airy.pcap   # PCAP，Ctrl+C 退出
cmake --install build-sdk --prefix "$PWD/install-sdk"
```

下游 CMake 项目将安装前缀加到 `CMAKE_PREFIX_PATH`，然后使用 `find_package(airy96_sdk CONFIG REQUIRED)` 并链接 `airy96::sdk`。参考 `sdk/examples/sample.cpp`。应用在控制线程调用 `start()` 和 `stop()`。回调持有驱动借出的引用，异步使用前需复制。长时处理放到应用自己的有界工作队列中。

## 构建与使用 ROS 2 节点

在目标电脑解压整个迁移包，进入解压后的 `airy96` 目录。保留 `sdk` 和 `airy96_ros` 的同级目录结构。安装目标版本的 ROS 2 后运行以下命令。若只使用 ROS 2，`colcon` 会一起编译 SDK。

```bash
sudo apt update
sudo apt install build-essential cmake git libpcap-dev python3-colcon-common-extensions
source /opt/ros/humble/setup.bash
colcon build --base-paths airy96_ros --packages-select airy96_ros --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ros2 run airy96_ros airy96_node --ros-args --params-file "$PWD/airy96_ros/config/airy96.yaml"
```

Ubuntu 24.04 / Jazzy 环境将上面的 `humble` 换成 `jazzy`。若已将固定版本的 `rs_driver` 源码复制到目标电脑，在构建命令的 `--cmake-args` 后追加 `-DFETCHCONTENT_SOURCE_DIR_RS_DRIVER=/绝对路径/rs_driver`。

配置雷达将 UDP 发往采集主机，按设备实际配置设置 MSOP/DIFOP/IMU 端口。 `host_address` 是采集主机本地网卡地址，默认监听所有接口。默认等待 DIFOP，采集文件应包含 DIFOP 和目标数据流。 `pcap_vlan` 用于带 VLAN 标签且标签保留在文件内的抓包。

有 Airy96 抓包时，可先用 PCAP 验证解码与话题发布，再测试真机 UDP。回放前在另一终端加载 ROS 2 和 `install/setup.bash` 并准备订阅，避免短抓包播完后才开始观察。仅调试话题时可加 `-p pcap_repeat:=true`，正式同步验证或录包应使用单次回放。

```bash
ros2 run airy96_ros airy96_node --ros-args -p input:=pcap -p pcap_path:=/path/to/airy.pcap
ros2 topic info /points --verbose
ros2 topic hz /points
ros2 topic hz /imu
ros2 bag record --qos-profile-overrides-path "$PWD/airy96_ros/config/record_qos.yaml" /points /imu
```

时空标定采集验收应检查点云帧率、有效线号范围、逐点时间跨度、IMU 静止加速度量级以及点云/IMU/相机时间差。10 Hz 模式的点云帧率应接近 10 Hz。将相机话题一并放入录包命令，并按相机实际 QoS 配置录包。

