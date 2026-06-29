# taobotics_imu

`taobotics_imu` 是一个 ROS 2 C++ IMU 驱动包，用于通过串口读取 TAOBOTICS / HandsFree IMU 数据，并发布标准 ROS 2 传感器消息。

当前包提供两个组件节点：

- `hfi_a9_node`：适配 HFI-A9 协议。
- `hfi_b9_node`：适配 HFI-B9 协议。

两个节点都会启动名为 `imu_node` 的 ROS 2 节点，读取串口数据并发布 IMU 与磁力计话题。

## 功能

- 通过 `serial_driver` 异步读取串口数据。
- 发布 `sensor_msgs/msg/Imu` 到 `imu`。
- 发布 `sensor_msgs/msg/MagneticField` 到 `mag`。
- 支持配置串口设备、波特率、坐标系 `frame_id`。
- 提供 A9/B9 两套 launch 文件。

## 目录结构

```text
taobotics_imu-master/
├── CMakeLists.txt
├── package.xml
├── include/taobotics_imu/
│   ├── hfi_a9.hpp
│   └── hfi_b9.hpp
├── src/
│   ├── hfi_a9.cpp
│   └── hfi_b9.cpp
├── launch/
│   ├── hfi_a9.launch.py
│   └── hfi_b9.launch.py
└── scripts/
    ├── set_usb_rules.sh
    └── usb_rules/serial.rules
```

## 依赖

需要先安装 ROS 2 及以下依赖包：

- `rclcpp`
- `rclcpp_components`
- `serial_driver`
- `asio_cmake_module`
- `sensor_msgs`
- `geometry_msgs`
- `ament_cmake`

如果使用 Ubuntu + ROS 2，可以先加载 ROS 2 环境：

```bash
source /opt/ros/$ROS_DISTRO/setup.bash
```

## 编译

在 ROS 2 工作区根目录执行：

```bash
cd ~/ros2_ws
colcon build --packages-select taobotics_imu
source install/setup.bash
```

## 串口权限

如果打开 `/dev/ttyUSB0` 失败，先确认当前用户有串口访问权限：

```bash
sudo usermod -a -G dialout $USER
```

执行后需要注销并重新登录。

项目也提供了 udev 规则脚本。建议从 `scripts` 目录执行，避免相对路径找不到 `usb_rules/serial.rules`：

```bash
cd ~/ros2_ws/src/taobotics_imu-master/scripts
bash set_usb_rules.sh
```

常见串口检查命令：

```bash
ls -l /dev/ttyUSB*
dmesg | grep tty
```

## 运行

### HFI-A9

```bash
ros2 launch taobotics_imu hfi_a9.launch.py
```

或直接运行节点：

```bash
ros2 run taobotics_imu hfi_a9_node
```

### HFI-B9

```bash
ros2 launch taobotics_imu hfi_b9.launch.py
```

或直接运行节点：

```bash
ros2 run taobotics_imu hfi_b9_node
```

## 参数

| 参数名 | 类型 | 默认值 | 说明 |
| --- | --- | --- | --- |
| `port` | `string` | `/dev/ttyUSB0` | IMU 串口设备路径 |
| `baudrate` | `int` | `921600` | 串口波特率 |
| `frame_id` | `string` | `imu` | 发布消息的坐标系名称 |
| `gra_normalization` | `bool` | `true` | A9 中用于加速度重力归一化；B9 当前声明并读取该参数，但发布逻辑未使用 |

运行时覆盖参数示例：

```bash
ros2 run taobotics_imu hfi_b9_node --ros-args \
  -p port:=/dev/ttyUSB1 \
  -p baudrate:=921600 \
  -p frame_id:=imu_link
```

launch 文件内也可以直接修改默认参数：

- `launch/hfi_a9.launch.py`
- `launch/hfi_b9.launch.py`

## 话题

| 话题 | 消息类型 | 说明 |
| --- | --- | --- |
| `imu` | `sensor_msgs/msg/Imu` | 姿态四元数、角速度、线加速度 |
| `mag` | `sensor_msgs/msg/MagneticField` | 三轴磁力计数据 |

查看话题：

```bash
ros2 topic list
ros2 topic echo /imu
ros2 topic echo /mag
```

## 协议解析说明

### HFI-A9

`hfi_a9_node` 查找 `0xAA 0x55` 帧头，并根据 payload 长度解析数据：

- `0x2c`：解析角速度、加速度、磁力计。
- `0x14`：解析欧拉角。

A9 发布姿态时会把欧拉角转换为四元数，当前代码中 pitch 和 yaw 取反后参与转换。

### HFI-B9

`hfi_b9_node` 解析 11 字节 `0x55` 帧：

- `0x51`：加速度。
- `0x52`：角速度。
- `0x53`：欧拉角。
- `0x54`：磁力计。

B9 在收到加速度、角速度和欧拉角后发布一次 `imu` 和 `mag`。

## 常见问题

### 打不开串口

检查设备是否存在：

```bash
ls -l /dev/ttyUSB0
```

检查权限：

```bash
groups
```

如果当前用户不在 `dialout` 组，按上面的串口权限步骤处理。

### 没有 IMU 数据

确认设备型号和启动节点匹配：

- HFI-A9 使用 `hfi_a9_node` 或 `hfi_a9.launch.py`。
- HFI-B9 使用 `hfi_b9_node` 或 `hfi_b9.launch.py`。

再确认波特率、串口号和设备输出协议：

```bash
ros2 param get /imu_node port
ros2 param get /imu_node baudrate
```

### 校验失败

如果日志中持续出现 `Checksum failed` 或 `B9 checksum failed`，通常需要检查：

- 是否选错 A9/B9 节点。
- IMU 输出协议是否与当前代码匹配。
- 波特率是否正确。
- 串口数据是否被其他程序占用或打断。
