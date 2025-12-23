# Distance Sensor ROS Node

距离传感器ROS节点，通过串口 `/dev/ttyACM0` 读取距离测量数据并发布到ROS话题。

## 功能特性

- 通过串口读取13字节的测量数据包
- 自动识别以 `0xAA` 开头的数据包
- 解析BCD码格式的距离数据（字节6-9）
- 发布距离数据到ROS话题 `/distance_sensor/distance`
- 自动超时重发机制（5秒未收到数据自动重发命令）
- 数据包缓冲和重组，处理数据包被分割的情况

## 依赖

- ROS (tested with ROS Melodic/Noetic)
- Python 3
- pyserial: `pip3 install pyserial`

## 编译

```bash
cd ~/ros_ws
catkin_make
source devel/setup.bash
```

## 使用方法

### 1. 使用launch文件启动（推荐）

**单传感器（默认使用 /dev/ttyACM0）：**
```bash
roslaunch distance_sensor distance_sensor.launch
```

**双传感器（同时使用 /dev/ttyUSB0 和 /dev/ttyACM0）：**
```bash
roslaunch distance_sensor dual_distance_sensor.launch
```

### 2. 直接运行节点

```bash
rosrun distance_sensor distance_sensor_node.py
```

### 3. 查看发布的数据

```bash
# 查看话题
rostopic list

# 查看距离数据
rostopic echo /distance_sensor/distance

# 查看话题信息
rostopic info /distance_sensor/distance
```

## 参数配置

可以通过launch文件或命令行参数配置：

- `port`: 串口设备路径（默认: `/dev/ttyACM0`）
- `baudrate`: 波特率（默认: `9600`）
- `command`: 测量命令，十六进制字符串（默认: `AA 00 00 21 00 01 00 00 22`）
- `timeout`: 超时时间，秒（默认: `5.0`）
- `publish_rate`: 发布频率，Hz（默认: `10.0`）
- `distance_topic`: 发布话题名称（默认: `/distance_sensor/distance`）

### 示例：自定义参数

```bash
roslaunch distance_sensor distance_sensor.launch port:=/dev/ttyACM1 baudrate:=115200
```

### 双传感器配置

当使用 `dual_distance_sensor.launch` 时，会同时启动两个节点：

- **节点1**: `distance_sensor_usb0`
  - 串口: `/dev/ttyUSB0`
  - 话题: `/distance_sensor/usb0/distance`

- **节点2**: `distance_sensor_acm0`
  - 串口: `/dev/ttyACM0`
  - 话题: `/distance_sensor/acm0/distance`

查看两个传感器的数据：
```bash
# 查看USB0传感器的数据
rostopic echo /distance_sensor/usb0/distance

# 查看ACM0传感器的数据
rostopic echo /distance_sensor/acm0/distance

# 同时查看两个话题
rostopic echo /distance_sensor/usb0/distance /distance_sensor/acm0/distance
```

## 数据格式

### 输入数据包格式

- 数据包大小: 13字节
- 起始标志: `0xAA`（第1个字节）
- 距离数据: 字节6-9，BCD码格式
- BCD码解析: 每个字节的高4位和低4位分别是一个0-9的数字

### 输出话题

- 话题名称: `/distance_sensor/distance`
- 消息类型: `std_msgs/Float32`
- 单位: 米（m）
- 数据范围: 距离值（从毫米转换为米）

## 故障排除

### 权限问题

如果遇到权限错误，需要将用户添加到dialout组：

```bash
sudo usermod -a -G dialout $USER
# 然后重新登录或执行
newgrp dialout
```

### 串口被占用

检查串口是否被其他程序占用：

```bash
lsof | grep ttyACM0
```

### 查看节点日志

节点会输出详细的日志信息，包括：
- 串口连接状态
- 接收到的数据包
- 解析的距离值
- 错误和警告信息

## 许可证

TODO

