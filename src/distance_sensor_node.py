#!/usr/bin/env python3
"""
距离传感器ROS节点
基于 send_hex_command.py 的实现，通过串口读取距离测量数据并发布到ROS话题
"""

import rospy
import serial
import time
from std_msgs.msg import Float32

class DistanceSensorNode:
    def __init__(self):
        """初始化距离传感器节点"""
        # ROS参数
        self.port = rospy.get_param('~port', '/dev/ttyACM0')
        self.baudrate = rospy.get_param('~baudrate', 9600)
        self.command = rospy.get_param('~command', 'aa 00 00 21 00 01 00 00 22')
        self.timeout_seconds = rospy.get_param('~timeout', 5.0)
        self.publish_rate = rospy.get_param('~publish_rate', 10.0)  # Hz
        
        # 话题名称
        self.distance_topic = rospy.get_param('~distance_topic', '/distance_sensor/distance')
        
        # 创建发布者
        self.distance_pub = rospy.Publisher(self.distance_topic, Float32, queue_size=10)
        
        # 数据包参数（与 send_hex_command.py 保持一致）
        self.PACKET_SIZE = 13  # 数据包大小
        self.PACKET_START = 0xAA  # 数据包起始标志
        self.MAX_BUFFER_SIZE = 256  # 最大缓冲区大小（防止无限增长）
        
        # 初始化串口
        self.ser = None
        self.cmd_bytes = None
        self.receive_buffer = bytearray()  # 接收缓冲区
        self.last_packet_time = None
        
        rospy.loginfo("=" * 60)
        rospy.loginfo("距离传感器节点启动")
        rospy.loginfo(f"串口设备: {self.port}")
        rospy.loginfo(f"波特率: {self.baudrate}")
        rospy.loginfo(f"发布话题: {self.distance_topic}")
        rospy.loginfo(f"超时时间: {self.timeout_seconds} 秒")
        rospy.loginfo(f"发布频率: {self.publish_rate} Hz")
        rospy.loginfo("=" * 60)
        
    def hex_string_to_bytes(self, hex_str):
        """
        将十六进制字符串转换为字节
        例如: "aa 00 01" -> b'\xaa\x00\x01'
        """
        # 移除空格并分割
        hex_bytes = hex_str.replace(' ', '').replace('\n', '').replace('\t', '')
        
        # 确保是偶数长度
        if len(hex_bytes) % 2 != 0:
            raise ValueError("十六进制字符串长度必须是偶数")
        
        # 每两个字符转换为一个字节
        return bytes.fromhex(hex_bytes)
    
    def bcd_to_decimal(self, bcd_bytes):
        """
        将BCD码字节转换为十进制数
        例如: b'\x12\x34\x56\x78' -> 12345678
        每个字节的高4位和低4位分别是一个BCD数字（0-9）
        """
        result = 0
        for byte in bcd_bytes:
            high_nibble = (byte >> 4) & 0x0F
            low_nibble = byte & 0x0F
            # 检查是否为有效的BCD码（每个半字节应该在0-9之间）
            if high_nibble > 9 or low_nibble > 9:
                return None  # 无效的BCD码
            result = result * 100 + high_nibble * 10 + low_nibble
        return result
    
    def parse_measurement_data(self, data):
        """
        解析测量数据
        如果数据是13字节且以0xAA开头，提取字节6-9并解析为BCD码
        返回: (是否匹配, BCD值, 格式化字符串)
        """
        if len(data) == 13 and data[0] == 0xAA:
            # 提取字节6-9（索引6,7,8,9）
            bcd_bytes = data[6:10]
            # 格式化为0xAABBCCDD的形式（每个字节用两个十六进制字符表示）
            # 例如: [0x12, 0x34, 0x56, 0x78] -> 0x12345678
            formatted_hex = f"0x{bcd_bytes[0]:02X}{bcd_bytes[1]:02X}{bcd_bytes[2]:02X}{bcd_bytes[3]:02X}"
            
            # 解析BCD码
            decimal_value = self.bcd_to_decimal(bcd_bytes)
            if decimal_value is not None:
                return (True, decimal_value, formatted_hex)
            else:
                return (True, None, formatted_hex)
        return (False, None, None)
    
    def open_serial(self):
        """打开串口"""
        try:
            # 如果串口已经打开，先关闭它
            if self.ser is not None and self.ser.is_open:
                rospy.logwarn(f"串口 {self.port} 已经打开，先关闭...")
                try:
                    self.ser.close()
                    time.sleep(0.1)  # 等待串口完全关闭
                except Exception as e:
                    rospy.logwarn(f"关闭串口时出现警告: {e}")
            
            # 将十六进制字符串转换为字节
            self.cmd_bytes = self.hex_string_to_bytes(self.command)
            
            rospy.loginfo(f"十六进制命令: {self.command}")
            rospy.loginfo(f"字节数据: {self.cmd_bytes.hex(' ').upper()}")
            rospy.loginfo(f"字节长度: {len(self.cmd_bytes)} 字节")
            
            # 打开串口
            self.ser = serial.Serial(
                port=self.port,
                baudrate=self.baudrate,
                bytesize=serial.EIGHTBITS,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                timeout=1.0,
                write_timeout=1.0
            )
            
            rospy.loginfo(f"✓ 成功打开串口 {self.port}")
            rospy.loginfo(f"  串口配置: {self.baudrate} 8N1 (8数据位, 无校验, 1停止位)")
            rospy.loginfo(f"  超时设置: 读取 {self.ser.timeout}秒, 写入 {self.ser.write_timeout}秒")
            
            # 清空缓冲区
            self.ser.reset_input_buffer()
            self.ser.reset_output_buffer()
            time.sleep(0.1)
            rospy.loginfo(f"  缓冲区已清空")
            
            # 发送初始命令
            bytes_written = self.ser.write(self.cmd_bytes)
            self.ser.flush()  # 确保数据发送完成
            
            rospy.loginfo(f"✓ 成功发送 {bytes_written} 字节")
            rospy.loginfo(f"✓ 发送的数据: {self.cmd_bytes.hex(' ').upper()}")
            
            self.last_packet_time = time.time()
            return True
            
        except serial.SerialException as e:
            error_str = str(e)
            
            # 设备被占用的情况
            if "Device or resource busy" in error_str or "[Errno 16]" in error_str:
                rospy.logerr(f"✗ 错误: 串口 {self.port} 被占用")
                rospy.logerr(f"  可能原因: 串口被其他进程占用或之前的实例未正确关闭")
                rospy.logerr(f"  建议: 检查占用进程: lsof {self.port} 或 fuser {self.port}")
                rospy.logerr(f"  或尝试重新插拔USB设备")
                return False
            
            # 权限错误
            if "Permission denied" in error_str or "[Errno 13]" in error_str:
                rospy.logerr(f"✗ 错误: 无法打开串口 {self.port} - 权限不足")
                rospy.logerr(f"  解决方案:")
                rospy.logerr(f"  1. 将用户添加到 dialout 组: sudo usermod -a -G dialout $USER")
                rospy.logerr(f"  2. 重新登录或重启系统使组权限生效")
                return False
            
            # I/O 错误（硬件或驱动问题）
            if "[Errno 5]" in error_str or "Input/output error" in error_str:
                rospy.logerr(f"✗ 错误: 无法打开串口 {self.port} - I/O 错误")
                rospy.logerr(f"  可能原因:")
                rospy.logerr(f"  1. 设备硬件故障或未正确连接")
                rospy.logerr(f"  2. 驱动问题，尝试重新插拔设备")
                rospy.logerr(f"  3. 设备配置错误")
                return False
            
            # 其他串口错误
            if "could not open port" in error_str.lower():
                rospy.logerr(f"✗ 错误: 无法打开串口 {self.port}")
                rospy.logerr(f"  详情: {error_str}")
                rospy.logerr(f"  可能原因: 设备不存在、被占用或权限不足")
                return False
            
            # 其他未知错误
            rospy.logerr(f"✗ 串口错误: {e}")
            return False
        except ValueError as e:
            rospy.logerr(f"✗ 错误: 无效的十六进制字符串")
            rospy.logerr(f"  详情: {e}")
            return False
        except Exception as e:
            rospy.logerr(f"✗ 错误: {e}")
            return False
    
    def process_packet(self, packet):
        """
        处理数据包并发布距离数据
        参考 send_hex_command.py 的处理方式
        """
        packet_count = getattr(self, '_packet_count', 0) + 1
        self._packet_count = packet_count
        
        rospy.logdebug(f"数据包 #{packet_count} ({len(packet)} 字节):")
        rospy.logdebug(f"  十六进制: {packet.hex(' ').upper()}")
        rospy.logdebug(f"  字节数组: {list(packet)}")
        
        # 检查是否是13字节且以AA开头的数据包
        is_measurement, bcd_value, formatted_hex = self.parse_measurement_data(packet)
        if is_measurement:
            rospy.logdebug(f"  → 检测到测量数据包")
            rospy.logdebug(f"  字节6-9 (BCD码): {packet[6:10].hex(' ').upper()}")
            rospy.logdebug(f"  格式化: {formatted_hex}")
            
            if bcd_value is not None:
                # 转换为米
                distance_m = bcd_value / 1000.0
                
                # 发布距离数据
                msg = Float32()
                msg.data = distance_m
                self.distance_pub.publish(msg)
                
                rospy.loginfo(f"距离: {bcd_value} mm ({distance_m:.3f} m) | BCD数据: {formatted_hex}")
                return True
            else:
                rospy.logwarn(f"  警告: BCD码解析失败（可能包含无效值）")
                return False
        
        return False
    
    def run(self):
        """主循环（持续监听模式，参考 send_hex_command.py）"""
        if not self.open_serial():
            rospy.logerr("串口初始化失败，节点退出")
            return
        
        self._packet_count = 0
        rate = rospy.Rate(self.publish_rate)
        
        rospy.loginfo("开始接收数据...")
        rospy.loginfo("=" * 60)
        
        try:
            while not rospy.is_shutdown():
                # 检查超时，如果超过指定时间没有收到数据包，重新发送命令
                current_time = time.time()
                if self.last_packet_time and (current_time - self.last_packet_time) > self.timeout_seconds:
                    timestamp = time.strftime("%H:%M:%S", time.localtime())
                    rospy.logwarn(f"[{timestamp}] ⚠ 超过 {self.timeout_seconds} 秒未收到数据包，重新发送命令...")
                    try:
                        self.ser.write(self.cmd_bytes)
                        self.ser.flush()
                        self.last_packet_time = current_time  # 重置计时器
                        rospy.loginfo(f"  ✓ 已重新发送命令: {self.cmd_bytes.hex(' ').upper()}")
                    except Exception as e:
                        rospy.logerr(f"重新发送命令失败: {e}")
                
                # 读取串口数据（非阻塞）
                if self.ser.in_waiting > 0:
                    # 读取可用数据并添加到缓冲区
                    chunk = self.ser.read(self.ser.in_waiting)
                    self.receive_buffer.extend(chunk)
                    # 收到任何数据都更新计时器（说明设备还在响应）
                    self.last_packet_time = time.time()
                    
                    # 防止缓冲区无限增长
                    if len(self.receive_buffer) > self.MAX_BUFFER_SIZE:
                        # 如果缓冲区太大，尝试查找最近的0xAA
                        last_aa = -1
                        for i in range(len(self.receive_buffer) - 1, 
                                     max(0, len(self.receive_buffer) - self.MAX_BUFFER_SIZE // 2), -1):
                            if self.receive_buffer[i] == self.PACKET_START:
                                last_aa = i
                                break
                        
                        if last_aa > 0:
                            self.receive_buffer = self.receive_buffer[last_aa:]
                        else:
                            # 没找到0xAA，清空缓冲区（保留最后一部分）
                            self.receive_buffer = self.receive_buffer[-(self.PACKET_SIZE-1):]
                
                # 处理缓冲区中的数据包（每次循环最多处理一个数据包，避免阻塞）
                if len(self.receive_buffer) >= self.PACKET_SIZE:
                    # 查找起始标志0xAA
                    start_idx = -1
                    for i in range(len(self.receive_buffer) - self.PACKET_SIZE + 1):
                        if self.receive_buffer[i] == self.PACKET_START:
                            start_idx = i
                            break
                    
                    if start_idx == -1:
                        # 没有找到起始标志，移除前面的数据（保留最后PACKET_SIZE-1字节，以防起始标志被分割）
                        if len(self.receive_buffer) > self.PACKET_SIZE:
                            self.receive_buffer = self.receive_buffer[-(self.PACKET_SIZE-1):]
                    elif start_idx + self.PACKET_SIZE <= len(self.receive_buffer):
                        # 找到完整的数据包，提取并处理
                        packet = bytes(self.receive_buffer[start_idx:start_idx + self.PACKET_SIZE])
                        
                        # 移除已处理的数据（包括起始标志之前的数据）
                        self.receive_buffer = self.receive_buffer[start_idx + self.PACKET_SIZE:]
                        
                        # 处理数据包
                        self.last_packet_time = time.time()  # 更新最后收到数据包的时间
                        self.process_packet(packet)
                
                # 始终按照设定的频率休眠，确保循环频率稳定
                rate.sleep()
                    
        except rospy.ROSInterruptException:
            rospy.loginfo("节点被中断")
        except Exception as e:
            rospy.logerr(f"运行时错误: {e}")
        finally:
            if self.ser and self.ser.is_open:
                self.ser.close()
                rospy.loginfo("=" * 60)
                rospy.loginfo("串口已关闭")
                rospy.loginfo("=" * 60)

def main():
    """主函数"""
    rospy.init_node('distance_sensor_node', anonymous=True)
    
    try:
        node = DistanceSensorNode()
        node.run()
    except rospy.ROSInterruptException:
        pass

if __name__ == '__main__':
    main()
