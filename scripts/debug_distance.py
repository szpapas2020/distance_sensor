#!/usr/bin/env python3
"""
调试距离传感器数据包格式
"""

import serial
import time

def hex_string_to_bytes(hex_str):
    """将十六进制字符串转换为字节"""
    hex_bytes = hex_str.replace(' ', '').replace('\n', '').replace('\t', '')
    if len(hex_bytes) % 2 != 0:
        raise ValueError("十六进制字符串长度必须是偶数")
    return bytes.fromhex(hex_bytes)

def bcd_to_decimal(bcd_bytes):
    """将BCD码字节转换为十进制数"""
    result = 0
    for byte in bcd_bytes:
        high_nibble = (byte >> 4) & 0x0F
        low_nibble = byte & 0x0F
        if high_nibble > 9 or low_nibble > 9:
            return None
        result = result * 100 + high_nibble * 10 + low_nibble
    return result

def analyze_packet(packet):
    """分析数据包"""
    print(f"\n完整数据包 ({len(packet)} 字节):")
    print(f"  十六进制: {packet.hex(' ').upper()}")
    print(f"  字节数组: {list(packet)}")
    
    if len(packet) >= 13:
        print(f"\n字节分析:")
        print(f"  字节0 (起始): 0x{packet[0]:02X} ({'✓' if packet[0] == 0xAA else '✗'})")
        print(f"  字节1-5: {packet[1:6].hex(' ').upper()}")
        print(f"  字节6-9 (距离数据): {packet[6:10].hex(' ').upper()}")
        print(f"  字节10-12: {packet[10:13].hex(' ').upper()}")
        
        # 提取字节6-9
        bcd_bytes = packet[6:10]
        
        print(f"\n距离数据解析:")
        print(f"  字节6-9: {bcd_bytes.hex(' ').upper()}")
        print(f"  字节数组: {list(bcd_bytes)}")
        
        # BCD码解析
        bcd_value = bcd_to_decimal(bcd_bytes)
        if bcd_value is not None:
            print(f"  BCD码解析: {bcd_value} mm ({bcd_value/1000.0:.3f} m)")
        else:
            print(f"  BCD码解析: 失败（包含无效值）")
        
        # 大端字节序
        value_big = int.from_bytes(bcd_bytes, byteorder='big')
        print(f"  大端字节序: {value_big} mm ({value_big/1000.0:.3f} m)")
        
        # 小端字节序
        value_little = int.from_bytes(bcd_bytes, byteorder='little')
        print(f"  小端字节序: {value_little} mm ({value_little/1000.0:.3f} m)")
        
        # 尝试不同的字节组合
        print(f"\n其他可能的解析方式:")
        # 只使用字节6-7
        if len(bcd_bytes) >= 2:
            value_2bytes_big = int.from_bytes(bcd_bytes[0:2], byteorder='big')
            value_2bytes_little = int.from_bytes(bcd_bytes[0:2], byteorder='little')
            print(f"  字节6-7 (大端): {value_2bytes_big} mm ({value_2bytes_big/1000.0:.3f} m)")
            print(f"  字节6-7 (小端): {value_2bytes_little} mm ({value_2bytes_little/1000.0:.3f} m)")
        
        # 只使用字节8-9
        if len(bcd_bytes) >= 4:
            value_2bytes_big = int.from_bytes(bcd_bytes[2:4], byteorder='big')
            value_2bytes_little = int.from_bytes(bcd_bytes[2:4], byteorder='little')
            print(f"  字节8-9 (大端): {value_2bytes_big} mm ({value_2bytes_big/1000.0:.3f} m)")
            print(f"  字节8-9 (小端): {value_2bytes_little} mm ({value_2bytes_little/1000.0:.3f} m)")

def main():
    import sys
    
    port = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyACM0"
    baudrate = int(sys.argv[2]) if len(sys.argv) > 2 else 9600
    command = sys.argv[3] if len(sys.argv) > 3 else "AA 00 00 21 00 01 00 00 22"
    
    print("=" * 70)
    print("距离传感器数据包调试工具")
    print("=" * 70)
    print(f"串口: {port}")
    print(f"波特率: {baudrate}")
    print(f"命令: {command}")
    print("=" * 70)
    
    try:
        ser = serial.Serial(port, baudrate, timeout=2.0)
        cmd_bytes = hex_string_to_bytes(command)
        
        print(f"\n发送命令: {cmd_bytes.hex(' ').upper()}")
        ser.write(cmd_bytes)
        ser.flush()
        
        # 等待并接收数据包
        receive_buffer = bytearray()
        PACKET_SIZE = 13
        PACKET_START = 0xAA
        
        print("\n等待数据包...")
        start_time = time.time()
        
        while time.time() - start_time < 10.0:
            if ser.in_waiting > 0:
                chunk = ser.read(ser.in_waiting)
                receive_buffer.extend(chunk)
            
            # 查找完整的数据包
            if len(receive_buffer) >= PACKET_SIZE:
                start_idx = -1
                for i in range(len(receive_buffer) - PACKET_SIZE + 1):
                    if receive_buffer[i] == PACKET_START:
                        start_idx = i
                        break
                
                if start_idx >= 0 and start_idx + PACKET_SIZE <= len(receive_buffer):
                    packet = bytes(receive_buffer[start_idx:start_idx + PACKET_SIZE])
                    analyze_packet(packet)
                    receive_buffer = receive_buffer[start_idx + PACKET_SIZE:]
                    break
            
            time.sleep(0.1)
        
        ser.close()
        
    except Exception as e:
        print(f"错误: {e}")
        import traceback
        traceback.print_exc()

if __name__ == '__main__':
    main()

