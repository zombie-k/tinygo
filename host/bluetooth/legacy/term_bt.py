"""HC-05 AT 模式交互终端（USB-TTL）。

主线程读键盘并发送指令（自动追加 ``\\r\\n``），后台线程实时打印模块回复。
AT 模式默认波特率 38400，端口默认 /dev/ttyUSB0；输入 exit 或 Ctrl+C 退出。
"""

import serial
import threading
import sys

# 配置
SERIAL_PORT = '/dev/ttyUSB1'
SERIAL_PORT = '/dev/ttyUSB0'
BAUD_RATE = 38400 # AT模式默认38400

try:
    ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=0.1)
    print(f"已连接到 {SERIAL_PORT} ({BAUD_RATE})")
    print("提示: 直接输入指令并回车 (如 AT)，脚本会自动添加 \\r\\n")
    print("按 Ctrl+C 退出")
    print("-" * 40)
except Exception as e:
    print(f"串口打开失败: {e}")
    sys.exit(1)

# 接收线程：不断读取串口并打印
def read_from_port(ser):
    """后台循环：有数据就读空并解码打印，串口关闭（OSError）时退出。"""
    while True:
        try:
            if ser.in_waiting > 0:
                # 读取数据并解码
                data = ser.read(ser.in_waiting)
                try:
                    text = data.decode(errors='ignore')
                    print(text, end='', flush=True)
                except:
                    print(data)
        except OSError:
            break

# 启动接收线程
t = threading.Thread(target=read_from_port, args=(ser,), daemon=True)
t.start()

# 主线程：读取键盘输入并发送
try:
    while True:
        # 获取用户输入
        user_input = input()
        
        # 退出命令
        if user_input.lower() == 'exit':
            break
            
        # 自动添加回车换行符
        command = user_input + "\r\n"
        ser.write(command.encode())
        
except KeyboardInterrupt:
    print("\n退出...")
finally:
    ser.close()
