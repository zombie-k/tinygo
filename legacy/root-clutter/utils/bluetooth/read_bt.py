import serial
import time
import sys

# 配置
PORT = '/dev/rfcomm0'
BAUD = 115200

print(f"正在连接 {PORT} @ {BAUD}...")

try:
    # 打开串口
    ser = serial.Serial(PORT, BAUD, timeout=1)
    print("✅ 连接成功，正在接收数据...")
    
    while True:
        if ser.in_waiting > 0:
            # 读取所有可用数据
            data = ser.read(ser.in_waiting)
            # 打印十六进制
            print(f"收到: {data.hex(' ')}")
        else:
            time.sleep(0.01)

except KeyboardInterrupt:
    print("\n退出")
except Exception as e:
    print(f"\n❌ 错误: {e}")
    print("提示: 请检查是否已运行 'sudo rfcomm bind ...'")
finally:
    if 'ser' in locals() and ser.is_open:
        ser.close()
