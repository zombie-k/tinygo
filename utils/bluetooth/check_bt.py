import serial
import time
import sys

# 修改为你的 USB-TTL 端口
PORT = '/dev/ttyUSB1' 
PORT = '/dev/ttyUSB0' 

# 待测试的波特率列表
# 38400: HC-05 AT模式标准速率
# 9600:  默认通信速率
# 115200: 你可能修改过的速率
BAUD_RATES = [38400, 9600, 115200, 57600]

def test_baud(baud):
    print(f"--- 尝试波特率: {baud} ---")
    try:
        ser = serial.Serial(PORT, baud, timeout=1)
        # 清空缓冲区
        ser.reset_input_buffer()
        
        # 发送 AT 指令 (带回车换行)
        cmd = "AT\r\n"
        ser.write(cmd.encode())
        
        # 等待回复
        time.sleep(0.5)
        response = ser.read_all().decode(errors='ignore').strip()
        
        ser.close()
        
        if "OK" in response:
            return True, response
        else:
            return False, response
    except Exception as e:
        print(f"串口错误: {e}")
        return False, str(e)

print(f"开始诊断蓝牙模块 ({PORT})...")
print("请确保模块指示灯处于【慢闪】状态 (HC-05) 或 【未连接状态】 (HC-06)")
print("如果是 HC-05，进入 AT 模式必须按住按钮上电！\n")

found = False
for b in BAUD_RATES:
    success, resp = test_baud(b)
    if success:
        print(f"\n✅ 成功！检测到模块！")
        print(f"✅ 当前有效波特率: {b}")
        print(f"✅ 模块回复: {resp}")
        found = True
        break
    else:
        print(f"❌ 无响应 (收到: '{resp}')")

if not found:
    print("\n❌ 所有波特率均无响应。建议：")
    print("1. 交换 RX 和 TX 线再试一次。")
    print("2. 确认指示灯是否慢闪 (AT模式)。")
    print("3. 检查 VCC 是否供电不足 (尝试换 5V)。")
