"""HC-05 蓝牙模块 AT 模式暴力扫描工具。

依次尝试常见波特率（38400/9600/115200/...）与行结束符组合发送 ``AT``，
只要收到任何回显就报告，用于忘记模块当前 UART 配置时排障。需要通过
USB-TTL 直连模块（默认 /dev/ttyUSB0），模块须处于 AT 慢闪模式。
"""

import serial
import time
import sys

# 修改为你的 USB-TTL 端口
PORT = '/dev/ttyUSB0' 

# 暴力扫描列表
BAUD_RATES = [38400, 9600, 115200, 57600, 19200, 4800, 2400, 1200]
LINE_ENDINGS = [
    (b"\r\n", "\\r\\n (标准CRLF)"),
    (b"",     "无换行 (None)"),
    (b"\n",   "\\n (LF)"),
    (b"\r",   "\\r (CR)"),
]

def try_connect(baud, end_char, desc):
    """用给定波特率/结束符发一次 AT，返回 (是否有回显, 原始字节)。"""
    print(f"  ...尝试 {baud} 波特率 + {desc}", end="\r")
    try:
        # timeout 设置短一点，加快扫描速度
        ser = serial.Serial(PORT, baud, timeout=0.5)
        ser.reset_input_buffer()
        
        # 发送 AT 指令
        cmd = b"AT" + end_char
        ser.write(cmd)
        
        # 读取回复
        response = ser.read(100) # 最多读100字节
        ser.close()
        
        # 只要收到东西（哪怕是乱码），都说明有反应
        if len(response) > 0:
            return True, response
        return False, b""
        
    except Exception as e:
        return False, b""

print(f"=== 蓝牙暴力破解工具 ({PORT}) ===")
print("正在对模块进行全波特率、全格式扫描...\n")

found = False

for baud in BAUD_RATES:
    print(f"[*] 正在扫描波特率: {baud}")
    for end_char, desc in LINE_ENDINGS:
        success, resp = try_connect(baud, end_char, desc)
        
        if success:
            try:
                decoded = resp.decode(errors='ignore').strip()
            except:
                decoded = str(resp)

            # 过滤掉显然是噪声的空字节
            if not decoded and len(resp) < 2:
                continue

            print(f"\n✅ ！！！找到响应！！！")
            print(f"   ---------------------------")
            print(f"   波特率: {baud}")
            print(f"   结束符: {desc}")
            print(f"   原始回复 (Hex): {resp.hex()}")
            print(f"   文本回复: {decoded}")
            print(f"   ---------------------------")
            
            if "OK" in decoded or "ERROR" in decoded:
                print("   -> 这是一个有效的 AT 指令响应！")
                print(f"   -> 请使用波特率 {baud} 和结束符 {desc} 进行配置。")
                found = True
                # 找到一个最匹配的就退出，或者你可以注释掉 break 让它扫完
                break 
    if found:
        break

if not found:
    print("\n❌ 扫描结束，模块没有任何反应。")
    print("可能原因：")
    print("1. 模块已损坏（TX/RX 烧了）。")
    print("2. 它是 HC-05 但你没按住按钮进慢闪模式。")
    print("3. 接线依然是反的（现在的 TX 没接到模块的 RX）。")
    print("4. 供电不足（换个 USB 口试试）。")
else:
    print("\n测试结束。")
