"""HC-05 蓝牙模块配置工具（AT 指令）。

通过 USB-TTL 在 AT 模式（固定 38400）写入角色、UART 波特率、名称和配对
密码，然后逐项回读验证。改完需断电松开 KEY/按钮再上电，模块才会以新的
115200 波特率进入正常通信（快闪）模式。

注意：确认处于 AT 慢闪模式再运行，配置会持久化到模块。
"""

import serial
import time
import sys

# ================= 配置区域 =================
# 目标配置 (配置完成后，模块将变成这个状态)
TARGET_BAUD = 115200       # STM32 通信波特率
TARGET_NAME = "MySmartCar" # 蓝牙名称
TARGET_PIN  = "1234"       # 配对密码
TARGET_ROLE = 0            # 0=从机(Slave), 1=主机(Master)

# 调试工具配置
# Linux 下通常是 /dev/ttyUSB0
# HC-05 进入 AT 模式后，波特率固定为 38400
PORT = '/dev/ttyUSB0'
AT_BAUD = 38400
# ===========================================

def send_at(ser, command, delay=0.5):
    """发送一条 AT 指令（自动补 \\r\\n），等待并返回模块回复文本。

    查询指令（带 ``?``）没有 OK 也属正常，会额外打印查询结果。
    """
    print(f"[发送] {command}")

    # 清空缓冲区
    ser.reset_input_buffer()

    # HC-05 必须加 \r\n (回车换行)
    cmd_bytes = (command + "\r\n").encode('utf-8')
    ser.write(cmd_bytes)

    # 等待模块处理
    time.sleep(delay)

    # 读取所有回复
    response = ser.read_all().decode(errors='ignore').strip()

    if "OK" in response:
        print(f"  -> ✅ 成功: {response}")
    else:
        print(f"  -> ❌ 失败/无响应: {response}")
        # 如果是查询指令，没有 OK 也是正常的，打印出来即可
        if "?" in command:
            print(f"     (查询结果: {response})")

    return response

def main():
    """执行 AT 连通性测试 → 写配置 → 回读验证的完整流程。"""
    print(f"=== HC-05 蓝牙配置工具 ===")
    print(f"端口: {PORT}")
    print("--------------------------------------------------")
    print("⚠️  请务必确认已进入 AT 模式！")
    print("   1. 拔掉 USB 断电。")
    print("   2. 按住模块上的按钮 (或将 KEY 脚接 5V)。")
    print("   3. 插上 USB 上电。")
    print("   4. 指示灯必须是【慢闪】(约2秒闪一次)。")
    print("--------------------------------------------------")

    input("按回车键开始配置...")

    try:
        ser = serial.Serial(PORT, AT_BAUD, timeout=1)
    except Exception as e:
        print(f"\n❌ 无法打开串口: {e}")
        print("请检查 USB 是否插入，或是否有权限 (尝试 sudo)")
        return

    try:
        # 1. 测试连接
        resp = send_at(ser, "AT")
        if "OK" not in resp:
            print("\n❌ 连接失败！请检查接线 (RX接TX) 或是否处于慢闪模式。")
            return

        print("\n--- 开始写入配置 ---")

        # 2. 恢复出厂设置 (可选，防止以前乱改过)
        # send_at(ser, "AT+ORGL")

        # 3. 设置角色 (从机)
        send_at(ser, f"AT+ROLE={TARGET_ROLE}")

        # 4. 设置波特率, 停止位1, 校验0
        send_at(ser, f"AT+UART={TARGET_BAUD},0,0")

        # 5. 设置名称
        send_at(ser, f"AT+NAME={TARGET_NAME}")

        # 6. 设置密码
        send_at(ser, f"AT+PSWD={TARGET_PIN}")

        print("\n--- 验证配置 ---")
        send_at(ser, "AT+ROLE?")
        send_at(ser, "AT+UART?")
        send_at(ser, "AT+NAME?")
        send_at(ser, "AT+PSWD?")

        print("\n=== ✅ 配置完成 ===")
        print(f"1. 波特率已改为: {TARGET_BAUD}")
        print("2. 请断电，拔掉 KEY 线(松开按钮)。")
        print("3. 重新上电，模块应进入【快闪】配对模式。")

    except KeyboardInterrupt:
        print("\n用户中断")
    finally:
        ser.close()

if __name__ == "__main__":
    main()