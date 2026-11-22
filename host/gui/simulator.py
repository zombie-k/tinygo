"""虚拟 PS2 遥控器上位机：用键盘模拟手柄并通过串口驱动 STM32 小车。

按键映射：
  W/S  前后油门（映射到右摇杆 RY，128 居中，0/255 到底）
  A/D  左右转向（映射到左摇杆 LX）
  1/2  L1/L2（手动/循迹模式键位，固件侧解释）
  Enter START（Ready） | Space 急刹（R2） | I/K 三角/叉

连接成功后先发送 SetMode(3) 进入上位机 Link 模式，随后后台发送线程
以 20Hz（每 50ms）把摇杆状态换算为约 -100..100 的油门/转向（整数截断），
通过 SetDrive 下发。当前按键位仅用于界面显示，未随 SetDrive 上报。
"""
import tkinter as tk
from tkinter import ttk
import serial
import serial.tools.list_ports
import threading
import time

# 旧版 GUI 与新上位机共用同一份协议实现（host/desktop/protocol.py）。
import os
import sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "desktop"))

from protocol import encode_request, DEV_SYSTEM, DEV_CHASSIS, CMD_SYSTEM_SET_MODE, CMD_CHASSIS_SET_DRIVE

class PS2Simulator:
    """虚拟 PS2 遥控器主类：维护摇杆/按键状态并定时发送 SetDrive。"""

    def __init__(self, root):
        """初始化虚拟手柄状态并启动后台发送线程。"""
        self.root = root
        self.root.title("TinyGo Car - PS2 虚拟上位机")
        self.root.geometry("400x350")

        self.serial_port = None
        self.is_connected = False

        # 虚拟 PS2 状态 (摇杆默认居中 128)
        self.state = {
            'LX': 128, 'LY': 128,
            'RX': 128, 'RY': 128,
            'BTN1': 0x00, # 模拟 L1, L2, R1, R2 等
            'BTN2': 0x00  # 模拟 三角, 叉 等
        }

        self.setup_ui()
        self.bind_keys()

        # 开启发送线程 (20Hz / 50ms 发送一次)
        self.send_thread = threading.Thread(target=self.serial_tx_loop, daemon=True)
        self.send_thread.start()

    def setup_ui(self):
        """搭建串口连接区、按键说明与虚拟状态显示区。"""
        # --- 串口设置区 ---
        frame_serial = tk.LabelFrame(self.root, text="串口连接", padx=10, pady=10)
        frame_serial.pack(fill="x", padx=10, pady=5)

        self.cb_ports = ttk.Combobox(frame_serial, values=self.get_ports(), width=15)
        self.cb_ports.pack(side="left", padx=5)
        if self.cb_ports['values']:
            self.cb_ports.current(0)

        self.btn_refresh = tk.Button(frame_serial, text="刷新", command=lambda: self.cb_ports.config(values=self.get_ports()))
        self.btn_refresh.pack(side="left", padx=5)

        self.btn_connect = tk.Button(frame_serial, text="连接", command=self.toggle_serial, bg="lightcoral")
        self.btn_connect.pack(side="left", padx=5)

        # --- 状态显示区 ---
        frame_status = tk.LabelFrame(self.root, text="虚拟 PS2 状态 (按键映射)", padx=10, pady=10)
        frame_status.pack(fill="both", expand=True, padx=10, pady=5)

        tk.Label(frame_status, text="W/S: 前后油门 (RY)\nA/D: 左右转向 (LX)").pack(anchor="w")
        tk.Label(frame_status, text="1: L1 (手动模式) | 2: L2 (循迹模式)").pack(anchor="w")
        tk.Label(frame_status, text="Enter: START (Ready) | Space: 急刹 (R1/R2)").pack(anchor="w")
        tk.Label(frame_status, text="I: 加速 (三角) | K: 减速 (叉)").pack(anchor="w")

        self.lbl_data = tk.Label(frame_status, text="LX: 128 | RY: 128 | BTN: 0", font=("Consolas", 12), fg="blue")
        self.lbl_data.pack(pady=15)

    def get_ports(self):
        """列出系统串口设备。"""
        return [port.device for port in serial.tools.list_ports.comports()]

    def toggle_serial(self):
        """连接/断开串口；连接成功后立即发送 SetMode(3) 进入 Link 模式。

        Link 模式下固件接受上位机的 SetDrive；seq 固定用 1，
        后续发送线程从 2 开始递增。
        """
        if not self.is_connected:
            try:
                self.serial_port = serial.Serial(self.cb_ports.get(), 115200, timeout=0.1)
                self.is_connected = True
                self.btn_connect.config(text="断开", bg="lightgreen")
                self.serial_port.write(encode_request(DEV_SYSTEM, CMD_SYSTEM_SET_MODE, 1, b"\x03"))
            except Exception as e:
                print(f"连接失败: {e}")
        else:
            self.serial_port.close()
            self.is_connected = False
            self.btn_connect.config(text="连接", bg="lightcoral")

    def bind_keys(self):
        """绑定键盘按下/松开事件（按下置位，松开复原）。"""
        # 按下事件
        self.root.bind('<KeyPress>', self.on_key_press)
        # 松开事件
        self.root.bind('<KeyRelease>', self.on_key_release)

    def on_key_press(self, event):
        """按键按下：更新摇杆坐标或置位对应按键位掩码。"""
        char = event.keysym.lower()
        # 摇杆映射 (0~255)
        if char == 'w': self.state['RY'] = 0   # 推到底
        if char == 's': self.state['RY'] = 255 # 拉到底
        if char == 'a': self.state['LX'] = 0   # 左打死
        if char == 'd': self.state['LX'] = 255 # 右打死

        # 按键映射 (使用位掩码模拟)
        if char == '1': self.state['BTN1'] |= 0x01 # 假设 0x01 是 L1
        if char == '2': self.state['BTN1'] |= 0x02 # 假设 0x02 是 L2
        if char == 'return': self.state['BTN1'] |= 0x08 # START
        if char == 'space': self.state['BTN1'] |= 0x10  # R2 刹车
        if char == 'i': self.state['BTN2'] |= 0x01 # 三角
        if char == 'k': self.state['BTN2'] |= 0x02 # 叉

        self.update_ui_state()

    def on_key_release(self, event):
        """按键松开：摇杆回中 128，清除对应按键位。"""
        char = event.keysym.lower()
        # 摇杆回中
        if char in ['w', 's']: self.state['RY'] = 128
        if char in ['a', 'd']: self.state['LX'] = 128

        # 按键释放
        if char == '1': self.state['BTN1'] &= ~0x01
        if char == '2': self.state['BTN1'] &= ~0x02
        if char == 'return': self.state['BTN1'] &= ~0x08
        if char == 'space': self.state['BTN1'] &= ~0x10
        if char == 'i': self.state['BTN2'] &= ~0x01
        if char == 'k': self.state['BTN2'] &= ~0x02

        self.update_ui_state()

    def update_ui_state(self):
        """刷新界面上的摇杆与按键状态显示。"""
        self.lbl_data.config(text=f"LX: {self.state['LX']:03d} | RY: {self.state['RY']:03d} \nBTN1: {bin(self.state['BTN1'])} | BTN2: {bin(self.state['BTN2'])}")

    def serial_tx_loop(self):
        """后台发送线程：每 50ms（20Hz）把摇杆状态换算为 SetDrive 并下发。

        摇杆值域 0..255、中心 128，换算为 -100..100：
          throttle = (128 - RY) * 100 / 128（W 推杆为正）
          turn     = (LX - 128) * 100 / 128（D 向右为正）
        两个值按 int8 编码后发送，seq 从 2 开始逐帧递增（uint8 回绕）。
        未连接时跳过发送；写失败静默忽略，等待下一次 tick 重试。
        """
        seq = 2
        while True:
            if self.is_connected and self.serial_port:
                throttle = int((128 - self.state['RY']) * 100 / 128)
                turn = int((self.state['LX'] - 128) * 100 / 128)
                try:
                    self.serial_port.write(
                        encode_request(DEV_CHASSIS, CMD_CHASSIS_SET_DRIVE, seq,
                                       bytes([throttle & 0xFF, turn & 0xFF]))
                    )
                    seq = (seq + 1) & 0xFF
                except Exception:
                    pass
            time.sleep(0.05)

if __name__ == "__main__":
    # Tk 主循环：键盘事件在这里处理，发送线程在后台独立运行。
    root = tk.Tk()
    app = PS2Simulator(root)
    root.mainloop()