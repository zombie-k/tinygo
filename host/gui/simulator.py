import tkinter as tk
from tkinter import ttk
import serial
import serial.tools.list_ports
import threading
import time

from protocol import encode_request, DEV_SYSTEM, DEV_CHASSIS, CMD_SYSTEM_SET_MODE, CMD_CHASSIS_SET_DRIVE

class PS2Simulator:
    def __init__(self, root):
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
        return [port.device for port in serial.tools.list_ports.comports()]

    def toggle_serial(self):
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
        # 按下事件
        self.root.bind('<KeyPress>', self.on_key_press)
        # 松开事件
        self.root.bind('<KeyRelease>', self.on_key_release)

    def on_key_press(self, event):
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
        self.lbl_data.config(text=f"LX: {self.state['LX']:03d} | RY: {self.state['RY']:03d} \nBTN1: {bin(self.state['BTN1'])} | BTN2: {bin(self.state['BTN2'])}")

    def serial_tx_loop(self):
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
    root = tk.Tk()
    app = PS2Simulator(root)
    root.mainloop()