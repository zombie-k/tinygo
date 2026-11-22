import tkinter as tk
from tkinter import ttk, messagebox
import serial
import serial.tools.list_ports
import struct
import threading
import time
from collections import deque
import matplotlib.pyplot as plt
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
import matplotlib.animation as animation

import protocol as proto

class PIDTunerApp:
    def __init__(self, root):
        self.root = root
        self.root.title("STM32 Smart Car PID Tuner")
        self.root.geometry("1200x800")

        self.lbl_speed = None

        # 设置默认字体
        # self.default_font = ("Arial", 12)
        # style = ttk.Style()
        # style.configure(".", font=self.default_font)
        # style.configure("TLabelframe.Label", font=("Arial", 10, "bold"))

        self.ser = None
        self.is_connected = False
        self.read_thread = None
        self.running = True
        self.seq = 0
        self.decoder = proto.Decoder()

        # 数据缓存 (用于绘图)
        self.max_points = 200
        self.data_l = deque([0]*self.max_points, maxlen=self.max_points)
        self.data_r = deque([0]*self.max_points, maxlen=self.max_points)
        self.data_target = deque([0]*self.max_points, maxlen=self.max_points)

        # 当前状态
        self.target_speed = 0

        self.setup_ui()

    def setup_ui(self):
        # 1. 顶部：串口连接
        frame_conn = ttk.LabelFrame(self.root, text="Connection")
        frame_conn.pack(side=tk.TOP, fill=tk.X, padx=5, pady=5)

        ttk.Label(frame_conn, text="Port:").pack(side=tk.LEFT, padx=5)
        self.combo_port = ttk.Combobox(frame_conn, values=self.get_ports())
        self.combo_port.pack(side=tk.LEFT, padx=5)
        self.combo_port.set("/dev/rfcomm0") # 默认蓝牙

        ttk.Label(frame_conn, text="Baud:").pack(side=tk.LEFT, padx=5)
        self.entry_baud = ttk.Entry(frame_conn, width=10)
        self.entry_baud.insert(0, "115200")
        self.entry_baud.pack(side=tk.LEFT, padx=5)

        self.btn_connect = ttk.Button(frame_conn, text="Connect", command=self.toggle_connect)
        self.btn_connect.pack(side=tk.LEFT, padx=5)

        ttk.Button(frame_conn, text="Refresh Ports", command=self.refresh_ports).pack(side=tk.LEFT, padx=5)

        # 2. 中部左侧：PID 调节
        frame_mid = tk.Frame(self.root)
        frame_mid.pack(fill=tk.BOTH, expand=True, padx=5, pady=5)

        frame_pid = ttk.LabelFrame(frame_mid, text="PID Parameters (x1000 internally)")
        frame_pid.pack(side=tk.LEFT, fill=tk.Y, padx=5)

        # Kp, Ki, Kd Widgets
        self.vars_pid = {}
        for key, default in [('Kp', 1.5), ('Ki', 0.5), ('Kd', 0.1)]:
            f = tk.Frame(frame_pid)
            f.pack(fill=tk.X, pady=5)
            ttk.Label(f, text=key, width=4).pack(side=tk.LEFT)

            var = tk.DoubleVar(value=default)
            self.vars_pid[key] = var

            # Slider
            s = ttk.Scale(f, from_=0, to=10, variable=var, orient=tk.HORIZONTAL, length=150)
            s.pack(side=tk.LEFT, padx=5)

            # Entry
            e = ttk.Entry(f, textvariable=var, width=6)
            e.pack(side=tk.LEFT)

        self.btn_send_pid = ttk.Button(frame_pid, text="Update PID to STM32", command=self.send_pid)
        self.btn_send_pid.pack(pady=10)

        # 3. 中部中间：速度控制
        frame_ctrl = ttk.LabelFrame(frame_mid, text="Motor Control")
        frame_ctrl.pack(side=tk.LEFT, fill=tk.Y, padx=5)

        self.lbl_speed = ttk.Label(frame_ctrl, text="Speed: 0")
        self.scale_speed = ttk.Scale(frame_ctrl, from_=-100, to=100, orient=tk.VERTICAL, length=200, command=self.on_speed_change)
        self.scale_speed.set(0)
        self.scale_speed.pack(pady=5)
        self.lbl_speed.pack()

        ttk.Button(frame_ctrl, text="STOP (Space)", command=self.emergency_stop).pack(pady=10)
        self.root.bind('<space>', lambda e: self.emergency_stop())

        ttk.Button(frame_ctrl, text="DISARM", command=self.emergency_reset).pack(pady=10)

        # 4. 中部右侧：遥测数据显示
        frame_data = ttk.LabelFrame(frame_mid, text="Telemetry Data")
        frame_data.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=5)

        self.lbl_dist = ttk.Label(frame_data, text="Ultrasonic: -- mm", font=("Arial", 14))
        self.lbl_dist.pack(pady=5)

        self.lbl_ir = ttk.Label(frame_data, text="IR Sensors: --", font=("Arial", 12))
        self.lbl_ir.pack(pady=5)

        self.lbl_real_speed = ttk.Label(frame_data, text="L: --  R: -- (Pulses)", font=("Arial", 12, "bold"))
        self.lbl_real_speed.pack(pady=10)

        # 5. 底部：波形图
        frame_plot = ttk.LabelFrame(self.root, text="Real-time Speed Response")
        frame_plot.pack(side=tk.BOTTOM, fill=tk.BOTH, expand=True, padx=5, pady=5)

        self.fig, self.ax = plt.subplots(figsize=(8, 3), dpi=100)
        self.line_l, = self.ax.plot([], [], label='Actual L', color='blue')
        self.line_r, = self.ax.plot([], [], label='Actual R', color='red')
        self.line_t, = self.ax.plot([], [], label='Target', color='green', linestyle='--')

        self.ax.set_ylim(-10, 100) # 根据脉冲数范围调整，假设最大60-70
        self.ax.legend(loc='upper left')
        self.ax.grid(True)

        self.canvas = FigureCanvasTkAgg(self.fig, master=frame_plot)
        self.canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)

        # 启动动画
        self.ani = animation.FuncAnimation(self.fig, self.update_plot, interval=100, blit=False, cache_frame_data=False)

    def get_ports(self):
        return [p.device for p in serial.tools.list_ports.comports()]

    def refresh_ports(self):
        self.combo_port['values'] = self.get_ports()

    def toggle_connect(self):
        if not self.is_connected:
            try:
                port = self.combo_port.get()
                baud = int(self.entry_baud.get())
                self.ser = serial.Serial(port, baud, timeout=0.1)
                self.is_connected = True
                self.btn_connect.config(text="Disconnect")
                self.decoder = proto.Decoder()
                self.seq = 0

                # 启动读取线程
                self.read_thread = threading.Thread(target=self.read_loop, daemon=True)
                self.read_thread.start()

            except Exception as e:
                messagebox.showerror("Error", str(e))
        else:
            self.is_connected = False
            if self.ser:
                self.ser.close()
            self.btn_connect.config(text="Connect")

    def send_packet(self, dev_type, cmd, payload=b""):
        if not self.is_connected or not self.ser:
            return

        try:
            pkt = proto.encode_frame(proto.TYPE_REQ, dev_type, cmd, self.seq, payload)
        except ValueError as e:
            print(f"Bad frame: {e}")
            return
        self.seq = (self.seq + 1) & 0xFF

        try:
            self.ser.write(pkt)
        except Exception:
            self.is_connected = False
            self.btn_connect.config(text="Connect")

    def send_pid(self):
        # 获取浮点数并转为 int32 (x1000)
        kp = int(self.vars_pid['Kp'].get() * 1000)
        ki = int(self.vars_pid['Ki'].get() * 1000)
        kd = int(self.vars_pid['Kd'].get() * 1000)

        # Chassis.SetPID: 3 个 big-endian int16 (已乘 1000)
        payload = struct.pack('>hhh', kp, ki, kd)
        self.send_packet(proto.DEV_CHASSIS, proto.CMD_CHASSIS_SET_PID, payload)
        print(f"Sent PID: P={kp} I={ki} D={kd}")

    def on_speed_change(self, val):
        speed = int(float(val))
        self.target_speed = speed # 用于绘图参考
        self.lbl_speed.config(text=f"Speed: {speed}%")

        # Chassis.SetWheel: 2 个 int8 百分比
        payload = struct.pack('>bb', speed, speed)
        self.send_packet(proto.DEV_CHASSIS, proto.CMD_CHASSIS_WHEEL, payload)

    def emergency_stop(self):
        self.scale_speed.set(0)
        self.target_speed = 0
        self.lbl_speed.config(text="Speed: 0%")
        self.send_packet(proto.DEV_SYSTEM, proto.CMD_SYSTEM_STOP)

    def emergency_reset(self):
        # System.Reset 在本版固件不支持；改为有序 disarm。
        self.scale_speed.set(0)
        self.target_speed = 0
        self.lbl_speed.config(text="Speed: 0%")
        self.send_packet(proto.DEV_SYSTEM, proto.CMD_SYSTEM_SET_READY, b'\x00')

    def read_loop(self):
        while self.is_connected:
            try:
                if self.ser.in_waiting:
                    chunk = self.ser.read(self.ser.in_waiting)
                    for frame in self.decoder.feed(chunk):
                        self.handle_frame(frame)
                else:
                    time.sleep(0.01)
            except Exception as e:
                print(f"Read error: {e}")
                self.is_connected = False
                break

    def handle_frame(self, frame):
        if frame.type == proto.TYPE_EVT and frame.dev == proto.DEV_SYSTEM \
                and frame.cmd == proto.CMD_EVT_TELEMETRY:
            tel = proto.decode_telemetry(frame)
            if tel is not None:
                self.parse_telemetry(tel)

    def parse_telemetry(self, tel):
        # 16 字节遥测载荷 (pkg/protocol/telemetry.go)。
        dist_ult = tel.distance_mm if tel.distance_valid else 0
        speed_l = tel.enc_l
        speed_r = tel.enc_r

        ir_left = (tel.ir_mask & 1) != 0
        ir_right = (tel.ir_mask & 2) != 0

        # 更新 UI (需要在主线程)
        self.root.after(0, self.update_ui_labels, dist_ult, speed_l, speed_r, ir_left, ir_right)

        # 更新绘图数据
        self.data_l.append(speed_l)
        self.data_r.append(speed_r)

        # 目标速度需要换算成脉冲数才能在图上对齐 (这里简单乘以一个系数模拟，或者直接画百分比)
        # 假设 100% = 60 脉冲
        self.data_target.append(abs(self.target_speed) * 0.6)

    def update_ui_labels(self, dist, sl, sr, irl, irr):
        self.lbl_dist.config(text=f"Ultrasonic: {dist} mm")
        self.lbl_real_speed.config(text=f"L: {sl}  R: {sr}")
        ir_text = "L: " + ("BLOCK" if irl else "---") + "  R: " + ("BLOCK" if irr else "---")
        self.lbl_ir.config(text=f"IR Sensors: {ir_text}")

    def update_plot(self, frame):
        if not self.is_connected: return

        self.line_l.set_data(range(len(self.data_l)), self.data_l)
        self.line_r.set_data(range(len(self.data_r)), self.data_r)
        self.line_t.set_data(range(len(self.data_target)), self.data_target)

        self.ax.set_xlim(0, len(self.data_l))
        # 自动调整 Y 轴
        current_max = max(max(self.data_l, default=0), max(self.data_r, default=0))
        self.ax.set_ylim(0, max(100, current_max + 10))

        return self.line_l, self.line_r, self.line_t

if __name__ == "__main__":
    root = tk.Tk()
    app = PIDTunerApp(root)
    root.mainloop()