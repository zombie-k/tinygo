"""STM32 智能车 PID 调参上位机（Tkinter GUI）。

界面包含串口连接、PID 参数（默认原始整型系数 Kp=300 / Ki=0 / Kd=800）、
手动速度与舵机控制、遥测显示以及实时速度曲线。

线程模型：Tk 主循环负责全部控件操作；后台 daemon 线程持续读取串口并解析帧，
通过 root.after(0, ...) 把标签更新投递回主线程；matplotlib 的 FuncAnimation
每 100ms 用数据队列刷新曲线。

Link 模式约定：速度滑块属于“上位机 Link”模式（mode=3）。只有用户显式调速
（0→非 0，或 PS2 接管后再次调速）才发送 SetMode(3)；200ms 保活定时器仅在
target_speed != 0 且 link_engaged 时补发 SetWheel；收到 RESULT_NOT_READY
时解除 link_engaged（PS2 已接管），避免覆盖 PS2 按键输入。
"""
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

# 旧版 GUI 与新上位机共用同一份协议实现（host/desktop/protocol.py）。
import os
import sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "desktop"))

from protocol import (
    Parser, encode_request, decode_telemetry, crc8,
    DEV_SYSTEM, DEV_CHASSIS, DEV_STEERING,
    CMD_SYSTEM_STATUS, CMD_SYSTEM_SET_MODE, CMD_CHASSIS_SET_WHEEL, CMD_CHASSIS_SET_PID,
    CMD_CHASSIS_STOP, CMD_STEERING_SET_ANGLE,
    TYPE_RSP, TYPE_EVT, EVT_TELEMETRY, RESULT_OK, RESULT_NOT_READY,
)

class PIDTunerApp:
    """应用主类：持有串口、协议解析器、Link 状态与绘图数据。"""

    def __init__(self, root):
        """初始化状态并搭建界面；此时尚未连接串口。"""
        self.root = root
        self.root.title("STM32 Smart Car PID Tuner")
        # [UI优化] 适当增加宽度以容纳新的控制面板
        self.root.geometry("1200x750")

        self.lbl_speed = None

        self.default_font = ("Arial", 11)
        style = ttk.Style()
        style.configure(".", font=self.default_font)
        style.configure("TLabelframe.Label", font=("Arial", 11, "bold"))

        self.ser = None
        self.is_connected = False
        self.read_thread = None
        self.running = True

        # 协议解析器与请求序号：序号用于把 RSP 与请求配对（uint8 回绕）。
        self.parser = Parser()
        self.seq = 0

        # 绘图缓冲区：保留最近 200 个遥测点（maxlen 自动淘汰旧点）。
        self.max_points = 200
        self.data_l = deque([0]*self.max_points, maxlen=self.max_points)
        self.data_r = deque([0]*self.max_points, maxlen=self.max_points)
        self.data_target = deque([0]*self.max_points, maxlen=self.max_points)

        self.target_speed = 0

        # Link 保活状态：只有用户显式调速进入 Link 后才发送 SetWheel，
        # 避免每 200ms 重发 SetMode(3) 覆盖 PS2 模式键/停车。
        self.link_engaged = False
        self.link_after_id = None

        # 舵机状态 (预留)
        self.servo_h_angle = 90
        self.servo_v_angle = 90

        self.setup_ui()

    def setup_ui(self):
        """搭建界面：连接栏、PID 面板、手动控制、遥测显示与曲线。"""
        # 1. 顶部：串口连接
        frame_conn = ttk.LabelFrame(self.root, text="Connection")
        frame_conn.pack(side=tk.TOP, fill=tk.X, padx=5, pady=5)

        ttk.Label(frame_conn, text="Port:").pack(side=tk.LEFT, padx=5)
        self.combo_port = ttk.Combobox(frame_conn, values=self.get_ports(), width=15)
        self.combo_port.pack(side=tk.LEFT, padx=5)
        self.combo_port.set("/dev/rfcomm0")

        ttk.Label(frame_conn, text="Baud:").pack(side=tk.LEFT, padx=5)
        self.entry_baud = ttk.Entry(frame_conn, width=10)
        self.entry_baud.insert(0, "115200")
        self.entry_baud.pack(side=tk.LEFT, padx=5)

        self.btn_connect = ttk.Button(frame_conn, text="Connect", command=self.toggle_connect)
        self.btn_connect.pack(side=tk.LEFT, padx=5)

        ttk.Button(frame_conn, text="Refresh", command=self.refresh_ports).pack(side=tk.LEFT, padx=5)

        # 2. 中部区域容器
        frame_mid = tk.Frame(self.root)
        frame_mid.pack(fill=tk.BOTH, expand=True, padx=5, pady=5)

        # 2.1 左侧：PID 调节
        frame_pid = ttk.LabelFrame(frame_mid, text="PID Parameters")
        frame_pid.pack(side=tk.LEFT, fill=tk.Y, padx=5)

        # PID 默认值为固件约定的原始整型系数（非归一化浮点）：
        # Kp=300, Ki=0, Kd=800，可直接下发给 STM32。
        self.vars_pid = {}
        for key, default in [('Kp', 300), ('Ki', 0), ('Kd', 800)]:
            f = tk.Frame(frame_pid)
            f.pack(fill=tk.X, pady=5)
            ttk.Label(f, text=key, width=3).pack(side=tk.LEFT)

            var = tk.DoubleVar(value=default)
            self.vars_pid[key] = var

            s = ttk.Scale(f, from_=0, to=1000, variable=var, orient=tk.HORIZONTAL, length=120)
            s.pack(side=tk.LEFT, padx=5)

            e = ttk.Entry(f, textvariable=var, width=5)
            e.pack(side=tk.LEFT)

        ttk.Button(frame_pid, text="Update PID", command=self.send_pid).pack(pady=10)

        # 2.2 中间：手动控制 (包含 电机 和 舵机)
        frame_manual = tk.Frame(frame_mid)
        frame_manual.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=5)

        # --- A. 电机控制 (横向布局) ---
        frame_motor = ttk.LabelFrame(frame_manual, text="Motor Control")
        frame_motor.pack(fill=tk.X, pady=5)

        # 速度标签
        self.lbl_speed = ttk.Label(frame_motor, text="Speed: 0%", font=("Arial", 12, "bold"))
        self.lbl_speed.pack(pady=2)

        # 水平滑块容器
        f_slider = tk.Frame(frame_motor)
        f_slider.pack(fill=tk.X, padx=10, pady=5)

        ttk.Label(f_slider, text="Rev (-100)").pack(side=tk.LEFT)
        self.scale_speed = ttk.Scale(f_slider, from_=-100, to=100, orient=tk.HORIZONTAL, command=self.on_speed_change)
        self.scale_speed.set(0)
        self.scale_speed.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=10)
        ttk.Label(f_slider, text="Fwd (100)").pack(side=tk.LEFT)

        # 急停按钮 (大一点)
        btn_stop = tk.Button(frame_motor, text="EMERGENCY STOP (Space)", bg="red", fg="white", font=("Arial", 10, "bold"), command=self.emergency_stop)
        btn_stop.pack(fill=tk.X, padx=20, pady=10)
        self.root.bind('<space>', lambda e: self.emergency_stop())

        # --- B. 舵机控制 (十字键布局) ---
        frame_servo = ttk.LabelFrame(frame_manual, text="Servo Control")
        frame_servo.pack(fill=tk.BOTH, expand=True, pady=5)

        # 使用 Grid 布局做方向键
        f_grid = tk.Frame(frame_servo)
        f_grid.pack(expand=True, pady=10)

        # 按钮样式
        btn_opts = {'width': 5, 'padding': 5}

        ttk.Button(f_grid, text="▲", width=5, command=lambda: self.move_servo('up')).grid(row=0, column=1, padx=2, pady=2)
        ttk.Button(f_grid, text="◀", width=5, command=lambda: self.move_servo('left')).grid(row=1, column=0, padx=2, pady=2)
        ttk.Button(f_grid, text="●", width=5, command=lambda: self.move_servo('center')).grid(row=1, column=1, padx=2, pady=2)
        ttk.Button(f_grid, text="▶", width=5, command=lambda: self.move_servo('right')).grid(row=1, column=2, padx=2, pady=2)
        ttk.Button(f_grid, text="▼", width=5, command=lambda: self.move_servo('down')).grid(row=2, column=1, padx=2, pady=2)

        self.lbl_servo_status = ttk.Label(frame_servo, text="H: 90°  V: 90°")
        self.lbl_servo_status.pack(pady=5)

        # 2.3 右侧：遥测数据显示
        frame_data = ttk.LabelFrame(frame_mid, text="Telemetry")
        frame_data.pack(side=tk.LEFT, fill=tk.Y, padx=5) # 恢复 fill=Y 保持对齐，或者 anchor=N

        self.lbl_dist = ttk.Label(frame_data, text="Ultrasonic:\n-- mm", font=("Arial", 14), justify=tk.CENTER)
        self.lbl_dist.pack(pady=10)

        ttk.Separator(frame_data, orient=tk.HORIZONTAL).pack(fill=tk.X, padx=5, pady=5)

        self.lbl_real_speed = ttk.Label(frame_data, text="Motor Speed:\nL: --\nR: --", font=("Arial", 14, "bold"), justify=tk.CENTER)
        self.lbl_real_speed.pack(pady=10)

        ttk.Separator(frame_data, orient=tk.HORIZONTAL).pack(fill=tk.X, padx=5, pady=5)

        self.lbl_ir = ttk.Label(frame_data, text="IR Sensors:\n--", font=("Arial", 12), justify=tk.CENTER)
        self.lbl_ir.pack(pady=10)

        # 3. 底部：波形图
        frame_plot = ttk.LabelFrame(self.root, text="Speed Response Graph")
        frame_plot.pack(side=tk.BOTTOM, fill=tk.BOTH, expand=True, padx=5, pady=5)

        self.fig, self.ax = plt.subplots(figsize=(8, 3), dpi=100)
        self.line_l, = self.ax.plot([], [], label='Left', color='#1f77b4', linewidth=1.5)
        self.line_r, = self.ax.plot([], [], label='Right', color='#ff7f0e', linewidth=1.5)
        self.line_t, = self.ax.plot([], [], label='Target', color='green', linestyle='--', alpha=0.6)

        self.ax.set_ylim(-110, 110)
        self.ax.set_xlim(0, self.max_points)
        self.ax.legend(loc='upper left', fontsize='small')
        self.ax.grid(True, linestyle=':', alpha=0.6)

        # 紧凑布局图表
        self.fig.tight_layout()

        self.canvas = FigureCanvasTkAgg(self.fig, master=frame_plot)
        self.canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)

        # matplotlib 动画每 100ms 回调 update_plot，运行在 Tk 主线程。
        self.ani = animation.FuncAnimation(self.fig, self.update_plot, interval=100, blit=False, cache_frame_data=False)

    def get_ports(self):
        """列出系统串口；始终附加默认蓝牙口 /dev/rfcomm0 以便直接选用。"""
        ports = [p.device for p in serial.tools.list_ports.comports()]
        if "/dev/rfcomm0" not in ports:
            ports.append("/dev/rfcomm0")
        return ports

    def refresh_ports(self):
        """重新扫描串口并刷新下拉框。"""
        self.combo_port['values'] = self.get_ports()

    def toggle_connect(self):
        """连接/断开串口。

        连接：以 timeout=0.1s 打开 pyserial，重置解析器与 Link 状态，
        启动 200ms 保活定时器（link_tick）和后台读取线程。
        断开：先清除 is_connected 让读线程退出循环，取消保活定时器
        （after_cancel），再关闭串口，避免断连后定时器继续触发。
        """
        if not self.is_connected:
            try:
                port = self.combo_port.get()
                baud = int(self.entry_baud.get())
                self.ser = serial.Serial(port, baud, timeout=0.1)
                self.is_connected = True
                self.btn_connect.config(text="Disconnect")

                self.parser = Parser()
                self.link_engaged = False
                if self.link_after_id is not None:
                    self.root.after_cancel(self.link_after_id)
                self.link_after_id = self.root.after(200, self.link_tick)

                self.read_thread = threading.Thread(target=self.read_loop, daemon=True)
                self.read_thread.start()

            except Exception as e:
                messagebox.showerror("Error", str(e))
        else:
            self.is_connected = False
            self.link_engaged = False
            if self.link_after_id is not None:
                self.root.after_cancel(self.link_after_id)
                self.link_after_id = None
            if self.ser:
                self.ser.close()
            self.btn_connect.config(text="Connect")

    def send_packet(self, dev_type, cmd, payload=b""):
        """编码并发送一条请求；seq 每次自增（uint8 回绕）。

        未连接时静默丢弃；写失败视为链路断开，同时解除 Link 状态。
        """
        if not self.is_connected or not self.ser:
            return
        self.seq = (self.seq + 1) & 0xFF
        try:
            self.ser.write(encode_request(dev_type, cmd, self.seq, payload))
        except Exception:
            self.is_connected = False
            self.link_engaged = False
            self.btn_connect.config(text="Connect")

    def link_tick(self):
        """Link 模式 200ms 保活定时回调。

        仅在 target_speed != 0 且 link_engaged 时补发 SetWheel；
        执行后重新排程，断连时由 toggle_connect 取消。
        """
        self.link_after_id = None
        if not self.is_connected:
            return
        # 只发送驱动保活，不重发 SetMode(3)：后者会强制 ready=true，
        # 在约 200ms 内覆盖 PS2 的 L1/L2/Square/SELECT。
        if self.target_speed and self.link_engaged:
            self.send_packet(DEV_CHASSIS, CMD_CHASSIS_SET_WHEEL,
                             struct.pack('>bb', self.target_speed, self.target_speed))
        self.link_after_id = self.root.after(200, self.link_tick)

    def send_pid(self):
        """把 PID 面板的三个原始系数打包为 >hhh（大端 int16）下发 SetPID。"""
        kp = int(self.vars_pid['Kp'].get())
        ki = int(self.vars_pid['Ki'].get())
        kd = int(self.vars_pid['Kd'].get())
        payload = struct.pack('>hhh', kp, ki, kd)
        self.send_packet(DEV_CHASSIS, CMD_CHASSIS_SET_PID, payload)
        print(f"Sent PID: P={kp} I={ki} D={kd}")

    def on_speed_change(self, val):
        """速度滑块回调：更新目标速度，必要时显式进入 Link 模式。

        仅当速度由 0 变为非 0，或 PS2 接管（link_engaged 已被
        RESULT_NOT_READY 清除）后用户再次调速时发送 SetMode(3)；
        速度归零会解除 link_engaged。随后立即下发一次左右轮速度。
        """
        speed = int(float(val))
        prev_speed = self.target_speed
        self.target_speed = speed
        if self.lbl_speed is not None:
            self.lbl_speed.config(text=f"Speed: {speed}%")
        if speed:
            # 仅在速度 0→非 0，或 PS2 接管（link_engaged 已被 NotReady 清除）
            # 后用户再次调速时显式进入 Link。
            if not self.link_engaged or prev_speed == 0:
                self.send_packet(DEV_SYSTEM, CMD_SYSTEM_SET_MODE, b"\x03")
                self.link_engaged = True
        else:
            self.link_engaged = False
        self.send_packet(DEV_CHASSIS, CMD_CHASSIS_SET_WHEEL,
                         struct.pack('>bb', speed, speed))

    def emergency_stop(self):
        """急停：滑块归零、解除 Link 状态并发送底盘 STOP。"""
        self.scale_speed.set(0)
        self.target_speed = 0
        self.link_engaged = False
        if self.lbl_speed is not None:
            self.lbl_speed.config(text="Speed: 0%")
        self.send_packet(DEV_CHASSIS, CMD_CHASSIS_STOP)

    # --- 舵机控制逻辑 (预留) ---
    def move_servo(self, direction):
        """按方向键调整水平/垂直舵机角度（预留功能），下发通道 0 水平角。"""
        step = 10 # 每次移动角度

        if direction == 'up':
            self.servo_v_angle = min(180, self.servo_v_angle + step)
        elif direction == 'down':
            self.servo_v_angle = max(0, self.servo_v_angle - step)
        elif direction == 'left':
            self.servo_h_angle = min(180, self.servo_h_angle + step)
        elif direction == 'right':
            self.servo_h_angle = max(0, self.servo_h_angle - step)
        elif direction == 'center':
            self.servo_h_angle = 90
            self.servo_v_angle = 90

        self.lbl_servo_status.config(text=f"H: {self.servo_h_angle}°  V: {self.servo_v_angle}°")

        payload = struct.pack('>BB', 0, self.servo_h_angle)
        self.send_packet(DEV_STEERING, CMD_STEERING_SET_ANGLE, payload)

        print(f"Servo: H={self.servo_h_angle} V={self.servo_v_angle}")

    def read_loop(self):
        """后台串口读取线程（daemon）。

        循环读取 in_waiting 字节并喂给协议解析器：错误 RSP 打印 result，
        其中 RESULT_NOT_READY 表示 PS2 已接管/固件退出 Link，需解除
        link_engaged 以停止保活；EVT 遥测交给 parse_telemetry。
        无数据时 sleep 10ms；读异常时标记断开并退出线程。
        """
        while self.is_connected:
            try:
                if self.ser.in_waiting:
                    for pkt in self.parser.feed(self.ser.read(self.ser.in_waiting)):
                        if pkt["type"] == TYPE_RSP:
                            if pkt["payload"] and pkt["payload"][0] != RESULT_OK:
                                print(f"RSP dev={pkt['dev']} cmd={pkt['cmd']} result={pkt['payload'][0]}")
                                if pkt["payload"][0] == RESULT_NOT_READY:
                                    # PS2 已接管或固件已退出 Link：停止保活驱动，
                                    # 等用户再次调速时显式重新进入 Link。
                                    self.link_engaged = False
                        elif pkt["type"] == TYPE_EVT and pkt["cmd"] == EVT_TELEMETRY:
                            self.parse_telemetry(pkt)
                else:
                    time.sleep(0.01)
            except Exception as e:
                print(f"Read error: {e}")
                self.is_connected = False
                break

    def parse_telemetry(self, pkt):
        """解析遥测事件：投递界面更新并追加绘图数据。

        IR 掩码位 0/1 分别表示左/右遮挡。本方法运行在读取线程，
        标签更新必须通过 root.after(0, ...) 交给 Tk 主线程；
        曲线 deque 线程安全地追加，目标曲线按 0.6 经验系数把
        百分比速度换算成脉冲量级以便对比。
        """
        t = decode_telemetry(pkt["payload"])
        if t is None:
            return
        ir_left = (t["ir"] & 1) != 0
        ir_right = (t["ir"] & 2) != 0
        self.root.after(0, self.update_ui_labels,
                        t["distance"], t["speed_l"], t["speed_r"], ir_left, ir_right)
        self.data_l.append(t["speed_l"])
        self.data_r.append(t["speed_r"])
        self.data_target.append(abs(self.target_speed) * 0.6)

    def update_ui_labels(self, dist, sl, sr, irl, irr):
        """在主线程刷新距离、实际轮速与红外遮挡标签。"""
        self.lbl_dist.config(text=f"Ultrasonic:\n{dist} mm")
        self.lbl_real_speed.config(text=f"Motor Speed:\nL: {sl}\nR: {sr}")

        ir_text = "OK"
        fg_color = "green"
        if irl or irr:
            ir_text = f"BLOCK\n(L:{int(irl)} R:{int(irr)})"
            fg_color = "red"

        self.lbl_ir.config(text=f"IR Sensors:\n{ir_text}", foreground=fg_color)

    def update_plot(self, frame):
        """FuncAnimation 每 100ms 调用的曲线刷新（Tk 主线程）。

        断连时不更新；写入左/右/目标三条曲线，X 轴随样本数扩展，
        Y 轴下限保持 80 并按当前峰值动态放大。
        """
        if not self.is_connected: return

        self.line_l.set_data(range(len(self.data_l)), self.data_l)
        self.line_r.set_data(range(len(self.data_r)), self.data_r)
        self.line_t.set_data(range(len(self.data_target)), self.data_target)

        self.ax.set_xlim(0, len(self.data_l))
        # 动态 Y 轴
        current_max = max(max(self.data_l, default=0), max(self.data_r, default=0))
        self.ax.set_ylim(0, max(80, current_max + 10))

        return self.line_l, self.line_r, self.line_t

if __name__ == "__main__":
    # Tk 主循环：控件回调与 matplotlib 动画回调都在此线程执行。
    root = tk.Tk()
    app = PIDTunerApp(root)
    root.mainloop()