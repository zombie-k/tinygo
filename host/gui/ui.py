"""PID 调参 GUI（Tk + matplotlib）：串口连小车，发调参/驱动命令并显示遥测。

默认端口 /dev/rfcomm0 @115200；帧格式见 protocol.py（与固件 pkg/protocol
一致，AA 55 ... CRC8 0xED）。数据流：

    UI 线程 send_packet 编码请求（seq 自增，不等待响应）
      → 后台 read_loop 读串口字节
      → Decoder 增量拆帧
      → handle_frame 处理 TypeRsp 结果码与 System.Telemetry 事件
      → root.after 回主线程刷新结果标签/遥测/波形

权限前提（由固件裁决，GUI 本身不校验）：
  - 驱动（Chassis.SetWheel）需先进入 Link 并 arm。连接栏的 "Link+Arm"
    单键会背靠背发送 System.SetMode(MODE_LINK) 与 System.SetReady(1)，
    避免 disarmed Link 的 LinkTimeoutMs（默认 500ms）超时窗口；单独的
    Arm 按钮用于 Stop 后重新武装（Link 保持）。未满足时电机不会动。
  - Link 心跳只由 Drive/Wheel（含被拒绝的帧）、SetMode(Link)、
    SetReady(true) 刷新；Ping/Status/调参帧不保活。
  - Chassis.SetPID、Steering.SetAngle、Sonar.SetServoAngle：未武装或 Link
    时受理；armed 且非 Link 时返回 BUSY。
  - System.Stop 永远受理，停车并 disarm；STOP 按钮任何状态都可用。
响应帧首字节是结果码，连接栏的 Result 标签展示最新一条（不做请求/响应
匹配，也不需要等待响应）。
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

import protocol as proto

class PIDTunerApp:
    """PID 调参窗口：管理串口、控件状态和后台收包线程。

    控件回调在 Tk 主线程执行；收包线程只解析遥测并通过 root.after 把界面
    更新投递回主线程，避免跨线程直接碰 Tk 对象。
    """

    def __init__(self, root):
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
        self.seq = 0
        self.decoder = proto.Decoder()

        self.max_points = 200
        self.data_l = deque([0]*self.max_points, maxlen=self.max_points)
        self.data_r = deque([0]*self.max_points, maxlen=self.max_points)
        self.data_target = deque([0]*self.max_points, maxlen=self.max_points)

        self.target_speed = 0

        # 舵机状态 (预留)
        self.servo_h_angle = 90
        self.servo_v_angle = 90

        self.setup_ui()

    def setup_ui(self):
        """搭建连接栏（含 Link+Arm/单独 Arm 与结果码）、PID 滑杆、电机/舵机控制、
        遥测标签和底部波形图。"""
        # 1. 顶部：串口连接与系统级控制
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

        # 系统级控制：Link+Arm 一键进入并武装；Arm 用于重新武装；
        # STOP（下方红色按钮）任何状态都可用。
        ttk.Button(frame_conn, text="Link+Arm", command=self.link_and_arm).pack(side=tk.LEFT, padx=5)
        ttk.Button(frame_conn, text="Arm", command=self.arm).pack(side=tk.LEFT, padx=5)

        # 最新一条响应的结果码（由 handle_frame 更新）。
        self.lbl_result = ttk.Label(frame_conn, text="Result: --")
        self.lbl_result.pack(side=tk.LEFT, padx=10)

        # 2. 中部区域容器
        frame_mid = tk.Frame(self.root)
        frame_mid.pack(fill=tk.BOTH, expand=True, padx=5, pady=5)

        # 2.1 左侧：PID 调节
        frame_pid = ttk.LabelFrame(frame_mid, text="PID Parameters")
        frame_pid.pack(side=tk.LEFT, fill=tk.Y, padx=5)

        self.vars_pid = {}
        for key, default in [('Kp', 1.5), ('Ki', 0.5), ('Kd', 0.1)]:
            f = tk.Frame(frame_pid)
            f.pack(fill=tk.X, pady=5)
            ttk.Label(f, text=key, width=3).pack(side=tk.LEFT)

            var = tk.DoubleVar(value=default)
            self.vars_pid[key] = var

            s = ttk.Scale(f, from_=0, to=10, variable=var, orient=tk.HORIZONTAL, length=120)
            s.pack(side=tk.LEFT, padx=5)

            e = ttk.Entry(f, textvariable=var, width=5)
            e.pack(side=tk.LEFT)

        ttk.Button(frame_pid, text="Update PID", command=self.send_pid).pack(pady=10)

        # 编码器闭环速度环：独立的 Kp/Ki/Kd、开关与满速脉冲量程。三条命令
        # 权限均为“未武装或 Link”；armed 且非 Link 时固件返回 BUSY。
        ttk.Separator(frame_pid, orient=tk.HORIZONTAL).pack(fill=tk.X, pady=8)
        ttk.Label(frame_pid, text="Encoder Speed Loop", font=("Arial", 10, "bold")).pack(pady=2)
        self.vars_speed = {}
        for key, default in [('Kp', 0.5), ('Ki', 0.8), ('Kd', 0.0)]:
            f = tk.Frame(frame_pid)
            f.pack(fill=tk.X, pady=3)
            ttk.Label(f, text=key, width=3).pack(side=tk.LEFT)
            var = tk.DoubleVar(value=default)
            self.vars_speed[key] = var
            s = ttk.Scale(f, from_=0, to=10, variable=var, orient=tk.HORIZONTAL, length=120)
            s.pack(side=tk.LEFT, padx=5)
            e = ttk.Entry(f, textvariable=var, width=5)
            e.pack(side=tk.LEFT)
        ttk.Button(frame_pid, text="Update Speed PID", command=self.send_speed_pid).pack(pady=4)

        self.var_closed = tk.BooleanVar(value=True)
        ttk.Checkbutton(frame_pid, text="Closed loop", variable=self.var_closed,
                        command=self.send_closed_loop).pack(anchor=tk.W, padx=5)

        f_mp = tk.Frame(frame_pid)
        f_mp.pack(fill=tk.X, pady=4)
        ttk.Label(f_mp, text="MaxPulses L/R").pack(side=tk.LEFT)
        self.var_max_l = tk.IntVar(value=370)
        self.var_max_r = tk.IntVar(value=370)
        tk.Entry(f_mp, textvariable=self.var_max_l, width=6).pack(side=tk.LEFT, padx=2)
        tk.Entry(f_mp, textvariable=self.var_max_r, width=6).pack(side=tk.LEFT, padx=2)
        ttk.Button(frame_pid, text="Set Max Pulses", command=self.send_max_pulses).pack(pady=4)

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

        self.ani = animation.FuncAnimation(self.fig, self.update_plot, interval=100, blit=False, cache_frame_data=False)

    def get_ports(self):
        """列出系统串口，并保证 /dev/rfcomm0（蓝牙绑定口）始终可选。"""
        ports = [p.device for p in serial.tools.list_ports.comports()]
        if "/dev/rfcomm0" not in ports:
            ports.append("/dev/rfcomm0")
        return ports

    def refresh_ports(self):
        """重新枚举串口并刷新下拉框。"""
        self.combo_port['values'] = self.get_ports()

    def toggle_connect(self):
        """连接/断开串口。连接时重置 Decoder 与 seq，并启动 daemon 读线程。"""
        if not self.is_connected:
            try:
                port = self.combo_port.get()
                baud = int(self.entry_baud.get())
                self.ser = serial.Serial(port, baud, timeout=0.1)
                self.is_connected = True
                self.btn_connect.config(text="Disconnect")
                # 新连接从零开始：清空解码缓冲与序号，避免带入上一次的半帧。
                self.decoder = proto.Decoder()
                self.seq = 0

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
        """编码并发送一帧 TypeReq；未连接直接返回。

        不等待/匹配响应（响应由 read_loop 统一处理，结果码显示在 Result
        标签），seq 每发一帧自增一次；编码失败只打印，不打断界面。
        """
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
            # 写失败视为链路断开，让读线程自然退出。
            self.is_connected = False
            self.btn_connect.config(text="Connect")

    def send_pid(self):
        """把界面浮点增益 ×1000 取整，以大端 int16×3 发 Chassis.SetPID。

        权限：未武装或 Link 时受理；armed 且非 Link 会得到 BUSY。
        """
        kp = int(self.vars_pid['Kp'].get() * 1000)
        ki = int(self.vars_pid['Ki'].get() * 1000)
        kd = int(self.vars_pid['Kd'].get() * 1000)

        # Chassis.SetPID：三个大端 int16，增益已 ×1000（Kp=1.5 → 1500）。
        payload = struct.pack('>hhh', kp, ki, kd)
        self.send_packet(proto.DEV_CHASSIS, proto.CMD_CHASSIS_SET_PID, payload)
        print(f"Sent PID: P={kp} I={ki} D={kd}")

    def send_speed_pid(self):
        """发送编码器速度环 Kp/Ki/Kd（×1000）；仅未武装或 Link 受理。"""
        kp = int(self.vars_speed['Kp'].get() * 1000)
        ki = int(self.vars_speed['Ki'].get() * 1000)
        kd = int(self.vars_speed['Kd'].get() * 1000)
        try:
            payload = proto.speed_pid_payload(kp, ki, kd)
        except ValueError as e:
            messagebox.showerror("Speed PID", str(e))
            return
        self.send_packet(proto.DEV_CHASSIS, proto.CMD_CHASSIS_SET_SPEED_PID, payload)
        print(f"Sent Speed PID: P={kp} I={ki} D={kd}")

    def send_closed_loop(self):
        """切换编码器闭/开环：1=闭环，0=目标直通 PWM。"""
        enabled = bool(self.var_closed.get())
        self.send_packet(proto.DEV_CHASSIS, proto.CMD_CHASSIS_SET_CLOSED_LOOP,
                         proto.closed_loop_payload(enabled))
        print(f"Closed loop: {enabled}")

    def send_max_pulses(self):
        """发送左右轮满速 50ms 脉冲量程（必须实车标定）。"""
        try:
            payload = proto.max_pulses_payload(int(self.var_max_l.get()),
                                                int(self.var_max_r.get()))
        except (ValueError, tk.TclError) as e:
            messagebox.showerror("Max Pulses", str(e))
            return
        self.send_packet(proto.DEV_CHASSIS, proto.CMD_CHASSIS_SET_MAX_PULSES, payload)
        print(f"MaxPulses: L={self.var_max_l.get()} R={self.var_max_r.get()}")

    def link_and_arm(self):
        """Link+Arm 一键：先发 System.SetMode(MODE_LINK)，紧接着发
        System.SetReady(1)。

        固件只有 Drive/Wheel、SetMode(Link)、SetReady(true) 刷新 Link
        心跳，且 disarmed Link 也会在 LinkTimeoutMs（默认 500ms）后超时
        退出；分两次点击容易落在超时窗口内，因此一次点击背靠背发送。
        单独 Arm 按钮仍可用于 Stop 后重新武装（Link 保持不变）。
        """
        self.send_packet(proto.DEV_SYSTEM, proto.CMD_SYSTEM_SET_MODE,
                         bytes([proto.MODE_LINK]))
        self.send_packet(proto.DEV_SYSTEM, proto.CMD_SYSTEM_SET_READY, b"\x01")

    def arm(self):
        """重新武装：System.SetReady(1)，仅 Link 模式内被固件受理。

        首次连接请用 Link+Arm；本按钮用于 Stop 后 Link 仍保持时再次武装。
        未进入 Link 时固件返回 NOT_ARMED，结果码会显示在连接栏。STOP 随时
        可停车并解除武装。
        """
        self.send_packet(proto.DEV_SYSTEM, proto.CMD_SYSTEM_SET_READY, b"\x01")

    def on_speed_change(self, val):
        """速度滑杆回调：左右轮同速，以 int8×2 发 Chassis.SetWheel。

        该命令只在 Link 且已武装时被固件受理；未满足前提时电机不动。
        """
        speed = int(float(val))
        self.target_speed = speed

        if self.lbl_speed is not None:
            self.lbl_speed.config(text=f"Speed: {speed}%")

        # 左右轮速度一致（Chassis.SetWheel：两个 int8 百分比）。
        payload = struct.pack('>bb', speed, speed)
        self.send_packet(proto.DEV_CHASSIS, proto.CMD_CHASSIS_WHEEL, payload)

    def emergency_stop(self):
        """急停：滑杆归零并发 System.Stop（永远受理，固件停车并 disarm）。"""
        self.scale_speed.set(0)
        self.target_speed = 0
        if self.lbl_speed is not None:
            self.lbl_speed.config(text="Speed: 0%")
        self.send_packet(proto.DEV_SYSTEM, proto.CMD_SYSTEM_STOP)

    # --- 舵机控制逻辑 (预留) ---
    def move_servo(self, direction):
        """舵机十字键：每次 10°，角度夹在 0..180。

        H（水平）发 Steering.SetAngle，V（垂直）发 Sonar.SetServoAngle；
        两者载荷都是一个 u8 角度，权限为未武装或 Link。
        """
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

        # 通道 0 = 前轮转向舵机 (Steering.SetAngle)，通道 1 = 声波舵机
        # (Sonar.SetServoAngle)。载荷都是一个 u8 角度。
        self.send_packet(proto.DEV_STEERING, proto.CMD_STEERING_ANGLE,
                         bytes([self.servo_h_angle]))
        self.send_packet(proto.DEV_SONAR, proto.CMD_SONAR_SET_SERVO,
                         bytes([self.servo_v_angle]))

        print(f"Servo: H={self.servo_h_angle} V={self.servo_v_angle}")

    def read_loop(self):
        """后台接收线程：有多少读多少，整块喂给 Decoder；出错即标记断开。"""
        while self.is_connected:
            try:
                if self.ser.in_waiting:
                    chunk = self.ser.read(self.ser.in_waiting)
                    for frame in self.decoder.feed(chunk):
                        self.handle_frame(frame)
                else:
                    # 无数据时小睡，避免空转占满 CPU。
                    time.sleep(0.01)
            except Exception as e:
                print(f"Read error: {e}")
                self.is_connected = False
                break

    def handle_frame(self, frame):
        """处理响应结果码与 System.Telemetry 事件，其他事件忽略。

        TypeRsp 的 payload[0] 是结果码，映射成名称后显示在 Result 标签；
        不匹配请求、不等待响应，只展示最新一条。遥测照旧刷新标签/波形。
        """
        if frame.type == proto.TYPE_RSP:
            if frame.payload:
                code = frame.payload[0]
                text = "Result: " + proto.RESULT_NAMES.get(
                    code, f"UNKNOWN({code})")
            else:
                text = "Result: (empty)"
            # 收包线程不能直接改 Tk 控件，用 after(0) 投递到主线程。
            self.root.after(0, self.update_result_label, text)
            return

        if frame.type == proto.TYPE_EVT and frame.dev == proto.DEV_SYSTEM \
                and frame.cmd == proto.CMD_EVT_TELEMETRY:
            tel = proto.decode_telemetry(frame)
            if tel is not None:
                self.parse_telemetry(tel)

    def update_result_label(self, text):
        """在主线程刷新 Result 标签（由 root.after 调度）。"""
        self.lbl_result.config(text=text)

    def parse_telemetry(self, tel):
        """把 16 字节遥测映射到界面与波形。

        距离 0xFFFF 表示无效，界面显示 0；IR 位图低两位分别代表左/右；
        enc_l/enc_r 是编码器 counts/s，直接作为波形速度值。
        """
        # 遥测载荷布局见 pkg/protocol/telemetry.go 与 protocol.py 的 Telemetry。
        dist_ult = tel.distance_mm if tel.distance_valid else 0
        speed_l = tel.enc_l
        speed_r = tel.enc_r

        ir_left = (tel.ir_mask & 1) != 0
        ir_right = (tel.ir_mask & 2) != 0

        # 收包线程不能直接改 Tk 控件，用 after(0) 投递到主线程。
        self.root.after(0, self.update_ui_labels, dist_ult, speed_l, speed_r, ir_left, ir_right)

        self.data_l.append(speed_l)
        self.data_r.append(speed_r)
        # 目标线按“100% ≈ 60 counts/s”的粗略换算对齐到速度量纲，仅作参考。
        self.data_target.append(abs(self.target_speed) * 0.6)

    def update_ui_labels(self, dist, sl, sr, irl, irr):
        """在主线程刷新距离/左右轮速度/IR 标签（由 root.after 调度）。"""
        self.lbl_dist.config(text=f"Ultrasonic:\n{dist} mm")
        self.lbl_real_speed.config(text=f"Motor Speed:\nL: {sl}\nR: {sr}")

        ir_text = "OK"
        fg_color = "green"
        if irl or irr:
            ir_text = f"BLOCK\n(L:{int(irl)} R:{int(irr)})"
            fg_color = "red"

        self.lbl_ir.config(text=f"IR Sensors:\n{ir_text}", foreground=fg_color)

    def update_plot(self, frame):
        """matplotlib 动画回调：画左右轮速度与目标线，Y 轴随最大值扩展。"""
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
    root = tk.Tk()
    app = PIDTunerApp(root)
    root.mainloop()