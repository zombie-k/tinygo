"""PID 调参 GUI（Tk + matplotlib）：使用 protocol.py 帧格式。

默认端口 /dev/rfcomm0 @115200。数据流与 ui.py 相同：

    UI 线程 send_packet 编码请求（seq 自增，不等待响应）
      → 后台 read_loop 读串口字节
      → Decoder 增量拆帧
      → handle_frame 处理 TypeRsp 结果码与 System.Telemetry 事件
      → root.after 刷新结果标签/遥测标签与波形

权限前提（固件裁决）：驱动（SetWheel）需先进入 Link 并 arm。连接栏的
"Link+Arm" 单键背靠背发送 System.SetMode(MODE_LINK) 与
System.SetReady(1)，避免 disarmed Link 的 500ms 超时窗口；单独的 Arm
按钮用于重新武装。SetPID/SetAngle 在未武装或 Link 时受理；System.Stop
永远受理；DISARM 发 System.SetReady(0)，任何状态都接受。Link 心跳只由
Drive/Wheel、SetMode(Link)、SetReady(true) 刷新，Ping/Status/调参帧不
保活。响应首字节的结果码显示在连接栏 Result 标签，只展示最新一条，
不等待/匹配响应。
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
    """PID 调参窗口：串口连接、控件状态、后台收包与波形刷新。

    回调在 Tk 主线程执行；收包线程只解析遥测，界面更新通过 root.after
    投递回主线程。
    """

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
        """搭建连接栏（含 Link+Arm/单独 Arm 与结果码）、PID 滑杆、速度控制、
        遥测标签和底部波形图。"""
        # 1. 顶部：串口连接与系统级控制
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

        # 系统级控制：Link+Arm 一键进入并武装；Arm 用于重新武装；
        # STOP/DISARM（下方速度控制区）始终可用。
        ttk.Button(frame_conn, text="Link+Arm", command=self.link_and_arm).pack(side=tk.LEFT, padx=5)
        ttk.Button(frame_conn, text="Arm", command=self.arm).pack(side=tk.LEFT, padx=5)

        # 最新一条响应的结果码（由 handle_frame 更新）。
        self.lbl_result = ttk.Label(frame_conn, text="Result: --")
        self.lbl_result.pack(side=tk.LEFT, padx=10)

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

        # 编码器闭环速度环：独立参数，不与上面的循迹 PID 混用。
        ttk.Separator(frame_pid, orient=tk.HORIZONTAL).pack(fill=tk.X, pady=8)
        ttk.Label(frame_pid, text="Encoder Speed Loop", font=("Arial", 10, "bold")).pack(pady=2)
        self.vars_speed = {}
        for key, default in [('Kp', 0.5), ('Ki', 0.8), ('Kd', 0.0)]:
            f = tk.Frame(frame_pid)
            f.pack(fill=tk.X, pady=3)
            ttk.Label(f, text=key, width=4).pack(side=tk.LEFT)
            var = tk.DoubleVar(value=default)
            self.vars_speed[key] = var
            s = ttk.Scale(f, from_=0, to=10, variable=var, orient=tk.HORIZONTAL, length=150)
            s.pack(side=tk.LEFT, padx=5)
            e = ttk.Entry(f, textvariable=var, width=6)
            e.pack(side=tk.LEFT)
        self.btn_send_speed_pid = ttk.Button(frame_pid, text="Update Speed PID",
                                            command=self.send_speed_pid)
        self.btn_send_speed_pid.pack(pady=4)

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
        """枚举系统串口设备名。"""
        return [p.device for p in serial.tools.list_ports.comports()]

    def refresh_ports(self):
        """重新枚举串口并刷新下拉框。"""
        self.combo_port['values'] = self.get_ports()

    def toggle_connect(self):
        """连接/断开串口。连接时重置 Decoder/seq，并启动 daemon 读线程。"""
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
        """编码并发送一帧 TypeReq；未连接直接返回。

        不等待/匹配响应，seq 每帧自增；编码失败只打印，不打断界面。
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
        # 浮点增益 ×1000 后转 int16（struct 的 h 是有符号 16 位，不是 int32）。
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
        未进入 Link 时固件返回 NOT_ARMED，结果码显示在连接栏。STOP/DISARM
        随时可解除武装。
        """
        self.send_packet(proto.DEV_SYSTEM, proto.CMD_SYSTEM_SET_READY, b"\x01")

    def on_speed_change(self, val):
        """速度滑杆回调：左右轮同速，以 int8×2 发 Chassis.SetWheel。

        仅 Link 且已武装时固件才受理；否则电机不动。
        """
        speed = int(float(val))
        self.target_speed = speed # 用于绘图参考
        self.lbl_speed.config(text=f"Speed: {speed}%")

        # Chassis.SetWheel：两个 int8 百分比。
        payload = struct.pack('>bb', speed, speed)
        self.send_packet(proto.DEV_CHASSIS, proto.CMD_CHASSIS_WHEEL, payload)

    def emergency_stop(self):
        """急停：滑杆归零并发 System.Stop（永远受理，固件停车并 disarm）。"""
        self.scale_speed.set(0)
        self.target_speed = 0
        self.lbl_speed.config(text="Speed: 0%")
        self.send_packet(proto.DEV_SYSTEM, proto.CMD_SYSTEM_STOP)

    def emergency_reset(self):
        """DISARM：发 System.SetReady(0) 有序解除武装。

        System.Reset 在本版固件不支持（会返回 UNSUPPORTED），因此用
        SetReady(false)；该命令在任何状态都被接受。
        """
        self.scale_speed.set(0)
        self.target_speed = 0
        self.lbl_speed.config(text="Speed: 0%")
        self.send_packet(proto.DEV_SYSTEM, proto.CMD_SYSTEM_SET_READY, b'\x00')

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

        # 更新绘图数据
        self.data_l.append(speed_l)
        self.data_r.append(speed_r)

        # 目标速度换算成脉冲数才能与编码器曲线对齐；这里按 100% ≈ 60
        # counts/s 粗略模拟（仅作参考线）。
        self.data_target.append(abs(self.target_speed) * 0.6)

    def update_ui_labels(self, dist, sl, sr, irl, irr):
        """在主线程刷新距离/左右轮速度/IR 标签（由 root.after 调度）。"""
        self.lbl_dist.config(text=f"Ultrasonic: {dist} mm")
        self.lbl_real_speed.config(text=f"L: {sl}  R: {sr}")
        ir_text = "L: " + ("BLOCK" if irl else "---") + "  R: " + ("BLOCK" if irr else "---")
        self.lbl_ir.config(text=f"IR Sensors: {ir_text}")

    def update_plot(self, frame):
        """matplotlib 动画回调：画左右轮速度与目标线，Y 轴随最大值扩展。"""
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