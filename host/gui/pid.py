"""STM32 智能车 PID 调参上位机（Tkinter GUI，垂直速度滑块版本）。

与 ui.py 使用同一套串口协议，界面布局不同：PID 参数默认原始整型系数
Kp=300 / Ki=0 / Kd=800，速度用垂直滑块控制，另有 STOP/RESET 按钮。

线程模型：Tk 主循环负责控件；后台 daemon 线程持续读串口并解析帧，
标签更新经 root.after(0, ...) 投递回主线程；FuncAnimation 每 100ms
刷新速度曲线。

Link 模式约定：速度滑块属于“上位机 Link”模式（mode=3）。仅当用户显式调速
（0→非 0，或 PS2 接管后再次调速）才发送 SetMode(3)；200ms 保活定时器只在
target_speed != 0 且 link_engaged 时补发 SetWheel；收到 RESULT_NOT_READY
时解除 link_engaged（PS2 已接管），避免覆盖 PS2 按键/停车。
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
    Parser, encode_request, decode_telemetry,
    DEV_SYSTEM, DEV_CHASSIS,
    CMD_SYSTEM_RESET, CMD_SYSTEM_SET_MODE, CMD_CHASSIS_SET_WHEEL, CMD_CHASSIS_SET_PID,
    CMD_CHASSIS_STOP, TYPE_RSP, TYPE_EVT, EVT_TELEMETRY, RESULT_OK, RESULT_NOT_READY,
)

class PIDTunerApp:
    """应用主类：持有串口、协议解析器、Link 状态与绘图数据。"""

    def __init__(self, root):
        """初始化状态并搭建界面；此时尚未连接串口。"""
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

        # 协议解析器与请求序号：序号用于把 RSP 与请求配对（uint8 回绕）。
        self.parser = Parser()
        self.seq = 0

        # 数据缓存 (用于绘图)
        self.max_points = 200
        self.data_l = deque([0]*self.max_points, maxlen=self.max_points)
        self.data_r = deque([0]*self.max_points, maxlen=self.max_points)
        self.data_target = deque([0]*self.max_points, maxlen=self.max_points)

        # 当前状态
        self.target_speed = 0

        # Link 保活状态：只有用户显式调速进入 Link 后才发送 SetWheel，
        # 避免每 200ms 重发 SetMode(3) 覆盖 PS2 模式键/停车。
        self.link_engaged = False
        self.link_after_id = None

        self.setup_ui()

    def setup_ui(self):
        """搭建界面：连接栏、PID 面板、速度控制、遥测显示与曲线。"""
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

        frame_pid = ttk.LabelFrame(frame_mid, text="PID Parameters")
        frame_pid.pack(side=tk.LEFT, fill=tk.Y, padx=5)

        # Kp, Ki, Kd Widgets
        # 默认值为固件约定的原始整型系数（非归一化浮点）：300/0/800。
        self.vars_pid = {}
        for key, default in [('Kp', 300), ('Ki', 0), ('Kd', 800)]:
            f = tk.Frame(frame_pid)
            f.pack(fill=tk.X, pady=5)
            ttk.Label(f, text=key, width=4).pack(side=tk.LEFT)

            var = tk.DoubleVar(value=default)
            self.vars_pid[key] = var

            # Slider
            s = ttk.Scale(f, from_=0, to=1000, variable=var, orient=tk.HORIZONTAL, length=150)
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

        ttk.Button(frame_ctrl, text="RESET (Space)", command=self.emergency_reset).pack(pady=10)
        # 注意：<space> 被重复 bind 且未用 "+" 追加，后一次绑定覆盖前一次，
        # 因此空格键实际触发 emergency_reset 而不是 emergency_stop。
        self.root.bind('<space>', lambda e: self.emergency_reset())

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
        """列出系统串口设备。"""
        return [p.device for p in serial.tools.list_ports.comports()]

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

                # 启动读取线程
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

    def send_packet(self, cmd, payload=b""):
        """向底盘设备（DEV_CHASSIS）发送一条请求；seq 每次自增（uint8 回绕）。

        未连接时静默丢弃；写失败视为链路断开，同时解除 Link 状态。
        """
        if not self.is_connected or not self.ser:
            return
        self.seq = (self.seq + 1) & 0xFF
        try:
            self.ser.write(encode_request(DEV_CHASSIS, cmd, self.seq, payload))
        except Exception:
            self.is_connected = False
            self.link_engaged = False
            self.btn_connect.config(text="Connect")

    def send_system(self, cmd, payload=b""):
        """向系统设备（DEV_SYSTEM）发送一条请求（如 SetMode/Reset）。"""
        if not self.is_connected or not self.ser:
            return
        self.seq = (self.seq + 1) & 0xFF
        try:
            self.ser.write(encode_request(DEV_SYSTEM, cmd, self.seq, payload))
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
            self.send_packet(CMD_CHASSIS_SET_WHEEL,
                             struct.pack('>bb', self.target_speed, self.target_speed))
        self.link_after_id = self.root.after(200, self.link_tick)

    def send_pid(self):
        """把 PID 面板的三个原始系数打包为 >hhh（大端 int16）下发 SetPID。"""
        kp = int(self.vars_pid['Kp'].get())
        ki = int(self.vars_pid['Ki'].get())
        kd = int(self.vars_pid['Kd'].get())
        self.send_packet(CMD_CHASSIS_SET_PID, struct.pack('>hhh', kp, ki, kd))
        print(f"Sent PID: P={kp} I={ki} D={kd}")

    def on_speed_change(self, val):
        """垂直速度滑块回调：更新目标速度，必要时显式进入 Link 模式。

        仅当速度由 0 变为非 0，或 PS2 接管（link_engaged 已被
        RESULT_NOT_READY 清除）后用户再次调速时发送 SetMode(3)；
        速度归零会解除 link_engaged。随后立即下发一次左右轮速度。
        """
        speed = int(float(val))
        prev_speed = self.target_speed
        self.target_speed = speed
        self.lbl_speed.config(text=f"Speed: {speed}%")
        if speed:
            # 仅在速度 0→非 0，或 PS2 接管（link_engaged 已被 NotReady 清除）
            # 后用户再次调速时显式进入 Link。
            if not self.link_engaged or prev_speed == 0:
                self.send_system(CMD_SYSTEM_SET_MODE, b"\x03")
                self.link_engaged = True
        else:
            self.link_engaged = False
        self.send_packet(CMD_CHASSIS_SET_WHEEL, struct.pack('>bb', speed, speed))

    def emergency_stop(self):
        """急停：滑块归零、解除 Link 状态并发送底盘 STOP。"""
        self.scale_speed.set(0)
        self.target_speed = 0
        self.link_engaged = False
        self.lbl_speed.config(text="Speed: 0%")
        self.send_packet(CMD_CHASSIS_STOP)

    def emergency_reset(self):
        """复位：滑块归零、解除 Link 状态并向系统设备发送 Reset。"""
        self.scale_speed.set(0)
        self.target_speed = 0
        self.link_engaged = False
        self.lbl_speed.config(text="Speed: 0%")
        self.send_system(CMD_SYSTEM_RESET)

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
        曲线 deque 追加左/右轮速，目标曲线按 0.6 经验系数把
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
        """在主线程刷新距离、左右轮速与红外遮挡标签。"""
        self.lbl_dist.config(text=f"Ultrasonic: {dist} mm")
        self.lbl_real_speed.config(text=f"L: {sl}  R: {sr}")
        ir_text = "L: " + ("BLOCK" if irl else "---") + "  R: " + ("BLOCK" if irr else "---")
        self.lbl_ir.config(text=f"IR Sensors: {ir_text}")

    def update_plot(self, frame):
        """FuncAnimation 每 100ms 调用的曲线刷新（Tk 主线程）。

        断连时不更新；写入左/右/目标三条曲线，X 轴随样本数扩展，
        Y 轴下限保持 100 并按当前峰值动态放大。
        """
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
    # Tk 主循环：控件回调与 matplotlib 动画回调都在此线程执行。
    root = tk.Tk()
    app = PIDTunerApp(root)
    root.mainloop()