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

# --- 协议常量 ---
HEADER = b'\x55\xAB'
TAIL = b'\xED'
PACKET_LEN = 22

MAGIC0 = 0x55
MAGIC1 = 0xAA
EOF = 0xED
DEV_SERVO = 0x01           # 替换为 ioctrl.DevServo
SERVO_CMD_SET_ANGLE = 0x01 # 替换为 ioctrl.ServoCmdSetAngle

# 设备类型
CMD_SERVO = 0x01 # 假设 DevServo 为 0x01
CMD_MOTOR = 0x02

# 电机指令
CMD_MOTOR_SET_SPEED = 0x01
CMD_MOTOR_STOP      = 0x02
CMD_MOTOR_SET_PID   = 0x03

# 舵机指令 (预留)
CMD_SERVO_SET_ANGLE = 0x01

class PIDTunerApp:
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
        ports = [p.device for p in serial.tools.list_ports.comports()]
        if "/dev/rfcomm0" not in ports:
            ports.append("/dev/rfcomm0")
        return ports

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

                self.read_thread = threading.Thread(target=self.read_loop, daemon=True)
                self.read_thread.start()

            except Exception as e:
                messagebox.showerror("Error", str(e))
        else:
            self.is_connected = False
            if self.ser:
                self.ser.close()
            self.btn_connect.config(text="Connect")

    def send_packet(self, dev_type, cmd, payload):
        if not self.is_connected or not self.ser:
            return

        pkt = bytearray(PACKET_LEN)
        pkt[0] = 0x55
        pkt[1] = 0xAA
        pkt[2] = dev_type
        pkt[3] = cmd

        if len(payload) > 16: payload = payload[:16]
        pkt[4:4+len(payload)] = payload

        xor = 0
        for i in range(2, 20):
            xor ^= pkt[i]
        pkt[20] = xor
        pkt[21] = 0xED

        try:
            self.ser.write(pkt)
        except:
            self.is_connected = False
            self.btn_connect.config(text="Connect")

    def send_pid(self):
        kp = int(self.vars_pid['Kp'].get() * 1000)
        ki = int(self.vars_pid['Ki'].get() * 1000)
        kd = int(self.vars_pid['Kd'].get() * 1000)

        payload = struct.pack('>iii', kp, ki, kd)
        self.send_packet(CMD_MOTOR, CMD_MOTOR_SET_PID, payload)
        print(f"Sent PID: P={kp} I={ki} D={kd}")

    def on_speed_change(self, val):
        speed = int(float(val))
        self.target_speed = speed

        if self.lbl_speed is not None:
            self.lbl_speed.config(text=f"Speed: {speed}%")

        # 左右轮速度一致
        payload = struct.pack('>hh', speed, speed)
        self.send_packet(CMD_MOTOR, CMD_MOTOR_SET_SPEED, payload)

    def emergency_stop(self):
        self.scale_speed.set(0)
        self.target_speed = 0
        if self.lbl_speed is not None:
            self.lbl_speed.config(text="Speed: 0%")
        self.send_packet(CMD_MOTOR, CMD_MOTOR_STOP, b'\x00'*4)

    # --- 舵机控制逻辑 (预留) ---
    def move_servo(self, direction):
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

        # 发送指令 (Payload: [Channel 4B][Angle 4B] or [H_Angle 2B][V_Angle 2B])
        # 这里假设直接发两个角度: H (Channel 0), V (Channel 1)
        # 你可以根据实际协议调整
        # 例如: 发送 Channel 0 的角度
        payload = struct.pack('>II', 0, self.servo_h_angle)

        self.send_packet(DEV_SERVO, SERVO_CMD_SET_ANGLE, payload)

        print(f"Servo: H={self.servo_h_angle} V={self.servo_v_angle}")

    def read_loop(self):
        buffer = bytearray()
        while self.is_connected:
            try:
                if self.ser.in_waiting:
                    chunk = self.ser.read(self.ser.in_waiting)
                    buffer.extend(chunk)
                    print(buffer)

                    while len(buffer) >= PACKET_LEN:
                        if buffer[0:2] != HEADER:
                            buffer.pop(0)
                            continue
                        if buffer[PACKET_LEN-1] != TAIL[0]:
                            buffer.pop(0)
                            buffer.pop(0)
                            continue

                        packet = buffer[:PACKET_LEN]
                        buffer = buffer[PACKET_LEN:]
                        self.parse_telemetry(packet)
                else:
                    time.sleep(0.01)
            except Exception as e:
                print(f"Read error: {e}")
                self.is_connected = False
                break

    def parse_telemetry(self, pkt):
        payload = pkt[4:20]

        dist_ult = struct.unpack('>H', payload[0:2])[0]
        speed_l = struct.unpack('>H', payload[4:6])[0]
        speed_r = struct.unpack('>H', payload[6:8])[0]
        mask = struct.unpack('>I', payload[8:12])[0]

        ir_left = (mask & 1) != 0
        ir_right = (mask & 2) != 0

        self.root.after(0, self.update_ui_labels, dist_ult, speed_l, speed_r, ir_left, ir_right)

        self.data_l.append(speed_l)
        self.data_r.append(speed_r)
        self.data_target.append(abs(self.target_speed) * 0.6)

    def update_ui_labels(self, dist, sl, sr, irl, irr):
        self.lbl_dist.config(text=f"Ultrasonic:\n{dist} mm")
        self.lbl_real_speed.config(text=f"Motor Speed:\nL: {sl}\nR: {sr}")

        ir_text = "OK"
        fg_color = "green"
        if irl or irr:
            ir_text = f"BLOCK\n(L:{int(irl)} R:{int(irr)})"
            fg_color = "red"

        self.lbl_ir.config(text=f"IR Sensors:\n{ir_text}", foreground=fg_color)

    def update_plot(self, frame):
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