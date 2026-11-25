"""TinyGo STM32 双车 Tkinter 上位机。

================================================================================
界面布局（先看这里）
================================================================================
┌──────────────────┬─────────────────────────────────────────────────────────┐
│ 连接             │ [驾驶] [调参] [舵机/传感器] [监视/日志] [曲线]          │
│  串口/刷新/连接  │                                                         │
├──────────────────┤ 驾驶：油门/转向/左右轮/Level，UART Link 开关，模式/Armed │
│ 状态             │ 调参：循迹 PID、速度环 PID、闭环、最大脉冲、遥测开关     │
│  模式/Armed/PS2  │ 舵机：转向角度/脉宽/回中，超声波云台、读传感器            │
│  Link/距离/速度  │ 监视：TX/RX 帧、结果码、日志、CSV                        │
│  偏航            │ 曲线：速度 L/R、距离、偏航滚动 60s                       │
├──────────────────┤                                                         │
│ TX/RX/ERR 统计   │                                                         │
│ [急停 STOP]      │                                                         │
└──────────────────┴─────────────────────────────────────────────────────────┘
================================================================================
线程与数据流
================================================================================
Tk 主线程：
  滑杆/按钮 ──> client.send() ──> 串口写 ──> TX 事件入队
  _poll() 每 50ms：drain() 事件 → 更新标签/曲线/CSV/日志
  UART 驾驶开启时：每 150ms 发送 SetDrive/SetWheel（Link 500ms 超时）

读线程（client.py）：
  serial.read() → Parser.feed_ex() → 完整帧(rx) / 非协议字节(raw) → events

安全状态机：
  连接 + 显式 Link + Armed → 允许发驱动
  ResultNotArmed / 遥测离开 Link / 断线 / 急停 → 退出 UART 驾驶并停车
================================================================================
驾驶安全：
  * UART 驾驶必须显式进入 Link（`SetMode(3)` + `SetReady(1)`）；
  * 每 150ms 用 `SetDrive`/`SetWheel` 续期（固件 Link 超时 500ms）；
  * 收到 `ResultNotArmed`、遥测模式离开 Link、断线或急停时自动退出；
  * 任何时刻都可以用红色急停发送 `Chassis.Stop`。
调参/舵机/传感器命令都是显式按钮；参数是否掉电保存取决于固件
`config.go`，本程序只影响当前开机周期。
"""
from __future__ import annotations

import csv
import json
import os
import struct
import sys
import time
import tkinter as tk
from collections import deque
from pathlib import Path
from tkinter import ttk, messagebox, filedialog

import matplotlib

matplotlib.use("TkAgg")
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure

import protocol as proto
from client import SerialClient

SETTINGS_PATH = Path.home() / ".tinygo_car_ui.json"
MODE_NAMES = {0: "Manual", 1: "Line", 2: "Auto", 3: "Link"}
RESULT_NAMES = {
    0: "OK", 1: "BAD_FRAME", 2: "UNKNOWN_CMD", 3: "BAD_PARAM",
    4: "BUSY", 5: "NOT_ARMED", 6: "UNSUPPORTED",
}
DEFAULT_SETTINGS = {
    "port": "",
    "baud": 115200,
    "line_pid": [300, 0, 800],
    "speed_pid": [500, 800, 0],
    "max_pulses": [370, 370],
    "closed_loop": True,
    "level": 0,
    "telemetry_enabled": True,
}

# 系统 Python（带 Xft）下直接钉 Noto；conda 无 Xft 时由 main.py 切换解释器。
_UI_FONT_FAMILY = "Noto Sans CJK SC"
_UI_FONT_SIZE_DEFAULT = 14
_TK_NAMED_FONTS = (
    "TkDefaultFont",
    "TkTextFont",
    "TkFixedFont",
    "TkMenuFont",
    "TkHeadingFont",
    "TkCaptionFont",
    "TkSmallCaptionFont",
    "TkIconFont",
    "TkTooltipFont",
)


class CarApp(tk.Tk):
    """主窗口：连接、驾驶、调参、舵机/传感器、日志和曲线。"""

    def __init__(self, initial_port: str = "", initial_baud: int = 115200) -> None:
        super().__init__()
        self.title("TinyGo STM32 双车上位机")
        self.geometry("1240x800")
        self.minsize(1080, 700)
        self._ui_font_family, self._ui_font_size = self._configure_ui_fonts()

        self.settings = self._load_settings()
        self.client = SerialClient()
        self.uart_drive = False
        self.wheel_mode = False
        self._last_drive = 0.0
        self._drive_enabled_at = 0.0
        self._pending: dict[int, str] = {}
        self._csv_file = None
        self._csv_writer = None
        self._log_lines = 0
        self.telemetry: dict = {}

        # 绘图缓存：最多 600 个遥测样本（默认 60s @ 10Hz）。
        self._plot_t = deque(maxlen=600)
        self._plot_speed_l = deque(maxlen=600)
        self._plot_speed_r = deque(maxlen=600)
        self._plot_dist = deque(maxlen=600)
        self._plot_yaw = deque(maxlen=600)
        self._plot_t0 = time.monotonic()

        self._build_vars()
        self._build_ui()
        self._apply_settings_to_ui()
        self._bind_keys()
        self.protocol("WM_DELETE_WINDOW", self._on_close)
        self.after(50, self._poll)
        self.after(200, self._update_plot)
        if initial_port:
            self.port_var.set(initial_port)
        self.baud_var.set(str(initial_baud))
        self.refresh_ports()

    def _configure_ui_fonts(self) -> tuple[str, int]:
        """钉 Noto + 字号；解释器切换由 main.py 负责，这里不再探测 fontconfig。"""
        family = os.environ.get("TINYGO_UI_FONT", "").strip() or _UI_FONT_FAMILY
        try:
            size = int(os.environ.get("TINYGO_UI_FONT_SIZE", "") or _UI_FONT_SIZE_DEFAULT)
        except ValueError:
            size = _UI_FONT_SIZE_DEFAULT
        size = max(8, min(28, size))

        for named in _TK_NAMED_FONTS:
            try:
                named_size = size + 1 if named in ("TkHeadingFont", "TkCaptionFont") else size
                if named == "TkFixedFont":
                    named_size = max(10, size - 1)
                self.tk.call("font", "configure", named, "-family", family, "-size", named_size)
            except tk.TclError:
                continue

        try:
            matplotlib.rcParams["font.family"] = "sans-serif"
            matplotlib.rcParams["font.sans-serif"] = [family, "DejaVu Sans"]
            matplotlib.rcParams["axes.unicode_minus"] = False
        except Exception:
            pass
        return family, size

    # --------------------------------------------------------------- 设置
    def _load_settings(self) -> dict:
        data = dict(DEFAULT_SETTINGS)
        try:
            if SETTINGS_PATH.exists():
                raw = json.loads(SETTINGS_PATH.read_text(encoding="utf-8"))
                if isinstance(raw, dict):
                    data.update(raw)
        except Exception:
            pass
        return data

    def _save_settings(self) -> None:
        def int_or(var, default):
            try:
                return int(float(var.get()))
            except Exception:
                return default

        data = {
            "port": self.port_var.get(),
            "baud": int_or(self.baud_var, 115200),
            "line_pid": [
                int_or(self.trk_kp_var, 300),
                int_or(self.trk_ki_var, 0),
                int_or(self.trk_kd_var, 800),
            ],
            "speed_pid": [
                int_or(self.spd_kp_var, 500),
                int_or(self.spd_ki_var, 800),
                int_or(self.spd_kd_var, 0),
            ],
            "max_pulses": [
                int_or(self.max_l_var, 370),
                int_or(self.max_r_var, 370),
            ],
            "closed_loop": bool(self.closed_loop_var.get()),
            "level": int_or(self.level_var, 0),
            "telemetry_enabled": bool(self.telemetry_enabled_var.get()),
        }
        try:
            SETTINGS_PATH.write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8")
        except Exception:
            pass

    # --------------------------------------------------------------- 控件变量
    def _build_vars(self) -> None:
        s = self.settings
        self.port_var = tk.StringVar(value=s.get("port", ""))
        self.baud_var = tk.StringVar(value=str(s.get("baud", 115200)))
        self.throttle_var = tk.DoubleVar(value=0)
        self.turn_var = tk.DoubleVar(value=0)
        self.wheel_l_var = tk.DoubleVar(value=0)
        self.wheel_r_var = tk.DoubleVar(value=0)
        self.level_var = tk.StringVar(value=str(s.get("level", 0)))
        self.uart_drive_var = tk.BooleanVar(value=False)
        self.wheel_mode_var = tk.BooleanVar(value=False)
        self.closed_loop_var = tk.BooleanVar(value=bool(s.get("closed_loop", True)))

        trk = list(s.get("line_pid", [300, 0, 800]))
        spd = list(s.get("speed_pid", [500, 800, 0]))
        mp = list(s.get("max_pulses", [370, 370]))
        self.trk_kp_var = tk.StringVar(value=str(trk[0]))
        self.trk_ki_var = tk.StringVar(value=str(trk[1]))
        self.trk_kd_var = tk.StringVar(value=str(trk[2]))
        self.spd_kp_var = tk.StringVar(value=str(spd[0]))
        self.spd_ki_var = tk.StringVar(value=str(spd[1]))
        self.spd_kd_var = tk.StringVar(value=str(spd[2]))
        self.max_l_var = tk.StringVar(value=str(mp[0]))
        self.max_r_var = tk.StringVar(value=str(mp[1]))
        self.telemetry_enabled_var = tk.BooleanVar(value=bool(s.get("telemetry_enabled", True)))

        self.steer_angle_var = tk.StringVar(value="90")
        self.steer_pulse_var = tk.StringVar(value="1500")
        self.sonar_angle_var = tk.StringVar(value="90")

        self.mode_text = tk.StringVar(value="--")
        self.ready_text = tk.StringVar(value="--")
        self.line_text = tk.StringVar(value="--")
        self.ps2_text = tk.StringVar(value="--")
        self.link_text = tk.StringVar(value="--")
        self.dist_text = tk.StringVar(value="--")
        self.speed_text = tk.StringVar(value="--")
        self.yaw_text = tk.StringVar(value="--")
        self.conn_text = tk.StringVar(value="未连接")
        self.stats_text = tk.StringVar(value="TX 0 / RX 0 / ERR 0")
        self.sonar_result = tk.StringVar(value="--")
        self.line_result = tk.StringVar(value="--")
        self.yaw_result = tk.StringVar(value="--")
        self.auto_scroll_var = tk.BooleanVar(value=True)
        self.plot_pause_var = tk.BooleanVar(value=False)

    def _apply_ttk_font(self, family: str, size: int) -> None:
        """theme_use 之后必须重钉，否则 clam 会丢掉前面的字体设置。"""
        try:
            style = ttk.Style(self)
            style.configure(".", font=(family, size))
            style.configure("TLabelframe.Label", font=(family, size))
            style.configure("TButton", font=(family, size))
            style.configure("TLabel", font=(family, size))
            style.configure("TCheckbutton", font=(family, size))
            style.configure("TRadiobutton", font=(family, size))
            style.configure("TNotebook.Tab", font=(family, size))
            style.configure("TEntry", font=(family, size))
            style.configure("TCombobox", font=(family, size))
            style.configure("TSpinbox", font=(family, size))
        except tk.TclError:
            pass

    # --------------------------------------------------------------- 界面
    def _build_ui(self) -> None:
        style = ttk.Style(self)
        try:
            style.theme_use("clam")
        except Exception:
            pass
        # clam 会重置字体；在此按已选 CJK family + 字号重钉。
        self._apply_ttk_font(self._ui_font_family, self._ui_font_size)
        self.columnconfigure(0, weight=0)
        self.columnconfigure(1, weight=1)
        self.rowconfigure(0, weight=1)

        self._build_sidebar()
        self.notebook = ttk.Notebook(self)
        self.notebook.grid(row=0, column=1, sticky="nsew", padx=(4, 8), pady=8)
        self._build_drive_tab()
        self._build_tuning_tab()
        self._build_servo_tab()
        self._build_monitor_tab()
        self._build_plot_tab()
        self._build_status_bar()

    def _build_sidebar(self) -> None:
        side = ttk.Frame(self, width=270)
        side.grid(row=0, column=0, sticky="ns", padx=8, pady=8)
        side.grid_propagate(False)

        conn = ttk.LabelFrame(side, text="连接")
        conn.pack(fill="x", pady=(0, 8))
        ttk.Label(conn, text="串口").grid(row=0, column=0, sticky="w", padx=6, pady=4)
        self.port_combo = ttk.Combobox(conn, textvariable=self.port_var, width=18, values=[])
        self.port_combo.grid(row=0, column=1, padx=4, pady=4)
        ttk.Button(conn, text="刷新", command=self.refresh_ports, width=5).grid(row=0, column=2, padx=2)
        ttk.Label(conn, text="波特率").grid(row=1, column=0, sticky="w", padx=6, pady=4)
        ttk.Entry(conn, textvariable=self.baud_var, width=10).grid(row=1, column=1, sticky="w", padx=4)
        self.connect_btn = ttk.Button(conn, text="连接", command=self.toggle_connect)
        self.connect_btn.grid(row=2, column=0, columnspan=3, sticky="ew", padx=6, pady=(4, 2))
        ttk.Label(conn, textvariable=self.conn_text).grid(row=3, column=0, columnspan=3, padx=6, pady=(0, 4))

        status = ttk.LabelFrame(side, text="状态")
        status.pack(fill="x", pady=(0, 8))
        rows = [
            ("模式", self.mode_text),
            ("Armed", self.ready_text),
            ("PS2", self.ps2_text),
            ("Link", self.link_text),
            ("距离", self.dist_text),
            ("速度", self.speed_text),
            ("偏航", self.yaw_text),
            ("循迹", self.line_text),
        ]
        for i, (label, var) in enumerate(rows):
            ttk.Label(status, text=label).grid(row=i, column=0, sticky="w", padx=6, pady=1)
            ttk.Label(status, textvariable=var).grid(row=i, column=1, sticky="w", padx=6, pady=1)

        ttk.Label(side, textvariable=self.stats_text, foreground="#555").pack(fill="x", pady=(0, 6))
        self.stop_btn = tk.Button(
            side,
            text="急停 STOP",
            command=self.emergency_stop,
            bg="#c0392b",
            fg="white",
            font=(self._ui_font_family, self._ui_font_size + 4, "bold"),
            height=2,
        )
        self.stop_btn.pack(fill="x", pady=(4, 8))
        ttk.Label(
            side,
            text="提示：UART 驾驶需显式进入 Link；\nPS2 接管/断线会自动退出。",
            foreground="#666",
            justify="left",
        ).pack(fill="x", side="bottom")

    def _scale_row(self, parent, row: int, label: str, var: tk.DoubleVar,
                   lo: int, hi: int, suffix: str = "") -> None:
        ttk.Label(parent, text=label).grid(row=row, column=0, sticky="w", padx=6, pady=4)
        value_label = ttk.Label(parent, text=f"{var.get():.0f}{suffix}", width=8)

        def on_change(v):
            value_label.config(text=f"{float(v):.0f}{suffix}")

        scale = ttk.Scale(parent, from_=lo, to=hi, variable=var, command=on_change)
        scale.grid(row=row, column=1, sticky="ew", padx=4, pady=4)
        value_label.grid(row=row, column=2, sticky="e", padx=6)

    def _build_drive_tab(self) -> None:
        tab = ttk.Frame(self.notebook)
        self.notebook.add(tab, text="驾驶")
        tab.columnconfigure(1, weight=1)

        manual = ttk.LabelFrame(tab, text="手动控制（UART Link）")
        manual.grid(row=0, column=0, columnspan=2, sticky="ew", padx=8, pady=8)
        manual.columnconfigure(1, weight=1)
        self._scale_row(manual, 0, "油门", self.throttle_var, -100, 100)
        self._scale_row(manual, 1, "转向", self.turn_var, -100, 100)
        self._scale_row(manual, 2, "左轮", self.wheel_l_var, -100, 100)
        self._scale_row(manual, 3, "右轮", self.wheel_r_var, -100, 100)

        ttk.Label(manual, text="Level").grid(row=4, column=0, sticky="w", padx=6, pady=4)
        ttk.Spinbox(manual, from_=0, to=100, increment=10, textvariable=self.level_var, width=8).grid(
            row=4, column=1, sticky="w", padx=4)
        ttk.Button(manual, text="应用 Level", command=self.apply_level).grid(row=4, column=2, padx=6)

        opts = ttk.Frame(manual)
        opts.grid(row=5, column=0, columnspan=3, sticky="ew", padx=6, pady=(8, 2))
        ttk.Checkbutton(opts, text="启用 UART 驾驶（进入 Link）", variable=self.uart_drive_var,
                        command=self.toggle_uart_drive).pack(side="left")
        ttk.Checkbutton(opts, text="轮速模式（SetWheel）", variable=self.wheel_mode_var).pack(side="left", padx=12)
        ttk.Button(opts, text="Armed ON", command=lambda: self.set_ready(True)).pack(side="left", padx=4)
        ttk.Button(opts, text="Armed OFF", command=lambda: self.set_ready(False)).pack(side="left", padx=4)

        modes = ttk.LabelFrame(tab, text="模式")
        modes.grid(row=1, column=0, columnspan=2, sticky="ew", padx=8, pady=(0, 8))
        for text, mode in (("Manual", 0), ("Line", 1), ("Auto (akeman)", 2), ("Link", 3)):
            ttk.Button(modes, text=text, width=14,
                       command=lambda m=mode: self.set_mode(m)).pack(side="left", padx=6, pady=6)
        ttk.Button(modes, text="停止", command=self.emergency_stop).pack(side="left", padx=24, pady=6)
        ttk.Label(
            tab,
            text="键盘：W/S 油门 ±5，A/D 转向 ∓5，空格急停。\n"
                 "轮速模式用于闭环标定；普通驾驶使用 SetDrive。Link 超时 500ms，本程序每 150ms 续期。",
            foreground="#666",
            justify="left",
        ).grid(row=2, column=0, columnspan=2, sticky="w", padx=14, pady=6)

    def _build_tuning_tab(self) -> None:
        tab = ttk.Frame(self.notebook)
        self.notebook.add(tab, text="调参")
        tab.columnconfigure(1, weight=1)

        def pid_group(parent, row, title, kp, ki, kd, apply_cmd):
            box = ttk.LabelFrame(parent, text=title)
            box.grid(row=row, column=0, columnspan=2, sticky="ew", padx=8, pady=6)
            for i, (name, var) in enumerate((("Kp", kp), ("Ki", ki), ("Kd", kd))):
                ttk.Label(box, text=name).grid(row=0, column=i * 3, sticky="e", padx=(8, 2), pady=6)
                ttk.Entry(box, textvariable=var, width=8).grid(row=0, column=i * 3 + 1, padx=2)
            ttk.Button(box, text="应用", command=apply_cmd).grid(row=0, column=9, padx=8)

        pid_group(tab, 0, "循迹 PID（Chassis.SetPID，原始系数）",
                  self.trk_kp_var, self.trk_ki_var, self.trk_kd_var, self.apply_line_pid)
        pid_group(tab, 1, "速度环 PID（Chassis.SetSpeedPID，原始系数）",
                  self.spd_kp_var, self.spd_ki_var, self.spd_kd_var, self.apply_speed_pid)

        speed = ttk.LabelFrame(tab, text="编码器闭环")
        speed.grid(row=2, column=0, columnspan=2, sticky="ew", padx=8, pady=6)
        ttk.Checkbutton(speed, text="闭环启用", variable=self.closed_loop_var).grid(row=0, column=0, padx=8, pady=6)
        ttk.Button(speed, text="应用闭环开关", command=self.apply_closed_loop).grid(row=0, column=1, padx=8)
        ttk.Label(speed, text="最大脉冲 L/R").grid(row=1, column=0, sticky="e", padx=8, pady=4)
        ttk.Entry(speed, textvariable=self.max_l_var, width=8).grid(row=1, column=1, sticky="w")
        ttk.Entry(speed, textvariable=self.max_r_var, width=8).grid(row=1, column=2, sticky="w")
        ttk.Button(speed, text="应用最大脉冲", command=self.apply_max_pulses).grid(row=1, column=3, padx=8)

        period = ttk.LabelFrame(tab, text="遥测与状态")
        period.grid(row=3, column=0, columnspan=2, sticky="ew", padx=8, pady=6)
        ttk.Checkbutton(period, text="遥测开启（固件固定 100ms）",
                        variable=self.telemetry_enabled_var).pack(side="left", padx=8)
        ttk.Button(period, text="应用遥测开关", command=self.apply_telemetry_enabled).pack(side="left", padx=8)
        ttk.Button(period, text="Ping", command=lambda: self._send(proto.DEV_SYSTEM, proto.CMD_SYSTEM_PING)).pack(
            side="left", padx=8)
        ttk.Button(period, text="读取状态", command=lambda: self._send(
            proto.DEV_SYSTEM, proto.CMD_SYSTEM_STATUS, kind="status")).pack(side="left", padx=4)
        ttk.Button(period, text="软复位", command=lambda: self._send(
            proto.DEV_SYSTEM, proto.CMD_SYSTEM_RESET)).pack(side="left", padx=4)
        ttk.Button(period, text="ResetYaw", command=lambda: self._send(
            proto.DEV_IMU, proto.CMD_IMU_RESET_YAW)).pack(side="left", padx=4)

        ttk.Label(
            tab,
            text="注意：PID/最大脉冲/闭环/遥测开关只影响当前开机周期；\n"
                 "需要掉电保存请修改固件 config.go 并重新编译。首次闭环标定请架起车轮。",
            foreground="#666",
            justify="left",
        ).grid(row=4, column=0, columnspan=2, sticky="w", padx=14, pady=8)

    def _build_servo_tab(self) -> None:
        tab = ttk.Frame(self.notebook)
        self.notebook.add(tab, text="舵机/传感器")
        tab.columnconfigure(1, weight=1)

        steer = ttk.LabelFrame(tab, text="转向舵机（固定 PCA9685 ch0）")
        steer.grid(row=0, column=0, columnspan=2, sticky="ew", padx=8, pady=6)
        ttk.Label(steer, text="角度").grid(row=0, column=0, sticky="e", padx=6)
        ttk.Entry(steer, textvariable=self.steer_angle_var, width=7).grid(row=0, column=1)
        ttk.Button(steer, text="设置角度", command=self.apply_steer_angle).grid(row=0, column=2, padx=6)
        ttk.Label(steer, text="脉宽 µs").grid(row=1, column=0, sticky="e", padx=6)
        ttk.Entry(steer, textvariable=self.steer_pulse_var, width=8).grid(row=1, column=1)
        ttk.Button(steer, text="设置脉宽", command=self.apply_steer_pulse).grid(row=1, column=2, padx=6)
        ttk.Button(steer, text="回中", command=self.center_steer).grid(row=1, column=3, padx=6)
        ttk.Label(steer, text="Arcade 无转向舵机，相关命令返回 UNSUPPORTED。",
                  foreground="#666").grid(row=2, column=0, columnspan=4, sticky="w", padx=6, pady=4)

        sonar = ttk.LabelFrame(tab, text="超声波云台 / 传感器（实时值以遥测为准）")
        sonar.grid(row=1, column=0, columnspan=2, sticky="ew", padx=8, pady=6)
        ttk.Label(sonar, text="云台角度").grid(row=0, column=0, sticky="e", padx=6)
        ttk.Entry(sonar, textvariable=self.sonar_angle_var, width=7).grid(row=0, column=1)
        ttk.Button(sonar, text="设置云台", command=self.apply_sonar_angle).grid(row=0, column=2, padx=6)
        ttk.Button(sonar, text="请求距离", command=lambda: self._send(
            proto.DEV_SONAR, proto.CMD_SONAR_READ, kind="sonar")).grid(row=1, column=0, padx=6, pady=6)
        ttk.Label(sonar, textvariable=self.sonar_result).grid(row=1, column=1, columnspan=3, sticky="w")
        ttk.Button(sonar, text="请求循迹", command=lambda: self._send(
            proto.DEV_LINE, proto.CMD_LINE_READ, kind="line")).grid(row=2, column=0, padx=6, pady=6)
        ttk.Label(sonar, textvariable=self.line_result).grid(row=2, column=1, columnspan=3, sticky="w")
        ttk.Button(sonar, text="请求偏航", command=lambda: self._send(
            proto.DEV_IMU, proto.CMD_IMU_READ_YAW, kind="yaw")).grid(row=3, column=0, padx=6, pady=6)
        ttk.Label(sonar, textvariable=self.yaw_result).grid(row=3, column=1, columnspan=3, sticky="w")
        ttk.Label(sonar, text="固件只回结果码；距离/循迹/yaw 的实时值由 100ms 遥测刷新。",
                  foreground="#666").grid(row=4, column=0, columnspan=4, sticky="w", padx=6, pady=4)

    def _build_monitor_tab(self) -> None:
        tab = ttk.Frame(self.notebook)
        self.notebook.add(tab, text="监视/日志")
        tab.rowconfigure(0, weight=1)
        tab.columnconfigure(0, weight=1)

        frame = ttk.Frame(tab)
        frame.grid(row=0, column=0, sticky="nsew", padx=8, pady=6)
        frame.rowconfigure(0, weight=1)
        frame.columnconfigure(0, weight=1)
        self.log_text = tk.Text(
            frame, wrap="none", height=24, font=(self._ui_font_family, max(10, self._ui_font_size - 1))
        )
        self.log_text.grid(row=0, column=0, sticky="nsew")
        yscroll = ttk.Scrollbar(frame, orient="vertical", command=self.log_text.yview)
        yscroll.grid(row=0, column=1, sticky="ns")
        self.log_text.configure(yscrollcommand=yscroll.set)
        self.log_text.configure(state="disabled")

        tools = ttk.Frame(tab)
        tools.grid(row=1, column=0, sticky="ew", padx=8, pady=(0, 8))
        ttk.Checkbutton(tools, text="自动滚动", variable=self.auto_scroll_var).pack(side="left")
        ttk.Button(tools, text="清空日志", command=self.clear_log).pack(side="left", padx=8)
        ttk.Button(tools, text="保存日志", command=self.save_log).pack(side="left")
        ttk.Button(tools, text="开始/停止 CSV", command=self.toggle_csv).pack(side="left", padx=8)

    def _build_plot_tab(self) -> None:
        tab = ttk.Frame(self.notebook)
        self.notebook.add(tab, text="曲线")
        tab.rowconfigure(0, weight=1)
        tab.columnconfigure(0, weight=1)

        self.figure = Figure(figsize=(8, 6), dpi=100)
        self.ax_speed = self.figure.add_subplot(311)
        self.ax_dist = self.figure.add_subplot(312, sharex=self.ax_speed)
        self.ax_yaw = self.figure.add_subplot(313, sharex=self.ax_speed)
        self.ax_speed.set_ylabel("Speed L/R")
        self.ax_dist.set_ylabel("Distance mm")
        self.ax_yaw.set_ylabel("Yaw 0.01°")
        self.ax_yaw.set_xlabel("Time s")
        for ax in (self.ax_speed, self.ax_dist, self.ax_yaw):
            ax.grid(True, linestyle=":", alpha=0.6)
        self.speed_l_line, = self.ax_speed.plot([], [], label="L", color="#1f77b4")
        self.speed_r_line, = self.ax_speed.plot([], [], label="R", color="#ff7f0e")
        self.ax_speed.legend(loc="upper left", fontsize="small")
        self.dist_line, = self.ax_dist.plot([], [], color="#2ca02c")
        self.yaw_line, = self.ax_yaw.plot([], [], color="#9467bd")
        self.figure.tight_layout()
        self.canvas = FigureCanvasTkAgg(self.figure, master=tab)
        self.canvas.get_tk_widget().grid(row=0, column=0, sticky="nsew")
        tools = ttk.Frame(tab)
        tools.grid(row=1, column=0, sticky="ew", padx=8, pady=(0, 8))
        ttk.Checkbutton(tools, text="暂停绘图", variable=self.plot_pause_var).pack(side="left")
        ttk.Button(tools, text="清空曲线", command=self.clear_plot).pack(side="left", padx=8)

    def _build_status_bar(self) -> None:
        bar = ttk.Frame(self)
        bar.grid(row=1, column=0, columnspan=2, sticky="ew", padx=8, pady=(0, 6))
        ttk.Label(bar, textvariable=self.conn_text).pack(side="left")
        ttk.Label(bar, textvariable=self.stats_text).pack(side="right")

    def _apply_settings_to_ui(self) -> None:
        # 变量已在 _build_vars 中按设置初始化；此处只同步端口默认值。
        if self.settings.get("port"):
            self.port_var.set(self.settings["port"])

    # --------------------------------------------------------------- 连接
    def refresh_ports(self) -> None:
        ports = self.client.list_ports()
        self.port_combo["values"] = ports
        if not self.port_var.get() and ports:
            self.port_var.set(ports[0])

    def toggle_connect(self) -> None:
        if self.client.connected:
            self._disable_uart_drive(send_stop=False)
            self.client.disconnect()
            self.connect_btn.config(text="连接")
            self.conn_text.set("未连接")
            self._log("INFO 串口已断开")
            return
        port = self.port_var.get().strip()
        if not port:
            messagebox.showwarning("连接", "请选择串口")
            return
        try:
            baud = int(self.baud_var.get())
            self.client.connect(port, baud)
        except Exception as exc:
            messagebox.showerror("连接失败", str(exc))
            self.conn_text.set(f"连接失败: {exc}")
            return
        self.connect_btn.config(text="断开")
        self.conn_text.set(f"已连接 {port} @ {baud}")
        self._log(f"INFO 已连接 {port} @ {baud}")
        self._send(proto.DEV_SYSTEM, proto.CMD_SYSTEM_PING)

    # --------------------------------------------------------------- 发送
    def _send(self, dev: int, cmd: int, payload: bytes = b"", kind: str | None = None) -> int | None:
        try:
            seq = self.client.send(dev, cmd, payload)
        except Exception as exc:
            self._log(f"ERR 发送失败: {exc}")
            self.conn_text.set(f"发送失败: {exc}")
            return None
        if kind:
            self._pending[seq] = kind
        return seq

    @staticmethod
    def _clamp_pct(value) -> int:
        return max(-100, min(100, int(round(float(value)))))

    def _send_drive(self) -> None:
        if not self.client.connected:
            return
        if self.wheel_mode:
            payload = struct.pack(">bb", self._clamp_pct(self.wheel_l_var.get()),
                                  self._clamp_pct(self.wheel_r_var.get()))
            self._send(proto.DEV_CHASSIS, proto.CMD_CHASSIS_SET_WHEEL, payload)
        else:
            payload = struct.pack(">bb", self._clamp_pct(self.throttle_var.get()),
                                  self._clamp_pct(self.turn_var.get()))
            self._send(proto.DEV_CHASSIS, proto.CMD_CHASSIS_SET_DRIVE, payload)
        self._last_drive = time.monotonic()

    def toggle_uart_drive(self) -> None:
        if self.uart_drive_var.get():
            if not self.client.connected:
                self.uart_drive_var.set(False)
                messagebox.showwarning("UART 驾驶", "请先连接串口")
                return
            self.uart_drive = True
            self._drive_enabled_at = time.monotonic()
            self._send(proto.DEV_SYSTEM, proto.CMD_SYSTEM_SET_MODE, bytes([3]))
            self._send(proto.DEV_SYSTEM, proto.CMD_SYSTEM_SET_READY, bytes([1]))
            self._last_drive = 0
            self._log("INFO 进入 Link，UART 驾驶已启用")
        else:
            self._disable_uart_drive(send_stop=True)

    def _disable_uart_drive(self, send_stop: bool = True) -> None:
        was = self.uart_drive
        self.uart_drive = False
        self.uart_drive_var.set(False)
        if was and send_stop and self.client.connected:
            self._send(proto.DEV_CHASSIS, proto.CMD_CHASSIS_STOP)
            self._send(proto.DEV_SYSTEM, proto.CMD_SYSTEM_SET_READY, bytes([0]))
            self._send(proto.DEV_SYSTEM, proto.CMD_SYSTEM_SET_MODE, bytes([0]))
        if was:
            self._log("INFO 已退出 UART 驾驶")

    def set_ready(self, ready: bool) -> None:
        if not ready:
            self._disable_uart_drive(send_stop=True)
        self._send(proto.DEV_SYSTEM, proto.CMD_SYSTEM_SET_READY, bytes([1 if ready else 0]))

    def set_mode(self, mode: int) -> None:
        if mode == 3:
            self.uart_drive_var.set(True)
            self.toggle_uart_drive()
            return
        self._disable_uart_drive(send_stop=True)
        self._send(proto.DEV_SYSTEM, proto.CMD_SYSTEM_SET_MODE, bytes([mode]))

    def emergency_stop(self) -> None:
        self.throttle_var.set(0)
        self.turn_var.set(0)
        self.wheel_l_var.set(0)
        self.wheel_r_var.set(0)
        self._disable_uart_drive(send_stop=True)
        if self.client.connected:
            self._send(proto.DEV_CHASSIS, proto.CMD_CHASSIS_STOP)
            self._log("WARN 急停已发送")
        else:
            self._log("WARN 急停：串口未连接，仅清空界面")

    # --------------------------------------------------------------- 调参
    def _int_var(self, var: tk.StringVar, lo: int, hi: int, name: str) -> int | None:
        try:
            value = int(float(var.get()))
        except Exception:
            messagebox.showerror("参数错误", f"{name} 不是整数")
            return None
        if not (lo <= value <= hi):
            messagebox.showerror("参数错误", f"{name} 超出范围 {lo}..{hi}")
            return None
        return value

    def apply_level(self) -> None:
        level = self._int_var(self.level_var, 0, 100, "Level")
        if level is None:
            return
        self._send(proto.DEV_CHASSIS, proto.CMD_CHASSIS_SET_LEVEL, bytes([level]))

    def apply_line_pid(self) -> None:
        vals = [self._int_var(v, 0, 10000, n) for v, n in (
            (self.trk_kp_var, "Kp"), (self.trk_ki_var, "Ki"), (self.trk_kd_var, "Kd"))]
        if None in vals:
            return
        self._send(proto.DEV_CHASSIS, proto.CMD_CHASSIS_SET_PID, struct.pack(">hhh", *vals))

    def apply_speed_pid(self) -> None:
        vals = [self._int_var(v, 0, 10000, n) for v, n in (
            (self.spd_kp_var, "Kp"), (self.spd_ki_var, "Ki"), (self.spd_kd_var, "Kd"))]
        if None in vals:
            return
        self._send(proto.DEV_CHASSIS, proto.CMD_CHASSIS_SET_SPEED_PID, struct.pack(">hhh", *vals))

    def apply_closed_loop(self) -> None:
        self._send(proto.DEV_CHASSIS, proto.CMD_CHASSIS_SET_CLOSED_LOOP,
                   bytes([1 if self.closed_loop_var.get() else 0]))

    def apply_max_pulses(self) -> None:
        left = self._int_var(self.max_l_var, 1, 65535, "左最大脉冲")
        right = self._int_var(self.max_r_var, 1, 65535, "右最大脉冲")
        if left is None or right is None:
            return
        self._send(proto.DEV_CHASSIS, proto.CMD_CHASSIS_SET_MAX_PULSES, struct.pack(">HH", left, right))

    def apply_telemetry_enabled(self) -> None:
        self._send(proto.DEV_SYSTEM, proto.CMD_SYSTEM_SET_TELEMETRY,
                   bytes([1 if self.telemetry_enabled_var.get() else 0]))

    # --------------------------------------------------------------- 舵机
    def apply_steer_angle(self) -> None:
        angle = self._int_var(self.steer_angle_var, 0, 180, "角度")
        if angle is None:
            return
        # tinygo-claude 的 Steering.SetAngle 载荷只有 1 字节角度（固定 ch0）。
        self._send(proto.DEV_STEERING, proto.CMD_STEERING_SET_ANGLE, bytes([angle]))

    def apply_steer_pulse(self) -> None:
        us = self._int_var(self.steer_pulse_var, 500, 2500, "脉宽")
        if us is None:
            return
        # 线上 u16 微秒；固件再夹到 cfg.Servo 标定端点。
        self._send(proto.DEV_STEERING, proto.CMD_STEERING_SET_PULSE, struct.pack(">H", us))

    def center_steer(self) -> None:
        self._send(proto.DEV_STEERING, proto.CMD_STEERING_CENTER)

    def apply_sonar_angle(self) -> None:
        angle = self._int_var(self.sonar_angle_var, 0, 180, "云台角度")
        if angle is None:
            return
        self._send(proto.DEV_SONAR, proto.CMD_SONAR_SET_SERVO_ANGLE, bytes([angle]))

    # --------------------------------------------------------------- 轮询/解析
    def _poll(self) -> None:
        for event in self.client.drain():
            if event.direction == "tx":
                self._log_packet("TX", event.packet)
            elif event.direction == "rx":
                self._log_packet("RX", event.packet)
                self._handle_rx(event.packet)
            elif event.direction == "raw":
                # 非 AA55 协议字节（固件 printf / 启动日志），原样进监视窗口。
                text = event.packet.get("text", "")
                if text:
                    self._log(text)
            elif event.direction == "err":
                self.conn_text.set("串口错误")
                self._log(f"ERR 串口: {event.packet.get('error', '')}")
                self._disable_uart_drive(send_stop=False)

        if self.uart_drive and self.client.connected:
            if time.monotonic() - self._last_drive >= 0.15:
                self._send_drive()

        self.stats_text.set(
            f"TX {self.client.tx_count} / RX {self.client.rx_count} / ERR {self.client.error_count}"
        )
        self.after(50, self._poll)

    def _handle_rx(self, pkt: dict) -> None:
        typ = pkt.get("type")
        payload = pkt.get("payload", b"")
        if typ == proto.TYPE_RSP:
            result = payload[0] if payload else None
            kind = self._pending.pop(pkt.get("seq"), None)
            if result == proto.RESULT_NOT_ARMED and self.uart_drive:
                self._log("WARN NotArmed：PS2 已接管或未进入 Link，退出 UART 驾驶")
                self._disable_uart_drive(send_stop=False)
            if kind:
                self._handle_typed_response(kind, result, payload)
        elif typ == proto.TYPE_EVT and pkt.get("cmd") == proto.EVT_TELEMETRY:
            self._handle_telemetry(payload)

    def _handle_typed_response(self, kind: str, result, payload: bytes) -> None:
        if result != proto.RESULT_OK:
            self._log(f"WARN {kind} 失败: {RESULT_NAMES.get(result, result)}")
            return
        body = payload[1:]
        # tinygo-claude 的 Sonar.Read/Line.Read/IMU.ReadYaw 只返回结果码；
        # 实时数据只看 System.Telemetry，避免把截断载荷误当测量值。
        if kind in ("sonar", "line", "yaw"):
            target = {"sonar": self.sonar_result,
                      "line": self.line_result,
                      "yaw": self.yaw_result}[kind]
            target.set("OK（实时值见遥测）")
        elif kind == "status" and len(body) >= 4:
            # Status 响应：[mode, armed, level, flags]，flags bit4=HasIMU 能力。
            mode, armed, level, flags = body[0], body[1], body[2], body[3]
            self.mode_text.set(MODE_NAMES.get(mode, str(mode)))
            self.ready_text.set("YES" if armed else "no")
            self.ps2_text.set("YES" if flags & proto.FLAG_PS2 else "no")
            self.link_text.set("YES" if flags & proto.FLAG_LINK else "no")
            self._log(f"INFO Status mode={mode} armed={armed} level={level} flags=0x{flags:02X}")

    def _handle_telemetry(self, payload: bytes) -> None:
        t = proto.decode_telemetry(payload)
        if t:
            self._apply_telemetry(t)

    def _apply_telemetry(self, t: dict) -> None:
        self.telemetry = t
        mode = MODE_NAMES.get(t["mode"], str(t["mode"]))
        self.mode_text.set(mode)
        self.ready_text.set("YES" if t["flags"] & proto.FLAG_ARMED else "no")
        self.ps2_text.set("YES" if t["flags"] & proto.FLAG_PS2 else "no")
        self.link_text.set("YES" if t["flags"] & proto.FLAG_LINK else "no")
        dist = t["distance"]
        self.dist_text.set("--" if dist == 0xFFFF else f"{dist} mm")
        self.sonar_result.set("--" if dist == 0xFFFF else f"{dist} mm（遥测）")
        self.speed_text.set(f"L {t['speed_l']} / R {t['speed_r']} counts/s")
        self.yaw_text.set(f"{t['yaw']/100.0:.2f}°")
        self.yaw_result.set(f"{t['yaw']/100.0:.2f}°（遥测）")
        line = "".join("1" if t["line"] & (1 << i) else "0" for i in range(5))
        self.line_text.set(line)
        self.line_result.set(f"mask=0x{t['line']:04X}（遥测）")

        now = time.monotonic() - self._plot_t0
        self._plot_t.append(now)
        self._plot_speed_l.append(t["speed_l"])
        self._plot_speed_r.append(t["speed_r"])
        self._plot_dist.append(0 if dist == 0xFFFF else dist)
        self._plot_yaw.append(t["yaw"])

        if self._csv_writer is not None:
            self._csv_writer.writerow([
                f"{time.time():.3f}", t["mode"], t["flags"], t["throttle"], t["turn"],
                dist, t["ir"], t["line"], t["yaw"], t["speed_l"], t["speed_r"],
            ])
            self._csv_file.flush()

        # 显式 Link 驾驶期间，若遥测已离开 Link（PS2 接管），1s 后自动退出。
        if self.uart_drive and time.monotonic() - self._drive_enabled_at > 1.0 and t["mode"] != 3:
            self._log("WARN 遥测显示已离开 Link，退出 UART 驾驶")
            self._disable_uart_drive(send_stop=False)

    # --------------------------------------------------------------- 日志
    def _log_packet(self, direction: str, pkt: dict) -> None:
        payload = pkt.get("payload", b"")
        body = payload.hex(" ").upper()
        line = (
            f"{direction} dev=0x{pkt.get('dev', 0):02X} cmd=0x{pkt.get('cmd', 0):02X} "
            f"seq={pkt.get('seq', 0):3d} len={len(payload):2d}"
        )
        if direction == "RX" and pkt.get("type") == proto.TYPE_RSP and payload:
            line += f" result={RESULT_NAMES.get(payload[0], payload[0])}"
        if body:
            line += f" | {body}"
        self._log(line)

    def _log(self, text: str) -> None:
        ts = time.strftime("%H:%M:%S")
        line = f"[{ts}] {text}"
        self.log_text.configure(state="normal")
        self.log_text.insert("end", line + "\n")
        self._log_lines += 1
        if self._log_lines > 1000:
            self.log_text.delete("1.0", "201.0")
            self._log_lines -= 200
        self.log_text.configure(state="disabled")
        if self.auto_scroll_var.get():
            self.log_text.see("end")

    def clear_log(self) -> None:
        self.log_text.configure(state="normal")
        self.log_text.delete("1.0", "end")
        self.log_text.configure(state="disabled")
        self._log_lines = 0

    def save_log(self) -> None:
        path = filedialog.asksaveasfilename(defaultextension=".log", filetypes=[("Log", "*.log"), ("All", "*")])
        if not path:
            return
        try:
            Path(path).write_text(self.log_text.get("1.0", "end"), encoding="utf-8")
            self._log(f"INFO 日志已保存到 {path}")
        except Exception as exc:
            messagebox.showerror("保存失败", str(exc))

    def toggle_csv(self) -> None:
        if self._csv_writer is not None:
            try:
                self._csv_file.close()
            except Exception:
                pass
            self._csv_file = None
            self._csv_writer = None
            self._log("INFO CSV 记录已停止")
            return
        path = filedialog.asksaveasfilename(defaultextension=".csv", filetypes=[("CSV", "*.csv"), ("All", "*")])
        if not path:
            return
        try:
            self._csv_file = open(path, "w", newline="", encoding="utf-8")
            self._csv_writer = csv.writer(self._csv_file)
            self._csv_writer.writerow([
                "time", "mode", "flags", "throttle", "turn", "distance_mm",
                "ir_mask", "line_mask", "yaw_centideg", "speed_l", "speed_r",
            ])
            self._log(f"INFO CSV 记录到 {path}")
        except Exception as exc:
            messagebox.showerror("CSV 打开失败", str(exc))

    # --------------------------------------------------------------- 绘图
    def _update_plot(self) -> None:
        if not self.plot_pause_var.get() and self._plot_t:
            t = list(self._plot_t)
            self.speed_l_line.set_data(t, list(self._plot_speed_l))
            self.speed_r_line.set_data(t, list(self._plot_speed_r))
            self.dist_line.set_data(t, list(self._plot_dist))
            self.yaw_line.set_data(t, list(self._plot_yaw))
            tmax = max(60.0, t[-1])
            tmin = max(0.0, tmax - 60.0)
            for ax in (self.ax_speed, self.ax_dist, self.ax_yaw):
                ax.set_xlim(tmin, tmax)
                ax.relim()
                ax.autoscale_view(scalex=False)
            self.canvas.draw_idle()
        self.after(200, self._update_plot)

    def clear_plot(self) -> None:
        for d in (self._plot_t, self._plot_speed_l, self._plot_speed_r, self._plot_dist, self._plot_yaw):
            d.clear()
        self._plot_t0 = time.monotonic()

    # --------------------------------------------------------------- 键盘
    def _text_focus(self) -> bool:
        widget = self.focus_get()
        return isinstance(widget, (tk.Entry, ttk.Entry, tk.Text, ttk.Spinbox, ttk.Combobox))

    def _bind_keys(self) -> None:
        self.bind_all("<KeyPress>", self._on_key)

    def _on_key(self, event) -> None:
        if self._text_focus():
            return
        key = event.keysym.lower()
        if key == "space":
            self.emergency_stop()
        elif key == "w":
            self.throttle_var.set(min(100, self.throttle_var.get() + 5))
        elif key == "s":
            self.throttle_var.set(max(-100, self.throttle_var.get() - 5))
        elif key == "a":
            self.turn_var.set(max(-100, self.turn_var.get() - 5))
        elif key == "d":
            self.turn_var.set(min(100, self.turn_var.get() + 5))

    # --------------------------------------------------------------- 关闭
    def _on_close(self) -> None:
        try:
            self._save_settings()
        except Exception:
            pass
        try:
            if self._csv_file is not None:
                self._csv_file.close()
        except Exception:
            pass
        self.client.disconnect()
        self.destroy()


def run_gui(port: str = "", baud: int = 115200) -> None:
    app = CarApp(initial_port=port, initial_baud=baud)
    app.mainloop()
