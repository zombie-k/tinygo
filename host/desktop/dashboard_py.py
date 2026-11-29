#!/usr/bin/env python3
"""
host/desktop/dashboard_py.py — TinyGo STM32 智能小车 Python 原生可视化上位机（零 cla 高性能版）

性能架构说明：
  - 所有图元（曲线 Line2D、5路循迹圆点、超声雷达扇区 Wedge、轮速柱 Rectangle、状态文本 Text）
    在初始化阶段一次性创建并持久化复用；
  - 刷新循环绝不调用 ax.cla()，只做轻量级 set_data() / set_text() / set_facecolor() 就地更新，
    单帧渲染开销从 ~240ms 降至 ~20ms 级，彻底释放 GUI 主线程响应鼠标点击与键盘输入。

用法：
  # 1. 离线 Demo 仿真体验
  python3 host/desktop/dashboard_py.py --demo

  # 2. 连接真实 STM32 串口 / HC-05 蓝牙串口
  python3 host/desktop/dashboard_py.py --port /dev/rfcomm0 --baud 115200
"""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from ground_station import GroundStation  # noqa: E402


class PythonGroundDashboard:
    def __init__(self, gs: GroundStation, headless: bool = False) -> None:
        import matplotlib
        if headless:
            matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        from matplotlib.animation import FuncAnimation
        from matplotlib.patches import Circle, FancyBboxPatch, Rectangle, Wedge
        from matplotlib.widgets import Button, Slider, TextBox

        self.plt = plt
        self.FuncAnimation = FuncAnimation
        self.Rectangle = Rectangle
        self.FancyBboxPatch = FancyBboxPatch
        self.Wedge = Wedge
        self.Circle = Circle

        self.gs = gs
        self.notice = ""
        self._last_tune_len = -1
        plt.rcParams["axes.unicode_minus"] = False

        self.fig = plt.figure(figsize=(15.0, 8.8), facecolor="#0d1117")
        self.fig.canvas.manager.set_window_title("TinyGo STM32 Ground Station (Python Fast)")

        # 左侧：底盘态势图 + 状态卡片
        self.ax_car = self.fig.add_axes([0.025, 0.42, 0.34, 0.52], facecolor="#111824")
        self.ax_stat = self.fig.add_axes([0.025, 0.21, 0.34, 0.19], facecolor="#111824")

        # 右侧：3 通道实时波形 + 自动调参阶跃图
        self.ax_spd = self.fig.add_axes([0.41, 0.78, 0.56, 0.17], facecolor="#0b1018")
        self.ax_dst = self.fig.add_axes([0.41, 0.57, 0.56, 0.17], facecolor="#0b1018")
        self.ax_yaw = self.fig.add_axes([0.41, 0.40, 0.26, 0.13], facecolor="#0b1018")
        self.ax_tune = self.fig.add_axes([0.71, 0.40, 0.26, 0.13], facecolor="#0b1018")

        self._init_artists()

        if not headless:
            self._build_controls(Button, Slider, TextBox)
            self.fig.canvas.mpl_connect("key_press_event", self._on_key)

    # ------------------------------------------------------------------ 一次性创建全部持久化图元
    def _init_artists(self) -> None:
        # 1. 底盘静态骨架 + 可变图元
        ax = self.ax_car
        ax.set_xlim(-1.6, 1.6)
        ax.set_ylim(-1.5, 1.8)
        ax.set_aspect("equal")
        ax.set_xticks([])
        ax.set_yticks([])

        self._car_title = ax.set_title("Chassis Live View", color="#f8fafc", fontsize=9.5, pad=5)
        self._sonar_fill = self.Wedge((0.0, 0.45), 1.0, 74, 106, color="#34d399", alpha=0.22)
        self._sonar_edge = self.Wedge((0.0, 0.45), 1.0, 74, 106, fill=False, ec="#34d399", lw=1.4)
        ax.add_patch(self._sonar_fill)
        ax.add_patch(self._sonar_edge)
        self._sonar_txt = ax.text(0.0, 1.58, "Sonar: N/A", color="#34d399", ha="center", fontsize=8.8, fontweight="bold")

        # 车身与四轮（静态一次绘制）
        ax.add_patch(self.FancyBboxPatch((-0.42, -0.58), 0.84, 1.05, boxstyle="round,pad=0.06", fc="#1e293b", ec="#38bdf8", lw=2.0))
        ax.arrow(0.0, 0.05, 0.0, 0.35, head_width=0.10, head_length=0.10, fc="#fbbf24", ec="#fbbf24")
        ax.add_patch(self.Rectangle((-0.56, -0.45), 0.12, 0.36, fc="#64748b", ec="#cbd5e1", lw=1.0))
        ax.add_patch(self.Rectangle((0.44, -0.45), 0.12, 0.36, fc="#64748b", ec="#cbd5e1", lw=1.0))
        ax.add_patch(self.Rectangle((-0.56, 0.12), 0.12, 0.32, fc="#38bdf8", ec="#e2e8f0", lw=1.0))
        ax.add_patch(self.Rectangle((0.44, 0.12), 0.12, 0.32, fc="#38bdf8", ec="#e2e8f0", lw=1.0))

        # 5 路循迹 LED
        self._line_leds = []
        for i in range(5):
            x = -0.32 + i * 0.16
            led = self.Circle((x, 0.56), 0.055, fc="#1e293b", ec="#94a3b8", lw=1.0)
            ax.add_patch(led)
            ax.text(x, 0.67, f"T{i+1}", color="#cbd5e1", ha="center", fontsize=7)
            self._line_leds.append(led)

        # 左右 IR 障碍灯
        self._ir_l = self.Circle((-0.38, 0.45), 0.045, fc="#1e293b", ec="#94a3b8")
        self._ir_r = self.Circle((0.38, 0.45), 0.045, fc="#1e293b", ec="#94a3b8")
        ax.add_patch(self._ir_l)
        ax.add_patch(self._ir_r)

        # 左右轮速柱
        self._bar_l = self.Rectangle((-1.25, 0.0), 0.22, 0.0, fc="#34d399")
        self._bar_r = self.Rectangle((1.03, 0.0), 0.22, 0.0, fc="#34d399")
        ax.add_patch(self._bar_l)
        ax.add_patch(self._bar_r)
        self._txt_l = ax.text(-1.14, -1.05, "L\n0", color="#34d399", ha="center", fontsize=8, family="monospace")
        self._txt_r = ax.text(1.14, -1.05, "R\n0", color="#34d399", ha="center", fontsize=8, family="monospace")
        self._txt_yaw = ax.text(0.0, -1.22, "Yaw: +0.0 deg   |   Steer: 90 deg", color="#e2e8f0", ha="center", fontsize=8.5, family="monospace")

        # 2. 左侧状态文本（7 行持久化 Text 对象）
        ax_s = self.ax_stat
        ax_s.set_xlim(0, 1)
        ax_s.set_ylim(0, 1)
        ax_s.set_xticks([])
        ax_s.set_yticks([])
        self._stat_texts = []
        y = 0.90
        for idx in range(7):
            col = "#34d399" if idx == 0 else ("#fbbf24" if idx == 6 else "#cbd5e1")
            t_obj = ax_s.text(0.025, y, "", color=col, fontsize=7.6, family="monospace", va="center")
            self._stat_texts.append(t_obj)
            y -= 0.13

        # 3. 轮速示波器
        ax1 = self.ax_spd
        (self._ln_sl,) = ax1.plot([], [], color="#38bdf8", lw=1.4, label="Left (cps)")
        (self._ln_sr,) = ax1.plot([], [], color="#34d399", lw=1.4, label="Right (cps)")
        ax1.legend(loc="upper left", fontsize=7.5, facecolor="#111824", edgecolor="#334155", labelcolor="#e2e8f0")
        ax1.grid(True, color="#1e293b", lw=0.6)
        ax1.tick_params(colors="#94a3b8", labelsize=7.5)
        ax1.set_ylim(-500, 500)
        ax1.set_title("Wheel Speed L/R (counts/s)", color="#e2e8f0", fontsize=8.8, pad=3)

        # 4. 超声示波器
        ax2 = self.ax_dst
        (self._ln_dst,) = ax2.plot([], [], color="#fbbf24", lw=1.4, label="Sonar (mm)")
        ax2.axhline(350.0, color="#ef4444", ls="--", lw=1.0, label="350mm Stop")
        ax2.legend(loc="upper left", fontsize=7.5, facecolor="#111824", edgecolor="#334155", labelcolor="#e2e8f0")
        ax2.grid(True, color="#1e293b", lw=0.6)
        ax2.tick_params(colors="#94a3b8", labelsize=7.5)
        ax2.set_ylim(0, 2000)
        ax2.set_title("Ultrasonic Distance (mm)", color="#e2e8f0", fontsize=8.8, pad=3)

        # 5. IMU 偏航示波器
        ax3 = self.ax_yaw
        (self._ln_yaw,) = ax3.plot([], [], color="#a78bfa", lw=1.3)
        ax3.grid(True, color="#1e293b", lw=0.6)
        ax3.tick_params(colors="#94a3b8", labelsize=7.5)
        ax3.set_ylim(-35, 35)
        ax3.set_title("IMU Yaw (deg)", color="#e2e8f0", fontsize=8.5, pad=3)

        # 6. 自动调参阶跃曲线
        ax4 = self.ax_tune
        (self._ln_tune,) = ax4.plot([], [], color="#14b8a6", lw=1.5, label="Closed-Loop")
        self._ln_sp = ax4.axhline(0.0, color="#f472b6", ls="--", lw=1.0, label="Setpoint")
        self._ln_sp.set_visible(False)
        self._tune_hint = ax4.text(0.5, 0.5, "Click [Auto-Tune]\nfor Speed PID", color="#64748b", ha="center", va="center", fontsize=8, transform=ax4.transAxes)
        ax4.grid(True, color="#1e293b", lw=0.6)
        ax4.tick_params(colors="#94a3b8", labelsize=7.5)
        ax4.set_title("Auto-Tune Step Response", color="#e2e8f0", fontsize=8.5, pad=3)

    def _build_controls(self, Button, Slider, TextBox) -> None:
        btn_specs = [
            ([0.025, 0.135, 0.085, 0.048], "Link + Arm", "#1d4ed8", "#2563eb", lambda _: self._safe_call(self.gs.enter_link_and_arm, "Link+Arm OK")),
            ([0.118, 0.135, 0.095, 0.048], "STOP (Space)", "#b91c1c", "#dc2626", lambda _: self._safe_call(self.gs.emergency_stop, "EMERGENCY STOP")),
            ([0.221, 0.135, 0.070, 0.048], "Manual", "#1f2937", "#334155", lambda _: self._safe_call(lambda: self.gs.set_mode(0), "Mode=Manual")),
            ([0.298, 0.135, 0.068, 0.048], "Line", "#1f2937", "#334155", lambda _: self._safe_call(lambda: self.gs.set_mode(1), "Mode=Line")),
            ([0.025, 0.075, 0.085, 0.048], "Auto-Tune", "#0f766e", "#14b8a6", lambda _: self._safe_call(self.gs.start_autotune, "Auto-Tune started")),
            ([0.118, 0.075, 0.085, 0.048], "Apply PID", "#1f2937", "#334155", lambda _: self._safe_call(self.gs.apply_autotune_to_firmware, "Applied PID")),
            ([0.211, 0.075, 0.080, 0.048], "Export Go", "#1f2937", "#334155", self._on_export_go),
            ([0.298, 0.075, 0.068, 0.048], "Save CSV", "#1f2937", "#334155", self._on_export_csv),
            ([0.025, 0.018, 0.110, 0.045], "ClosedLoop", "#1f2937", "#334155", self._on_toggle_cl),
            ([0.143, 0.018, 0.105, 0.045], "Reset Yaw", "#1f2937", "#334155", lambda _: self._safe_call(self.gs.reset_yaw, "Yaw Reset")),
            ([0.256, 0.018, 0.110, 0.045], "Ping/Sync", "#1f2937", "#334155", self._on_ping_sync),
            ([0.885, 0.140, 0.085, 0.036], "Send H-PI", "#0f766e", "#14b8a6", self._on_send_hpi),
            ([0.885, 0.085, 0.085, 0.036], "Send L-PID", "#1e40af", "#2563eb", self._on_send_lpid),
            ([0.885, 0.030, 0.085, 0.036], "Send S-PID", "#1e40af", "#2563eb", self._on_send_spid),
        ]
        self._buttons = []
        for rect, label, col, hcol, cb in btn_specs:
            ax_b = self.fig.add_axes(rect)
            b = Button(ax_b, label, color=col, hovercolor=hcol)
            b.label.set_color("#f8fafc")
            b.label.set_fontsize(8.3)
            b.on_clicked(cb)
            self._buttons.append(b)

        slider_specs = [
            ([0.46, 0.315, 0.21, 0.022], "Thr", -100, 100, 0, 2, "thr"),
            ([0.74, 0.315, 0.21, 0.022], "Turn", -100, 100, 0, 2, "trn"),
            ([0.46, 0.265, 0.21, 0.022], "Level", 0, 90, self.gs.level, 5, "lvl"),
            ([0.74, 0.265, 0.21, 0.022], "Steer", 0, 180, 90, 2, "steer"),
            ([0.46, 0.215, 0.21, 0.022], "Sonar", 0, 180, 90, 2, "sonar"),
        ]
        self._sliders = {}
        for rect, name, lo, hi, init, step, key in slider_specs:
            ax_s = self.fig.add_axes(rect, facecolor="#161d29")
            sl = Slider(ax_s, name, lo, hi, valinit=init, valstep=step, color="#38bdf8")
            sl.label.set_color("#cbd5e1")
            sl.label.set_fontsize(8.2)
            sl.valtext.set_color("#38bdf8")
            sl.valtext.set_fontsize(8.2)
            sl.on_changed(lambda val, k=key: self._on_slider(k, val))
            self._sliders[key] = sl

        tb_specs = [
            ([0.475, 0.140, 0.095, 0.036], "H-Kp ", str(self.gs.heading_pi[0]), "hkp"),
            ([0.625, 0.140, 0.095, 0.036], "H-Ki ", str(self.gs.heading_pi[1]), "hki"),
            ([0.775, 0.140, 0.095, 0.036], "H-DB ", str(self.gs.heading_pi[2]), "hdb"),
            ([0.475, 0.085, 0.095, 0.036], "L-Kp ", str(self.gs.line_pid[0]), "lkp"),
            ([0.625, 0.085, 0.095, 0.036], "L-Ki ", str(self.gs.line_pid[1]), "lki"),
            ([0.775, 0.085, 0.095, 0.036], "L-Kd ", str(self.gs.line_pid[2]), "lkd"),
            ([0.475, 0.030, 0.095, 0.036], "S-Kp ", str(self.gs.speed_pid[0]), "skp"),
            ([0.625, 0.030, 0.095, 0.036], "S-Ki ", str(self.gs.speed_pid[1]), "ski"),
            ([0.775, 0.030, 0.095, 0.036], "S-Kd ", str(self.gs.speed_pid[2]), "skd"),
        ]
        self._textboxes = {}
        for rect, label, init_txt, key in tb_specs:
            ax_t = self.fig.add_axes(rect)
            tb = TextBox(ax_t, label, initial=init_txt, color="#161d29", hovercolor="#1e293b")
            tb.label.set_color("#cbd5e1")
            tb.label.set_fontsize(8.0)
            tb.text_disp.set_color("#f8fafc")
            tb.text_disp.set_fontsize(8.5)
            self._textboxes[key] = tb

    def _safe_call(self, fn, ok_msg: str) -> None:
        try:
            fn()
            self.notice = ok_msg
        except Exception as exc:
            self.notice = f"ERR: {exc}"

    def _on_slider(self, key: str, val: float) -> None:
        try:
            v = int(round(val))
            if key == "thr":
                self.gs.set_drive_target(v, int(round(self._sliders["trn"].val)))
            elif key == "trn":
                self.gs.set_drive_target(int(round(self._sliders["thr"].val)), v)
            elif key == "lvl":
                self.gs.set_level(v)
            elif key == "steer":
                self.gs.set_steering_angle(v)
            elif key == "sonar":
                self.gs.set_sonar_angle(v)
        except Exception as exc:
            self.notice = f"ERR: {exc}"

    def _read_int(self, key: str, default: int) -> int:
        raw = self._textboxes[key].text.strip()
        return int(float(raw)) if raw else default

    def _on_send_hpi(self, _e=None) -> None:
        def _do():
            self.gs.set_heading_pi(
                self._read_int("hkp", self.gs.heading_pi[0]),
                self._read_int("hki", self.gs.heading_pi[1]),
                self._read_int("hdb", self.gs.heading_pi[2]),
            )
        self._safe_call(_do, "Sent Heading PI (0x08)")

    def _on_send_lpid(self, _e=None) -> None:
        def _do():
            self.gs.set_line_pid(
                self._read_int("lkp", self.gs.line_pid[0]),
                self._read_int("lki", self.gs.line_pid[1]),
                self._read_int("lkd", self.gs.line_pid[2]),
            )
        self._safe_call(_do, "Sent Line PID (0x03)")

    def _on_send_spid(self, _e=None) -> None:
        def _do():
            self.gs.set_speed_pid(
                self._read_int("skp", self.gs.speed_pid[0]),
                self._read_int("ski", self.gs.speed_pid[1]),
                self._read_int("skd", self.gs.speed_pid[2]),
            )
        self._safe_call(_do, "Sent Speed PID (0x05)")

    def _on_ping_sync(self, _e) -> None:
        def _do():
            self.gs.ping()
            self.gs.set_telemetry(True)
            self.gs.request_status()
        self._safe_call(_do, "Ping + Telemetry ON + GetStatus")

    def _on_toggle_cl(self, _e) -> None:
        self._safe_call(lambda: self.gs.set_closed_loop(not self.gs.closed_loop), f"ClosedLoop={not self.gs.closed_loop}")

    def _on_export_go(self, _e) -> None:
        code = self.gs.build_go_config_snippet()
        out = Path(__file__).resolve().parent / "exported_speed_config.go.txt"
        out.write_text(code, encoding="utf-8")
        print("\n" + code)
        self.notice = f"Exported -> {out.name}"

    def _on_export_csv(self, _e) -> None:
        out = Path(__file__).resolve().parent / "telemetry_export.csv"
        n = self.gs.export_csv(str(out))
        self.notice = f"Saved {n} rows -> {out.name}"

    def _on_key(self, event) -> None:
        if hasattr(self, "_textboxes") and any(getattr(tb, "capturekeystrokes", False) for tb in self._textboxes.values()):
            return
        if event.key == " ":
            self.gs.emergency_stop()
            if "thr" in self._sliders:
                self._sliders["thr"].set_val(0)
                self._sliders["trn"].set_val(0)
            self.notice = "EMERGENCY STOP"
        elif event.key in ("w", "up"):
            self._sliders["thr"].set_val(min(100, self._sliders["thr"].val + 10))
        elif event.key in ("s", "down"):
            self._sliders["thr"].set_val(max(-100, self._sliders["thr"].val - 10))
        elif event.key in ("a", "left"):
            self._sliders["trn"].set_val(max(-100, self._sliders["trn"].val - 10))
        elif event.key in ("d", "right"):
            self._sliders["trn"].set_val(min(100, self._sliders["trn"].val + 10))

    # ------------------------------------------------------------------ 零 cla 极速就地刷新
    def render_once(self) -> None:
        snap = self.gs.snapshot()
        tel = snap["telemetry"]
        st = snap["stats"]
        at = snap["autotune"]

        # 1. 更新底盘图元
        dist = tel["distance_mm"]
        sonar_ang = snap["sonar_angle"]
        r_vis = 1.25 if dist == 0xFFFF else max(0.28, min(1.25, dist / 1500.0))
        cdeg = 90.0 + (sonar_ang - 90.0)
        scol = "#ef4444" if (dist != 0xFFFF and dist < 350) else "#34d399"
        self._sonar_fill.set_radius(r_vis)
        self._sonar_fill.set_theta1(cdeg - 16)
        self._sonar_fill.set_theta2(cdeg + 16)
        self._sonar_fill.set_facecolor(scol)
        self._sonar_edge.set_radius(r_vis)
        self._sonar_edge.set_theta1(cdeg - 16)
        self._sonar_edge.set_theta2(cdeg + 16)
        self._sonar_edge.set_edgecolor(scol)
        self._sonar_txt.set_text(f"Sonar: {'N/A' if dist == 0xFFFF else f'{dist} mm'}  (Servo {sonar_ang} deg)")
        self._sonar_txt.set_color(scol)

        lmask = tel["line_mask"]
        for i, led in enumerate(self._line_leds):
            led.set_facecolor("#fbbf24" if (lmask & (1 << i)) else "#1e293b")
        ir = tel["ir_mask"]
        self._ir_l.set_facecolor("#ef4444" if (ir & 1) else "#1e293b")
        self._ir_r.set_facecolor("#ef4444" if (ir & 2) else "#1e293b")

        max_cps = max(1000.0, snap["max_pulses"][0] * 20.0)
        hl = max(-0.8, min(0.8, tel["speed_l"] / max_cps * 0.8))
        hr = max(-0.8, min(0.8, tel["speed_r"] / max_cps * 0.8))
        self._bar_l.set_y(0.0 if hl >= 0 else hl)
        self._bar_l.set_height(abs(hl))
        self._bar_l.set_facecolor("#34d399" if hl >= 0 else "#f87171")
        self._bar_r.set_y(0.0 if hr >= 0 else hr)
        self._bar_r.set_height(abs(hr))
        self._bar_r.set_facecolor("#34d399" if hr >= 0 else "#f87171")
        self._txt_l.set_text(f"L\n{tel['speed_l']}")
        self._txt_r.set_text(f"R\n{tel['speed_r']}")
        self._txt_yaw.set_text(f"Yaw: {tel['yaw_deg']:+.1f} deg   |   Steer: {snap['steer_angle']} deg")

        conn_tag = "DEMO" if snap["demo_mode"] else (snap["port"] or "DISCONNECTED")
        tel_cnt = snap.get("telemetry_rx_count", 0)
        tel_age = snap.get("telemetry_age_s")
        tel_tag = f"TEL:{tel_cnt} ({tel_age:.1f}s)" if tel_age is not None else "TEL:WAITING..."
        self._car_title.set_text(f"Chassis Live View [{conn_tag} | {tel_tag}]")

        # 2. 更新 7 行状态文本
        line_bits = "".join("1" if (lmask & (1 << i)) else "0" for i in range(5))
        logs = snap.get("logs") or []
        last_log = f"[{logs[-1]['tag']}] {logs[-1]['msg']}" if logs else (self.notice or "Waiting for telemetry...")
        lines = [
            f"MODE : {tel['mode_name']:<7s}  ARMED: {'YES' if tel['armed'] else 'NO ':<3s}  FS: {'YES' if tel['failsafe'] else 'NO '}",
            f"FLAGS: LINK={'ON ' if tel['link_ok'] else 'OFF'} PS2={'OK' if tel['ps2_ok'] else '--'} IMU={'OK' if tel['imu_ok'] else '--'} OBS={int(tel['obstacle'])} AVD={int(tel['avoiding'])}",
            f"SENS : Line={line_bits}(0x{lmask:02X}) IR=L{ir&1}/R{(ir>>1)&1} Spd={tel['speed_l']}/{tel['speed_r']}",
            f"DRIVE: Thr={tel['throttle']:+4d}%  Turn={tel['turn']:+4d}  Lv={snap['level']:2d}  CL={'ON' if snap['closed_loop'] else 'OFF'}  UART={'ON' if snap['uart_drive'] else 'OFF'}",
            f"STATS: TX={st['tx']} RX={st['rx']} TEL={tel_cnt} ERR={st['err']}",
            f"TUNE : {at['status'][:48]}",
            f"LOG  : {last_log[:50]}",
        ]
        self._stat_texts[0].set_color("#f87171" if tel["failsafe"] else "#34d399")
        for obj, txt in zip(self._stat_texts, lines):
            obj.set_text(txt)

        # 3. 更新 3 条实时波形（仅 set_data + xlim/ylim，零 cla）
        hist = snap["history"]
        t = hist["t"]
        if len(t) >= 2:
            x0, x1 = t[0], max(t[-1], t[0] + 1.0)
            self._ln_sl.set_data(t, hist["speed_l"])
            self._ln_sr.set_data(t, hist["speed_r"])
            self.ax_spd.set_xlim(x0, x1)
            peak = max([500] + [abs(x) for x in hist["speed_l"]] + [abs(x) for x in hist["speed_r"]])
            self.ax_spd.set_ylim(-peak * 1.15, peak * 1.15)

            dvals = [np.nan if v is None else v for v in hist["dist"]]
            self._ln_dst.set_data(t, dvals)
            self.ax_dst.set_xlim(x0, x1)
            valid_d = [v for v in hist["dist"] if v is not None]
            if valid_d:
                self.ax_dst.set_ylim(0, max(1200.0, max(valid_d) * 1.15))

            self._ln_yaw.set_data(t, hist["yaw"])
            self.ax_yaw.set_xlim(x0, x1)
            yp = max([30.0] + [abs(v) for v in hist["yaw"]])
            self.ax_yaw.set_ylim(-yp * 1.15, yp * 1.15)

        # 4. 自动调参曲线只在数据变化时刷新
        ct = at["curve_t"]
        if len(ct) != self._last_tune_len and len(ct) >= 2:
            self._last_tune_len = len(ct)
            self._tune_hint.set_visible(False)
            self._ln_tune.set_data(ct, at["curve_y"])
            self._ln_sp.set_ydata([at["curve_sp"], at["curve_sp"]])
            self._ln_sp.set_visible(True)
            self.ax_tune.set_xlim(ct[0], max(ct[-1], 0.5))
            ymax = max([at["curve_sp"] * 1.35] + at["curve_y"] + [10.0])
            self.ax_tune.set_ylim(0, ymax)

    def run(self) -> None:
        def _tick(_f):
            # 输入框正在键入时不抢主线程重绘
            if hasattr(self, "_textboxes") and any(getattr(tb, "capturekeystrokes", False) for tb in self._textboxes.values()):
                return
            self.render_once()

        self._anim = self.FuncAnimation(self.fig, _tick, interval=200, cache_frame_data=False)
        self.plt.show()
        self.gs.close()

    def save_preview(self, out_path: str) -> None:
        self.render_once()
        self.fig.savefig(out_path, dpi=130, facecolor=self.fig.get_facecolor())
        self.gs.close()


def main() -> None:
    ap = argparse.ArgumentParser(description="TinyGo STM32 Python 原生可视化上位机")
    ap.add_argument("--demo", action="store_true", help="离线 Demo 仿真模式（无需连接 STM32）")
    ap.add_argument("--port", default="", help="串口设备路径（如 /dev/rfcomm0）")
    ap.add_argument("--baud", type=int, default=115200, help="波特率")
    ap.add_argument("--run-autotune", action="store_true", help="启动时自动跑一轮速度环 PID 整定")
    ap.add_argument("--save-preview", default="", help="无界面渲染预览图保存路径")
    args = ap.parse_args()

    gs = GroundStation()
    if args.port:
        gs.connect_serial(args.port, args.baud)
    else:
        gs.connect_demo()
        if args.demo or args.save_preview:
            gs.enter_link_and_arm()
            gs.set_drive_target(45, 18)

    if args.run_autotune:
        gs.start_autotune(simulate=True)
        for _ in range(80):
            if not gs.autotune_running and gs.autotune_result is not None:
                break
            time.sleep(0.05)

    if args.save_preview:
        time.sleep(1.0)
        app = PythonGroundDashboard(gs, headless=True)
        app.save_preview(args.save_preview)
        print(f"Saved Python ground station preview to {args.save_preview}")
    else:
        app = PythonGroundDashboard(gs, headless=False)
        app.run()


if __name__ == "__main__":
    main()
