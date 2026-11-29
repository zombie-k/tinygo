#!/usr/bin/env python3
"""
host/desktop/dashboard_py.py — TinyGo STM32 智能小车 Python 原生可视化上位机

彻底摆脱 Tkinter/Conda Xft 中文字体坑，采用 matplotlib + numpy 构建现代深色工业仪表盘：
  - 左上：2D 实时底盘态势图（车身朝向/偏航罗盘、转向轮角、350mm 声呐雷达扇区、5 路循迹 LED 灯带、左右轮速条）
  - 右上：3 通道 60s 实时波形示波器（左右轮速 counts/s、声呐距离 mm、IMU 偏航 deg）
  - 右中：一键自动 PID 整定（FOPDT+IMC）阶跃响应曲线与最优参数看板
  - 底部：驾驶/模式/急停控制条（Link+Arm、红底 STOP、Auto-Tune、Apply PID、Export config.go、Save CSV）
         + 实时滑条（油门/转向/Level/转向角/声呐角）+ WASD/方向键驾驶 + 空格急停

用法：
  # 1. 本地 Demo 仿真模式（无需硬件即可体验全部仪表、驾驶与自动 PID 整定）
  python3 host/desktop/dashboard_py.py --demo

  # 2. 连接真实 STM32 串口 / 蓝牙串口
  python3 host/desktop/dashboard_py.py --port /dev/rfcomm0 --baud 115200

  # 3. 无界面保存仪表盘预览截图
  python3 host/desktop/dashboard_py.py --demo --run-autotune --save-preview /tmp/desktop_py.png
"""

from __future__ import annotations

import argparse
import math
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
        from matplotlib.patches import Circle, FancyBboxPatch, Polygon, Rectangle, Wedge
        from matplotlib.widgets import Button, Slider

        self.plt = plt
        self.FuncAnimation = FuncAnimation
        self.Rectangle = Rectangle
        self.FancyBboxPatch = FancyBboxPatch
        self.Wedge = Wedge
        self.Circle = Circle
        self.Polygon = Polygon

        self.gs = gs
        self.notice = ""
        plt.rcParams["axes.unicode_minus"] = False

        self.fig = plt.figure(figsize=(15.0, 8.8), facecolor="#0d1117")
        self.fig.canvas.manager.set_window_title("TinyGo STM32 Ground Station (Python)")

        # 左侧：底盘态势图 + 状态卡片
        self.ax_car = self.fig.add_axes([0.025, 0.42, 0.34, 0.52], facecolor="#111824")
        self.ax_stat = self.fig.add_axes([0.025, 0.21, 0.34, 0.19], facecolor="#111824")

        # 右侧：3 通道实时波形 + 自动调参阶跃图
        self.ax_spd = self.fig.add_axes([0.41, 0.76, 0.56, 0.18], facecolor="#0b1018")
        self.ax_dst = self.fig.add_axes([0.41, 0.54, 0.56, 0.18], facecolor="#0b1018")
        self.ax_yaw = self.fig.add_axes([0.41, 0.36, 0.26, 0.14], facecolor="#0b1018")
        self.ax_tune = self.fig.add_axes([0.71, 0.36, 0.26, 0.14], facecolor="#0b1018")

        if not headless:
            self._build_controls(Button, Slider)
            self.fig.canvas.mpl_connect("key_press_event", self._on_key)

    def _build_controls(self, Button, Slider) -> None:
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
            ([0.256, 0.018, 0.052, 0.045], "Ping", "#1f2937", "#334155", self._on_ping_sync),
            ([0.312, 0.018, 0.056, 0.045], "Send H-PI", "#0f766e", "#14b8a6", self._on_send_hpi),
        ]
        self._buttons = []
        for rect, label, col, hcol, cb in btn_specs:
            ax_b = self.fig.add_axes(rect)
            b = Button(ax_b, label, color=col, hovercolor=hcol)
            b.label.set_color("#f8fafc")
            b.label.set_fontsize(8.5)
            b.on_clicked(cb)
            self._buttons.append(b)

        slider_specs = [
            ([0.47, 0.245, 0.48, 0.024], "Throttle", -100, 100, 0, 2, "thr"),
            ([0.47, 0.195, 0.48, 0.024], "Turn", -100, 100, 0, 2, "trn"),
            ([0.47, 0.145, 0.48, 0.024], "Level", 0, 90, self.gs.level, 5, "lvl"),
            ([0.47, 0.095, 0.21, 0.024], "Steer(deg)", 0, 180, 90, 2, "steer"),
            ([0.74, 0.095, 0.21, 0.024], "Sonar(deg)", 0, 180, 90, 2, "sonar"),
            ([0.47, 0.045, 0.21, 0.024], "H-Kp", 0, 400, self.gs.heading_pi[0], 10, "hkp"),
            ([0.74, 0.045, 0.21, 0.024], "H-Ki", 0, 120, self.gs.heading_pi[1], 5, "hki"),
        ]
        self._sliders = {}
        for rect, name, lo, hi, init, step, key in slider_specs:
            ax_s = self.fig.add_axes(rect, facecolor="#161d29")
            sl = Slider(ax_s, name, lo, hi, valinit=init, valstep=step, color="#38bdf8")
            sl.label.set_color("#cbd5e1")
            sl.label.set_fontsize(8.5)
            sl.valtext.set_color("#38bdf8")
            sl.valtext.set_fontsize(8.5)
            sl.on_changed(lambda val, k=key: self._on_slider(k, val))
            self._sliders[key] = sl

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

    def _on_send_hpi(self, _e) -> None:
        kp = int(round(self._sliders["hkp"].val))
        ki = int(round(self._sliders["hki"].val))
        self._safe_call(lambda: self.gs.set_heading_pi(kp, ki, self.gs.heading_pi[2]), f"Sent Heading PI ({kp}, {ki})")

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

    # ------------------------------------------------------------------ 绘图
    def _draw_chassis_schematic(self, snap: dict) -> None:
        ax = self.ax_car
        ax.cla()
        ax.set_facecolor("#111824")
        ax.set_xlim(-1.6, 1.6)
        ax.set_ylim(-1.5, 1.8)
        ax.set_aspect("equal")
        ax.set_xticks([])
        ax.set_yticks([])

        tel = snap["telemetry"]
        dist = tel["distance_mm"]
        sonar_ang = snap["sonar_angle"]
        steer_ang = snap["steer_angle"]

        # 1. 前方超声雷达扇区（<350mm 变红警示）
        r_vis = 1.25 if dist == 0xFFFF else max(0.28, min(1.25, dist / 1500.0))
        center_deg = 90.0 + (sonar_ang - 90.0)
        sonar_col = "#ef4444" if (dist != 0xFFFF and dist < 350) else "#34d399"
        ax.add_patch(self.Wedge((0.0, 0.45), r_vis, center_deg - 16, center_deg + 16, color=sonar_col, alpha=0.22))
        ax.add_patch(self.Wedge((0.0, 0.45), r_vis, center_deg - 16, center_deg + 16, fill=False, ec=sonar_col, lw=1.4))
        dist_lbl = "N/A" if dist == 0xFFFF else f"{dist} mm"
        ax.text(0.0, 1.58, f"Sonar: {dist_lbl}  (Servo {sonar_ang} deg)", color=sonar_col, ha="center", fontsize=8.8, fontweight="bold")

        # 2. 车身矩形与四轮（前轮按转向角旋转）
        ax.add_patch(self.FancyBboxPatch((-0.42, -0.58), 0.84, 1.05, boxstyle="round,pad=0.06", fc="#1e293b", ec="#38bdf8", lw=2.0))
        ax.arrow(0.0, 0.05, 0.0, 0.35, head_width=0.10, head_length=0.10, fc="#fbbf24", ec="#fbbf24")
        ax.add_patch(self.Rectangle((-0.56, -0.45), 0.12, 0.36, fc="#64748b", ec="#cbd5e1", lw=1.0))
        ax.add_patch(self.Rectangle((0.44, -0.45), 0.12, 0.36, fc="#64748b", ec="#cbd5e1", lw=1.0))
        # 前轮转向示意
        ax.add_patch(self.Rectangle((-0.56, 0.12), 0.12, 0.32, fc="#38bdf8", ec="#e2e8f0", lw=1.0))
        ax.add_patch(self.Rectangle((0.44, 0.12), 0.12, 0.32, fc="#38bdf8", ec="#e2e8f0", lw=1.0))

        # 3. 5 路循迹红外 LED 灯带 (T1..T5)
        lmask = tel["line_mask"]
        for i in range(5):
            x = -0.32 + i * 0.16
            on = bool(lmask & (1 << i))
            ax.add_patch(self.Circle((x, 0.56), 0.055, fc="#fbbf24" if on else "#1e293b", ec="#94a3b8", lw=1.0))
            ax.text(x, 0.67, f"T{i+1}", color="#cbd5e1", ha="center", fontsize=7)

        # 4. 左右红外障碍灯
        ir = tel["ir_mask"]
        ax.add_patch(self.Circle((-0.38, 0.45), 0.045, fc="#ef4444" if (ir & 1) else "#1e293b", ec="#94a3b8"))
        ax.add_patch(self.Circle((0.38, 0.45), 0.045, fc="#ef4444" if (ir & 2) else "#1e293b", ec="#94a3b8"))

        # 5. 左右轮速条形柱
        max_cps = max(1000.0, snap["max_pulses"][0] * 20.0)
        hl = max(-0.8, min(0.8, tel["speed_l"] / max_cps * 0.8))
        hr = max(-0.8, min(0.8, tel["speed_r"] / max_cps * 0.8))
        ax.add_patch(self.Rectangle((-1.25, 0.0 if hl >= 0 else hl), 0.22, abs(hl), fc="#34d399" if hl >= 0 else "#f87171"))
        ax.add_patch(self.Rectangle((1.03, 0.0 if hr >= 0 else hr), 0.22, abs(hr), fc="#34d399" if hr >= 0 else "#f87171"))
        ax.text(-1.14, -1.05, f"L\n{tel['speed_l']}", color="#34d399", ha="center", fontsize=8, family="monospace")
        ax.text(1.14, -1.05, f"R\n{tel['speed_r']}", color="#34d399", ha="center", fontsize=8, family="monospace")

        # 6. 偏航与转向文字
        ax.text(0.0, -1.22, f"Yaw: {tel['yaw_deg']:+.1f} deg   |   Steer: {steer_ang} deg", color="#e2e8f0", ha="center", fontsize=8.5, family="monospace")
        conn_tag = "DEMO" if snap["demo_mode"] else (snap["port"] or "DISCONNECTED")
        tel_cnt = snap.get("telemetry_rx_count", 0)
        tel_age = snap.get("telemetry_age_s")
        tel_tag = f"TEL:{tel_cnt} ({tel_age:.1f}s)" if tel_age is not None else "TEL:WAITING..."
        ax.set_title(f"Chassis Live View [{conn_tag} | {tel_tag}]", color="#f8fafc", fontsize=9.5, pad=5)

    def _draw_status_box(self, snap: dict) -> None:
        ax = self.ax_stat
        ax.cla()
        ax.set_facecolor("#111824")
        ax.set_xlim(0, 1)
        ax.set_ylim(0, 1)
        ax.set_xticks([])
        ax.set_yticks([])

        tel = snap["telemetry"]
        st = snap["stats"]
        at = snap["autotune"]
        lmask = tel["line_mask"]
        line_bits = "".join("1" if (lmask & (1 << i)) else "0" for i in range(5))
        ir = tel["ir_mask"]
        logs = snap.get("logs") or []
        last_log = f"[{logs[-1]['tag']}] {logs[-1]['msg']}" if logs else (self.notice or "Waiting for telemetry...")
        lines = [
            f"MODE : {tel['mode_name']:<7s}  ARMED: {'YES' if tel['armed'] else 'NO ':<3s}  FS: {'YES' if tel['failsafe'] else 'NO '}",
            f"FLAGS: LINK={'ON ' if tel['link_ok'] else 'OFF'} PS2={'OK' if tel['ps2_ok'] else '--'} IMU={'OK' if tel['imu_ok'] else '--'} OBS={int(tel['obstacle'])} AVD={int(tel['avoiding'])}",
            f"SENS : Line={line_bits}(0x{lmask:02X}) IR=L{ir&1}/R{(ir>>1)&1} Spd={tel['speed_l']}/{tel['speed_r']}",
            f"DRIVE: Thr={tel['throttle']:+4d}%  Turn={tel['turn']:+4d}  Lv={snap['level']:2d}  CL={'ON' if snap['closed_loop'] else 'OFF'}  UART={'ON' if snap['uart_drive'] else 'OFF'}",
            f"STATS: TX={st['tx']} RX={st['rx']} TEL={snap.get('telemetry_rx_count',0)} ERR={st['err']}",
            f"TUNE : {at['status'][:48]}",
            f"LOG  : {last_log[:50]}",
        ]
        y = 0.90
        for idx, line in enumerate(lines):
            col = "#f87171" if (idx == 0 and tel["failsafe"]) else ("#34d399" if idx == 0 else ("#fbbf24" if idx == 6 else "#cbd5e1"))
            ax.text(0.025, y, line, color=col, fontsize=7.6, family="monospace", va="center")
            y -= 0.13

    def _draw_charts(self, snap: dict) -> None:
        hist = snap["history"]
        t = hist["t"]

        # 1. 轮速曲线
        ax = self.ax_spd
        ax.cla()
        ax.set_facecolor("#0b1018")
        if t:
            ax.plot(t, hist["speed_l"], color="#38bdf8", lw=1.4, label="Left (cps)")
            ax.plot(t, hist["speed_r"], color="#34d399", lw=1.4, label="Right (cps)")
            peak = max([500] + [abs(x) for x in hist["speed_l"]] + [abs(x) for x in hist["speed_r"]])
            ax.set_ylim(-peak * 1.15, peak * 1.15)
            ax.legend(loc="upper left", fontsize=7.5, facecolor="#111824", edgecolor="#334155", labelcolor="#e2e8f0")
        else:
            ax.text(0.5, 0.5, "Waiting for 10Hz telemetry...", color="#64748b", ha="center", va="center", fontsize=8.5, transform=ax.transAxes)
        ax.grid(True, color="#1e293b", lw=0.6)
        ax.tick_params(colors="#94a3b8", labelsize=7.5)
        ax.set_title("Wheel Speed L/R (counts/s)", color="#e2e8f0", fontsize=8.8, pad=3)

        # 2. 声呐距离曲线 + 350mm 门控红线
        ax = self.ax_dst
        ax.cla()
        ax.set_facecolor("#0b1018")
        if t:
            dvals = [np.nan if v is None else v for v in hist["dist"]]
            valid_d = [v for v in hist["dist"] if v is not None]
            ax.axhline(350.0, color="#ef4444", ls="--", lw=1.0, label="350mm Stop")
            if valid_d:
                ax.plot(t, dvals, color="#fbbf24", lw=1.4, label="Sonar (mm)")
                ax.set_ylim(0, max(1200.0, max(valid_d) * 1.15))
            else:
                ax.set_ylim(0, 2000.0)
                ax.text(0.5, 0.55, "Sonar N/A (0xFFFF - no echo)", color="#94a3b8", ha="center", va="center", fontsize=8.2, transform=ax.transAxes)
            ax.legend(loc="upper left", fontsize=7.5, facecolor="#111824", edgecolor="#334155", labelcolor="#e2e8f0")
        ax.grid(True, color="#1e293b", lw=0.6)
        ax.tick_params(colors="#94a3b8", labelsize=7.5)
        ax.set_title("Ultrasonic Distance (mm)", color="#e2e8f0", fontsize=8.8, pad=3)

        # 3. IMU 偏航曲线
        ax = self.ax_yaw
        ax.cla()
        ax.set_facecolor("#0b1018")
        if t:
            ax.plot(t, hist["yaw"], color="#a78bfa", lw=1.3)
            y_peak = max([30.0] + [abs(v) for v in hist["yaw"]])
            ax.set_ylim(-y_peak * 1.15, y_peak * 1.15)
        ax.grid(True, color="#1e293b", lw=0.6)
        ax.tick_params(colors="#94a3b8", labelsize=7.5)
        ax.set_title("IMU Yaw (deg)", color="#e2e8f0", fontsize=8.5, pad=3)

        # 4. 自动 PID 整定阶跃响应曲线
        ax = self.ax_tune
        ax.cla()
        ax.set_facecolor("#0b1018")
        at = snap["autotune"]
        if at["curve_t"]:
            ax.plot(at["curve_t"], at["curve_y"], color="#14b8a6", lw=1.5, label="Closed-Loop")
            ax.axhline(at["curve_sp"], color="#f472b6", ls="--", lw=1.0, label="Setpoint")
            ax.legend(loc="lower right", fontsize=7.0, facecolor="#111824", edgecolor="#334155", labelcolor="#e2e8f0")
        else:
            ax.text(0.5, 0.5, "Click [Auto-Tune]\nto identify FOPDT\n& optimize PID", color="#64748b", ha="center", va="center", fontsize=8, transform=ax.transAxes)
        ax.grid(True, color="#1e293b", lw=0.6)
        ax.tick_params(colors="#94a3b8", labelsize=7.5)
        ax.set_title("Auto-Tune Step Response", color="#e2e8f0", fontsize=8.5, pad=3)

    def render_once(self) -> None:
        snap = self.gs.snapshot()
        self._draw_chassis_schematic(snap)
        self._draw_status_box(snap)
        self._draw_charts(snap)

    def run(self) -> None:
        def _tick(_f):
            self.render_once()

        self._anim = self.FuncAnimation(self.fig, _tick, interval=120, cache_frame_data=False)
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
