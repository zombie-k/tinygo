#!/usr/bin/env python3
"""
vision/sim/sim3d.py — 智能小车行人跟随 Python 版 3D 闭环仿真器

与 vision/sim/sim3d.html 功能完全对齐，使用标准 matplotlib + numpy 实现，代码结构清晰易读：
  - 左侧 3D 世界视图：右手坐标系 (+X 前 / +Y 左 / +Z 上)、小车底盘、350mm 声呐扇区、
    俯仰云台与 3D 视锥、三维行人及实时几何标注（h_cam, H_person, h_torso, d_true, alpha）。
  - 右上 2D 模拟摄像头画中画 (640x480)：中心十字、±6% 死区、候选框、高亮选中框与误差连线。
  - 右下实时控制与几何遥测仪表盘 + 参数滑条 + 场景/视角切换 + 实时桥接 (SSE)。

用法：
  # 1. 本地离线仿真（默认绕圈场景）
  python3 vision/sim/sim3d.py

  # 2. 指定场景（circle / zigzag / approach / cross / manual）
  python3 vision/sim/sim3d.py --scenario cross

  # 3. 实时桥接模式（同步接收 Ubuntu PC follow-preview -ws :8765 的真实摄像头检测与决策）
  python3 vision/sim/sim3d.py --bridge http://127.0.0.1:8765

  # 4. 无界面渲染单帧预览图（便于自动化验证或无显示器服务器截图）
  python3 vision/sim/sim3d.py --scenario approach --steps 45 --save-preview /tmp/sim3d.png
"""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path
from typing import List, Optional, Tuple

import numpy as np

# 允许直接从任意目录运行 `python3 vision/sim/sim3d.py`
sys.path.insert(0, str(Path(__file__).resolve().parent))
from sim_core import BridgeClient, PinholeCamera, SimWorld  # noqa: E402


class Sim3DApp:
    def __init__(
        self,
        scenario: str = "circle",
        bridge_url: Optional[str] = None,
        headless: bool = False,
    ) -> None:
        import matplotlib
        if headless:
            matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        from matplotlib.animation import FuncAnimation
        from matplotlib.patches import Rectangle
        from matplotlib.widgets import Button, RadioButtons, Slider

        self.plt = plt
        self.Rectangle = Rectangle
        self.FuncAnimation = FuncAnimation

        self.world = SimWorld(scenario="live" if bridge_url else scenario)
        self.bridge_client: Optional[BridgeClient] = None
        if bridge_url:
            self.bridge_client = BridgeClient(bridge_url)
            self.bridge_client.start()

        self.paused = False
        self.view_mode = "persp"   # persp / top / side / chase
        self.export_notice = ""

        # 深色主题风格，与 HTML 仿真器视觉保持一致
        plt.rcParams["axes.unicode_minus"] = False
        self.fig = plt.figure(figsize=(14.5, 8.4), facecolor="#0d1117")
        self.fig.canvas.manager.set_window_title("TinyGo Smart Car - Python 3D Follow Simulator")

        # 布局：左侧 3D 视图，右侧 2D 相机 + 遥测面板 + 控件区
        self.ax3d = self.fig.add_axes([0.02, 0.20, 0.56, 0.76], projection="3d", facecolor="#0d1117")
        self.ax2d = self.fig.add_axes([0.61, 0.56, 0.37, 0.38], facecolor="#080c12")
        self.ax_info = self.fig.add_axes([0.61, 0.20, 0.37, 0.33], facecolor="#121822")
        self.ax_info.set_xticks([])
        self.ax_info.set_yticks([])

        self._apply_camera_view()

        if not headless:
            self._build_widgets(Button, RadioButtons, Slider)
            self.fig.canvas.mpl_connect("key_press_event", self._on_key)

    def _build_widgets(self, Button, RadioButtons, Slider) -> None:
        # 场景选择单选框
        ax_scen = self.fig.add_axes([0.02, 0.02, 0.13, 0.16], facecolor="#161d29")
        labels = ["circle", "zigzag", "approach", "cross", "manual", "live"]
        active_idx = labels.index(self.world.scenario) if self.world.scenario in labels else 0
        self.radio_scen = RadioButtons(ax_scen, labels, active=active_idx, activecolor="#38bdf8")
        for lbl in self.radio_scen.labels:
            lbl.set_color("#e6edf3")
            lbl.set_fontsize(8.5)
        self.radio_scen.on_clicked(self._on_scenario)

        # 视角预设与动作按钮
        btn_specs = [
            ([0.165, 0.125, 0.065, 0.045], "3D Persp", lambda _: self._set_view("persp")),
            ([0.235, 0.125, 0.065, 0.045], "Top", lambda _: self._set_view("top")),
            ([0.305, 0.125, 0.065, 0.045], "Side", lambda _: self._set_view("side")),
            ([0.375, 0.125, 0.065, 0.045], "Chase", lambda _: self._set_view("chase")),
            ([0.165, 0.065, 0.085, 0.045], "Pause/Go", self._on_pause),
            ([0.255, 0.065, 0.085, 0.045], "Stall 300ms", self._on_freeze),
            ([0.345, 0.065, 0.095, 0.045], "Reset", self._on_reset),
            ([0.165, 0.015, 0.140, 0.040], "Export Go Params", self._on_export_go),
        ]
        self._buttons = []
        for rect, text, cb in btn_specs:
            ax_b = self.fig.add_axes(rect)
            b = Button(ax_b, text, color="#1f2937", hovercolor="#334155")
            b.label.set_color("#e6edf3")
            b.label.set_fontsize(8.5)
            b.on_clicked(cb)
            self._buttons.append(b)

        # 实时物理与控制律参数滑条
        p = self.world.params
        slider_specs = [
            ([0.52, 0.145, 0.17, 0.022], "CamH(mm)", 100, 600, p.cam_height_mm, 10, "cam_height_mm"),
            ([0.52, 0.110, 0.17, 0.022], "PersonH", 1200, 2000, p.person_height_mm, 20, "person_height_mm"),
            ([0.52, 0.075, 0.17, 0.022], "VFOV(deg)", 45, 90, p.vfov_deg, 1, "vfov_deg"),
            ([0.52, 0.040, 0.17, 0.022], "MaxThr(%)", 10, 45, p.max_throttle, 1, "max_throttle"),
            ([0.79, 0.145, 0.17, 0.022], "TurnGain", 30, 100, p.turn_gain, 2, "turn_gain"),
            ([0.79, 0.110, 0.17, 0.022], "TurnKd", 0, 20, p.turn_kd, 1, "turn_kd"),
            ([0.79, 0.075, 0.17, 0.022], "Pitch°/s", 5, 60, p.pitch_max_deg_per_sec, 1, "pitch_max_deg_per_sec"),
            ([0.79, 0.040, 0.17, 0.022], "YOLO FPS", 4, 30, p.sim_vision_fps, 1, "sim_vision_fps"),
        ]
        self._sliders = []
        for rect, name, lo, hi, init, step, attr in slider_specs:
            ax_s = self.fig.add_axes(rect, facecolor="#161d29")
            sl = Slider(ax_s, name, lo, hi, valinit=init, valstep=step, color="#38bdf8")
            sl.label.set_color("#cbd5e1")
            sl.label.set_fontsize(8)
            sl.valtext.set_color("#38bdf8")
            sl.valtext.set_fontsize(8)
            sl.on_changed(lambda val, k=attr: self._on_slider(k, val))
            self._sliders.append(sl)

    def _on_slider(self, key: str, val: float) -> None:
        if key == "disagree_pct":
            self.world.params.disagree_ratio = float(val) / 100.0
        elif key in ("max_throttle", "pitch_step"):
            setattr(self.world.params, key, int(round(val)))
        else:
            setattr(self.world.params, key, float(val))

    def _on_scenario(self, label: str) -> None:
        self.world.reset(label)

    def _set_view(self, mode: str) -> None:
        self.view_mode = mode
        self._apply_camera_view()

    def _apply_camera_view(self) -> None:
        if self.view_mode == "top":
            self.ax3d.view_init(elev=88, azim=-90)
        elif self.view_mode == "side":
            self.ax3d.view_init(elev=6, azim=-90)
        elif self.view_mode == "chase":
            az = math.degrees(self.world.car.yaw) - 180.0
            self.ax3d.view_init(elev=22, azim=az)
        else:
            self.ax3d.view_init(elev=26, azim=-132)

    def _on_pause(self, _event) -> None:
        self.paused = not self.paused

    def _on_freeze(self, _event) -> None:
        self.world.toggle_camera_freeze()

    def _on_reset(self, _event) -> None:
        self.world.reset()

    def _on_export_go(self, _event=None) -> None:
        snippet = self.world.params.to_go_default_params()
        out_file = Path(__file__).resolve().parent / "exported_params.go.txt"
        out_file.write_text(snippet, encoding="utf-8")
        print("\n" + snippet)
        self.export_notice = f"Exported -> {out_file.name}"

    def _on_key(self, event) -> None:
        step = 0.22
        if event.key in ("w", "up"):
            self.world.move_manual_person(step, 0.0)
        elif event.key in ("s", "down"):
            self.world.move_manual_person(-step, 0.0)
        elif event.key in ("a", "left"):
            self.world.move_manual_person(0.0, step)
        elif event.key in ("d", "right"):
            self.world.move_manual_person(0.0, -step)
        elif event.key == " ":
            self.paused = not self.paused
        elif event.key == "r":
            self.world.reset()
        elif event.key == "e":
            self._on_export_go()

    def _draw_3d_scene(self) -> None:
        ax = self.ax3d
        elev, azim = ax.elev, ax.azim
        ax.cla()
        ax.set_facecolor("#0d1117")
        for axis in (ax.xaxis, ax.yaxis, ax.zaxis):
            axis.pane.set_facecolor((0.07, 0.10, 0.14, 0.92))
            axis.pane.set_edgecolor("#1e293b")
        if self.view_mode == "chase":
            ax.view_init(elev=22, azim=math.degrees(self.world.car.yaw) - 180.0)
        else:
            ax.view_init(elev=elev, azim=azim)

        w = self.world
        car = w.car
        p = w.params

        # 1. 地面 0.5m 网格与世界坐标轴 (+X 红 / +Y 绿 / +Z 蓝)
        cx_c, cy_c = round(car.x * 2) / 2, round(car.y * 2) / 2
        span = 3.5
        for g in np.arange(cx_c - span, cx_c + span + 0.01, 0.5):
            ax.plot([g, g], [cy_c - span, cy_c + span], [0, 0], color="#1e293b", lw=0.6)
        for g in np.arange(cy_c - span, cy_c + span + 0.01, 0.5):
            ax.plot([cx_c - span, cx_c + span], [g, g], [0, 0], color="#1e293b", lw=0.6)

        ax.plot([0, 0.8], [0, 0], [0, 0], color="#ef4444", lw=2.0)
        ax.plot([0, 0], [0, 0.8], [0, 0], color="#22c55e", lw=2.0)
        ax.plot([0, 0], [0, 0], [0, 0.8], color="#3b82f6", lw=2.0)
        ax.text(0.85, 0, 0.02, "+X", color="#ef4444", fontsize=8)
        ax.text(0, 0.85, 0.02, "+Y", color="#22c55e", fontsize=8)
        ax.text(0, 0, 0.85, "+Z", color="#3b82f6", fontsize=8)

        # 2. 小车轨迹
        if len(car.trail) > 1:
            tx = [pt[0] for pt in car.trail]
            ty = [pt[1] for pt in car.trail]
            ax.plot(tx, ty, [0.01] * len(tx), color="#38bdf8", lw=1.4, alpha=0.6)

        # 3. 小车底盘矩形与朝向箭头
        c, s = math.cos(car.yaw), math.sin(car.yaw)
        L, W = 0.28, 0.20
        local_rect = [(L / 2, W / 2), (L / 2, -W / 2), (-L / 2, -W / 2), (-L / 2, W / 2), (L / 2, W / 2)]
        rx = [car.x + c * lx - s * ly for lx, ly in local_rect]
        ry = [car.y + s * lx + c * ly for lx, ly in local_rect]
        ax.plot(rx, ry, [0.05] * 5, color="#38bdf8", lw=2.2)
        ax.plot(rx, ry, [0.12] * 5, color="#38bdf8", lw=1.4)
        for i in range(4):
            ax.plot([rx[i], rx[i]], [ry[i], ry[i]], [0.05, 0.12], color="#38bdf8", lw=1.2)
        ax.plot([car.x, car.x + 0.35 * c], [car.y, car.y + 0.35 * s], [0.12, 0.12], color="#fbbf24", lw=2.0)

        # 4. 350mm 超声门控扇区（触发时高亮红色）
        sonar_col = "#ef4444" if w.sonar_hit else "#34d399"
        sx0, sy0 = car.x + 0.14 * c, car.y + 0.14 * s
        arc_ang = np.linspace(car.yaw - math.radians(15), car.yaw + math.radians(15), 11)
        r_sonar = p.sonar_stop_mm / 1000.0
        ax.plot(
            [sx0] + [sx0 + r_sonar * math.cos(a) for a in arc_ang] + [sx0],
            [sy0] + [sy0 + r_sonar * math.sin(a) for a in arc_ang] + [sy0],
            [0.06] * (len(arc_ang) + 2),
            color=sonar_col, lw=1.6, alpha=0.85,
        )

        # 5. 俯仰云台立柱 + 3D 摄像头视锥
        cam_o = PinholeCamera.camera_origin_world(car, p)
        ax.plot([cam_o[0], cam_o[0]], [cam_o[1], cam_o[1]], [0.12, cam_o[2]], color="#f59e0b", lw=2.2)
        ax.scatter([cam_o[0]], [cam_o[1]], [cam_o[2]], color="#f59e0b", s=35)
        ax.text(cam_o[0] - 0.15, cam_o[1] - 0.35, cam_o[2] + 0.18, f"h_cam={int(p.cam_height_mm)}mm", color="#fbbf24", fontsize=7.5)

        frustum = PinholeCamera.frustum_corners_world(car, p, depth_m=2.6)
        for corner in frustum:
            ax.plot([cam_o[0], corner[0]], [cam_o[1], corner[1]], [cam_o[2], corner[2]], color="#38bdf8", lw=0.9, alpha=0.45)
        fx = [pt[0] for pt in frustum] + [frustum[0][0]]
        fy = [pt[1] for pt in frustum] + [frustum[0][1]]
        fz = [pt[2] for pt in frustum] + [frustum[0][2]]
        ax.plot(fx, fy, fz, color="#38bdf8", lw=1.0, alpha=0.55)

        # 6. 三维行人 + 几何尺寸标注
        for idx, person in enumerate(w.people):
            is_main = (idx == 0)
            col = "#34d399" if is_main else "#a78bfa"
            H = person.height_m
            torso_z = H * 0.5
            # 简化火柴人骨架（双腿、躯干、双臂、头部）
            ax.plot([person.x, person.x], [person.y - 0.10, person.y], [0.0, H * 0.45], color=col, lw=2.2)
            ax.plot([person.x, person.x], [person.y + 0.10, person.y], [0.0, H * 0.45], color=col, lw=2.2)
            ax.plot([person.x, person.x], [person.y, person.y], [H * 0.45, H * 0.84], color=col, lw=2.8)
            ax.plot([person.x, person.x], [person.y - 0.22, person.y + 0.22], [H * 0.72, H * 0.72], color=col, lw=2.0)
            ax.scatter([person.x], [person.y], [H * 0.92], color=col, s=65)

            if is_main:
                # 躯干中心视线虚线 & 真实地面水平距离标注
                ax.plot([cam_o[0], person.x], [cam_o[1], person.y], [cam_o[2], torso_z], color="#f472b6", ls="--", lw=1.1)
                ax.plot([car.x, person.x], [car.y, person.y], [0.02, 0.02], color="#94a3b8", ls=":", lw=1.1)
                d_true = math.hypot(person.x - car.x, person.y - car.y)
                mx, my = (car.x + person.x) * 0.5, (car.y + person.y) * 0.5
                ax.text(mx, my, 0.08, f"d_true={d_true:.2f}m", color="#e2e8f0", fontsize=8)
                ax.text(person.x, person.y, H + 0.12, f"{person.label} H={int(H*1000)}mm\ntorso={int(torso_z*1000)}mm", color=col, fontsize=7.5)

        ax.set_xlim(cx_c - span, cx_c + span)
        ax.set_ylim(cy_c - span, cy_c + span)
        ax.set_zlim(0.0, 2.35)
        ax.set_xlabel("X (m)", color="#94a3b8", fontsize=8)
        ax.set_ylabel("Y (m)", color="#94a3b8", fontsize=8)
        ax.set_zlabel("Z (m)", color="#94a3b8", fontsize=8)
        ax.tick_params(colors="#64748b", labelsize=7)
        title_mode = f"LIVE BRIDGE ({'OK' if w.bridge_alive else 'WAIT'})" if w.scenario == "live" else f"Scenario: {w.scenario}"
        ax.set_title(f"3D World Coordinate Simulation  [{title_mode}]", color="#e6edf3", fontsize=10, pad=6)

    def _draw_2d_camera(self) -> None:
        ax = self.ax2d
        ax.cla()
        ax.set_facecolor("#080c12")
        p = self.world.params
        W, H = p.frame_w, p.frame_h
        ax.set_xlim(0, W)
        ax.set_ylim(H, 0)
        ax.set_xticks([])
        ax.set_yticks([])

        # 死区与中心十字
        cx, cy = W * 0.5, H * 0.5
        dzw, dzh = p.deadzone * cx, p.vert_deadzone * cy
        ax.add_patch(self.Rectangle((cx - dzw, cy - dzh), dzw * 2, dzh * 2, fill=False, ec="#fbbf24", ls="--", lw=1.0, alpha=0.7))
        ax.plot([cx - 14, cx + 14], [cy, cy], color="#e2e8f0", lw=1.0, alpha=0.8)
        ax.plot([cx, cx], [cy - 14, cy + 14], color="#e2e8f0", lw=1.0, alpha=0.8)

        dec = self.world.decision
        if dec.pred_box is not None and dec.pred_box.w > 0 and dec.pred_box.h > 0:
            pb = dec.pred_box
            ax.add_patch(self.Rectangle((pb.x, pb.y), pb.w, pb.h, fill=False, ec="#22d3ee", ls="--", lw=1.3, alpha=0.85))
            ax.text(pb.x + 3, min(H - 6, pb.y + pb.h + 12), "PRED", color="#22d3ee", fontsize=7.5, family="monospace")
        for i, b in enumerate(self.world.boxes):
            is_sel = (i == dec.selected_index)
            if is_sel:
                col = "#f87171" if dec.state == "VETO" else ("#fbbf24" if dec.track_locked else "#34d399")
                lw = 2.4
                tag = "VETO" if dec.state == "VETO" else ("LOCKED" if dec.track_locked else "TARGET")
            else:
                col = "#38bdf8"
                lw = 1.2
                tag = b.label
            ax.add_patch(self.Rectangle((b.x, b.y), b.w, b.h, fill=False, ec=col, lw=lw))
            tx, ty = b.x + b.w * 0.5, b.y + b.h * 0.5
            if is_sel:
                ax.plot([cx, tx], [cy, ty], color="#f472b6", lw=1.6)
                ax.scatter([tx], [ty], color=col, s=30, zorder=5)
            ax.text(b.x + 3, max(16, b.y - 5), f"{tag} h={int(b.h / H * 100)}%", color=col, fontsize=8, family="monospace")

        if self.world.camera_frozen:
            ax.text(14, 30, "CAMERA FROZEN (300ms STOP)", color="#f87171", fontsize=9, fontweight="bold")
        ax.set_title(f"Camera View ({int(W)}x{int(H)})  |  State: {dec.state}", color="#e6edf3", fontsize=9.5, pad=4)

    def _draw_telemetry_panel(self) -> None:
        ax = self.ax_info
        ax.cla()
        ax.set_facecolor("#121822")
        ax.set_xlim(0, 1)
        ax.set_ylim(0, 1)
        ax.set_xticks([])
        ax.set_yticks([])

        w = self.world
        p = w.params
        dec = w.decision
        alpha = (w.cmd.pitch - p.pitch_level) * p.pitch_sign
        d_true = math.hypot(w.people[0].x - w.car.x, w.people[0].y - w.car.y) if w.people else 0.0
        db = f"{dec.box_dist_mm/1000:.2f}m" if dec.box_dist_mm > 0 else "--"
        dp = f"{dec.pitch_dist_mm/1000:.2f}m" if dec.pitch_dist_mm > 0 else "--"
        sonar_txt = f"{int(w.sonar_mm)}mm {'[STOP]' if w.sonar_hit else ''}" if w.sonar_mm >= 0 else "clear"

        clip_txt = "TOP+BOT" if (dec.top_clipped and dec.bottom_clipped) else ("BOT" if dec.bottom_clipped else ("TOP" if dec.top_clipped else "NO"))
        lines = [
            f"STATE   : {dec.state}   LOCK: {dec.track_locked}   CLIP: {clip_txt}   VETO: {dec.dist_disagree}",
            f"DRIVE   : Thr={w.gated_thr:+3d}%  Turn={w.gated_turn:+3d} (P={dec.turn_p:+.1f} D={dec.turn_d:+.1f})  L/R=({w.car.wheel_l:+3d},{w.car.wheel_r:+3d})",
            f"GIMBAL  : Pitch={w.cmd.pitch:3d} deg (alpha={alpha:+3d}°)  Rate={int(p.pitch_max_deg_per_sec)}°/s  Moved={dec.pitch_moved}",
            f"DIST    : d_true={d_true:.2f}m   d_box={db}   d_pitch={dp}   Sonar={sonar_txt}",
            f"ERRORS  : eX={dec.horiz_err:+.3f}  eY={dec.vert_err:+.3f}  hRatio={dec.height_ratio:.2f}  vX={dec.vel_cx:+.0f}px/s",
            f"GEOM    : CamH={int(p.cam_height_mm)}mm  PersonH={int(p.person_height_mm)}mm  VFOV={int(p.vfov_deg)}°  SimFPS={int(p.sim_vision_fps)}",
        ]
        if w.scenario == "live":
            lines.append(f"BRIDGE  : {'CONNECTED' if w.bridge_alive else 'WAITING...'}   FPS={w.bridge_fps:.1f}   Infer={w.bridge_infer_ms:.1f}ms")
        else:
            extra = f" | {self.export_notice}" if self.export_notice else " | E export Go"
            lines.append("KEYS    : WASD/Arrows (manual) | Space pause | R reset" + extra)

        y = 0.88
        for idx, line in enumerate(lines):
            col = "#34d399" if idx == 0 else ("#fbbf24" if idx in (1, 2) else "#cbd5e1")
            if w.sonar_hit and idx == 3:
                col = "#f87171"
            ax.text(0.03, y, line, color=col, fontsize=8.4, family="monospace", va="center")
            y -= 0.13

    def render_once(self) -> None:
        self._draw_3d_scene()
        self._draw_2d_camera()
        self._draw_telemetry_panel()

    def run(self) -> None:
        def _tick(_frame):
            if not self.paused:
                self.world.step(0.05, self.bridge_client)
            self.render_once()

        self._anim = self.FuncAnimation(self.fig, _tick, interval=50, cache_frame_data=False)
        self.plt.show()
        if self.bridge_client:
            self.bridge_client.stop()

    def save_preview(self, out_path: str, steps: int = 40) -> None:
        for _ in range(steps):
            self.world.step(0.05, self.bridge_client)
        self.render_once()
        self.fig.savefig(out_path, dpi=130, facecolor=self.fig.get_facecolor())
        if self.bridge_client:
            self.bridge_client.stop()


def main() -> None:
    parser = argparse.ArgumentParser(description="TinyGo Smart Car Python 3D Follow Simulator")
    parser.add_argument("--scenario", default="circle", choices=["circle", "zigzag", "approach", "cross", "manual", "live"])
    parser.add_argument("--bridge", default="", help="实时桥接地址，如 http://127.0.0.1:8765（自动进入 live 模式）")
    parser.add_argument("--save-preview", default="", help="无界面运行若干步后保存 PNG 截图路径")
    parser.add_argument("--steps", type=int, default=40, help="--save-preview 仿真步数（每步 50ms）")
    args = parser.parse_args()

    headless = bool(args.save_preview)
    app = Sim3DApp(scenario=args.scenario, bridge_url=args.bridge or None, headless=headless)
    if headless:
        app.save_preview(args.save_preview, steps=args.steps)
        print(f"Saved Python 3D simulator preview to {args.save_preview}")
    else:
        app.run()


if __name__ == "__main__":
    main()
