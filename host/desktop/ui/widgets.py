"""host/desktop/ui/widgets.py — 脏门控 QPainter 控件（摇杆 / 2D 底盘 / 示波器 / 视觉画布；仅限 Qt 主线程）。

性能与协议对齐要点：
  - 所有高频 paintEvent 画笔与颜色在 __init__ 预分配，零每帧 QColor/QPen 分配；
  - JoystickPad 显式区分“未连接”与“视觉追踪接管中 / Auto-Tune 运行中”；
  - VisionCanvas 原生适配 Relay v2 VisionMeta（直接读取 decision / cmd / detect.Box / 5&17 关键点），
    支持 PAUSED / BLOCKED 变色与 block_reason HUD 显示；
  - ChassisCanvas 适配 Protocol v2 独立 steer_deg 与 distance_mm==0 (DISTANCE_INVALID)。
"""
from __future__ import annotations

import math
from typing import Any, Callable, Dict, List, Optional, Tuple

import protocol_gen as pgen
from ui.gating import SONAR_STOP_MM, filter_keypoints, line_error
from ui.qt_compat import (
    AlignCenter, AlignLeft, AlignVCenter, Antialiasing, ClickFocus,
    DashLine, DotLine, LeftButton, NoBrush, NoPen, QtCore, QtGui, QtWidgets,
)
from ui.theme import COCO17_EDGES, FACE_KP_COLORS, MONO_FONT


class JoystickPad(QtWidgets.QWidget):
    """2D 弹簧回中虚拟摇杆：上推正油门、右推正转向；清晰区分“未连接”与“视觉追踪接管中”。"""

    DEADZONE = 0.06

    def __init__(self, parent=None) -> None:
        super().__init__(parent)
        self.setMinimumSize(180, 180)
        self.setFocusPolicy(ClickFocus)
        self.on_change: Optional[Callable[[int, int, bool], None]] = None
        self.hold = False
        self.live = False
        self._disabled_reason = "未连接"
        self._x = 0.0
        self._y = 0.0
        self._dragging = False
        self._external = False

        # 预分配静态颜色与画笔
        self._c_bg = QtGui.QColor("#0b1018")
        self._c_pad = QtGui.QColor("#111a28")
        self._c_text_dim = QtGui.QColor("#64748b")
        self._c_text_off = QtGui.QColor("#94a3b8")
        self._c_text_on = QtGui.QColor("#e2e8f0")
        self._c_warn = QtGui.QColor("#f59e0b")
        self._c_info = QtGui.QColor("#60a5fa")
        self._c_ext = QtGui.QColor("#fbbf24")
        self._c_drag = QtGui.QColor("#38bdf8")
        self._c_vec_off = QtGui.QColor("#475569")
        self._pen_ring_live = QtGui.QPen(QtGui.QColor("#10b981"), 2.0)
        self._pen_ring_off = QtGui.QPen(QtGui.QColor("#334155"), 2.0)
        self._pen_ring_idle = QtGui.QPen(QtGui.QColor("#475569"), 2.0)
        self._pen_grid = QtGui.QPen(QtGui.QColor("#1f2b3e"), 1.0, DashLine)
        self._pen_dz = QtGui.QPen(QtGui.QColor("#334155"), 1.0)
        self._pen_knob_on = QtGui.QPen(QtGui.QColor("#e2e8f0"), 1.5)
        self._pen_knob_off = QtGui.QPen(QtGui.QColor("#94a3b8"), 1.5)

    def set_status(self, *, live: bool, disabled_reason: str) -> None:
        if self.live != live or self._disabled_reason != disabled_reason:
            self.live = live
            self._disabled_reason = disabled_reason
            self.update()

    @property
    def disabled_reason(self) -> str:
        return self._disabled_reason

    def value(self) -> Tuple[int, int]:
        return int(round(self._x * 100)), int(round(self._y * 100))

    def set_external(self, turn: int, throttle: int) -> None:
        if self._dragging:
            return
        nx = max(-1.0, min(1.0, turn / 100.0))
        ny = max(-1.0, min(1.0, throttle / 100.0))
        ext = bool(turn or throttle)
        if ext != self._external or abs(nx - self._x) > 1e-4 or abs(ny - self._y) > 1e-4:
            self._external = ext
            self._x, self._y = nx, ny
            self.update()

    def recenter(self, notify: bool = True) -> None:
        changed = (self._x != 0.0 or self._y != 0.0 or self._dragging or self._external)
        self._x = self._y = 0.0
        self._dragging = False
        self._external = False
        if changed:
            self.update()
        if notify and self.on_change:
            self.on_change(0, 0, True)

    def _geom(self) -> Tuple[float, float, float]:
        w, h = self.width(), self.height()
        r = min(w, h) * 0.5 - 28
        return w * 0.5, h * 0.5, max(20.0, r)

    def _set_from_pos(self, pos) -> None:
        cx, cy, r = self._geom()
        dx = (pos.x() - cx) / r
        dy = -(pos.y() - cy) / r
        mag = math.hypot(dx, dy)
        if mag > 1.0:
            dx, dy = dx / mag, dy / mag
        if abs(dx) < self.DEADZONE:
            dx = 0.0
        if abs(dy) < self.DEADZONE:
            dy = 0.0
        self._x, self._y = dx, dy
        self.update()
        if self.on_change:
            t, thr = self.value()
            self.on_change(t, thr, False)

    @staticmethod
    def _event_pos(ev):
        return ev.position() if hasattr(ev, "position") else ev.pos()

    def mousePressEvent(self, ev) -> None:
        if ev.button() == LeftButton:
            self._dragging = True
            self._external = False
            self._set_from_pos(self._event_pos(ev))

    def mouseMoveEvent(self, ev) -> None:
        if self._dragging:
            self._set_from_pos(self._event_pos(ev))

    def mouseReleaseEvent(self, ev) -> None:
        if ev.button() == LeftButton and self._dragging:
            self._dragging = False
            if not self.hold:
                self.recenter(notify=True)

    def paintEvent(self, _ev) -> None:
        p = QtGui.QPainter(self)
        p.setRenderHint(Antialiasing)
        cx, cy, r = self._geom()
        p.fillRect(self.rect(), self._c_bg)
        enabled = self.isEnabled()

        p.setPen(self._pen_ring_live if (enabled and self.live) else (self._pen_ring_off if not enabled else self._pen_ring_idle))
        p.setBrush(self._c_pad)
        p.drawEllipse(QtCore.QPointF(cx, cy), r, r)
        p.setPen(self._pen_grid)
        p.setBrush(NoBrush)
        p.drawEllipse(QtCore.QPointF(cx, cy), r * 0.5, r * 0.5)
        p.drawLine(QtCore.QPointF(cx - r, cy), QtCore.QPointF(cx + r, cy))
        p.drawLine(QtCore.QPointF(cx, cy - r), QtCore.QPointF(cx, cy + r))

        dz = r * self.DEADZONE
        p.setPen(self._pen_dz)
        p.drawRect(QtCore.QRectF(cx - dz, cy - dz, dz * 2, dz * 2))

        p.setPen(self._c_text_dim)
        f = p.font()
        f.setPointSize(8)
        p.setFont(f)
        p.drawText(QtCore.QRectF(cx - 40, cy - r - 2, 80, 14), AlignCenter, "前进 +")
        p.drawText(QtCore.QRectF(cx - 40, cy + r - 12, 80, 14), AlignCenter, "后退 −")
        p.drawText(QtCore.QRectF(cx - r + 2, cy - 16, 40, 14), AlignLeft, "左")
        p.drawText(QtCore.QRectF(cx + r - 22, cy - 16, 20, 14), AlignLeft, "右")

        kx, ky = cx + self._x * r, cy - self._y * r
        vec_col = self._c_vec_off if not enabled else (self._c_text_dim if not self.live else (self._c_ext if self._external else self._c_drag))
        p.setPen(QtGui.QPen(vec_col, 3.0))
        p.drawLine(QtCore.QPointF(cx, cy), QtCore.QPointF(kx, ky))
        p.setPen(self._pen_knob_on if enabled else self._pen_knob_off)
        p.setBrush(vec_col)
        p.drawEllipse(QtCore.QPointF(kx, ky), 15, 15)

        t, thr = self.value()
        f.setFamily(MONO_FONT)
        f.setPointSize(9)
        f.setBold(True)
        p.setFont(f)
        p.setPen(self._c_text_on if enabled else self._c_text_off)
        txt = f"油门 {thr:+d}  转向 {t:+d}" + ("  [HOLD]" if self.hold else "")
        p.drawText(QtCore.QRectF(0, self.height() - 16, self.width(), 14), AlignCenter, txt)
        if not enabled:
            banner_txt = self._disabled_reason or "未连接"
            p.setPen(self._c_info if "视觉" in banner_txt else self._c_text_off)
            p.drawText(QtCore.QRectF(0, 2, self.width(), 14), AlignCenter, banner_txt)
        elif not self.live:
            p.setPen(self._c_warn)
            p.drawText(QtCore.QRectF(0, 2, self.width(), 14), AlignCenter, "预览：未 Offboard+Armed，不会驱动车轮")


class ChassisCanvas(QtWidgets.QWidget):
    """QPainter 2D 底盘态势图（Protocol v2：独立 steer_deg + distance_mm==0 无效 + CCW 正偏航罗盘）。"""

    SONAR_RANGE_MM = 2000.0

    def __init__(self, parent=None) -> None:
        super().__init__(parent)
        self.setMinimumSize(280, 240)
        self._snap: Dict[str, Any] = {}
        self._c_bg = QtGui.QColor("#0b1018")
        self._c_body = QtGui.QColor("#1e293b")
        self._c_off = QtGui.QColor("#0f172a")
        self._c_wheel_idle = QtGui.QColor("#334155")
        self._c_fwd = QtGui.QColor("#10b981")
        self._c_rev = QtGui.QColor("#f87171")
        self._c_near = QtGui.QColor("#ef4444")
        self._c_safe = QtGui.QColor("#34d399")
        self._c_amber = QtGui.QColor("#fbbf24")
        self._c_text = QtGui.QColor("#cbd5e1")
        self._c_dim = QtGui.QColor("#94a3b8")
        self._c_muted = QtGui.QColor("#64748b")
        self._pen_ring = QtGui.QPen(QtGui.QColor("#1e293b"), 1.0, DotLine)
        self._pen_stop = QtGui.QPen(QtGui.QColor("#ef4444"), 1.2, DashLine)
        self._pen_axis = QtGui.QPen(QtGui.QColor("#475569"), 1.0, DashLine)
        self._pen_body = QtGui.QPen(QtGui.QColor("#38bdf8"), 2.0)
        self._pen_wheel = QtGui.QPen(QtGui.QColor("#94a3b8"), 1.0)
        self._pen_vec = QtGui.QPen(QtGui.QColor("#fbbf24"), 2.6)
        self._pen_yaw = QtGui.QPen(QtGui.QColor("#a78bfa"), 2.4)
        self._pen_compass = QtGui.QPen(QtGui.QColor("#334155"), 1.5)

    def update_snapshot(self, snap: Dict[str, Any]) -> None:
        self._snap = snap
        self.update()

    def paintEvent(self, _ev) -> None:
        p = QtGui.QPainter(self)
        p.setRenderHint(Antialiasing)
        w, h = self.width(), self.height()
        p.fillRect(0, 0, w, h, self._c_bg)
        if not self._snap or not self._snap.get("connected"):
            p.setPen(self._c_muted)
            p.drawText(self.rect(), AlignCenter, "等待连接…")
            return

        snap = self._snap
        tel = snap["telemetry"]
        dist = int(tel.get("distance_mm", pgen.DISTANCE_INVALID))
        raw_sonar = int(tel.get("sonar_deg", pgen.ANGLE_INVALID))
        sonar_ang = raw_sonar if 0 <= raw_sonar <= 180 else 90
        raw_steer = int(tel.get("steer_deg", pgen.ANGLE_INVALID))
        steer_ang = raw_steer if 0 <= raw_steer <= 180 else 90

        cx, cy = w * 0.5, h * 0.60
        body_w, body_h = 72.0, 104.0
        nose_y = cy - body_h * 0.5
        radar_r = min(w * 0.46, nose_y - 26)

        if tel.get("avoiding") or tel.get("obstacle"):
            glow = QtGui.QColor("#f97316" if tel.get("avoiding") else "#ef4444")
            glow.setAlpha(55)
            p.setPen(NoPen)
            p.setBrush(glow)
            p.drawRoundedRect(QtCore.QRectF(cx - body_w * 0.5 - 14, cy - body_h * 0.5 - 14, body_w + 28, body_h + 28), 18, 18)

        def mm_to_px(mm: float) -> float:
            return radar_r * max(0.0, min(1.0, mm / self.SONAR_RANGE_MM))

        p.setBrush(NoBrush)
        p.setPen(self._pen_ring)
        for mm in (500, 1000, 1500, 2000):
            rr = mm_to_px(mm)
            p.drawArc(QtCore.QRectF(cx - rr, nose_y - rr, rr * 2, rr * 2), 0, 180 * 16)
        rs = mm_to_px(SONAR_STOP_MM)
        p.setPen(self._pen_stop)
        p.drawArc(QtCore.QRectF(cx - rs, nose_y - rs, rs * 2, rs * 2), 0, 180 * 16)

        valid = dist != pgen.DISTANCE_INVALID and dist < 0xFFFF
        near = valid and dist < SONAR_STOP_MM
        scol = self._c_near if near else self._c_safe
        r_hit = mm_to_px(dist) if valid else radar_r
        fill = QtGui.QColor(scol)
        fill.setAlpha(70 if valid else 25)
        p.setBrush(fill)
        p.setPen(QtGui.QPen(scol, 1.4))
        p.drawPie(QtCore.QRectF(cx - r_hit, nose_y - r_hit, r_hit * 2, r_hit * 2), int((sonar_ang - 15) * 16), int(30 * 16))
        rad = math.radians(sonar_ang)
        p.setPen(self._pen_axis)
        p.drawLine(QtCore.QPointF(cx, nose_y), QtCore.QPointF(cx + radar_r * math.cos(rad), nose_y - radar_r * math.sin(rad)))

        p.setBrush(self._c_body)
        p.setPen(self._pen_body)
        p.drawRoundedRect(QtCore.QRectF(cx - body_w * 0.5, cy - body_h * 0.5, body_w, body_h), 9, 9)

        def draw_wheel(x: float, y: float, ang_deg: float, col: QtGui.QColor) -> None:
            p.save()
            p.translate(x, y)
            p.rotate(ang_deg)
            p.setPen(self._pen_wheel)
            p.setBrush(col)
            p.drawRoundedRect(QtCore.QRectF(-6, -14, 12, 28), 3, 3)
            p.restore()

        steer_dev = max(-40.0, min(40.0, -(steer_ang - 90.0)))
        max_cps = max(1000.0, snap.get("max_pulses", (422, 418))[0] * 20.0)
        sl, sr = int(tel.get("speed_l", 0)), int(tel.get("speed_r", 0))
        spd_col = lambda v: self._c_wheel_idle if abs(v) < 20 else (self._c_fwd if v > 0 else self._c_rev)

        fy, ry = cy - body_h * 0.32, cy + body_h * 0.32
        draw_wheel(cx - body_w * 0.5 - 8, fy, steer_dev, self._c_wheel_idle)
        draw_wheel(cx + body_w * 0.5 + 8, fy, steer_dev, self._c_wheel_idle)
        draw_wheel(cx - body_w * 0.5 - 8, ry, 0.0, spd_col(sl))
        draw_wheel(cx + body_w * 0.5 + 8, ry, 0.0, spd_col(sr))

        thr, trn = int(tel.get("throttle", 0)), int(tel.get("turn", 0))
        vx, vy = cx + trn * 0.28, cy - thr * 0.36
        p.setPen(self._pen_vec)
        p.drawLine(QtCore.QPointF(cx, cy + 6), QtCore.QPointF(vx, vy))
        p.setBrush(self._c_amber)
        p.drawEllipse(QtCore.QPointF(vx, vy), 3.5, 3.5)

        lmask = int(tel.get("line_mask", 0))
        led_y = nose_y + 12
        for i in range(5):
            lx = cx - 28 + i * 14
            p.setBrush(self._c_amber if (lmask & (1 << i)) else self._c_off)
            p.setPen(self._pen_wheel)
            p.drawEllipse(QtCore.QPointF(lx, led_y), 5, 5)
        err = line_error(lmask)
        bar_y = led_y + 11
        p.setPen(self._pen_compass)
        p.drawLine(QtCore.QPointF(cx - 30, bar_y), QtCore.QPointF(cx + 30, bar_y))
        if err is not None:
            p.setPen(self._pen_vec)
            p.drawLine(QtCore.QPointF(cx, bar_y), QtCore.QPointF(cx + err / 200.0 * 28, bar_y))

        ir = int(tel.get("ir_mask", 0))
        for bit, sx in ((1, -1), (2, 1)):
            on = bool(ir & bit)
            p.setBrush(self._c_near if on else self._c_off)
            p.setPen(self._pen_wheel)
            p.drawEllipse(QtCore.QPointF(cx + sx * (body_w * 0.5 - 6), nose_y + 4), 5, 5)

        mf = p.font()
        mf.setFamily(MONO_FONT)
        p.setFont(mf)
        bar_h = 70.0
        for side, spd, bx in (("L", sl, 14.0), ("R", sr, w - 34.0)):
            frac = max(-1.0, min(1.0, spd / max_cps))
            base_y = h - 40.0 - bar_h * 0.5
            p.setPen(self._pen_ring)
            p.setBrush(self._c_off)
            p.drawRect(QtCore.QRectF(bx, base_y - bar_h * 0.5, 20, bar_h))
            hh = abs(frac) * bar_h * 0.5
            p.setPen(NoPen)
            p.setBrush(self._c_fwd if frac >= 0 else self._c_rev)
            p.drawRect(QtCore.QRectF(bx, base_y - hh if frac >= 0 else base_y, 20, hh))
            p.setPen(self._c_text)
            p.drawText(QtCore.QRectF(bx - 14, base_y + bar_h * 0.5 + 2, 48, 16), AlignCenter, f"{side} {spd}")

        # 偏航罗盘（CCW 为正 -> 左偏逆时针）
        yaw = float(tel.get("yaw_deg", 0.0))
        kc = QtCore.QPointF(w - 36, 36)
        p.setPen(self._pen_compass)
        p.setBrush(self._c_off)
        p.drawEllipse(kc, 24, 24)
        yr = math.radians(yaw)
        p.setPen(self._pen_yaw)
        p.drawLine(kc, QtCore.QPointF(kc.x() - 20 * math.sin(yr), kc.y() - 20 * math.cos(yr)))
        p.setPen(self._c_text)
        p.drawText(QtCore.QRectF(w - 72, 62, 72, 16), AlignCenter, f"{yaw:+.1f}°")

        p.setPen(scol)
        dist_lbl = "无回波" if not valid else f"{dist} mm"
        p.drawText(QtCore.QRectF(8, 6, w - 90, 18), AlignLeft | AlignVCenter, f"声呐 {dist_lbl} · 扫描 {sonar_ang}°")
        p.setPen(self._c_dim)
        steer_lbl = f"{raw_steer}°" if 0 <= raw_steer <= 180 else "--"
        p.drawText(
            QtCore.QRectF(8, 24, w - 90, 18),
            AlignLeft | AlignVCenter,
            f"前轮转向 {steer_lbl} · 机动 {tel.get('maneuver_state_name', 'IDLE')}",
        )


class ScopeCanvas(QtWidgets.QWidget):
    """超轻量 QPainter 示波器组件（预分配静态画笔，<1ms/帧）。"""

    def __init__(self, title: str, y_min: float, y_max: float, ref_y: Optional[float] = None, parent=None) -> None:
        super().__init__(parent)
        self.setMinimumHeight(130)
        self.title = title
        self.default_ymin = y_min
        self.default_ymax = y_max
        self.ref_y = ref_y
        self._series: List[Tuple[str, str, List[Optional[float]]]] = []
        self._c_bg = QtGui.QColor("#0b1018")
        self._c_axis = QtGui.QColor("#94a3b8")
        self._c_title = QtGui.QColor("#e2e8f0")
        self._pen_grid = QtGui.QPen(QtGui.QColor("#1e293b"), 1.0)
        self._pen_ref = QtGui.QPen(QtGui.QColor("#ef4444"), 1.2, DashLine)
        self._color_cache: Dict[str, QtGui.QColor] = {}
        self._pen_cache: Dict[str, QtGui.QPen] = {}

    def _get_color_pen(self, color_hex: str) -> Tuple[QtGui.QColor, QtGui.QPen]:
        c = self._color_cache.get(color_hex)
        if c is None:
            c = QtGui.QColor(color_hex)
            self._color_cache[color_hex] = c
            self._pen_cache[color_hex] = QtGui.QPen(c, 1.8)
        return c, self._pen_cache[color_hex]

    def set_series(self, series: List[Tuple[str, str, List[Optional[float]]]], ref_y: Optional[float] = None) -> None:
        self._series = series
        if ref_y is not None:
            self.ref_y = ref_y
        self.update()

    def paintEvent(self, _ev) -> None:
        p = QtGui.QPainter(self)
        p.setRenderHint(Antialiasing)
        w, h = self.width(), self.height()
        p.fillRect(0, 0, w, h, self._c_bg)

        pad_l, pad_r, pad_t, pad_b = 54, 12, 24, 12
        pw, ph = max(10, w - pad_l - pad_r), max(10, h - pad_t - pad_b)
        p.setPen(self._pen_grid)
        for i in range(5):
            y = pad_t + ph * i / 4.0
            p.drawLine(int(pad_l), int(y), int(w - pad_r), int(y))

        vals = [v for _, _, arr in self._series for v in arr if v is not None and math.isfinite(v)]
        ymin, ymax = self.default_ymin, self.default_ymax
        if vals:
            vmin, vmax = min(vals), max(vals)
            if self.ref_y is not None:
                vmin, vmax = min(vmin, self.ref_y), max(vmax, self.ref_y)
            ymin = min(ymin, vmin * 1.15 if vmin < 0 else 0.0)
            ymax = max(ymax, vmax * 1.15 if vmax > 0 else ymax)
        if ymax <= ymin:
            ymax = ymin + 1.0

        def map_y(v: float) -> float:
            return pad_t + ph * (1.0 - (v - ymin) / (ymax - ymin))

        p.setPen(self._c_axis)
        p.drawText(6, pad_t + 8, f"{ymax:.0f}")
        p.drawText(6, int(pad_t + ph), f"{ymin:.0f}")
        p.setPen(self._c_title)
        p.drawText(pad_l, 16, self.title)

        if self.ref_y is not None and ymin <= self.ref_y <= ymax:
            ry = map_y(self.ref_y)
            p.setPen(self._pen_ref)
            p.drawLine(int(pad_l), int(ry), int(w - pad_r), int(ry))

        lx = w - pad_r - 6
        for name, color_hex, arr in reversed(self._series):
            last = next((v for v in reversed(arr) if v is not None and math.isfinite(v)), None)
            label = f"■ {name}" + (f" {last:.0f}" if last is not None else "")
            col, _ = self._get_color_pen(color_hex)
            p.setPen(col)
            lx -= len(label) * 7 + 14
            p.drawText(int(lx), 16, label)

        for _name, color_hex, arr in self._series:
            n = len(arr)
            if n < 2:
                continue
            _, pen = self._get_color_pen(color_hex)
            p.setPen(pen)
            path = QtGui.QPainterPath()
            started = False
            for i, v in enumerate(arr):
                if v is None or not math.isfinite(v):
                    started = False
                    continue
                x = pad_l + pw * i / (n - 1)
                y = map_y(v)
                if not started:
                    path.moveTo(x, y)
                    started = True
                else:
                    path.lineTo(x, y)
            p.drawPath(path)


class VisionCanvas(QtWidgets.QWidget):
    """零每帧 QColor 分配的原生 Qt 视觉叠加画布（直接适配 Relay v2 VisionMeta / Decision / Command / 5&17 关键点）。"""

    def __init__(self) -> None:
        super().__init__()
        self.setMinimumSize(360, 240)
        self._pixmap: Optional[QtGui.QPixmap] = None
        self._meta: Optional[Dict[str, Any]] = None
        self._media_ver: int = 0
        self._scaled_cache: Tuple[int, int, int, Optional[QtGui.QPixmap]] = (0, 0, 0, None)

        # 全部画笔与颜色在 __init__ 预分配，paintEvent 零 QColor 分配
        self._bg_col = QtGui.QColor("#020617")
        self._empty_col = QtGui.QColor("#64748b")
        self._hud_bg = QtGui.QColor(15, 23, 42, 195)
        self._hud_fg = QtGui.QColor("#f8fafc")
        self._pen_dz = QtGui.QPen(QtGui.QColor("#eab308"), 1, DashLine)
        self._pen_cross = QtGui.QPen(QtGui.QColor("#e2e8f0"), 1)
        self._pen_cand_det = QtGui.QPen(QtGui.QColor("#38bdf8"), 1.5)
        self._pen_cand_trk = QtGui.QPen(QtGui.QColor("#38bdf8"), 1.0)
        self._pen_raw = QtGui.QPen(QtGui.QColor("#93c5fd"), 1, DotLine)
        self._pen_vec = QtGui.QPen(QtGui.QColor("#f472b6"), 1.8)

        # 状态配色表（VETO/PAUSED/BLOCKED/LOCKED/TRACK 预分配 QColor + QPen）
        self._state_styles: Dict[str, Tuple[QtGui.QColor, QtGui.QPen]] = {}
        for k, hx in (
            ("VETO", "#ef4444"),
            ("PAUSED", "#06b6d4"),
            ("BLOCKED", "#f97316"),
            ("LOCKED", "#f59e0b"),
            ("TRACK", "#22c55e"),
        ):
            c = QtGui.QColor(hx)
            self._state_styles[k] = (c, QtGui.QPen(c, 2.5))

        # 5 点人脸与 17 点 COCO 预分配画刷/画笔（正常与半透明两档）
        self._face_brushes = (
            tuple(QtGui.QColor(hx) for hx in FACE_KP_COLORS),
            tuple(self._with_alpha(hx, 180) for hx in FACE_KP_COLORS),
        )
        self._coco_edge_pens = (
            QtGui.QPen(QtGui.QColor("#50cdff"), 2.0),
            QtGui.QPen(QtGui.QColor("#50cdff"), 1.5),
            QtGui.QPen(self._with_alpha("#50cdff", 180), 1.0),
        )
        self._coco_joint_cols = (QtGui.QColor("#ffc31e"), self._with_alpha("#ffc31e", 180))

    @staticmethod
    def _with_alpha(hex_col: str, alpha: int) -> QtGui.QColor:
        c = QtGui.QColor(hex_col)
        c.setAlpha(alpha)
        return c

    def update_media(self, meta: Optional[Dict[str, Any]], jpeg: bytes) -> None:
        self._meta = meta
        if jpeg:
            img = QtGui.QImage.fromData(jpeg, "JPG")
            if not img.isNull():
                self._pixmap = QtGui.QPixmap.fromImage(img)
                self._media_ver += 1
        self.update()

    def clear_media(self) -> None:
        if self._pixmap is None and self._meta is None:
            return
        self._pixmap = None
        self._meta = None
        self._media_ver += 1
        self._scaled_cache = (0, 0, 0, None)
        self.update()

    def _draw_keypoints(
        self,
        p: QtGui.QPainter,
        raw_kps: Any,
        ox: float, oy: float, sx: float, sy: float,
        fw: int, fh: int,
        *, selected: bool = False, dim: bool = False,
    ) -> None:
        kind, pts = filter_keypoints(raw_kps, fw, fh)
        if not kind:
            return
        rad = 3.0 if selected else (2.0 if dim else 2.5)
        if kind == "face5":
            brushes = self._face_brushes[1 if dim else 0]
            p.setPen(NoPen)
            for idx, pt in enumerate(pts):
                if pt is None:
                    continue
                p.setBrush(brushes[idx])
                p.drawEllipse(QtCore.QPointF(ox + pt[0] * sx, oy + pt[1] * sy), rad, rad)
        elif kind == "coco17":
            pen = self._coco_edge_pens[0 if selected else (2 if dim else 1)]
            p.setPen(pen)
            for i0, i1 in COCO17_EDGES:
                a, b = pts[i0], pts[i1]
                if a is None or b is None:
                    continue
                p.drawLine(
                    QtCore.QPointF(ox + a[0] * sx, oy + a[1] * sy),
                    QtCore.QPointF(ox + b[0] * sx, oy + b[1] * sy),
                )
            p.setPen(NoPen)
            p.setBrush(self._coco_joint_cols[1 if dim else 0])
            for pt in pts:
                if pt is None:
                    continue
                p.drawEllipse(QtCore.QPointF(ox + pt[0] * sx, oy + pt[1] * sy), rad, rad)
        p.setBrush(NoBrush)

    def paintEvent(self, _event) -> None:
        p = QtGui.QPainter(self)
        p.setRenderHint(Antialiasing, True)
        p.fillRect(self.rect(), self._bg_col)

        if self._pixmap is None or self._pixmap.isNull():
            p.setPen(self._empty_col)
            p.drawText(
                self.rect(),
                AlignCenter,
                "等待树莓派 UDP 视频流...\n顶部端点输入 udp://<树莓派IP>:9000 并点击连接",
            )
            return

        pm = self._pixmap
        pw, ph = pm.width(), pm.height()
        rw, rh = self.width(), self.height()
        scale = min(rw / max(1, pw), rh / max(1, ph))
        dw, dh = pw * scale, ph * scale
        ox, oy = (rw - dw) / 2.0, (rh - dh) / 2.0
        target_rect = QtCore.QRectF(ox, oy, dw, dh)
        idw, idh = max(1, int(round(dw))), max(1, int(round(dh)))
        c_ver, c_w, c_h, c_pm = self._scaled_cache
        if c_pm is None or c_ver != self._media_ver or c_w != idw or c_h != idh:
            c_pm = pm.scaled(idw, idh)
            self._scaled_cache = (self._media_ver, idw, idh, c_pm)
        p.drawPixmap(int(round(ox)), int(round(oy)), c_pm)

        meta = self._meta or {}
        vis = meta.get("vision") or {}
        dec = vis.get("decision") if isinstance(vis.get("decision"), dict) else {}
        cmd = vis.get("cmd") if isinstance(vis.get("cmd"), dict) else {}

        def _f(obj: Dict[str, Any], key: str, default: float = 0.0) -> float:
            try:
                v = obj.get(key)
                if v is None or isinstance(v, bool):
                    return default
                fv = float(v)
                return fv if math.isfinite(fv) else default
            except (TypeError, ValueError):
                return default

        fw = max(1, int(_f(vis, "frame_w", float(pw)) or pw))
        fh = max(1, int(_f(vis, "frame_h", float(ph)) or ph))
        sx, sy = dw / fw, dh / fh
        st_upper = str(dec.get("state") or "").upper()
        vmode = str(vis.get("vision_mode") or "").lower()
        if not vmode:
            vmode = "stream" if st_upper == "STREAM" else ("detect" if st_upper == "DETECT" else "track")

        p.save()
        p.setClipRect(target_rect)

        cx, cy = ox + dw / 2.0, oy + dh / 2.0
        if vmode == "track":
            dz_w = max(0.0, min(1.0, _f(vis, "deadzone", 0.08))) * dw / 2.0
            dz_h = max(0.0, min(1.0, _f(vis, "vert_deadzone", 0.08))) * dh / 2.0
            p.setPen(self._pen_dz)
            p.setBrush(NoBrush)
            p.drawRect(QtCore.QRectF(cx - dz_w, cy - dz_h, dz_w * 2, dz_h * 2))
            p.setPen(self._pen_cross)
            p.drawLine(QtCore.QPointF(cx - 12, cy), QtCore.QPointF(cx + 12, cy))
            p.drawLine(QtCore.QPointF(cx, cy - 12), QtCore.QPointF(cx, cy + 12))

        boxes = vis.get("boxes") or []
        has_sel = bool(dec.get("has_selected"))
        try:
            sel_idx = int(dec.get("selected_index") if dec.get("selected_index") is not None else -1)
        except (TypeError, ValueError):
            sel_idx = -1

        if vmode in ("detect", "track"):
            cand_pen = self._pen_cand_det if vmode == "detect" else self._pen_cand_trk
            dim_cand = vmode == "track"
            for i, b in enumerate(boxes):
                if not isinstance(b, dict) or (vmode == "track" and has_sel and i == sel_idx):
                    continue
                if b.get("keypoints"):
                    self._draw_keypoints(p, b["keypoints"], ox, oy, sx, sy, fw, fh, selected=False, dim=dim_cand)
                bx, by, bw, bh = _f(b, "x"), _f(b, "y"), _f(b, "w"), _f(b, "h")
                if bw > 0 and bh > 0:
                    p.setPen(cand_pen)
                    p.setBrush(NoBrush)
                    p.drawRect(QtCore.QRectF(ox + bx * sx, oy + by * sy, bw * sx, bh * sy))

        if vmode == "track" and has_sel:
            rb = dec.get("raw_selected") if isinstance(dec.get("raw_selected"), dict) else {}
            rx, ry, rbw, rbh = _f(rb, "x"), _f(rb, "y"), _f(rb, "w"), _f(rb, "h")
            if rbw > 0 and rbh > 0:
                p.setPen(self._pen_raw)
                p.setBrush(NoBrush)
                p.drawRect(QtCore.QRectF(ox + rx * sx, oy + ry * sy, rbw * sx, rbh * sy))
            sel_kps = (
                boxes[sel_idx].get("keypoints")
                if (0 <= sel_idx < len(boxes) and isinstance(boxes[sel_idx], dict))
                else None
            ) or rb.get("keypoints")
            if sel_kps:
                self._draw_keypoints(p, sel_kps, ox, oy, sx, sy, fw, fh, selected=True, dim=False)
            sb = dec.get("selected") if isinstance(dec.get("selected"), dict) else {}
            sx0, sy0, sw0, sh0 = _f(sb, "x"), _f(sb, "y"), _f(sb, "w"), _f(sb, "h")
            if sw0 > 0 and sh0 > 0:
                style_key = st_upper if st_upper in ("VETO", "PAUSED", "BLOCKED") else ("LOCKED" if dec.get("track_locked") else "TRACK")
                col, pen = self._state_styles[style_key]
                p.setPen(pen)
                p.setBrush(NoBrush)
                p.drawRect(QtCore.QRectF(ox + sx0 * sx, oy + sy0 * sy, sw0 * sx, sh0 * sy))
                tx, ty = ox + (sx0 + sw0 / 2.0) * sx, oy + (sy0 + sh0 / 2.0) * sy
                p.setPen(self._pen_vec)
                p.drawLine(QtCore.QPointF(cx, cy), QtCore.QPointF(tx, ty))
                p.setBrush(col)
                p.drawEllipse(QtCore.QPointF(tx, ty), 4, 4)

        p.restore()

        hud_rect = QtCore.QRectF(ox, oy, dw, 24)
        p.fillRect(hud_rect, self._hud_bg)
        hf = p.font()
        hf.setFamily(MONO_FONT)
        p.setFont(hf)
        p.setPen(self._hud_fg)
        fps_v = _f(vis, "fps", 0.0)
        infer_v = _f(vis, "infer_ms", 0.0)
        if vmode == "stream":
            hud_text = f" STREAM | Owner:{meta.get('owner', '--')} | {fw}x{fh} | FPS:{fps_v:.1f} | 纯图传"
        elif vmode == "detect":
            hud_text = (
                f" DETECT | Owner:{meta.get('owner', '--')} | {vis.get('detector', '--')} | "
                f"Boxes:{len(boxes)} | FPS:{fps_v:.1f} Infer:{infer_v:.1f}ms"
            )
        else:
            st_lbl = st_upper or "--"
            br = str(dec.get("block_reason") or "")
            if st_lbl == "BLOCKED" and br:
                st_lbl = f"BLOCKED:{br}"
            hud_text = (
                f" Owner:{meta.get('owner', '--')} | {vis.get('detector', '--')}/{dec.get('mode', '--')} "
                f"[{st_lbl}] | FPS:{fps_v:.1f} Infer:{infer_v:.1f}ms | "
                f"P:{cmd.get('pitch', 75)}° Y:{cmd.get('yaw', 90)}° "
                f"Thr:{cmd.get('throttle', 0)} Trn:{cmd.get('turn', 0)}"
            )
        p.drawText(hud_rect, AlignLeft | AlignVCenter, hud_text)
