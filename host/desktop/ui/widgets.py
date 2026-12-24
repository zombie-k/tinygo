"""host/desktop/ui/widgets.py — 虚拟摇杆、2D 底盘态势图、示波器与视觉渲染画布。"""

from __future__ import annotations

import math
from typing import Callable, Dict, List, Optional, Tuple

from ui.qt_compat import (
    AlignCenter, AlignLeft, AlignVCenter, Antialiasing, ClickFocus,
    DashLine, DotLine, LeftButton, NoBrush, NoPen, QtCore, QtGui, QtWidgets,
)
from ui.styles import COCO17_EDGES, FACE_KP_COLORS, MONO_FONT, SONAR_STOP_MM, filter_keypoints, line_error

# ============================================================================ 自绘控件
class JoystickPad(QtWidgets.QWidget):
    """2D 弹簧回中虚拟摇杆：上推 = 油门正，右推 = 右转正。松手立即回到 (0, 0)，可选 Hold 锁定。"""

    DEADZONE = 0.06

    def __init__(self, parent=None) -> None:
        super().__init__(parent)
        self.setMinimumSize(180, 180)
        self.setFocusPolicy(ClickFocus)  # 点击摇杆即把焦点从输入框移走，键盘驾驶立即可用
        self.on_change: Optional[Callable[[int, int, bool], None]] = None  # 回调 (turn, throttle, released)
        self.hold = False      # 是否锁定摇杆位置（True 时松手不自动回中）
        self.live = False      # 是否处于 PERM_DRIVE（仅影响绘制颜色与顶部提示）
        self._x = 0.0          # 归一化水平位移 [-1,1]（右为正，映射转向）
        self._y = 0.0          # 归一化垂直位移 [-1,1]（上为正，映射油门）
        self._dragging = False # 鼠标左键是否正在拖拽摇杆
        self._external = False # 当前位置是否来自键盘外部输入（影响向量配色）

    # ---- 公共接口
    def value(self) -> Tuple[int, int]:
        return int(round(self._x * 100)), int(round(self._y * 100))

    def set_external(self, turn: int, throttle: int) -> None:
        """键盘驾驶时同步显示外部输入（不触发回调）。"""
        if self._dragging:
            return
        self._external = bool(turn or throttle)
        self._x = max(-1.0, min(1.0, turn / 100.0))
        self._y = max(-1.0, min(1.0, throttle / 100.0))
        self.update()

    def recenter(self, notify: bool = True) -> None:
        self._x = self._y = 0.0
        self._dragging = False
        self._external = False
        self.update()
        if notify and self.on_change:
            self.on_change(0, 0, True)

    # ---- 几何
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
        p.fillRect(self.rect(), QtGui.QColor("#0b1018"))
        enabled = self.isEnabled()
        ring = QtGui.QColor("#10b981") if (enabled and self.live) else QtGui.QColor("#334155" if not enabled else "#475569")

        p.setPen(QtGui.QPen(ring, 2.0))
        p.setBrush(QtGui.QColor("#111a28"))
        p.drawEllipse(QtCore.QPointF(cx, cy), r, r)
        p.setPen(QtGui.QPen(QtGui.QColor("#1f2b3e"), 1.0, DashLine))
        p.setBrush(NoBrush)
        p.drawEllipse(QtCore.QPointF(cx, cy), r * 0.5, r * 0.5)
        p.drawLine(QtCore.QPointF(cx - r, cy), QtCore.QPointF(cx + r, cy))
        p.drawLine(QtCore.QPointF(cx, cy - r), QtCore.QPointF(cx, cy + r))
        # 死区方框
        dz = r * self.DEADZONE
        p.setPen(QtGui.QPen(QtGui.QColor("#334155"), 1.0))
        p.drawRect(QtCore.QRectF(cx - dz, cy - dz, dz * 2, dz * 2))

        p.setPen(QtGui.QColor("#64748b"))
        f = p.font()
        f.setPointSize(8)
        p.setFont(f)
        p.drawText(QtCore.QRectF(cx - 40, cy - r - 2, 80, 14), AlignCenter, "前进 +")
        p.drawText(QtCore.QRectF(cx - 40, cy + r - 12, 80, 14), AlignCenter, "后退 −")
        p.drawText(QtCore.QRectF(cx - r + 2, cy - 16, 40, 14), AlignLeft, "左")
        p.drawText(QtCore.QRectF(cx + r - 22, cy - 16, 20, 14), AlignLeft, "右")

        kx, ky = cx + self._x * r, cy - self._y * r
        vec_col = QtGui.QColor("#fbbf24") if self._external else QtGui.QColor("#38bdf8")
        if not enabled:
            vec_col = QtGui.QColor("#475569")
        elif not self.live:
            vec_col = QtGui.QColor("#64748b")
        p.setPen(QtGui.QPen(vec_col, 3.0))
        p.drawLine(QtCore.QPointF(cx, cy), QtCore.QPointF(kx, ky))
        p.setPen(QtGui.QPen(QtGui.QColor("#94a3b8" if not enabled else "#e2e8f0"), 1.5))
        p.setBrush(vec_col)
        p.drawEllipse(QtCore.QPointF(kx, ky), 15, 15)

        t, thr = self.value()
        f.setFamily(MONO_FONT)
        f.setPointSize(9)
        f.setBold(True)
        p.setFont(f)
        p.setPen(QtGui.QColor("#94a3b8" if not enabled else "#e2e8f0"))
        txt = f"油门 {thr:+d}  转向 {t:+d}"
        if self.hold:
            txt += "  [HOLD]"
        p.drawText(QtCore.QRectF(0, self.height() - 16, self.width(), 14), AlignCenter, txt)
        if not enabled:
            p.setPen(QtGui.QColor("#60a5fa"))
            p.drawText(QtCore.QRectF(0, 2, self.width(), 14), AlignCenter, "视觉追踪接管中（PC 已锁定）")
        elif not self.live:
            p.setPen(QtGui.QColor("#f59e0b"))
            p.drawText(QtCore.QRectF(0, 2, self.width(), 14), AlignCenter, "预览：未 Offboard+Armed，不会驱动车轮")


class ChassisCanvas(QtWidgets.QWidget):
    """QPainter 2D 底盘态势图（俯视，车头朝上）。"""

    SONAR_RANGE_MM = 2000.0

    def __init__(self, parent=None) -> None:
        super().__init__(parent)
        self.setMinimumSize(280, 240)
        self._snap: dict = {}

    def update_snapshot(self, snap: dict) -> None:
        self._snap = snap
        self.update()

    def paintEvent(self, _ev) -> None:
        p = QtGui.QPainter(self)
        p.setRenderHint(Antialiasing)
        w, h = self.width(), self.height()
        p.fillRect(0, 0, w, h, QtGui.QColor("#0b1018"))
        if not self._snap:
            p.setPen(QtGui.QColor("#64748b"))
            p.drawText(self.rect(), AlignCenter, "等待连接…")
            return

        snap = self._snap
        tel = snap["telemetry"]
        dist = tel["distance_mm"]
        sonar_ang = snap.get("sonar_angle", 90)
        steer_ang = snap.get("steer_angle", 90)
        cx, cy = w * 0.5, h * 0.60  # 车体中心
        body_w, body_h = 72.0, 104.0
        nose_y = cy - body_h * 0.5
        radar_r = min(w * 0.46, nose_y - 26)

        # ---- 1. 告警光晕（避障中 / 障碍）
        if tel["avoiding"] or tel["obstacle"]:
            glow = QtGui.QColor("#f97316" if tel["avoiding"] else "#ef4444")
            glow.setAlpha(55)
            p.setPen(NoPen)
            p.setBrush(glow)
            p.drawRoundedRect(QtCore.QRectF(cx - body_w * 0.5 - 14, cy - body_h * 0.5 - 14,
                                            body_w + 28, body_h + 28), 18, 18)

        # ---- 2. 声呐云台扇区 + 距离环（0..2000mm 线性；350mm 停车环）
        def mm_to_px(mm: float) -> float:
            return radar_r * max(0.0, min(1.0, mm / self.SONAR_RANGE_MM))

        p.setBrush(NoBrush)
        p.setPen(QtGui.QPen(QtGui.QColor("#1e293b"), 1.0, DotLine))
        for mm in (500, 1000, 1500, 2000):
            rr = mm_to_px(mm)
            p.drawArc(QtCore.QRectF(cx - rr, nose_y - rr, rr * 2, rr * 2), 0, 180 * 16)
        rs = mm_to_px(SONAR_STOP_MM)
        p.setPen(QtGui.QPen(QtGui.QColor("#ef4444"), 1.2, DashLine))
        p.drawArc(QtCore.QRectF(cx - rs, nose_y - rs, rs * 2, rs * 2), 0, 180 * 16)

        valid = dist != 0xFFFF
        near = valid and dist < SONAR_STOP_MM
        scol = QtGui.QColor("#ef4444") if near else QtGui.QColor("#34d399")
        # 云台 90° = 正前；角度增大朝左（与 drawPie 的逆时针角一致）
        r_hit = mm_to_px(dist) if valid else radar_r
        fill = QtGui.QColor(scol)
        fill.setAlpha(70 if valid else 25)
        p.setBrush(fill)
        p.setPen(QtGui.QPen(scol, 1.4))
        p.drawPie(QtCore.QRectF(cx - r_hit, nose_y - r_hit, r_hit * 2, r_hit * 2),
                  int((sonar_ang - 15) * 16), int(30 * 16))
        # 中轴线
        rad = math.radians(sonar_ang)
        p.setPen(QtGui.QPen(QtGui.QColor("#475569"), 1.0, DashLine))
        p.drawLine(QtCore.QPointF(cx, nose_y),
                   QtCore.QPointF(cx + radar_r * math.cos(rad), nose_y - radar_r * math.sin(rad)))

        # ---- 3. 车体 + 轮子（前轮按舵机角度偏转）
        p.setBrush(QtGui.QColor("#1e293b"))
        p.setPen(QtGui.QPen(QtGui.QColor("#38bdf8"), 2.0))
        p.drawRoundedRect(QtCore.QRectF(cx - body_w * 0.5, cy - body_h * 0.5, body_w, body_h), 9, 9)

        def draw_wheel(x: float, y: float, ang_deg: float, color: str) -> None:
            p.save()
            p.translate(x, y)
            p.rotate(ang_deg)
            p.setPen(QtGui.QPen(QtGui.QColor("#94a3b8"), 1.0))
            p.setBrush(QtGui.QColor(color))
            p.drawRoundedRect(QtCore.QRectF(-6, -14, 12, 28), 3, 3)
            p.restore()

        steer_dev = -(steer_ang - 90.0)  # 舵机 >90 向左（逆时针），画布 rotate 正为顺时针
        steer_dev = max(-40.0, min(40.0, steer_dev))
        max_cps = max(1000.0, snap["max_pulses"][0] * 20.0)
        sl, sr = tel["speed_l"], tel["speed_r"]

        def spd_col(v: int) -> str:
            if abs(v) < 20:
                return "#334155"
            return "#10b981" if v > 0 else "#f87171"

        fy, ry = cy - body_h * 0.32, cy + body_h * 0.32
        draw_wheel(cx - body_w * 0.5 - 8, fy, steer_dev, "#334155")
        draw_wheel(cx + body_w * 0.5 + 8, fy, steer_dev, "#334155")
        draw_wheel(cx - body_w * 0.5 - 8, ry, 0.0, spd_col(sl))
        draw_wheel(cx + body_w * 0.5 + 8, ry, 0.0, spd_col(sr))

        # ---- 4. 指令矢量（遥测 throttle/turn）
        thr, trn = tel["throttle"], tel["turn"]
        vx, vy = cx + trn * 0.28, cy - thr * 0.36
        p.setPen(QtGui.QPen(QtGui.QColor("#fbbf24"), 2.6))
        p.drawLine(QtCore.QPointF(cx, cy + 6), QtCore.QPointF(vx, vy))
        p.setBrush(QtGui.QColor("#fbbf24"))
        p.drawEllipse(QtCore.QPointF(vx, vy), 3.5, 3.5)

        # ---- 5. 5 路循迹 LED + 加权误差条（-200..200）
        lmask = tel["line_mask"]
        led_y = nose_y + 12
        for i in range(5):
            lx = cx - 28 + i * 14
            on = bool(lmask & (1 << i))
            p.setBrush(QtGui.QColor("#fbbf24") if on else QtGui.QColor("#0f172a"))
            p.setPen(QtGui.QPen(QtGui.QColor("#94a3b8"), 1.0))
            p.drawEllipse(QtCore.QPointF(lx, led_y), 5, 5)
        err = line_error(lmask)
        bar_y = led_y + 11
        p.setPen(QtGui.QPen(QtGui.QColor("#334155"), 1.0))
        p.drawLine(QtCore.QPointF(cx - 30, bar_y), QtCore.QPointF(cx + 30, bar_y))
        if err is not None:
            ex = cx + err / 200.0 * 28
            p.setPen(QtGui.QPen(QtGui.QColor("#fbbf24"), 3.0))
            p.drawLine(QtCore.QPointF(cx, bar_y), QtCore.QPointF(ex, bar_y))

        # ---- 6. 左右红外障碍灯（车头两角）
        ir = tel["ir_mask"]
        for bit, sx in ((1, -1), (2, 1)):
            on = bool(ir & bit)
            p.setBrush(QtGui.QColor("#ef4444") if on else QtGui.QColor("#0f172a"))
            p.setPen(QtGui.QPen(QtGui.QColor("#fca5a5") if on else QtGui.QColor("#475569"), 1.2))
            p.drawEllipse(QtCore.QPointF(cx + sx * (body_w * 0.5 - 6), nose_y + 4), 5, 5)

        # ---- 7. 左右轮速柱（底部两侧）
        mf = p.font()
        mf.setFamily(MONO_FONT)
        p.setFont(mf)
        bar_h = 70.0
        for side, spd, bx in (("L", sl, 14.0), ("R", sr, w - 34.0)):
            frac = max(-1.0, min(1.0, spd / max_cps))
            base_y = h - 40.0 - bar_h * 0.5
            p.setPen(QtGui.QPen(QtGui.QColor("#1e293b"), 1.0))
            p.setBrush(QtGui.QColor("#0f172a"))
            p.drawRect(QtCore.QRectF(bx, base_y - bar_h * 0.5, 20, bar_h))
            hh = abs(frac) * bar_h * 0.5
            p.setPen(NoPen)
            p.setBrush(QtGui.QColor("#10b981") if frac >= 0 else QtGui.QColor("#f87171"))
            p.drawRect(QtCore.QRectF(bx, base_y - hh if frac >= 0 else base_y, 20, hh))
            p.setPen(QtGui.QColor("#cbd5e1"))
            p.drawText(QtCore.QRectF(bx - 14, base_y + bar_h * 0.5 + 2, 48, 16), AlignCenter, f"{side} {spd}")

        # ---- 8. 偏航罗盘（右上角）
        yaw = tel["yaw_deg"]
        kc = QtCore.QPointF(w - 36, 36)
        p.setPen(QtGui.QPen(QtGui.QColor("#334155"), 1.5))
        p.setBrush(QtGui.QColor("#0f172a"))
        p.drawEllipse(kc, 24, 24)
        yr = math.radians(yaw)
        p.setPen(QtGui.QPen(QtGui.QColor("#a78bfa"), 2.4))
        p.drawLine(kc, QtCore.QPointF(kc.x() - 20 * math.sin(yr), kc.y() - 20 * math.cos(yr)))
        p.setPen(QtGui.QColor("#cbd5e1"))
        p.drawText(QtCore.QRectF(w - 72, 62, 72, 16), AlignCenter, f"{yaw:+.1f}°")

        # ---- 9. 顶部文字
        p.setPen(scol)
        dist_lbl = "无回波" if not valid else f"{dist} mm"
        p.drawText(QtCore.QRectF(8, 6, w - 90, 18), AlignLeft | AlignVCenter,
                   f"声呐 {dist_lbl} · 声呐扫描 {sonar_ang}°")
        p.setPen(QtGui.QColor("#94a3b8"))
        p.drawText(QtCore.QRectF(8, 24, w - 90, 18), AlignLeft | AlignVCenter,
                   f"转向舵机 {steer_ang}° ({snap.get('steer_pulse', 1500)}µs)")
        tags = []
        if tel["avoiding"]:
            tags.append("避障中")
        if tel["obstacle"]:
            tags.append("障碍!")
        if tags:
            p.setPen(QtGui.QColor("#fb923c"))
            p.drawText(QtCore.QRectF(0, h - 20, w, 18), AlignCenter, " · ".join(tags))


class ScopeCanvas(QtWidgets.QWidget):
    """超轻量 QPainter 示波器组件（<1ms/帧），支持多通道曲线与水平参考线。"""

    def __init__(self, title: str, y_min: float, y_max: float, ref_y: Optional[float] = None, parent=None) -> None:
        super().__init__(parent)
        self.setMinimumHeight(130)
        self.title = title               # 示波器左上角标题文本
        self.default_ymin = y_min        # 无数据或数据幅度较小时的默认纵轴下界
        self.default_ymax = y_max        # 默认纵轴上界
        self.ref_y = ref_y               # 可选红色水平参考线纵坐标（如 350mm 停车阈值或 0 线）
        self._series: List[Tuple[str, str, List[Optional[float]]]] = []  # 通道列表：[(图例名, 十六进制色, 数据序列)]

    def set_series(self, series: List[Tuple[str, str, List[Optional[float]]]], ref_y: Optional[float] = None) -> None:
        self._series = series
        if ref_y is not None:
            self.ref_y = ref_y
        self.update()

    def paintEvent(self, _ev) -> None:
        p = QtGui.QPainter(self)
        p.setRenderHint(Antialiasing)
        w, h = self.width(), self.height()
        p.fillRect(0, 0, w, h, QtGui.QColor("#0b1018"))

        pad_l, pad_r, pad_t, pad_b = 54, 12, 24, 12
        pw, ph = max(10, w - pad_l - pad_r), max(10, h - pad_t - pad_b)
        p.setPen(QtGui.QPen(QtGui.QColor("#1e293b"), 1.0))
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

        p.setPen(QtGui.QColor("#94a3b8"))
        p.drawText(6, pad_t + 8, f"{ymax:.0f}")
        p.drawText(6, int(pad_t + ph), f"{ymin:.0f}")
        p.setPen(QtGui.QColor("#e2e8f0"))
        p.drawText(pad_l, 16, self.title)

        if self.ref_y is not None and ymin <= self.ref_y <= ymax:
            ry = map_y(self.ref_y)
            p.setPen(QtGui.QPen(QtGui.QColor("#ef4444"), 1.2, DashLine))
            p.drawLine(int(pad_l), int(ry), int(w - pad_r), int(ry))

        lx = w - pad_r - 6
        for name, color_hex, arr in reversed(self._series):
            last = next((v for v in reversed(arr) if v is not None and math.isfinite(v)), None)
            label = f"■ {name}" + (f" {last:.0f}" if last is not None else "")
            p.setPen(QtGui.QColor(color_hex))
            lx -= len(label) * 7 + 14
            p.drawText(int(lx), 16, label)

        for _name, color_hex, arr in self._series:
            n = len(arr)
            if n < 2:
                continue
            p.setPen(QtGui.QPen(QtGui.QColor(color_hex), 1.8))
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


# ============================================================================ 主窗口
class VisionCanvas(QtWidgets.QWidget):
    """原生 Qt 视觉叠加渲染画布（零 OpenCV 依赖）：直接绘制树莓派推送的 JPEG + Meta 检测框/死区/误差线/HUD。"""

    def __init__(self) -> None:
        super().__init__()
        self.setMinimumSize(360, 240)
        self._pixmap: Optional[QtGui.QPixmap] = None  # 最近一帧解码后的树莓派 JPEG 图像缓存
        self._meta: Optional[Dict] = None             # 与 _pixmap 同步配对的视觉检测/跟踪元数据
        self._media_ver: int = 0
        self._scaled_cache: Tuple[int, int, int, Optional[QtGui.QPixmap]] = (0, 0, 0, None)
        # 预分配静态画笔/颜色，避免 60Hz paintEvent 每帧构造 QPen/QColor
        self._bg_col = QtGui.QColor("#020617")
        self._hud_bg = QtGui.QColor(15, 23, 42, 195)
        self._pen_dz = QtGui.QPen(QtGui.QColor("#eab308"), 1, DashLine)
        self._pen_cross = QtGui.QPen(QtGui.QColor("#e2e8f0"), 1)
        self._pen_cand_det = QtGui.QPen(QtGui.QColor("#38bdf8"), 1.5)
        self._pen_cand_trk = QtGui.QPen(QtGui.QColor("#38bdf8"), 1.0)
        self._pen_raw = QtGui.QPen(QtGui.QColor("#93c5fd"), 1, DotLine)
        self._pen_vec = QtGui.QPen(QtGui.QColor("#f472b6"), 1.8)

    def update_media(self, meta: Optional[Dict], jpeg: bytes) -> None:
        self._meta = meta
        if jpeg:
            img = QtGui.QImage.fromData(jpeg, "JPG")
            if not img.isNull():
                self._pixmap = QtGui.QPixmap.fromImage(img)
                self._media_ver += 1
        self.update()

    def clear_media(self) -> None:
        self._pixmap = None
        self._meta = None
        self._media_ver += 1
        self._scaled_cache = (0, 0, 0, None)
        self.update()

    @staticmethod
    def _draw_keypoints(
        p: QtGui.QPainter,
        raw_kps,
        ox: float, oy: float, sx: float, sy: float,
        fw: int, fh: int,
        *, selected: bool = False, dim: bool = False,
    ) -> None:
        kind, pts = filter_keypoints(raw_kps, fw, fh)
        if not kind:
            return
        alpha = 180 if dim else 255
        if selected:
            line_w, rad = 2.0, 3.0
        elif dim:
            line_w, rad = 1.0, 2.0
        else:
            line_w, rad = 1.5, 2.5

        if kind == "face5":
            p.setPen(NoPen)
            for idx, pt in enumerate(pts):
                if pt is None:
                    continue
                col = QtGui.QColor(FACE_KP_COLORS[idx])
                col.setAlpha(alpha)
                p.setBrush(col)
                p.drawEllipse(QtCore.QPointF(ox + pt[0] * sx, oy + pt[1] * sy), rad, rad)
        elif kind == "coco17":
            edge_col = QtGui.QColor("#50cdff")
            edge_col.setAlpha(alpha)
            p.setPen(QtGui.QPen(edge_col, line_w))
            for i0, i1 in COCO17_EDGES:
                a, b = pts[i0], pts[i1]
                if a is None or b is None:
                    continue
                p.drawLine(
                    QtCore.QPointF(ox + a[0] * sx, oy + a[1] * sy),
                    QtCore.QPointF(ox + b[0] * sx, oy + b[1] * sy),
                )
            joint_col = QtGui.QColor("#ffc31e")
            joint_col.setAlpha(alpha)
            p.setPen(NoPen)
            p.setBrush(joint_col)
            for pt in pts:
                if pt is None:
                    continue
                p.drawEllipse(QtCore.QPointF(ox + pt[0] * sx, oy + pt[1] * sy), rad, rad)
        p.setBrush(NoBrush)

    def paintEvent(self, _event) -> None:  # noqa: N802 - Qt API
        p = QtGui.QPainter(self)
        p.setRenderHint(Antialiasing, True)
        p.fillRect(self.rect(), QtGui.QColor("#020617"))

        if self._pixmap is None or self._pixmap.isNull():
            p.setPen(QtGui.QColor("#64748b"))
            p.drawText(
                self.rect(),
                AlignCenter,
                "等待树莓派 UDP 视频流...\n顶部端点输入 udp://<树莓派IP>:9000 并点击连接",
            )
            return

        # 等比缩放绘制原始 JPEG（按 (media_ver, dw, dh) 缓存缩放图避免静态帧重复缩放）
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

        def _f(obj: dict, key: str, default: float = 0.0) -> float:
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
        vmode = str(vis.get("vision_mode") or "").lower()
        if not vmode:
            st_upper = str(vis.get("state") or "").upper()
            vmode = "stream" if st_upper == "STREAM" else ("detect" if st_upper == "DETECT" else "track")

        # 裁剪到画面区域，防止异常/越界 bbox 污染画布外围
        p.save()
        p.setClipRect(target_rect)

        # 1. 中心十字与云台死区框（仅 TRACK 态展示）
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

        # 2. 候选目标层（DETECT / TRACK 态展示；先画骨架/关键点，再画检测框）
        boxes = vis.get("boxes") or []
        try:
            sel_idx = int(vis.get("selected_index") if vis.get("selected_index") is not None else -1)
        except (TypeError, ValueError):
            sel_idx = -1
        if vmode in ("detect", "track"):
            cand_pen = self._pen_cand_det if vmode == "detect" else self._pen_cand_trk
            dim_cand = vmode == "track"
            for i, b in enumerate(boxes):
                if not isinstance(b, dict) or (vmode == "track" and vis.get("has_selected") and i == sel_idx):
                    continue
                if b.get("keypoints"):
                    self._draw_keypoints(p, b["keypoints"], ox, oy, sx, sy, fw, fh, selected=False, dim=dim_cand)
                bx, by, bw, bh = _f(b, "x"), _f(b, "y"), _f(b, "w"), _f(b, "h")
                if bw > 0 and bh > 0:
                    p.setPen(cand_pen)
                    p.setBrush(NoBrush)
                    p.drawRect(QtCore.QRectF(ox + bx * sx, oy + by * sy, bw * sx, bh * sy))

        # 3. 选中目标层（原始框 -> 选中骨架/关键点 -> 滤波框 -> 误差向量，仅 TRACK 态展示）
        if vmode == "track" and vis.get("has_selected"):
            rb = vis.get("raw_box") if isinstance(vis.get("raw_box"), dict) else {}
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
            sb = vis.get("selected_box") if isinstance(vis.get("selected_box"), dict) else {}
            sx0, sy0, sw0, sh0 = _f(sb, "x"), _f(sb, "y"), _f(sb, "w"), _f(sb, "h")
            if sw0 > 0 and sh0 > 0:
                st = str(vis.get("state") or "")
                col = {"VETO": "#ef4444", "PAUSED": "#06b6d4", "BLOCKED": "#f97316"}.get(
                    st, "#f59e0b" if vis.get("track_locked") else "#22c55e"
                )
                p.setPen(QtGui.QPen(QtGui.QColor(col), 2.5))
                p.setBrush(NoBrush)
                p.drawRect(QtCore.QRectF(ox + sx0 * sx, oy + sy0 * sy, sw0 * sx, sh0 * sy))
                tx, ty = ox + (sx0 + sw0 / 2.0) * sx, oy + (sy0 + sh0 / 2.0) * sy
                p.setPen(self._pen_vec)
                p.drawLine(QtCore.QPointF(cx, cy), QtCore.QPointF(tx, ty))
                p.setBrush(QtGui.QColor(col))
                p.drawEllipse(QtCore.QPointF(tx, ty), 4, 4)

        p.restore()

        # 4. 顶部半透明 HUD 条
        hud_rect = QtCore.QRectF(ox, oy, dw, 24)
        p.fillRect(hud_rect, self._hud_bg)
        hf = p.font()
        hf.setFamily(MONO_FONT)
        p.setFont(hf)
        p.setPen(QtGui.QColor("#f8fafc"))
        fps_v = _f(vis, "fps", 0.0)
        infer_v = _f(vis, "infer_ms", 0.0)
        if vmode == "stream":
            hud_text = (
                f" STREAM | Owner:{meta.get('owner', '--')} | {fw}x{fh} | "
                f"FPS:{fps_v:.1f} | 纯图传（未控车）"
            )
        elif vmode == "detect":
            hud_text = (
                f" DETECT | Owner:{meta.get('owner', '--')} | {vis.get('detector', '--')} | "
                f"Boxes:{len(boxes)} | FPS:{fps_v:.1f} Infer:{infer_v:.1f}ms | 仅检测（未控车）"
            )
        else:
            st_lbl = str(vis.get("state", "--"))
            br = str(vis.get("block_reason") or "")
            if st_lbl == "BLOCKED" and br:
                st_lbl = f"BLOCKED:{br}"
            hud_text = (
                f" Owner:{meta.get('owner', '--')} | {vis.get('detector', '--')}/{vis.get('track_mode', '--')} "
                f"[{st_lbl}] | FPS:{fps_v:.1f} Infer:{infer_v:.1f}ms | "
                f"P:{vis.get('target_pitch', 90)}° Y:{vis.get('target_yaw', 90)}° "
                f"Thr:{vis.get('target_throttle', 0)} Trn:{vis.get('target_turn', 0)}"
            )
        p.drawText(hud_rect, AlignLeft | AlignVCenter, hud_text)

