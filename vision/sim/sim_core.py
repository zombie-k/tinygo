"""
vision/sim/sim_core.py — 智能小车行人跟随 3D 闭环仿真核心（纯 Python，无 GUI 依赖）

与以下生产代码 1:1 对齐，便于阅读、调试与单元测试：
  1. vision/follow/law.go          : 选框、IoU>=0.20 连续性锁、水平/垂直误差、油门插值、
                                     俯仰三角测距 vs 针孔框高测距否决、底边裁切跳过否决、
                                     300ms HOLD -> LOST 与云台 500ms 回中。
  2. firmware/app/follow/gate.go   : 350mm 超声正前方急停门控。
  3. firmware/control/actuator.go  : ArcadeMix 差速混控（超 100 同比例缩放）。
  4. vision/follow/bridge.go       : 通过标准库 SSE (/events) 实时接收 follow-preview 决策流。

坐标系约定（右手世界坐标系，单位：米）：
  +X : 初始正前方
  +Y : 初始正左方
  +Z : 竖直向上（地面 Z = 0）
  yaw: 绕 +Z 逆时针偏航角（rad），yaw=0 朝向 +X；注意转向指令 turn > 0 表示向右转（yaw 减小）！
"""

from __future__ import annotations

import json
import math
import threading
import time
import urllib.request
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple


def clamp(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else (hi if v > hi else v)


def box_iou(a: "Box", b: "Box") -> float:
    """计算两个像素矩形框的 IoU（交并比）。"""
    x1 = max(a.x, b.x)
    y1 = max(a.y, b.y)
    x2 = min(a.x + a.w, b.x + b.w)
    y2 = min(a.y + a.h, b.y + b.h)
    iw = max(0.0, x2 - x1)
    ih = max(0.0, y2 - y1)
    inter = iw * ih
    if inter <= 0.0:
        return 0.0
    union = a.w * a.h + b.w * b.h - inter
    return inter / union if union > 0.0 else 0.0


@dataclass
class Box:
    x: float = 0.0
    y: float = 0.0
    w: float = 0.0
    h: float = 0.0
    score: float = 0.95
    label: str = "P0"


@dataclass
class Params:
    """与 vision/follow/law.go DefaultParams 完全一致的物理与控制律参数。"""
    frame_w: float = 640.0
    frame_h: float = 480.0
    min_score: float = 0.45
    min_height_ratio: float = 0.08
    deadzone: float = 0.06
    vert_deadzone: float = 0.06
    turn_gain: float = 70.0
    max_turn: int = 55
    far_height_ratio: float = 0.18
    close_height_ratio: float = 0.55
    max_throttle: int = 25
    pitch_gain: float = 40.0
    pitch_step: int = 2
    pitch_min: int = 55
    pitch_max: int = 125
    pitch_level: int = 90
    pitch_sign: int = 1            # +1 表示舵机角度变大为低头
    cam_height_mm: float = 200.0   # 摄像头离地高度 (mm)
    person_height_mm: float = 1700.0
    torso_center_mm: float = 850.0 # 全身框中心离地高度，默认 PersonHeightMM / 2
    vfov_deg: float = 67.0
    disagree_ratio: float = 0.40
    min_pitch_deg: float = 5.0
    hold_ms: float = 300.0
    pitch_hold_ms: float = 500.0
    track_iou_min: float = 0.20
    bottom_clip_ratio: float = 0.96
    sonar_stop_mm: float = 350.0   # 固件超声门控阈值 (mm)

    def to_go_default_params(self) -> str:
        """导出与 vision/follow/law.go 完全一致的 Go DefaultParams 代码片段，可直接粘贴回固件/视觉库。"""
        person_mm = int(round(self.person_height_mm))
        torso_mm = int(round(self.person_height_mm * 0.5))
        return (
            "// 由 vision/sim 仿真器一键导出 — 可直接替换 vision/follow/law.go 中的 DefaultParams\n"
            "func DefaultParams(frameW, frameH float64) Params {\n"
            f"\tconst personMM = {person_mm}\n"
            "\treturn Params{\n"
            "\t\tFrameW: frameW, FrameH: frameH,\n"
            f"\t\tMaxThrottle: {int(self.max_throttle)},\n"
            f"\t\tMaxTurn:     {int(self.max_turn)},\n"
            f"\t\tTurnGain:    {self.turn_gain:.1f},\n"
            f"\t\tDeadzone:    {self.deadzone:.2f},\n"
            f"\t\tNearHeight:  {self.close_height_ratio:.2f},\n"
            f"\t\tFarHeight:   {self.far_height_ratio:.2f},\n"
            f"\t\tMinHeight:   {self.min_height_ratio:.2f},\n"
            f"\t\tMinScore:    {self.min_score:.2f},\n"
            f"\t\tLostAfter:   {int(round(self.hold_ms))} * time.Millisecond,\n\n"
            f"\t\tForwardPitch:   {int(self.pitch_level)},\n"
            f"\t\tPitchStep:      {int(self.pitch_step)},\n"
            f"\t\tPitchGain:      {self.pitch_gain:.1f},\n"
            f"\t\tVertDeadzone:   {self.vert_deadzone:.2f},\n"
            f"\t\tPitchHold:      {int(round(self.pitch_hold_ms))} * time.Millisecond,\n"
            f"\t\tLevelPitch:     {int(self.pitch_level)},\n"
            f"\t\tPitchSign:      {float(self.pitch_sign):.0f},\n"
            f"\t\tCamHeightMM:    {int(round(self.cam_height_mm))},\n"
            f"\t\tTorsoCenterMM:  {torso_mm}, // personMM / 2\n"
            "\t\tPersonHeightMM: personMM,\n"
            f"\t\tVFOVDeg:        {self.vfov_deg:.1f},\n"
            f"\t\tDisagreeRatio:  {self.disagree_ratio:.2f},\n"
            f"\t\tMinPitchDeg:    {self.min_pitch_deg:.1f},\n"
            "\t}\n"
            "}\n"
        )


@dataclass
class Command:
    throttle: int = 0
    turn: int = 0
    pitch: int = 90


@dataclass
class Decision:
    state: str = "IDLE"            # IDLE / TRACK / VETO / HOLD / LOST
    has_selected: bool = False
    selected_index: int = -1
    selected: Box = field(default_factory=Box)
    track_locked: bool = False
    horiz_err: float = 0.0
    vert_err: float = 0.0
    height_ratio: float = 0.0
    box_dist_mm: float = 0.0
    pitch_dist_mm: float = 0.0
    dist_disagree: bool = False
    bottom_clipped: bool = False
    pitch_moved: bool = False


class Tracker:
    """vision/follow/law.go 中 Tracker.UpdateDebug 的 1:1 Python 实现。"""

    def __init__(self, params: Params) -> None:
        self.p = params
        self.pitch: int = params.pitch_level
        self.last_cmd = Command(0, 0, params.pitch_level)
        self.seen_ever: bool = False
        self.last_seen_ms: float = 0.0
        self.has_prev_box: bool = False
        self.prev_box: Box = Box()

    def reset(self) -> None:
        self.pitch = self.p.pitch_level
        self.last_cmd = Command(0, 0, self.p.pitch_level)
        self.seen_ever = False
        self.last_seen_ms = 0.0
        self.has_prev_box = False
        self.prev_box = Box()

    def _pick_index(self, boxes: List[Box]) -> Tuple[int, bool]:
        p = self.p
        cands: List[int] = []
        for i, b in enumerate(boxes):
            if b.score < p.min_score:
                continue
            if b.h / p.frame_h < p.min_height_ratio:
                continue
            cands.append(i)
        if not cands:
            return -1, False

        # 1. IoU 连续性锁：多人交叉时优先锁定与上一帧目标重叠度最高者
        if self.has_prev_box:
            best_i = -1
            best_iou = p.track_iou_min
            for idx in cands:
                ov = box_iou(self.prev_box, boxes[idx])
                if ov >= best_iou:
                    best_iou = ov
                    best_i = idx
            if best_i >= 0:
                return best_i, True

        # 2. 兜底策略：面积最大 -> 更靠近水平中心 -> 分数更高
        cx_mid = p.frame_w * 0.5
        best_i = cands[0]
        for idx in cands[1:]:
            a, b = boxes[idx], boxes[best_i]
            area_a, area_b = a.w * a.h, b.w * b.h
            if area_a != area_b:
                if area_a > area_b:
                    best_i = idx
                continue
            da = abs((a.x + a.w * 0.5) - cx_mid)
            db = abs((b.x + b.w * 0.5) - cx_mid)
            if da != db:
                if da < db:
                    best_i = idx
                continue
            if a.score > b.score:
                best_i = idx
        return best_i, False

    def _box_distance_mm(self, h_px: float) -> float:
        p = self.p
        if h_px <= 1.0 or p.vfov_deg <= 1.0:
            return 0.0
        fy = (p.frame_h * 0.5) / math.tan(math.radians(p.vfov_deg * 0.5))
        return p.person_height_mm * fy / h_px

    def _pitch_distance_mm(self, pitch_deg: int) -> float:
        p = self.p
        # 俯角 alpha = (舵机角 - 水平角) * PitchSign；抬头时为负
        alpha_deg = (pitch_deg - p.pitch_level) * p.pitch_sign
        if abs(alpha_deg) < p.min_pitch_deg:
            return 0.0
        t = math.tan(math.radians(alpha_deg))
        if abs(t) < 1e-6:
            return 0.0
        torso_mm = p.person_height_mm * 0.5
        d = (p.cam_height_mm - torso_mm) / t
        return d if (math.isfinite(d) and d > 0.0) else 0.0

    def update(self, now_ms: float, boxes: List[Box]) -> Tuple[Command, Decision]:
        p = self.p
        dec = Decision()
        if p.frame_w <= 0 or p.frame_h <= 0:
            return Command(0, 0, p.pitch_level), dec

        idx, locked = self._pick_index(boxes)
        if idx < 0:
            self.has_prev_box = False
            if not self.seen_ever:
                dec.state = "IDLE"
                return Command(0, 0, p.pitch_level), dec

            elapsed = now_ms - self.last_seen_ms
            if elapsed < p.hold_ms:
                dec.state = "HOLD"
                cmd = Command(self.last_cmd.throttle, self.last_cmd.turn, self.pitch)
                return cmd, dec

            dec.state = "LOST"
            if elapsed >= p.hold_ms + p.pitch_hold_ms:
                diff = p.pitch_level - self.pitch
                if diff > p.pitch_step:
                    self.pitch += p.pitch_step
                elif diff < -p.pitch_step:
                    self.pitch -= p.pitch_step
                else:
                    self.pitch = p.pitch_level
            cmd = Command(0, 0, self.pitch)
            self.last_cmd = cmd
            return cmd, dec

        sel = boxes[idx]
        self.seen_ever = True
        self.last_seen_ms = now_ms
        self.has_prev_box = True
        self.prev_box = sel

        dec.has_selected = True
        dec.selected_index = idx
        dec.selected = sel
        dec.track_locked = locked

        # 归一化误差 [-1, 1]（右正、下正）
        ex = clamp(((sel.x + sel.w * 0.5) - p.frame_w * 0.5) / (p.frame_w * 0.5), -1.0, 1.0)
        ey = clamp(((sel.y + sel.h * 0.5) - p.frame_h * 0.5) / (p.frame_h * 0.5), -1.0, 1.0)
        dec.horiz_err = ex
        dec.vert_err = ey

        # 转向控制（正值右转）
        if abs(ex) < p.deadzone:
            turn = 0
        else:
            turn = int(round(clamp(ex * p.turn_gain, -p.max_turn, p.max_turn)))

        # 云台俯仰控制（单拍限幅 pitch_step）
        old_pitch = self.pitch
        if abs(ey) >= p.vert_deadzone:
            delta = clamp(ey * p.pitch_gain * p.pitch_sign, -p.pitch_step, p.pitch_step)
            step = int(round(delta))
            if step == 0:
                step = 1 if delta > 0 else -1
            self.pitch = int(clamp(self.pitch + step, p.pitch_min, p.pitch_max))
        dec.pitch_moved = (self.pitch != old_pitch)

        # 油门线性插值（框高占比：far -> max_throttle，close -> 0，不倒车）
        hr = sel.h / p.frame_h
        dec.height_ratio = hr
        if hr >= p.close_height_ratio:
            thr = 0
        elif hr <= p.far_height_ratio:
            thr = p.max_throttle
        else:
            ratio = (p.close_height_ratio - hr) / (p.close_height_ratio - p.far_height_ratio)
            thr = int(round(ratio * p.max_throttle))

        # 双路测距交叉否决（底边被裁切时跳过）
        dec.bottom_clipped = (sel.y + sel.h) >= (p.frame_h * p.bottom_clip_ratio)
        dec.box_dist_mm = self._box_distance_mm(sel.h)
        dec.pitch_dist_mm = self._pitch_distance_mm(self.pitch)

        if turn == 0 and (not dec.pitch_moved) and (not dec.bottom_clipped):
            if dec.box_dist_mm > 0.0 and dec.pitch_dist_mm > 0.0:
                rel = abs(dec.pitch_dist_mm - dec.box_dist_mm) / dec.box_dist_mm
                if rel > p.disagree_ratio:
                    dec.dist_disagree = True
                    thr = 0

        dec.state = "VETO" if dec.dist_disagree else "TRACK"
        cmd = Command(thr, turn, self.pitch)
        self.last_cmd = cmd
        return cmd, dec


def sonar_forward_gate(cmd: Command, sonar_mm: float, stop_mm: float = 350.0) -> Tuple[int, int, bool]:
    """复现 firmware/app/follow/gate.go：正油门且正前方超声距离 < 350mm 时双轮归零。"""
    if cmd.throttle > 0 and 0.0 <= sonar_mm < stop_mm:
        return 0, 0, True
    return cmd.throttle, cmd.turn, False


def arcade_mix(throttle: int, turn: int) -> Tuple[int, int]:
    """复现 firmware/control/actuator.go ArcadeMix：turn > 0 时左轮更快（向右转）。"""
    left = throttle + turn
    right = throttle - turn
    peak = max(abs(left), abs(right))
    if peak > 100:
        left = int(round(left * 100.0 / peak))
        right = int(round(right * 100.0 / peak))
    return left, right


@dataclass
class CarState:
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0               # rad，0 朝向 +X
    pitch_deg: int = 90
    wheel_l: int = 0
    wheel_r: int = 0
    trail: List[Tuple[float, float]] = field(default_factory=list)


@dataclass
class Person:
    x: float
    y: float
    height_m: float = 1.70
    width_m: float = 0.48
    label: str = "P0"
    is_distractor: bool = False


class PinholeCamera:
    """三维世界坐标 <-> 640x480 模拟摄像头像素的针孔投影与反投影。"""

    CAM_OFFSET_X = 0.12            # 镜头在车体中心前方 12cm

    @staticmethod
    def focal_px(params: Params) -> float:
        return (params.frame_h * 0.5) / math.tan(math.radians(params.vfov_deg * 0.5))

    @classmethod
    def camera_origin_world(cls, car: CarState, params: Params) -> Tuple[float, float, float]:
        cx = car.x + cls.CAM_OFFSET_X * math.cos(car.yaw)
        cy = car.y + cls.CAM_OFFSET_X * math.sin(car.yaw)
        cz = params.cam_height_mm / 1000.0
        return cx, cy, cz

    @classmethod
    def world_to_cam(cls, pt: Tuple[float, float, float], car: CarState, params: Params) -> Tuple[float, float, float]:
        """世界点 (x,y,z) -> 相机光轴系 (xc 前, yc 左, zc 上)。"""
        ox, oy, oz = cls.camera_origin_world(car, params)
        dx, dy, dz = pt[0] - ox, pt[1] - oy, pt[2] - oz
        c, s = math.cos(car.yaw), math.sin(car.yaw)
        # 车体局部坐标（xb 前, yb 左, zb 上）
        xb = c * dx + s * dy
        yb = -s * dx + c * dy
        zb = dz
        # 绕相机左轴 (+yb) 旋转俯角 alpha（低头为正）
        alpha = math.radians((car.pitch_deg - params.pitch_level) * params.pitch_sign)
        ca, sa = math.cos(alpha), math.sin(alpha)
        xc = ca * xb - sa * zb
        yc = yb
        zc = sa * xb + ca * zb
        return xc, yc, zc

    @classmethod
    def cam_to_world(cls, pt_cam: Tuple[float, float, float], car: CarState, params: Params) -> Tuple[float, float, float]:
        """相机光轴系 (xc, yc, zc) -> 世界坐标 (x, y, z)，用于视锥绘制与实时桥接反投影。"""
        xc, yc, zc = pt_cam
        alpha = math.radians((car.pitch_deg - params.pitch_level) * params.pitch_sign)
        ca, sa = math.cos(alpha), math.sin(alpha)
        xb = ca * xc + sa * zc
        yb = yc
        zb = -sa * xc + ca * zc
        c, s = math.cos(car.yaw), math.sin(car.yaw)
        ox, oy, oz = cls.camera_origin_world(car, params)
        wx = ox + c * xb - s * yb
        wy = oy + s * xb + c * yb
        wz = oz + zb
        return wx, wy, wz

    @classmethod
    def project_person(cls, person: Person, car: CarState, params: Params) -> Optional[Box]:
        """将三维行人的 8 个包围盒顶点投影到 640x480 图像，自动处理画面边界裁切。"""
        hw = person.width_m * 0.5
        hd = 0.16
        corners = [
            (person.x + dx, person.y + dy, z)
            for dx in (-hd, hd)
            for dy in (-hw, hw)
            for z in (0.0, person.height_m)
        ]
        fy = cls.focal_px(params)
        us: List[float] = []
        vs: List[float] = []
        for pt in corners:
            xc, yc, zc = cls.world_to_cam(pt, car, params)
            if xc <= 0.12:
                continue
            u = params.frame_w * 0.5 - fy * (yc / xc)
            v = params.frame_h * 0.5 - fy * (zc / xc)
            us.append(u)
            vs.append(v)

        if len(us) < 2:
            return None

        x1 = clamp(min(us), 0.0, params.frame_w)
        x2 = clamp(max(us), 0.0, params.frame_w)
        y1 = clamp(min(vs), 0.0, params.frame_h)
        y2 = clamp(max(vs), 0.0, params.frame_h)
        bw, bh = x2 - x1, y2 - y1
        if bw < 6.0 or bh < 12.0:
            return None
        return Box(x=x1, y=y1, w=bw, h=bh, score=0.92 if not person.is_distractor else 0.87, label=person.label)

    @classmethod
    def frustum_corners_world(cls, car: CarState, params: Params, depth_m: float = 2.6) -> List[Tuple[float, float, float]]:
        """返回 3D 视锥远平面 4 个角点（用于 3D 场景可视化）。"""
        fy = cls.focal_px(params)
        half_y = (params.frame_w * 0.5) / fy * depth_m
        half_z = (params.frame_h * 0.5) / fy * depth_m
        pts_cam = [
            (depth_m, half_y, half_z),
            (depth_m, -half_y, half_z),
            (depth_m, -half_y, -half_z),
            (depth_m, half_y, -half_z),
        ]
        return [cls.cam_to_world(p, car, params) for p in pts_cam]

    @classmethod
    def backproject_box_to_person(
        cls, box: Box, dist_mm: float, car: CarState, params: Params, label: str = "LIVE", is_distractor: bool = False
    ) -> Person:
        """实时桥接模式：根据 2D 检测框中心与估距，把真实相机里的行人反投影到 3D 世界坐标。"""
        fy = cls.focal_px(params)
        d_m = clamp(dist_mm / 1000.0 if dist_mm > 200.0 else 2.2, 0.35, 6.0)
        cx_px = box.x + box.w * 0.5
        cy_px = box.y + box.h * 0.5
        yc = -(cx_px - params.frame_w * 0.5) / fy * d_m
        zc = -(cy_px - params.frame_h * 0.5) / fy * d_m
        wx, wy, _ = cls.cam_to_world((d_m, yc, zc), car, params)
        return Person(x=wx, y=wy, height_m=params.person_height_mm / 1000.0, label=label, is_distractor=is_distractor)


class BridgeClient:
    """零依赖 Python 标准库 SSE 客户端，连接 follow-preview -ws :8765 的 /events 端点。"""

    def __init__(self, base_url: str) -> None:
        self.base_url = base_url.rstrip("/")
        self._lock = threading.Lock()
        self._latest: Optional[Dict] = None
        self._connected: bool = False
        self._last_rx: float = 0.0
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None

    def start(self) -> None:
        if self._thread is not None:
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()

    def get_latest(self) -> Tuple[Optional[Dict], bool]:
        with self._lock:
            alive = self._connected and (time.time() - self._last_rx < 2.0)
            return self._latest, alive

    def _run(self) -> None:
        url = self.base_url + "/events"
        while not self._stop.is_set():
            try:
                req = urllib.request.Request(url, headers={"Accept": "text/event-stream"})
                with urllib.request.urlopen(req, timeout=5.0) as resp:
                    with self._lock:
                        self._connected = True
                    for raw in resp:
                        if self._stop.is_set():
                            return
                        line = raw.decode("utf-8", errors="ignore").strip()
                        if not line.startswith("data:"):
                            continue
                        payload = line[5:].strip()
                        if not payload:
                            continue
                        data = json.loads(payload)
                        with self._lock:
                            self._latest = data
                            self._last_rx = time.time()
            except Exception:
                with self._lock:
                    self._connected = False
                time.sleep(0.8)


class SimWorld:
    """完整闭环仿真世界：管理小车运动学、场景轨迹、声呐门控与实时桥接同步。"""

    def __init__(self, scenario: str = "circle") -> None:
        self.params = Params()
        self.tracker = Tracker(self.params)
        self.scenario = scenario
        self.sim_time_s: float = 0.0
        self.camera_frozen: bool = False
        self.frozen_since_ms: float = 0.0
        self.car = CarState()
        self.people: List[Person] = []
        self.boxes: List[Box] = []
        self.cmd = Command()
        self.decision = Decision()
        self.gated_thr: int = 0
        self.gated_turn: int = 0
        self.sonar_hit: bool = False
        self.sonar_mm: float = -1.0
        self.bridge_alive: bool = False
        self.bridge_fps: float = 0.0
        self.bridge_infer_ms: float = 0.0
        self.reset(scenario)

    def reset(self, scenario: Optional[str] = None) -> None:
        if scenario is not None:
            self.scenario = scenario
        self.sim_time_s = 0.0
        self.camera_frozen = False
        self.tracker.reset()
        self.car = CarState(x=0.0, y=0.0, yaw=0.0, pitch_deg=self.params.pitch_level, trail=[(0.0, 0.0)])
        h = self.params.person_height_mm / 1000.0
        if self.scenario == "cross":
            self.people = [
                Person(x=2.6, y=0.0, height_m=h, label="P0", is_distractor=False),
                Person(x=2.2, y=-1.6, height_m=h, label="P1", is_distractor=True),
            ]
        elif self.scenario == "approach":
            self.people = [Person(x=3.0, y=0.0, height_m=h, label="P0")]
        else:
            self.people = [Person(x=2.5, y=0.0, height_m=h, label="P0")]
        self.boxes = []
        self.cmd = Command(0, 0, self.params.pitch_level)
        self.decision = Decision()
        self.gated_thr = 0
        self.gated_turn = 0
        self.sonar_hit = False
        self.sonar_mm = -1.0

    def move_manual_person(self, dx: float, dy: float) -> None:
        if self.people:
            self.people[0].x = clamp(self.people[0].x + dx, -5.0, 6.0)
            self.people[0].y = clamp(self.people[0].y + dy, -5.0, 5.0)

    def toggle_camera_freeze(self) -> bool:
        self.camera_frozen = not self.camera_frozen
        if self.camera_frozen:
            self.frozen_since_ms = self.sim_time_s * 1000.0
        return self.camera_frozen

    def _measure_sonar_mm(self) -> float:
        """模拟车头正前方 ±15° 声呐锥角，返回最近行人距离 (mm)，无遮挡返回 -1。"""
        best = -1.0
        c, s = math.cos(self.car.yaw), math.sin(self.car.yaw)
        for p in self.people:
            dx = p.x - (self.car.x + 0.14 * c)
            dy = p.y - (self.car.y + 0.14 * s)
            fwd = c * dx + s * dy
            lat = -s * dx + c * dy
            if fwd > 0.0 and abs(lat) <= max(0.24, fwd * math.tan(math.radians(15.0))):
                d_mm = max(0.0, (fwd - 0.18) * 1000.0)
                if best < 0.0 or d_mm < best:
                    best = d_mm
        return best

    def _update_people_motion(self, dt: float) -> None:
        t = self.sim_time_s
        h = self.params.person_height_mm / 1000.0
        for p in self.people:
            p.height_m = h
        if self.scenario == "circle":
            ang = t * 0.42
            self.people[0].x = 2.0 + 1.35 * math.cos(ang)
            self.people[0].y = 1.35 * math.sin(ang)
        elif self.scenario == "zigzag":
            self.people[0].x = 2.2 + 0.7 * math.sin(t * 0.5)
            self.people[0].y = 1.45 * math.sin(t * 0.85)
        elif self.scenario == "approach":
            # 周期性从 3.2m 走近到 0.25m（触发 BottomClipped + 350mm 声呐停车），再退远
            self.people[0].x = 1.75 + 1.50 * math.cos(t * 0.65)
            self.people[0].y = 0.05 * math.sin(t * 0.4)
        elif self.scenario == "cross" and len(self.people) >= 2:
            self.people[0].x = 2.5 + 0.25 * math.sin(t * 0.4)
            self.people[0].y = 0.55 * math.sin(t * 0.55)
            self.people[1].x = 2.15
            self.people[1].y = 1.75 * math.sin(t * 1.15)

    def apply_bridge_frame(self, data: Dict, dt: float) -> None:
        """实时桥接模式：直接消费来自 follow-preview 的 JSON 帧，并反投影重建 3D 行人与车体动作。"""
        self.sim_time_s += dt
        self.bridge_alive = True
        self.bridge_fps = float(data.get("fps", 0.0))
        self.bridge_infer_ms = float(data.get("infer_ms", 0.0))

        bp = data.get("params") or {}
        if bp.get("cam_height_mm"):
            self.params.cam_height_mm = float(bp["cam_height_mm"])
        if bp.get("person_height_mm"):
            self.params.person_height_mm = float(bp["person_height_mm"])
        if bp.get("vfov_deg"):
            self.params.vfov_deg = float(bp["vfov_deg"])

        fw = float(data.get("frame_w") or 640.0)
        fh = float(data.get("frame_h") or 480.0)
        self.params.frame_w = fw
        self.params.frame_h = fh

        raw_boxes = data.get("boxes") or []
        self.boxes = [
            Box(
                x=float(b["x"]), y=float(b["y"]), w=float(b["w"]), h=float(b["h"]),
                score=float(b.get("score", 0.9)), label=f"P{i}",
            )
            for i, b in enumerate(raw_boxes)
        ]

        c = data.get("cmd") or {}
        self.cmd = Command(
            throttle=int(c.get("throttle", 0)),
            turn=int(c.get("turn", 0)),
            pitch=int(c.get("pitch", self.params.pitch_level)),
        )
        d = data.get("decision") or {}
        sel = d.get("selected") or {}
        self.decision = Decision(
            state=str(d.get("state", "IDLE")),
            has_selected=bool(d.get("has_selected", False)),
            selected_index=int(d.get("selected_index", -1)),
            selected=Box(
                x=float(sel.get("x", 0.0)), y=float(sel.get("y", 0.0)),
                w=float(sel.get("w", 0.0)), h=float(sel.get("h", 0.0)),
                score=float(sel.get("score", 0.0)),
            ),
            track_locked=bool(d.get("track_locked", False)),
            horiz_err=float(d.get("horiz_err", 0.0)),
            vert_err=float(d.get("vert_err", 0.0)),
            height_ratio=float(d.get("height_ratio", 0.0)),
            box_dist_mm=float(d.get("box_dist_mm", 0.0)),
            pitch_dist_mm=float(d.get("pitch_dist_mm", 0.0)),
            dist_disagree=bool(d.get("dist_disagree", False)),
            bottom_clipped=bool(d.get("bottom_clipped", False)),
            pitch_moved=bool(d.get("pitch_moved", False)),
        )

        # 用检测框与单目估距反投影出 3D 场景中的行人位置（固定小车在原地旋转/微动，直观反映实景相对位置）
        self.car.pitch_deg = self.cmd.pitch
        reconstructed: List[Person] = []
        for i, b in enumerate(self.boxes):
            is_sel = (i == self.decision.selected_index)
            dist = self.decision.box_dist_mm if (is_sel and self.decision.box_dist_mm > 0) else (
                self.params.person_height_mm * PinholeCamera.focal_px(self.params) / max(b.h, 10.0)
            )
            reconstructed.append(
                PinholeCamera.backproject_box_to_person(
                    b, dist, self.car, self.params, label=f"LIVE{i}", is_distractor=not is_sel
                )
            )
        if reconstructed:
            self.people = reconstructed

        self.sonar_mm = self._measure_sonar_mm()
        self.gated_thr, self.gated_turn, self.sonar_hit = sonar_forward_gate(
            self.cmd, self.sonar_mm, self.params.sonar_stop_mm
        )
        self.car.wheel_l, self.car.wheel_r = arcade_mix(self.gated_thr, self.gated_turn)
        self._integrate_car_kinematics(dt)

    def _integrate_car_kinematics(self, dt: float) -> None:
        """差速运动学积分：左轮 > 右轮 时向右转（yaw 减小）。"""
        max_v = 1.15         # m/s @ 100% PWM
        wheel_base = 0.22    # m
        vl = (self.car.wheel_l / 100.0) * max_v
        vr = (self.car.wheel_r / 100.0) * max_v
        v = 0.5 * (vl + vr)
        omega = (vr - vl) / wheel_base
        self.car.yaw += omega * dt
        self.car.x += v * math.cos(self.car.yaw) * dt
        self.car.y += v * math.sin(self.car.yaw) * dt
        if not self.car.trail or math.hypot(self.car.x - self.car.trail[-1][0], self.car.y - self.car.trail[-1][1]) > 0.04:
            self.car.trail.append((self.car.x, self.car.y))
            if len(self.car.trail) > 260:
                self.car.trail.pop(0)

    def step(self, dt: float, bridge_client: Optional[BridgeClient] = None) -> None:
        if self.scenario == "live" and bridge_client is not None:
            data, alive = bridge_client.get_latest()
            self.bridge_alive = alive
            if data is not None and alive:
                self.apply_bridge_frame(data, dt)
            else:
                self.gated_thr = 0
                self.gated_turn = 0
                self.car.wheel_l = 0
                self.car.wheel_r = 0
            return

        self.sim_time_s += dt
        now_ms = self.sim_time_s * 1000.0
        self._update_people_motion(dt)

        # 模拟摄像头卡死超过 300ms -> 自动触发 Slot.LoadSeq 保护停车
        if self.camera_frozen:
            if now_ms - self.frozen_since_ms >= self.params.hold_ms:
                self.cmd = Command(0, 0, self.car.pitch_deg)
                self.decision.state = "STALE_CAM"
            self.sonar_mm = self._measure_sonar_mm()
            self.gated_thr, self.gated_turn, self.sonar_hit = sonar_forward_gate(
                self.cmd, self.sonar_mm, self.params.sonar_stop_mm
            )
            self.car.wheel_l, self.car.wheel_r = arcade_mix(self.gated_thr, self.gated_turn)
            self._integrate_car_kinematics(dt)
            return

        # 1. 针孔投影生成 2D 模拟检测框
        boxes: List[Box] = []
        for p in self.people:
            b = PinholeCamera.project_person(p, self.car, self.params)
            if b is not None:
                boxes.append(b)
        self.boxes = boxes

        # 2. 运行与 vision/follow/law.go 1:1 一致的控制律
        self.cmd, self.decision = self.tracker.update(now_ms, boxes)
        self.car.pitch_deg = self.cmd.pitch

        # 3. 固件 350mm 超声门控 + ArcadeMix 差速混控 + 运动学更新
        self.sonar_mm = self._measure_sonar_mm()
        self.gated_thr, self.gated_turn, self.sonar_hit = sonar_forward_gate(
            self.cmd, self.sonar_mm, self.params.sonar_stop_mm
        )
        self.car.wheel_l, self.car.wheel_r = arcade_mix(self.gated_thr, self.gated_turn)
        self._integrate_car_kinematics(dt)
