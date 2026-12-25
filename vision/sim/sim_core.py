"""
vision/sim/sim_core.py — 智能小车行人跟随 3D 闭环仿真核心（纯 Python，零 GUI 依赖）

与 refactor/ 生产代码单一真相源完全对齐：
  1. vision/follow/cmd/simstep：通过常驻 NDJSON 子进程直调 Go 生产控制律（直接 JSON patch follow.Params）；
  2. 全栈统一 AkeMan 云台 Pitch 水平中位 = 75°（forward_pitch = 75）；
  3. 完整支持 2D 云台（Yaw + Pitch）针孔投影/反投影与 TrackCascade 串级闭环；
  4. 完整支持 C1 树莓派侧超声/前向红外 SensorFeedback 注入；
  5. 同时支持差速（arcade）与阿克曼（ackermann，含几何前轮转角与内轮减速比）运动学模型。
"""

from __future__ import annotations

import atexit
import json
import math
import os
import subprocess
import threading
import time
import urllib.request
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Optional, Tuple


def clamp(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else (hi if v > hi else v)


@dataclass
class Box:
    """规范像素检测框（与 vision/detect.Box snake_case JSON 1:1 对齐）。"""

    x: float = 0.0
    y: float = 0.0
    w: float = 0.0
    h: float = 0.0
    score: float = 0.95
    label: str = "P0"
    keypoints: Optional[List[Dict[str, float]]] = None  # [{"x":..,"y":..,"conf":..}]


def _box_from_dict(d: Optional[Dict], default_score: float = 0.0, label: str = "") -> Box:
    if not d:
        return Box(score=default_score, label=label)
    return Box(
        x=float(d.get("x", 0.0)),
        y=float(d.get("y", 0.0)),
        w=float(d.get("w", 0.0)),
        h=float(d.get("h", 0.0)),
        score=float(d.get("score", default_score)),
        label=label,
    )


@dataclass
class SensorFeedback:
    """与 vision/follow.SensorFeedback 1:1 对齐的 C1 传感器遥测注入结构。"""

    valid: bool = False
    sonar_valid: bool = False
    sonar_mm: int = 0
    sonar_deg_valid: bool = True
    sonar_deg: int = 90
    ir_left: bool = False
    ir_right: bool = False
    fw_obstacle: bool = False
    steer_ackermann: bool = False
    has_steer_mode: bool = True

    def to_dict(self) -> Dict:
        return {
            "valid": self.valid,
            "sonar_valid": self.sonar_valid,
            "sonar_mm": int(max(0, min(65535, self.sonar_mm))),
            "sonar_deg_valid": self.sonar_deg_valid,
            "sonar_deg": int(max(0, min(255, self.sonar_deg))),
            "ir_left": self.ir_left,
            "ir_right": self.ir_right,
            "fw_obstacle": self.fw_obstacle,
            "steer_ackermann": self.steer_ackermann,
            "has_steer_mode": self.has_steer_mode,
        }


@dataclass
class Params:
    """与 vision/follow/params.go DefaultParams 对齐的控制律与仿真参数（forward_pitch = 75°）。"""

    frame_w: float = 640.0
    frame_h: float = 480.0
    min_score: float = 0.45
    min_height: float = 0.08
    deadzone: float = 0.06
    vert_deadzone: float = 0.06
    turn_gain: float = 70.0
    turn_kd: float = 8.0
    max_turn: int = 90
    max_spot_turn: int = 42
    far_height: float = 0.18
    near_height: float = 0.55
    stop_dist_mm: float = 1150.0
    cruise_dist_mm: float = 2400.0
    torso_width_mm: float = 450.0
    max_throttle: int = 45
    min_move_throttle: int = 18
    pitch_gain: float = 50.0
    pitch_kd: float = 10.0
    pitch_step: int = 2
    pitch_max_deg_per_sec: float = 60.0
    min_pitch: int = 15
    max_pitch: int = 175
    level_pitch: int = 90
    forward_pitch: int = 75  # AkeMan 云台 Pitch 水平中位全栈统一 75°
    pitch_sign: float = 1.0
    forward_yaw: int = 90
    min_yaw: int = 10
    max_yaw: int = 170
    yaw_gain: float = 65.0
    yaw_kd: float = 14.0
    yaw_max_deg_per_sec: float = 80.0
    yaw_sign: float = 1.0
    yaw_enabled: bool = False
    chassis_follow_enabled: bool = True
    track_mode: str = "chassis"
    cam_height_mm: float = 200.0
    person_height_mm: float = 1700.0
    torso_center_mm: float = 850.0
    vfov_deg: float = 33.1
    disagree_ratio: float = 0.40
    min_pitch_deg: float = 5.0
    lost_after_ms: float = 500.0
    pitch_hold_ms: float = 500.0
    reacquire_ms: float = 2500.0
    scan_interval_s: float = 10.0
    scan_half_range_deg: int = 60
    scan_deg_per_sec: float = 30.0
    scan_dwell_s: float = 0.4
    sonar_stop_mm: float = 350.0       # 固件级 350mm 硬防撞门控阈值
    sim_vision_fps: float = 10.0       # 模拟视觉推理帧率
    steer_mode: str = "arcade"         # 底盘运动学："arcade"（差速）或 "ackermann"（阿克曼）
    inject_c1_sensors: bool = False    # 是否向 Go Tracker 注入 C1 超声/IR SensorFeedback


@dataclass
class Command:
    """单拍跟随控制输出指令（来自 Go simstep，snake_case 1:1 映射）。"""

    throttle: int = 0
    turn: int = 0
    pitch: int = 75
    yaw: int = 90
    yaw_set: bool = False


@dataclass
class Decision:
    """单拍控制律内部诊断快照（来自 Go vision/follow.Decision）。"""

    state: str = "IDLE"
    mode: str = "chassis"
    has_selected: bool = False
    selected_index: int = -1
    selected: Box = field(default_factory=Box)
    pred_box: Optional[Box] = None
    track_locked: bool = False
    horiz_err: float = 0.0
    vert_err: float = 0.0
    turn_p: float = 0.0
    turn_d: float = 0.0
    vel_cx: float = 0.0
    height_ratio: float = 0.0
    box_dist_mm: float = 0.0
    pitch_dist_mm: float = 0.0
    dist_disagree: bool = False
    bottom_clipped: bool = False
    top_clipped: bool = False
    pitch_moved: bool = False
    yaw_moved: bool = False
    yaw_offset_deg: float = 0.0
    effective_dist_mm: float = 0.0
    block_reason: str = ""


_SIMSTEP_BIN_CACHE: Optional[str] = None
_SIMSTEP_BUILD_LOCK = threading.Lock()


def _ensure_simstep_binary() -> str:
    """编译并缓存当前工程下的纯 Go simstep 二进制（vision/follow/cmd/simstep）。"""
    global _SIMSTEP_BIN_CACHE
    env_bin = os.environ.get("SIMSTEP_BIN")
    if env_bin and os.path.isfile(env_bin):
        return env_bin
    with _SIMSTEP_BUILD_LOCK:
        if _SIMSTEP_BIN_CACHE and os.path.isfile(_SIMSTEP_BIN_CACHE):
            return _SIMSTEP_BIN_CACHE
        repo_root = Path(__file__).resolve().parents[2]
        out_bin = Path("/tmp/tinygo-refactor-simstep")
        follow_dir = repo_root / "vision" / "follow"
        need_build = not out_bin.is_file()
        if not need_build:
            bin_mtime = out_bin.stat().st_mtime
            for src in follow_dir.rglob("*.go"):
                if src.stat().st_mtime > bin_mtime:
                    need_build = True
                    break
        if need_build:
            subprocess.run(
                ["go", "build", "-o", str(out_bin), "./vision/follow/cmd/simstep"],
                cwd=str(repo_root),
                check=True,
            )
        _SIMSTEP_BIN_CACHE = str(out_bin)
        return _SIMSTEP_BIN_CACHE


class Tracker:
    """直接驱动 Go 生产控制律 vision/follow.Tracker.UpdateWithSensors 的单一真相源桥接器。"""

    def __init__(self, params: Params) -> None:
        self.p = params
        self._pitch: int = params.forward_pitch
        self._yaw: int = params.forward_yaw
        self._pending_pitch: Optional[int] = None
        self._pending_yaw: Optional[int] = None
        self._need_reset: bool = True
        self.last_cmd = Command(0, 0, params.forward_pitch, params.forward_yaw, params.yaw_enabled)
        self._proc: Optional[subprocess.Popen] = None
        atexit.register(self.close)

    @property
    def pitch(self) -> int:
        return self._pitch

    @pitch.setter
    def pitch(self, value: int) -> None:
        self._pitch = int(value)
        self._pending_pitch = int(value)

    @property
    def yaw(self) -> int:
        return self._yaw

    @yaw.setter
    def yaw(self, value: int) -> None:
        self._yaw = int(value)
        self._pending_yaw = int(value)

    def _ensure_proc(self) -> subprocess.Popen:
        if self._proc is None or self._proc.poll() is not None:
            bin_path = _ensure_simstep_binary()
            self._proc = subprocess.Popen(
                [bin_path, "-track-mode", self.p.track_mode],
                stdin=subprocess.PIPE,
                stdout=subprocess.PIPE,
                text=True,
                bufsize=1,
            )
            self._need_reset = True
        return self._proc

    def close(self) -> None:
        proc = self._proc
        self._proc = None
        if proc is not None:
            try:
                if proc.stdin:
                    proc.stdin.close()
                proc.wait(timeout=1.0)
            except Exception:
                try:
                    proc.kill()
                except Exception:
                    pass

    def __del__(self) -> None:
        self.close()

    def reset(self) -> None:
        self._pitch = self.p.forward_pitch
        self._yaw = self.p.forward_yaw
        self._pending_pitch = None
        self._pending_yaw = None
        self._need_reset = True
        self.last_cmd = Command(0, 0, self.p.forward_pitch, self.p.forward_yaw, self.p.yaw_enabled)

    def _params_patch(self) -> Dict:
        p = self.p
        return {
            "frame_w": float(p.frame_w),
            "frame_h": float(p.frame_h),
            "min_score": float(p.min_score),
            "min_height": float(p.min_height),
            "deadzone": float(p.deadzone),
            "vert_deadzone": float(p.vert_deadzone),
            "turn_gain": float(p.turn_gain),
            "turn_kd": float(p.turn_kd),
            "max_turn": int(p.max_turn),
            "max_spot_turn": int(p.max_spot_turn),
            "far_height": float(p.far_height),
            "near_height": float(p.near_height),
            "stop_dist_mm": float(p.stop_dist_mm),
            "cruise_dist_mm": float(p.cruise_dist_mm),
            "torso_width_mm": float(p.torso_width_mm),
            "max_throttle": int(p.max_throttle),
            "min_move_throttle": int(p.min_move_throttle),
            "pitch_gain": float(p.pitch_gain),
            "pitch_kd": float(p.pitch_kd),
            "pitch_step": int(p.pitch_step),
            "pitch_max_deg_per_sec": float(p.pitch_max_deg_per_sec),
            "min_pitch": int(p.min_pitch),
            "max_pitch": int(p.max_pitch),
            "level_pitch": int(p.level_pitch),
            "forward_pitch": int(p.forward_pitch),
            "pitch_sign": float(p.pitch_sign),
            "forward_yaw": int(p.forward_yaw),
            "min_yaw": int(p.min_yaw),
            "max_yaw": int(p.max_yaw),
            "yaw_gain": float(p.yaw_gain),
            "yaw_kd": float(p.yaw_kd),
            "yaw_max_deg_per_sec": float(p.yaw_max_deg_per_sec),
            "yaw_sign": float(p.yaw_sign),
            "cam_height_mm": float(p.cam_height_mm),
            "person_height_mm": float(p.person_height_mm),
            "torso_center_mm": float(p.torso_center_mm),
            "vfov_deg": float(p.vfov_deg),
            "disagree_ratio": float(p.disagree_ratio),
            "min_pitch_deg": float(p.min_pitch_deg),
            "lost_after": int(round(p.lost_after_ms * 1_000_000)),
            "pitch_hold": int(round(p.pitch_hold_ms * 1_000_000)),
            "reacquire_duration": int(round(p.reacquire_ms * 1_000_000)),
            "scan_interval": int(round(p.scan_interval_s * 1_000_000_000)),
            "scan_half_range_deg": int(p.scan_half_range_deg),
            "scan_deg_per_sec": float(p.scan_deg_per_sec),
            "scan_dwell": int(round(p.scan_dwell_s * 1_000_000_000)),
        }

    def update(
        self, now_ms: float, boxes: List[Box], sensors: Optional[SensorFeedback] = None
    ) -> Tuple[Command, Decision]:
        proc = self._ensure_proc()
        assert proc.stdin is not None and proc.stdout is not None
        box_dicts: List[Dict] = []
        for b in boxes:
            bd: Dict = {"x": b.x, "y": b.y, "w": b.w, "h": b.h, "score": b.score}
            if b.keypoints:
                bd["keypoints"] = b.keypoints
            box_dicts.append(bd)

        req: Dict = {
            "now_ms": int(round(now_ms)),
            "reset": self._need_reset,
            "track_mode": self.p.track_mode,
            "params": self._params_patch(),
            "boxes": box_dicts,
        }
        if sensors is not None and sensors.valid:
            req["sensors"] = sensors.to_dict()
        if self._pending_pitch is not None:
            req["set_pitch"] = self._pending_pitch
            self._pending_pitch = None
        if self._pending_yaw is not None:
            req["set_yaw"] = self._pending_yaw
            self._pending_yaw = None
        self._need_reset = False

        proc.stdin.write(json.dumps(req, separators=(",", ":")) + "\n")
        proc.stdin.flush()
        line = proc.stdout.readline()
        if not line:
            raise RuntimeError("simstep process exited unexpectedly")
        rsp = json.loads(line)
        c = rsp.get("cmd") or {}
        d = rsp.get("decision") or {}

        cmd = Command(
            throttle=int(c.get("throttle", 0)),
            turn=int(c.get("turn", 0)),
            pitch=int(c.get("pitch", self.p.forward_pitch)),
            yaw=int(c.get("yaw", self.p.forward_yaw)),
            yaw_set=bool(c.get("yaw_set", False)),
        )
        self._pitch = cmd.pitch
        self._yaw = cmd.yaw
        self.last_cmd = cmd

        dec = Decision(
            state=str(d.get("state", "IDLE")),
            mode=str(d.get("mode", self.p.track_mode)),
            has_selected=bool(d.get("has_selected", False)),
            selected_index=int(d.get("selected_index", -1)),
            selected=_box_from_dict(d.get("selected")),
            pred_box=_box_from_dict(d.get("pred_box")) if d.get("has_pred_box") else None,
            track_locked=bool(d.get("track_locked", False)),
            horiz_err=float(d.get("horiz_err", 0.0)),
            vert_err=float(d.get("vert_err", 0.0)),
            turn_p=float(d.get("turn_p", 0.0)),
            turn_d=float(d.get("turn_d", 0.0)),
            vel_cx=float(d.get("vel_cx", 0.0)),
            height_ratio=float(d.get("height_ratio", 0.0)),
            box_dist_mm=float(d.get("box_dist_mm", 0.0)),
            pitch_dist_mm=float(d.get("pitch_dist_mm", 0.0)),
            dist_disagree=bool(d.get("dist_disagree", False)),
            bottom_clipped=bool(d.get("bottom_clipped", False)),
            top_clipped=bool(d.get("top_clipped", False)),
            pitch_moved=bool(d.get("pitch_moved", False)),
            yaw_moved=bool(d.get("yaw_moved", False)),
            yaw_offset_deg=float(d.get("yaw_offset_deg", 0.0)),
            effective_dist_mm=float(d.get("effective_dist_mm", 0.0)),
            block_reason=str(d.get("block_reason", "")),
        )
        return cmd, dec


def sonar_forward_gate(cmd: Command, sonar_mm: float, stop_mm: float = 350.0) -> Tuple[int, int, bool]:
    """复现 firmware/control/safety.go：正油门且正前超声距离 < 350mm 时双轮归零。"""
    if cmd.throttle > 0 and 0.0 <= sonar_mm < stop_mm:
        return 0, 0, True
    return cmd.throttle, cmd.turn, False


def arcade_mix(throttle: int, turn: int) -> Tuple[int, int]:
    """复现 firmware/control/kinematics.go ArcadeMix：turn > 0 时左轮更快（向右转）。"""
    left = throttle + turn
    right = throttle - turn
    peak = max(abs(left), abs(right))
    if peak > 100:
        left = int(round(left * 100.0 / peak))
        right = int(round(right * 100.0 / peak))
    return left, right


def ackermann_mix(throttle: int, turn: int, inner_k: float = 0.45) -> Tuple[int, int, float]:
    """复现与固件一致的阿克曼混控：
      - throttle == 0 且 turn != 0：自动切差速原地转向（前轮回正 0°）；
      - 行进转向：前轮转角 steer_deg ∈ [-30°, +30°]（右转为正），内轮按几何下界 inner = t*(1 - k*|u|) 减速，绝不拖死。
    """
    if throttle == 0:
        l, r = arcade_mix(0, turn)
        return l, r, 0.0
    u = clamp(turn / 100.0, -1.0, 1.0)
    steer_deg = u * 30.0
    inner = int(round(throttle * (1.0 - inner_k * abs(u))))
    if turn > 0:
        return throttle, inner, steer_deg
    if turn < 0:
        return inner, throttle, steer_deg
    return throttle, throttle, 0.0


@dataclass
class CarState:
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0
    pitch_deg: int = 75   # 全栈统一 AkeMan Pitch 中位 75°
    yaw_deg: int = 90     # 二维云台水平中位 90°
    steer_deg: float = 0.0  # 阿克曼前轮转向角（右为正，度）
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
    """支持二维云台（Yaw + Pitch）的 3D 世界 <-> 640x480 图像针孔投影与反投影。"""

    CAM_OFFSET_X = 0.12

    @staticmethod
    def focal_px(params: Params) -> float:
        return (params.frame_h * 0.5) / math.tan(math.radians(params.vfov_deg * 0.5))

    @classmethod
    def camera_origin_world(cls, car: CarState, params: Params) -> Tuple[float, float, float]:
        cx = car.x + cls.CAM_OFFSET_X * math.cos(car.yaw)
        cy = car.y + cls.CAM_OFFSET_X * math.sin(car.yaw)
        cz = params.cam_height_mm / 1000.0
        return cx, cy, cz

    @staticmethod
    def _gimbal_yaw_rad(car: CarState, params: Params) -> float:
        # yaw_deg > forward_yaw（yaw_sign=+1）表示向右转，在右手系中为绕 +Z 负角度
        return -math.radians((car.yaw_deg - params.forward_yaw) * params.yaw_sign)

    @classmethod
    def world_to_cam(cls, pt: Tuple[float, float, float], car: CarState, params: Params) -> Tuple[float, float, float]:
        """世界点 (x,y,z) -> 经车身 yaw + 云台 yaw + 云台 pitch 变换后的相机光轴系 (xc 前, yc 左, zc 上)。"""
        ox, oy, oz = cls.camera_origin_world(car, params)
        dx, dy, dz = pt[0] - ox, pt[1] - oy, pt[2] - oz
        total_yaw = car.yaw + cls._gimbal_yaw_rad(car, params)
        c, s = math.cos(total_yaw), math.sin(total_yaw)
        xb = c * dx + s * dy
        yb = -s * dx + c * dy
        zb = dz
        alpha = math.radians((car.pitch_deg - params.level_pitch) * params.pitch_sign)
        ca, sa = math.cos(alpha), math.sin(alpha)
        return ca * xb - sa * zb, yb, sa * xb + ca * zb

    @classmethod
    def cam_to_world(cls, pt_cam: Tuple[float, float, float], car: CarState, params: Params) -> Tuple[float, float, float]:
        xc, yc, zc = pt_cam
        alpha = math.radians((car.pitch_deg - params.level_pitch) * params.pitch_sign)
        ca, sa = math.cos(alpha), math.sin(alpha)
        xb = ca * xc + sa * zc
        yb = yc
        zb = -sa * xc + ca * zc
        total_yaw = car.yaw + cls._gimbal_yaw_rad(car, params)
        c, s = math.cos(total_yaw), math.sin(total_yaw)
        ox, oy, oz = cls.camera_origin_world(car, params)
        return ox + c * xb - s * yb, oy + s * xb + c * yb, oz + zb

    @classmethod
    def project_person(cls, person: Person, car: CarState, params: Params) -> Optional[Box]:
        hw, hd = person.width_m * 0.5, 0.16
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
            us.append(params.frame_w * 0.5 - fy * (yc / xc))
            vs.append(params.frame_h * 0.5 - fy * (zc / xc))
        if len(us) < 2:
            return None
        x1, x2 = clamp(min(us), 0.0, params.frame_w), clamp(max(us), 0.0, params.frame_w)
        y1, y2 = clamp(min(vs), 0.0, params.frame_h), clamp(max(vs), 0.0, params.frame_h)
        bw, bh = x2 - x1, y2 - y1
        if bw < 6.0 or bh < 12.0:
            return None
        return Box(x=x1, y=y1, w=bw, h=bh, score=0.92 if not person.is_distractor else 0.87, label=person.label)

    @classmethod
    def frustum_corners_world(cls, car: CarState, params: Params, depth_m: float = 2.6) -> List[Tuple[float, float, float]]:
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
        fy = cls.focal_px(params)
        d_m = clamp(dist_mm / 1000.0 if dist_mm > 200.0 else 2.2, 0.35, 6.0)
        yc = -(box.x + box.w * 0.5 - params.frame_w * 0.5) / fy * d_m
        zc = -(box.y + box.h * 0.5 - params.frame_h * 0.5) / fy * d_m
        wx, wy, _ = cls.cam_to_world((d_m, yc, zc), car, params)
        return Person(x=wx, y=wy, height_m=params.person_height_mm / 1000.0, label=label, is_distractor=is_distractor)


class BridgeClient:
    """零依赖 Python 标准库 SSE 客户端，连接 vision/follow/bridge 的 /events 端点。"""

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
    """完整闭环仿真世界：支持 2D 云台、C1 超声/IR 遥测注入、差速/阿克曼运动学与 SSE 实时桥接。"""

    def __init__(self, scenario: str = "circle", params: Optional[Params] = None) -> None:
        self.params = params if params is not None else Params()
        self.tracker = Tracker(self.params)
        self.scenario = scenario
        self.sim_time_s: float = 0.0
        self._last_vision_ms: float = -1e9
        self._last_stale_ms: float = -1e9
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
        self.ir_left: bool = False
        self.ir_right: bool = False
        self.bridge_alive: bool = False
        self.bridge_fps: float = 0.0
        self.bridge_infer_ms: float = 0.0
        self.reset(scenario)

    def reset(self, scenario: Optional[str] = None) -> None:
        if scenario is not None:
            self.scenario = scenario
        self.sim_time_s = 0.0
        self._last_vision_ms = -1e9
        self._last_stale_ms = -1e9
        self.camera_frozen = False
        self.tracker.reset()
        self.car = CarState(
            x=0.0, y=0.0, yaw=0.0,
            pitch_deg=self.params.forward_pitch,
            yaw_deg=self.params.forward_yaw,
            trail=[(0.0, 0.0)],
        )
        h = self.params.person_height_mm / 1000.0
        if self.scenario == "cross":
            self.people = [
                Person(x=2.6, y=0.0, height_m=h, label="P0", is_distractor=False),
                Person(x=2.2, y=-1.6, height_m=h, label="P1", is_distractor=True),
            ]
        elif self.scenario == "approach":
            self.people = [Person(x=3.0, y=0.0, height_m=h, label="P0")]
        elif self.scenario == "circle":
            self.people = [Person(x=3.2, y=0.0, height_m=h, label="P0")]
        else:
            self.people = [Person(x=2.5, y=0.0, height_m=h, label="P0")]
        self.boxes = []
        self.cmd = Command(0, 0, self.params.forward_pitch, self.params.forward_yaw, self.params.yaw_enabled)
        self.decision = Decision()
        self.gated_thr = 0
        self.gated_turn = 0
        self.sonar_hit = False
        self.sonar_mm = -1.0
        self.ir_left = False
        self.ir_right = False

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

    def _build_sensor_feedback(self) -> Optional[SensorFeedback]:
        if not self.params.inject_c1_sensors:
            return None
        self.sonar_mm = self._measure_sonar_mm()
        sonar_valid = self.sonar_mm >= 0.0
        sonar_int = int(round(self.sonar_mm)) if sonar_valid else 0
        return SensorFeedback(
            valid=True,
            sonar_valid=sonar_valid,
            sonar_mm=sonar_int,
            sonar_deg_valid=True,
            sonar_deg=90,
            ir_left=self.ir_left,
            ir_right=self.ir_right,
            fw_obstacle=(sonar_valid and self.sonar_mm < self.params.sonar_stop_mm),
            steer_ackermann=(self.params.steer_mode == "ackermann"),
            has_steer_mode=True,
        )

    def _update_people_motion(self, dt: float) -> None:
        t = self.sim_time_s
        h = self.params.person_height_mm / 1000.0
        for p in self.people:
            p.height_m = h
        if self.scenario == "circle":
            ang = t * 0.42
            self.people[0].x = 2.4 + 0.8 * math.cos(ang)
            self.people[0].y = 0.8 * math.sin(ang)
        elif self.scenario == "zigzag":
            self.people[0].x = 2.2 + 0.7 * math.sin(t * 0.5)
            self.people[0].y = 1.45 * math.sin(t * 0.85)
        elif self.scenario == "approach":
            self.people[0].x = 1.75 + 1.50 * math.cos(t * 0.65)
            self.people[0].y = 0.05 * math.sin(t * 0.4)
        elif self.scenario == "cross" and len(self.people) >= 2:
            self.people[0].x = 2.5 + 0.25 * math.sin(t * 0.4)
            self.people[0].y = 0.55 * math.sin(t * 0.55)
            self.people[1].x = 2.15
            self.people[1].y = 1.75 * math.sin(t * 1.15)

    def apply_bridge_frame(self, data: Dict, dt: float) -> None:
        self.sim_time_s += dt
        self.bridge_alive = True
        self.bridge_fps = float(data.get("fps", 0.0))
        self.bridge_infer_ms = float(data.get("infer_ms", 0.0))

        bp = data.get("params") or {}
        for k, attr in (
            ("cam_height_mm", "cam_height_mm"),
            ("person_height_mm", "person_height_mm"),
            ("torso_center_mm", "torso_center_mm"),
            ("vfov_deg", "vfov_deg"),
            ("deadzone", "deadzone"),
            ("disagree_ratio", "disagree_ratio"),
        ):
            if k in bp and bp[k] is not None:
                setattr(self.params, attr, float(bp[k]))
        if "level_pitch" in bp:
            self.params.level_pitch = int(bp["level_pitch"])
        if "forward_pitch" in bp:
            self.params.forward_pitch = int(bp["forward_pitch"])
        if bp.get("pitch_sign"):
            self.params.pitch_sign = float(bp["pitch_sign"])
        if "forward_yaw" in bp:
            self.params.forward_yaw = int(bp["forward_yaw"])
        if bp.get("yaw_sign"):
            self.params.yaw_sign = float(bp["yaw_sign"])
        if "yaw_enabled" in bp:
            self.params.yaw_enabled = bool(bp["yaw_enabled"])

        self.params.frame_w = float(data.get("frame_w") or 640.0)
        self.params.frame_h = float(data.get("frame_h") or 480.0)
        self.boxes = [_box_from_dict(b, 0.9, f"P{i}") for i, b in enumerate(data.get("boxes") or [])]

        c = data.get("cmd") or {}
        self.cmd = Command(
            throttle=int(c.get("throttle", 0)),
            turn=int(c.get("turn", 0)),
            pitch=int(c.get("pitch", self.params.forward_pitch)),
            yaw=int(c.get("yaw", self.params.forward_yaw)),
            yaw_set=bool(c.get("yaw_set", False)),
        )
        d = data.get("decision") or {}
        self.decision = Decision(
            state=str(d.get("state", "IDLE")),
            mode=str(d.get("mode", self.params.track_mode)),
            has_selected=bool(d.get("has_selected", False)),
            selected_index=int(d.get("selected_index", -1)),
            selected=_box_from_dict(d.get("selected")),
            track_locked=bool(d.get("track_locked", False)),
            horiz_err=float(d.get("horiz_err", 0.0)),
            vert_err=float(d.get("vert_err", 0.0)),
            height_ratio=float(d.get("height_ratio", 0.0)),
            box_dist_mm=float(d.get("box_dist_mm", 0.0)),
            pitch_dist_mm=float(d.get("pitch_dist_mm", 0.0)),
            dist_disagree=bool(d.get("dist_disagree", False)),
            bottom_clipped=bool(d.get("bottom_clipped", False)),
            top_clipped=bool(d.get("top_clipped", False)),
            pitch_moved=bool(d.get("pitch_moved", False)),
            yaw_moved=bool(d.get("yaw_moved", False)),
            yaw_offset_deg=float(d.get("yaw_offset_deg", 0.0)),
        )

        self.car.pitch_deg = self.cmd.pitch
        if self.cmd.yaw_set:
            self.car.yaw_deg = self.cmd.yaw
        reconstructed: List[Person] = []
        for i, b in enumerate(self.boxes):
            is_sel = i == self.decision.selected_index
            dist = self.decision.box_dist_mm if (is_sel and self.decision.box_dist_mm > 0) else (
                self.params.person_height_mm * PinholeCamera.focal_px(self.params) / max(b.h, 10.0)
            )
            reconstructed.append(
                PinholeCamera.backproject_box_to_person(b, dist, self.car, self.params, f"LIVE{i}", not is_sel)
            )
        self.people = reconstructed
        self._step_actuators(dt)

    def _step_actuators(self, dt: float) -> None:
        self.sonar_mm = self._measure_sonar_mm()
        self.gated_thr, self.gated_turn, self.sonar_hit = sonar_forward_gate(
            self.cmd, self.sonar_mm, self.params.sonar_stop_mm
        )
        if self.params.steer_mode == "ackermann":
            self.car.wheel_l, self.car.wheel_r, self.car.steer_deg = ackermann_mix(self.gated_thr, self.gated_turn)
        else:
            self.car.wheel_l, self.car.wheel_r = arcade_mix(self.gated_thr, self.gated_turn)
            self.car.steer_deg = 0.0
        self._integrate_car_kinematics(dt)

    def _integrate_car_kinematics(self, dt: float) -> None:
        max_v = 1.15
        wheel_track = 0.22
        wheel_base = 0.24  # 前后轴距（m，用于阿克曼自行车模型）
        if self.params.steer_mode == "ackermann" and self.gated_thr != 0:
            v = (self.gated_thr / 100.0) * max_v
            # steer_deg > 0 为右转 -> 右手系 omega < 0
            omega = -(v / wheel_base) * math.tan(math.radians(self.car.steer_deg))
        else:
            vl = (self.car.wheel_l / 100.0) * max_v
            vr = (self.car.wheel_r / 100.0) * max_v
            v = 0.5 * (vl + vr)
            omega = (vr - vl) / wheel_track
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
        fb = self._build_sensor_feedback()

        if self.camera_frozen:
            if now_ms - self.frozen_since_ms >= self.params.lost_after_ms and (now_ms - self._last_stale_ms >= 100.0):
                self._last_stale_ms = now_ms
                self.cmd, self.decision = self.tracker.update(now_ms, [], fb)
                self.car.pitch_deg = self.cmd.pitch
                if self.cmd.yaw_set:
                    self.car.yaw_deg = self.cmd.yaw
                if self.decision.state in ("HOLD", "IDLE"):
                    self.decision.state = "STALE_CAM"
            self._step_actuators(dt)
            return

        vision_period_ms = 1000.0 / max(1.0, self.params.sim_vision_fps)
        if now_ms - self._last_vision_ms >= vision_period_ms - 1e-6:
            self._last_vision_ms = now_ms
            self._last_stale_ms = -1e9
            boxes: List[Box] = []
            for p in self.people:
                b = PinholeCamera.project_person(p, self.car, self.params)
                if b is not None:
                    boxes.append(b)
            self.boxes = boxes
            self.cmd, self.decision = self.tracker.update(now_ms, boxes, fb)
            self.car.pitch_deg = self.cmd.pitch
            if self.cmd.yaw_set:
                self.car.yaw_deg = self.cmd.yaw

        self._step_actuators(dt)
