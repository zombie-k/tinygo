"""
vision/sim/sim_core.py — 智能小车行人跟随 3D 闭环仿真核心（纯 Python，无 GUI 依赖）

与生产代码单一真相源对齐，便于阅读、调试与单元测试：
  1. vision/follow/cmd/simstep    : 通过常驻 NDJSON 子进程直调生产 Go 控制律 vision/follow.Tracker.UpdateDebug
                                    （含选框、IoU>=0.20 连续性锁、One-Euro/Alpha-Beta 滤波、双估距否决与回中）。
  2. firmware/control/link.go     : 350mm 超声正前方防撞急停门控。
  3. firmware/control/actuator.go : ArcadeMix 差速混控（超 100 同比例缩放）。
  4. vision/follow/bridge/server.go: 通过标准库 SSE (/events) 实时接收 follow-preview 决策流。

坐标系约定（右手世界坐标系，单位：米）：
  +X : 初始正前方
  +Y : 初始正左方
  +Z : 竖直向上（地面 Z = 0）
  yaw: 绕 +Z 逆时针偏航角（rad），yaw=0 朝向 +X；注意转向指令 turn > 0 表示向右转（yaw 减小）！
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
from pathlib import Path
from dataclasses import asdict, dataclass, field
from typing import Dict, List, Optional, Tuple


def clamp(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else (hi if v > hi else v)


@dataclass
class Box:
    """像素坐标系检测框（原点在画面左上角，单位：像素）。"""

    x: float = 0.0       # 左上角 X 坐标（px）
    y: float = 0.0       # 左上角 Y 坐标（px）
    w: float = 0.0       # 框宽（px）
    h: float = 0.0       # 框高（px）
    score: float = 0.95  # 检测置信度 [0,1]
    label: str = "P0"    # 仿真行人标识（用于 2D/3D 标注）
    keypoints: Optional[List[Dict[str, float]]] = None  # 可选 5/17 点关键点 [{"X":..,"Y":..,"Conf":..}]


def _box_from_dict(d: Optional[Dict], default_score: float = 0.0, label: str = "") -> Box:
    """从 Go PascalCase（X/Y/W/H/Score）或 bridge snake_case（x/y/w/h/score）字典构造 Box。"""
    if not d:
        return Box(score=default_score, label=label)
    return Box(
        x=float(d.get("x", d.get("X", 0.0))),
        y=float(d.get("y", d.get("Y", 0.0))),
        w=float(d.get("w", d.get("W", 0.0))),
        h=float(d.get("h", d.get("H", 0.0))),
        score=float(d.get("score", d.get("Score", default_score))),
        label=label,
    )


@dataclass
class Params:
    """与 vision/follow/params.go DefaultParams 对齐的物理与控制律参数（实时透传给 Go simstep）。"""

    frame_w: float = 640.0               # 模拟相机画面宽度（px）
    frame_h: float = 480.0               # 模拟相机画面高度（px）
    min_score: float = 0.45              # 最低有效检测置信度 [0,1]
    min_height_ratio: float = 0.08       # 最低有效目标框高占比 h/frame_h
    deadzone: float = 0.06               # 水平归一化死区半宽
    vert_deadzone: float = 0.06          # 垂直归一化死区半宽
    turn_gain: float = 70.0              # 转向比例增益 Kp
    turn_kd: float = 8.0                 # 连续时间水平误差微分阻尼（转向刻度·秒）
    max_turn: int = 90                   # 底盘行进最大转向指令幅值 [0,100]
    max_spot_turn: int = 42              # 零油门原地转向幅值上限 [0,100]
    far_height_ratio: float = 0.18       # 远距满油门阈值（框高占比，StopDistMM<=0 回退）
    close_height_ratio: float = 0.55     # 近距停稳阈值（框高占比，StopDistMM<=0 回退）
    stop_dist_mm: float = 1150.0         # 物理距离制停稳阈值（mm）
    cruise_dist_mm: float = 2400.0       # 物理距离制满油门巡航阈值（mm）
    torso_width_mm: float = 450.0        # 无关键点行人裁切/坐姿宽代理参考值（mm）
    max_throttle: int = 45               # 底盘最大前进油门幅值 [0,100]
    min_move_throttle: int = 18          # 起步前进油门下限 [0,100]
    pitch_gain: float = 50.0             # 云台俯仰比例增益
    pitch_kd: float = 10.0               # 云台俯仰微分阻尼 Kd（°），与 vision/follow/params.go 对齐
    pitch_step: int = 2                  # 单帧最大俯仰步进（度）
    pitch_max_deg_per_sec: float = 60.0  # 帧率无关的云台最大俯仰角速度（°/s），与 vision/follow/params.go 对齐
    pitch_min: int = 15                  # 俯仰舵机软下限（度）
    pitch_max: int = 175                 # 俯仰舵机软上限（度）
    pitch_level: int = 90                # 镜头水平时的舵机基准角（度）
    forward_pitch: int = 65              # 前视默认俯仰角（度），与 akeman/config.go 和 vision/follow/params.go 对齐
    pitch_sign: int = 1                  # +1 表示舵机角度变大为低头，-1 表示反向
    forward_yaw: int = 90                # 水平舵机正前中位角（度）
    yaw_sign: int = 1                    # 水平舵机方向符号（+1/-1）
    yaw_enabled: bool = False            # 是否启用水平云台轴
    track_mode: str = "chassis"          # 跟踪协同模式：chassis / gimbal / cascade
    cam_height_mm: float = 200.0         # 摄像头光心离地高度（mm）
    person_height_mm: float = 1700.0     # 目标行人参考身高（mm）
    torso_center_mm: float = 850.0       # 全身框中心离地高度（mm），默认 person_height_mm / 2
    vfov_deg: float = 33.1               # 相机垂直视场角（度），与 vision/follow/params.go 对齐
    disagree_ratio: float = 0.40         # 双估距相对误差否决阈值（超过触发 VETO）
    min_pitch_deg: float = 5.0           # 启用俯仰三角估距的最小低头角（度）
    hold_ms: float = 500.0               # 目标丢失后底盘指令保持时长（ms）
    pitch_hold_ms: float = 500.0         # 目标丢失后云台开始回中前的等待时长（ms，仅 reacquire_ms<=0 回退）
    reacquire_ms: float = 2500.0         # 丢目标后云台定向抬头/侧探重捕时长（ms）
    scan_interval_s: float = 10.0        # 定时水平扫描间隔（s）
    scan_half_range_deg: int = 60        # 定时水平扫描单侧幅度（度）
    scan_deg_per_sec: float = 30.0       # 定时水平扫描角速度（°/s）
    scan_dwell_s: float = 0.4            # 定时水平扫描端点停顿（s）
    sonar_stop_mm: float = 350.0         # 固件超声前向急停门控阈值（mm）
    sim_vision_fps: float = 10.0         # 模拟树莓派视觉推理帧率（5..30 fps）

    def to_go_default_params(self) -> str:
        """导出与 vision/follow/params.go 兼容的完整 Go DefaultParams 代码片段（保留安全限位与三层防抖滤波）。"""
        person_mm = int(round(self.person_height_mm))
        torso_mm = int(round(self.person_height_mm * 0.5))
        return (
            "// 由 vision/sim 仿真器一键导出 — 可直接参考更新 vision/follow/params.go 中的 DefaultParams\n"
            "func DefaultParams(frameW, frameH float64) Params {\n"
            f"\tconst personMM = {person_mm}\n"
            "\treturn Params{\n"
            "\t\tFrameW: frameW, FrameH: frameH,\n"
            f"\t\tMaxThrottle:          {int(self.max_throttle)},\n"
            f"\t\tMinMoveThrottle:      {int(self.min_move_throttle)},\n"
            f"\t\tMaxTurn:              {int(self.max_turn)},\n"
            f"\t\tMaxSpotTurn:          {int(self.max_spot_turn)},\n"
            f"\t\tTurnGain:             {self.turn_gain:.1f},\n"
            f"\t\tTurnKd:               {self.turn_kd:.1f},\n"
            f"\t\tDeadzone:             {self.deadzone:.2f},\n"
            f"\t\tNearHeight:           {self.close_height_ratio:.2f},\n"
            f"\t\tFarHeight:            {self.far_height_ratio:.2f},\n"
            f"\t\tMinHeight:            {self.min_height_ratio:.2f},\n"
            f"\t\tStopDistMM:           {self.stop_dist_mm:.0f},\n"
            f"\t\tCruiseDistMM:         {self.cruise_dist_mm:.0f},\n"
            f"\t\tTorsoWidthMM:         {self.torso_width_mm:.0f},\n"
            f"\t\tMinScore:             {self.min_score:.2f},\n"
            f"\t\tLostAfter:            {int(round(self.hold_ms))} * time.Millisecond,\n"
            f"\t\tReacquireDuration:    {int(round(self.reacquire_ms))} * time.Millisecond,\n\n"
            f"\t\tForwardPitch:      {int(self.forward_pitch)},\n"
            f"\t\tMinPitch:          {int(self.pitch_min)},\n"
            f"\t\tMaxPitch:          {int(self.pitch_max)},\n"
            f"\t\tPitchStep:         {int(self.pitch_step)},\n"
            f"\t\tPitchMaxDegPerSec: {self.pitch_max_deg_per_sec:.1f},\n"
            f"\t\tPitchGain:         {self.pitch_gain:.1f},\n"
            f"\t\tPitchKd:           {self.pitch_kd:.1f},\n"
            f"\t\tVertDeadzone:      {self.vert_deadzone:.2f},\n"
            f"\t\tPitchHold:         {int(round(self.pitch_hold_ms))} * time.Millisecond,\n"
            f"\t\tLevelPitch:        {int(self.pitch_level)},\n"
            f"\t\tPitchSign:         {float(self.pitch_sign):.0f},\n"
            f"\t\tCamHeightMM:       {int(round(self.cam_height_mm))},\n"
            f"\t\tTorsoCenterMM:     {torso_mm}, // personMM / 2\n"
            "\t\tPersonHeightMM:    personMM,\n"
            f"\t\tVFOVDeg:           {self.vfov_deg:.1f},\n"
            f"\t\tDisagreeRatio:     {self.disagree_ratio:.2f},\n"
            f"\t\tMinPitchDeg:       {self.min_pitch_deg:.1f},\n\n"
            "\t\t// 二维云台水平轴与串级底盘默认值（与 vision/follow/params.go 对齐）\n"
            "\t\tChassisFollowEnabled:  true,\n"
            "\t\tYawEnabled:            false,\n"
            "\t\tForwardYaw:            90,\n"
            "\t\tMinYaw:                10,\n"
            "\t\tMaxYaw:                170,\n"
            "\t\tYawStep:               3,\n"
            "\t\tYawGain:               65.0,\n"
            "\t\tYawKd:                 14.0,\n"
            "\t\tYawMaxDegPerSec:       80.0,\n"
            "\t\tYawSign:               1,\n"
            "\t\tGimbalDeadzone:        0.08,\n"
            "\t\tChassisYawDeadzoneDeg: 8.0,\n"
            "\t\tChassisYawGain:        2.8,\n"
            "\t\tChassisYawKd:          0.20,\n"
            "\t\tChassisTurnOnlyYawDeg: 55.0,\n\n"
            "\t\t// 三层防抖滤波默认值（禁止省略，避免粘回后静默关闭滤波）\n"
            "\t\tBoxFilterMinCutoff:     1.2,\n"
            "\t\tBoxFilterBeta:          5.0,\n"
            "\t\tBoxFilterDCutoff:       1.0,\n"
            "\t\tDeadzoneHysteresis:     0.5,\n"
            "\t\tThrottleMaxAccelPerSec: 65.0,\n"
            "\t\tThrottleMaxDecelPerSec: 120.0,\n\n"
            "\t\t// 丢目标/待机定时云台扫描默认值\n"
            f"\t\tScanInterval:     {int(round(self.scan_interval_s * 1000))} * time.Millisecond,\n"
            f"\t\tScanHalfRangeDeg: {int(self.scan_half_range_deg)},\n"
            f"\t\tScanDegPerSec:    {self.scan_deg_per_sec:.1f},\n"
            f"\t\tScanDwell:        {int(round(self.scan_dwell_s * 1000))} * time.Millisecond,\n"
            "\t}\n"
            "}\n"
        )


@dataclass
class Command:
    """单拍跟随控制输出指令（来自 Go simstep）。"""

    throttle: int = 0   # 底盘前进/后退油门 [-100,100]（正为前进）
    turn: int = 0       # 底盘转向指令 [-100,100]（正为向右转）
    pitch: int = 90     # 云台俯仰目标角（0..180°，90° 水平）
    yaw: int = 90       # 云台水平目标角（0..180°，90° 正前）
    yaw_set: bool = False


@dataclass
class Decision:
    """单拍控制律内部诊断快照（由 Go vision/follow.Decision 反序列化而来）。"""

    state: str = "IDLE"            # 跟踪状态机：IDLE / TRACK / VETO / HOLD / RETURN
    has_selected: bool = False     # 本拍是否选中有效目标框
    selected_index: int = -1       # 选中框在输入列表中的下标（-1 表示无）
    selected: Box = field(default_factory=Box)  # 经 One-Euro 滤波后参与控制律的目标框
    pred_box: Optional[Box] = None # Alpha-Beta 恒速预测框（供 2D 画中画虚线可视化）
    track_locked: bool = False     # 是否命中上一目标的 IoU 连续性锁存
    horiz_err: float = 0.0         # 过死区后的归一化水平误差 [-1,1]（右为正）
    vert_err: float = 0.0          # 过死区后的归一化垂直误差 [-1,1]（下为正）
    turn_p: float = 0.0            # 转向比例分量
    turn_d: float = 0.0            # 转向微分阻尼分量
    vel_cx: float = 0.0            # 目标水平像素速度 (px/s)
    height_ratio: float = 0.0      # 目标框高占画幅高比例 h/frame_h
    box_dist_mm: float = 0.0       # 针孔框高估距（mm，<=0 无效）
    pitch_dist_mm: float = 0.0     # 云台俯仰角三角估距（mm，<=0 无效）
    dist_disagree: bool = False    # 双估距相对误差是否超 disagree_ratio
    bottom_clipped: bool = False   # 目标底边是否贴近画面下沿（脚部出画）
    top_clipped: bool = False      # 目标顶边是否贴近画面上沿（头部出画）
    pitch_moved: bool = False      # 本拍云台俯仰角是否发生变化
    effective_dist_mm: float = 0.0 # 实际参与油门与安全判定的有效距离（mm）
    block_reason: str = ""         # 受阻原因："" / "sonar" / "ir" / "fw_gate"


_SIMSTEP_BIN_CACHE: Optional[str] = None
_SIMSTEP_BUILD_LOCK = threading.Lock()


def _ensure_simstep_binary() -> str:
    """编译并缓存纯 Go 生产控制律步进器（vision/follow/cmd/simstep），杜绝 Python 手工镜像漂移。"""
    global _SIMSTEP_BIN_CACHE
    env_bin = os.environ.get("SIMSTEP_BIN")
    if env_bin and os.path.isfile(env_bin):
        return env_bin
    with _SIMSTEP_BUILD_LOCK:
        if _SIMSTEP_BIN_CACHE and os.path.isfile(_SIMSTEP_BIN_CACHE):
            return _SIMSTEP_BIN_CACHE
        repo_root = Path(__file__).resolve().parents[2]
        out_bin = Path("/tmp/tinygo-simstep")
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
    """直接驱动 Go 生产控制律 vision/follow.Tracker.UpdateDebug 的单一真相源桥接器（NDJSON）。"""

    def __init__(self, params: Params) -> None:
        self.p = params                                   # 仿真控制律与相机几何参数（每拍热同步至 simstep）
        self._pitch: int = params.pitch_level             # 当前云台俯仰角缓存（度）
        self._pending_pitch: Optional[int] = None         # 外部显式设置 pitch 后待下拍透传给 simstep 的覆盖值
        self._need_reset: bool = True                     # 是否需要在下拍请求中让 simstep 重建 Tracker 实例
        self.last_cmd = Command(0, 0, params.pitch_level) # 最近一拍返回的控制指令快照
        self._proc: Optional[subprocess.Popen] = None     # 常驻 NDJSON simstep 子进程句柄（惰性启动）
        atexit.register(self.close)

    @property
    def pitch(self) -> int:
        return self._pitch

    @pitch.setter
    def pitch(self, value: int) -> None:
        self._pitch = int(value)
        self._pending_pitch = int(value)

    def _ensure_proc(self) -> subprocess.Popen:
        if self._proc is None or self._proc.poll() is not None:
            bin_path = _ensure_simstep_binary()
            self._proc = subprocess.Popen(
                [bin_path, "-track-mode", "chassis"],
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
        self._pitch = self.p.pitch_level
        self._pending_pitch = None
        self._need_reset = True
        self.last_cmd = Command(0, 0, self.p.pitch_level)

    _INT_PARAM_FIELDS = (
        "max_turn", "max_spot_turn", "max_throttle", "min_move_throttle", "pitch_step",
        "pitch_min", "pitch_max", "pitch_level", "forward_pitch", "pitch_sign",
        "scan_half_range_deg",
    )

    def _params_payload(self) -> Dict:
        payload = asdict(self.p)
        payload.pop("sonar_stop_mm", None)
        payload.pop("sim_vision_fps", None)
        payload.pop("forward_yaw", None)
        payload.pop("yaw_sign", None)
        payload.pop("yaw_enabled", None)
        scan_s = payload.pop("scan_interval_s", 10.0)
        dwell_s = payload.pop("scan_dwell_s", 0.4)
        payload["scan_interval_ms"] = float(scan_s) * 1000.0
        payload["scan_dwell_ms"] = float(dwell_s) * 1000.0
        for k in self._INT_PARAM_FIELDS:
            payload[k] = int(payload[k])
        return payload

    def update(self, now_ms: float, boxes: List[Box]) -> Tuple[Command, Decision]:
        proc = self._ensure_proc()
        assert proc.stdin is not None and proc.stdout is not None
        box_dicts: List[Dict] = []
        for b in boxes:
            bd: Dict = {"x": b.x, "y": b.y, "w": b.w, "h": b.h, "score": b.score}
            if b.keypoints:
                bd["Keypoints"] = b.keypoints
            box_dicts.append(bd)
        req: Dict = {
            "now_ms": int(round(now_ms)),
            "reset": self._need_reset,
            "params": self._params_payload(),
            "boxes": box_dicts,
        }
        if self._pending_pitch is not None:
            req["set_pitch"] = self._pending_pitch
            self._pending_pitch = None
        self._need_reset = False

        proc.stdin.write(json.dumps(req, separators=(",", ":")) + "\n")
        proc.stdin.flush()
        line = proc.stdout.readline()
        if not line:
            raise RuntimeError("simstep process exited unexpectedly")
        rsp = json.loads(line)
        c = rsp.get("cmd") or {}
        d = rsp.get("decision") or {}
        sel = d.get("Selected") or {}
        pred = d.get("PredBox") or {}

        cmd = Command(
            throttle=int(c.get("Throttle", 0)),
            turn=int(c.get("Turn", 0)),
            pitch=int(c.get("Pitch", self.p.pitch_level)),
            yaw=int(c.get("Yaw", self.p.forward_yaw)),
            yaw_set=bool(c.get("YawSet", False)),
        )
        self._pitch = cmd.pitch
        self.last_cmd = cmd
        dec = Decision(
            state=str(d.get("State", "IDLE")),
            has_selected=bool(d.get("HasSelected", False)),
            selected_index=int(d.get("SelectedIndex", -1)),
            selected=_box_from_dict(sel),
            pred_box=_box_from_dict(pred) if d.get("HasPredBox") else None,
            track_locked=bool(d.get("TrackLocked", False)),
            horiz_err=float(d.get("HorizErr", 0.0)),
            vert_err=float(d.get("VertErr", 0.0)),
            turn_p=float(d.get("TurnP", 0.0)),
            turn_d=float(d.get("TurnD", 0.0)),
            vel_cx=float(d.get("VelCX", 0.0)),
            height_ratio=float(d.get("HeightRatio", 0.0)),
            box_dist_mm=float(d.get("BoxDistMM", 0.0)),
            pitch_dist_mm=float(d.get("PitchDistMM", 0.0)),
            dist_disagree=bool(d.get("DistDisagree", False)),
            bottom_clipped=bool(d.get("BottomClipped", False)),
            top_clipped=bool(d.get("TopClipped", False)),
            pitch_moved=bool(d.get("PitchMoved", False)),
            effective_dist_mm=float(d.get("EffectiveDistMM", 0.0)),
            block_reason=str(d.get("BlockReason", "")),
        )
        return cmd, dec

def sonar_forward_gate(cmd: Command, sonar_mm: float, stop_mm: float = 350.0) -> Tuple[int, int, bool]:
    """复现 firmware/control/link.go：正油门且正前方超声距离 < 350mm 时双轮归零。"""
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
    """仿真小车在右手世界坐标系中的位姿、执行器输出与轨迹缓存。"""

    x: float = 0.0            # 车身中心世界 X 坐标（m，初始正前）
    y: float = 0.0            # 车身中心世界 Y 坐标（m，初始正左）
    yaw: float = 0.0          # 车身朝向偏航角（rad，绕 +Z 逆时针，0 朝向 +X）
    pitch_deg: int = 90       # 当前相机云台俯仰角（度，90° 为水平）
    wheel_l: int = 0          # 当前左轮混控输出 [-100,100]
    wheel_r: int = 0          # 当前右轮混控输出 [-100,100]
    trail: List[Tuple[float, float]] = field(default_factory=list)  # 历史行驶轨迹点列表 [(x, y), ...]


@dataclass
class Person:
    """三维仿真场景中的行人（目标或干扰者）几何实体。"""

    x: float                  # 行人脚底中心世界 X 坐标（m）
    y: float                  # 行人脚底中心世界 Y 坐标（m）
    height_m: float = 1.70    # 行人身高（m）
    width_m: float = 0.48     # 行人肩宽（m）
    label: str = "P0"         # 场景标签名
    is_distractor: bool = False  # True 表示干扰行人（测试防串扰/防远距误检）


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
        self.car = CarState(x=0.0, y=0.0, yaw=0.0, pitch_deg=self.params.pitch_level, trail=[(0.0, 0.0)])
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
            # 物理距离制（StopDistMM=1150, CruiseDistMM=2400）：3.2m 室内中距即可稳定触发主动跟随
            self.people[0].x = 2.4 + 0.8 * math.cos(ang)
            self.people[0].y = 0.8 * math.sin(ang)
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
        if bp.get("torso_center_mm"):
            self.params.torso_center_mm = float(bp["torso_center_mm"])
        if bp.get("vfov_deg"):
            self.params.vfov_deg = float(bp["vfov_deg"])
        if "level_pitch" in bp:
            self.params.pitch_level = int(bp["level_pitch"])
        if bp.get("pitch_sign"):
            self.params.pitch_sign = int(bp["pitch_sign"])
        if "forward_yaw" in bp:
            self.params.forward_yaw = int(bp["forward_yaw"])
        if bp.get("yaw_sign"):
            self.params.yaw_sign = int(bp["yaw_sign"])
        if "yaw_enabled" in bp:
            self.params.yaw_enabled = bool(bp["yaw_enabled"])
        if "deadzone" in bp:
            self.params.deadzone = float(bp["deadzone"])
        if "disagree_ratio" in bp:
            self.params.disagree_ratio = float(bp["disagree_ratio"])

        fw = float(data.get("frame_w") or 640.0)
        fh = float(data.get("frame_h") or 480.0)
        self.params.frame_w = fw
        self.params.frame_h = fh

        raw_boxes = data.get("boxes") or []
        self.boxes = [
            _box_from_dict(b, default_score=0.9, label=f"P{i}")
            for i, b in enumerate(raw_boxes)
        ]

        c = data.get("cmd") or {}
        self.cmd = Command(
            throttle=int(c.get("throttle", 0)),
            turn=int(c.get("turn", 0)),
            pitch=int(c.get("pitch", self.params.pitch_level)),
            yaw=int(c.get("yaw", self.params.forward_yaw)),
            yaw_set=bool(c.get("yaw_set", False)),
        )
        d = data.get("decision") or {}
        self.decision = Decision(
            state=str(d.get("state", "IDLE")),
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
        # 实时桥接模式下无框时清空幽灵行人，与真实画面一致
        self.people = reconstructed
        self._step_actuators(dt)

    def _step_actuators(self, dt: float) -> None:
        """固件 350mm 超声门控 + ArcadeMix 差速混控 + 运动学更新。"""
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

        # 模拟摄像头卡死超过 300ms -> 按 100ms 节拍向 Tracker 喂空框（对齐 cmd/follow/main.go）
        if self.camera_frozen:
            if now_ms - self.frozen_since_ms >= self.params.hold_ms and (now_ms - self._last_stale_ms >= 100.0):
                self._last_stale_ms = now_ms
                self.cmd, self.decision = self.tracker.update(now_ms, [])
                self.car.pitch_deg = self.cmd.pitch
                if self.decision.state in ("HOLD", "IDLE"):
                    self.decision.state = "STALE_CAM"
            self._step_actuators(dt)
            return

        # 1. 按可配模拟 YOLO 帧率（sim_vision_fps）投影检测框并推进 Tracker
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

            # 2. 运行与 vision/follow/law.go 1:1 一致的控制律
            self.cmd, self.decision = self.tracker.update(now_ms, boxes)
            self.car.pitch_deg = self.cmd.pitch

        # 3. 固件 350mm 超声门控 + ArcadeMix 差速混控 + 运动学更新
        self._step_actuators(dt)
