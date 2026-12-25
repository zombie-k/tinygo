#!/usr/bin/env python3
"""host/desktop/autotune.py — 速度环自动 PID 调参（FOPDT 辨识 + IMC 综合 + 闭环寻优）。

线程与依赖约定：
  - 运行于独立后台调参线程，经 SessionTarget 直接注入复用活跃 CarSession（不中断连接、不黑屏、不禁用急停）；
  - 零 Qt 依赖，原生兼容 Serial / Bluetooth SPP / UDP Relay / Demo 四种连接模式；
  - 利用 Protocol v2 遥测中的固件本地时间戳 UptimeMs16（16 位回绕解算）计算精确采样时刻，消除无线链路抖动；
  - 对齐 firmware/control/speed.go 千分比 ‰ 归一化误差量纲（Kp/Ki/Kd 与 MaxPulses 解耦）。
"""
from __future__ import annotations

import argparse
import json
import math
import queue
import sys
import threading
import time
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any, Callable, Optional, Protocol

_THIS_DIR = Path(__file__).resolve().parent
if str(_THIS_DIR) not in sys.path:
    sys.path.insert(0, str(_THIS_DIR))

import exporter
import protocol as proto
import relay

CONTROL_PERIOD_S = 0.05  # 固件速度环周期 50ms
CPS_TO_50MS = 20.0       # 遥测 speed_l/r 为 counts/s，除以 20 得 50ms 脉冲数


@dataclass
class FOPDTModel:
    """一阶惯性加纯滞后模型 G(s) = K * exp(-theta*s) / (tau*s + 1)。"""

    gain_k: float            # 直流增益：稳态 50ms 脉冲 / 占空比百分比
    tau_s: float             # 机电时间常数（秒）
    theta_s: float           # 纯滞后时间（秒）
    steady_pulses_50ms: float
    max_pulses_50ms: int


@dataclass
class StepMetrics:
    """闭环阶跃响应定量评估指标。"""

    kp: int
    ki: int
    kd: int
    setpoint_50ms: float
    rise_time_s: float
    overshoot_pct: float
    settling_time_s: float
    steady_err_pct: float
    zero_crossings: int
    iae: float
    itae: float
    cost: float
    stalled: bool = False


def unwrap_uptime_ms16(prev_ms16: Optional[int], cur_ms16: int, accum_ms: int) -> tuple[int, int]:
    """回绕安全地展开 Protocol v2 16 位毫秒时钟（0..65535 ms -> 单调累计 ms）。"""
    cur = int(cur_ms16) & 0xFFFF
    if prev_ms16 is None:
        return cur, 0
    delta = (cur - prev_ms16) & 0xFFFF
    # 超过半圈视为乱序旧包，不倒退时间
    if delta > 32768:
        return prev_ms16, accum_ms
    return cur, accum_ms + delta


def _interp_crossing_time(times: list[float], values: list[float], target: float) -> float | None:
    for i in range(len(values)):
        if values[i] >= target:
            if i == 0:
                return times[0]
            v0, v1 = values[i - 1], values[i]
            t0, t1 = times[i - 1], times[i]
            if v1 <= v0:
                return t1
            return t0 + ((target - v0) / (v1 - v0)) * (t1 - t0)
    return None


def identify_fopdt(times_s: list[float], pulses_50ms: list[float], step_u: float) -> FOPDTModel:
    """使用 Smith 两点法（28.3% 与 63.2%）辨识开环阶跃 FOPDT 模型。"""
    if len(times_s) < 5 or len(times_s) != len(pulses_50ms):
        raise ValueError("开环采样点不足，无法辨识 FOPDT 模型")
    if not math.isfinite(step_u) or step_u <= 0:
        raise ValueError("step_u 必须为有限正数")
    if not all(math.isfinite(x) for x in times_s) or not all(math.isfinite(x) for x in pulses_50ms):
        raise ValueError("开环采样数据包含非有限数值 (NaN/Inf)")
    if any(times_s[i] < times_s[i - 1] for i in range(1, len(times_s))):
        raise ValueError("开环采样时间戳必须单调非减")

    tail_start = max(1, int(len(pulses_50ms) * 0.65))
    y_inf = sum(pulses_50ms[tail_start:]) / len(pulses_50ms[tail_start:])
    if not math.isfinite(y_inf) or y_inf <= 1.0:
        raise ValueError(f"稳态脉冲过小 ({y_inf:.2f})，请检查编码器接线或 EncoderSign 极性")

    t28 = _interp_crossing_time(times_s, pulses_50ms, 0.283 * y_inf)
    t63 = _interp_crossing_time(times_s, pulses_50ms, 0.632 * y_inf)
    if t28 is None or t63 is None:
        tau_s, theta_s = 0.20, 0.05
    else:
        tau_s = max(0.05, 1.5 * (t63 - t28))
        theta_s = max(0.02, t63 - tau_s)

    gain_k = y_inf / step_u
    if not math.isfinite(gain_k) or gain_k <= 0.0:
        raise ValueError(f"辨识增益非法: {gain_k}")
    max_pulses = max(10, int(round(y_inf * (100.0 / step_u))))
    return FOPDTModel(
        gain_k=gain_k,
        tau_s=tau_s,
        theta_s=theta_s,
        steady_pulses_50ms=y_inf,
        max_pulses_50ms=max_pulses,
    )


def synthesize_imc_pid(model: FOPDTModel, dt_s: float = CONTROL_PERIOD_S) -> tuple[int, int, int]:
    """根据 FOPDT 模型用 IMC 规则综合归一化 ‰ 量纲 PI 初值（对齐 firmware/control/speed.go）。

    由于固件误差已归一化至 %SpeedErr = (sp - actual) * 100 / max_pulses，无量纲直流增益 K_norm ≈ 1.0：
      Kp_norm = tau / (K_norm * (lambda + theta))
      Ki_norm = 0.65 * Kp_norm * dt_s / max(0.05, tau)
    """
    if not all(math.isfinite(v) for v in (model.gain_k, model.tau_s, model.theta_s, dt_s)):
        raise ValueError("FOPDT 模型参数或控制周期包含非有限数值")
    if model.gain_k <= 0.0 or model.tau_s <= 0.0 or model.theta_s < 0.0 or dt_s <= 0.0:
        raise ValueError("FOPDT 模型参数非法")

    lam = max(0.6 * model.tau_s, 1.0 * model.theta_s, 0.12)
    k_norm = max(0.2, min(2.0, model.gain_k * 100.0 / max(1.0, float(model.max_pulses_50ms))))
    kp_norm = model.tau_s / (k_norm * (lam + model.theta_s))
    ki_norm = 0.65 * kp_norm * (dt_s / max(0.05, model.tau_s))

    kp_fw = max(100, min(5000, int(round(kp_norm * 1000.0))))
    ki_fw = max(40, min(5000, int(round(ki_norm * 1000.0))))
    return kp_fw, ki_fw, 0


def evaluate_step(
    times_s: list[float],
    actual_50ms: list[float],
    setpoint_50ms: float,
    kp: int,
    ki: int,
    kd: int,
    stalled: bool = False,
) -> StepMetrics:
    """计算闭环阶跃响应定量性能指标与综合代价。"""
    if (
        not times_s
        or len(times_s) != len(actual_50ms)
        or not math.isfinite(setpoint_50ms)
        or setpoint_50ms <= 0
        or not all(math.isfinite(x) for x in times_s)
        or not all(math.isfinite(x) for x in actual_50ms)
        or any(times_s[i] < times_s[i - 1] for i in range(1, len(times_s)))
    ):
        return StepMetrics(
            kp, ki, kd, setpoint_50ms if math.isfinite(setpoint_50ms) else 0.0,
            9.9, 100.0, 9.9, 100.0, 99, 1e6, 1e6, 1e9, stalled,
        )

    t10 = _interp_crossing_time(times_s, actual_50ms, 0.10 * setpoint_50ms)
    t90 = _interp_crossing_time(times_s, actual_50ms, 0.90 * setpoint_50ms)
    rise_time = (t90 - t10) if (t10 is not None and t90 is not None and t90 >= t10) else times_s[-1]

    peak = max(actual_50ms)
    overshoot_pct = max(0.0, (peak - setpoint_50ms) / setpoint_50ms * 100.0)

    band = 0.05 * setpoint_50ms
    settling_time = times_s[-1]
    for i in range(len(actual_50ms) - 1, -1, -1):
        if abs(actual_50ms[i] - setpoint_50ms) > band:
            settling_time = times_s[min(i + 1, len(times_s) - 1)]
            break
    else:
        settling_time = times_s[0]

    tail_start = min(len(actual_50ms) - 1, max(0, int(len(actual_50ms) * 0.60)))
    steady_errs = [abs(setpoint_50ms - y) for y in actual_50ms[tail_start:]]
    steady_err_pct = (sum(steady_errs) / len(steady_errs)) / setpoint_50ms * 100.0 if steady_errs else 100.0

    iae = itae = 0.0
    zc = prev_sign = 0
    for i, (t, y) in enumerate(zip(times_s, actual_50ms)):
        dt = (times_s[i] - times_s[i - 1]) if i > 0 else (times_s[0] if times_s[0] > 0 else 0.1)
        err = setpoint_50ms - y
        norm_err = abs(err) / setpoint_50ms
        iae += norm_err * dt
        itae += t * norm_err * dt
        sign = 1 if err > 0.01 * setpoint_50ms else (-1 if err < -0.01 * setpoint_50ms else 0)
        if sign != 0:
            if prev_sign != 0 and sign != prev_sign:
                zc += 1
            prev_sign = sign

    cost = (
        100.0 * itae
        + 2.5 * overshoot_pct
        + 4.0 * steady_err_pct
        + 12.0 * max(0, zc - 1)
        + (10000.0 if stalled else 0.0)
    )
    return StepMetrics(
        kp=kp,
        ki=ki,
        kd=kd,
        setpoint_50ms=setpoint_50ms,
        rise_time_s=rise_time,
        overshoot_pct=overshoot_pct,
        settling_time_s=settling_time,
        steady_err_pct=steady_err_pct,
        zero_crossings=zc,
        iae=iae,
        itae=itae,
        cost=cost,
        stalled=stalled,
    )


class TuneTarget(Protocol):
    """被调参对象抽象（支持共享 CarSession 实车/Demo 与离线仿真器）。"""

    def connect(self) -> None: ...
    def close(self) -> None: ...
    def stop(self) -> None: ...
    def run_open_loop_step(self, wheel_pct: int, duration_s: float) -> tuple[list[float], list[float], list[float]]: ...
    def run_closed_loop_step(
        self, max_l: int, max_r: int, kp: int, ki: int, kd: int, wheel_pct: int, duration_s: float
    ) -> tuple[list[float], list[float], list[float], bool]: ...


class SimulatedPlant:
    """高保真离线仿真电机模型（与 firmware/control/speed.go 千分比 ‰ 归一化速度环完全同构）。"""

    def __init__(
        self,
        max_pulses_l: float = 420.0,
        max_pulses_r: float = 410.0,
        tau_s: float = 0.20,
        dead_time_s: float = 0.05,
        load_factor: float = 0.88,
        deadzone_pwm: float = 4.0,
    ) -> None:
        self.max_l = max_pulses_l
        self.max_r = max_pulses_r
        self.tau_s = tau_s
        self.dead_time_s = dead_time_s
        self.load_factor = load_factor
        self.deadzone_pwm = deadzone_pwm

    def connect(self) -> None:
        pass

    def close(self) -> None:
        pass

    def stop(self) -> None:
        pass

    def _sim_wheel(
        self,
        max_p: float,
        target: int,
        closed_loop: bool,
        cfg_max_p: int,
        kp: int,
        ki: int,
        kd: int,
        duration_s: float,
    ) -> tuple[list[float], list[float]]:
        dt = CONTROL_PERIOD_S
        steps = int(round(duration_s / dt))
        delay_steps = max(0, int(round(self.dead_time_s / dt)))
        pwm_hist = [0.0] * (delay_steps + 1)

        y = 0.0
        corr = 0.0
        e1 = 0.0
        prev_pwm = 0.0
        slew = 25.0
        min_pwm = 5.0
        alpha = math.exp(-dt / self.tau_s)

        times: list[float] = []
        ys: list[float] = []
        for k in range(1, steps + 1):
            actual = y
            if closed_loop:
                sp = target * cfg_max_p / 100.0
                e_pm = (sp - actual) * 1000.0 / max(1, cfg_max_p)
                d_pm = (e_pm - e1) if k > 1 else 0.0
                e1 = e_pm
                p_term = (kp * e_pm) / 10000.0
                i_inc = (ki * e_pm) / 10000.0
                d_term = (kd * d_pm) / 10000.0
                max_a = min(100.0, prev_pwm + slew)
                min_a = max(-100.0, prev_pwm - slew)
                tentative = target + corr + p_term + i_inc + d_term
                if (tentative > max_a and i_inc > 0) or (tentative < min_a and i_inc < 0):
                    i_inc = 0.0
                corr = max(-100.0 - target, min(100.0 - target, corr + i_inc))
                out = max(-100.0, min(100.0, target + p_term + corr + d_term))
            else:
                out = float(max(-100, min(100, target)))

            if out > prev_pwm + slew:
                out = prev_pwm + slew
            elif out < prev_pwm - slew:
                out = prev_pwm - slew
            if 0.0 < out < min_pwm:
                out = min_pwm
            elif -min_pwm < out < 0.0:
                out = -min_pwm
            prev_pwm = out

            pwm_hist.append(out)
            u_eff = pwm_hist.pop(0)
            if abs(u_eff) < self.deadzone_pwm:
                u_eff = 0.0
            y = alpha * y + (1.0 - alpha) * (u_eff / 100.0) * max_p * self.load_factor

            if k % 2 == 0:
                times.append(round(k * dt, 3))
                ys.append(y)
        return times, ys

    def run_open_loop_step(self, wheel_pct: int, duration_s: float) -> tuple[list[float], list[float], list[float]]:
        t, yl = self._sim_wheel(self.max_l, wheel_pct, False, 420, 0, 0, 0, duration_s)
        _, yr = self._sim_wheel(self.max_r, wheel_pct, False, 410, 0, 0, 0, duration_s)
        return t, yl, yr

    def run_closed_loop_step(
        self, max_l: int, max_r: int, kp: int, ki: int, kd: int, wheel_pct: int, duration_s: float
    ) -> tuple[list[float], list[float], list[float], bool]:
        t, yl = self._sim_wheel(self.max_l, wheel_pct, True, max_l, kp, ki, kd, duration_s)
        _, yr = self._sim_wheel(self.max_r, wheel_pct, True, max_r, kp, ki, kd, duration_s)
        return t, yl, yr, False


class SessionTarget:
    """直接注入复用活跃 CarSession 的实车/UDP/Demo Auto-Tune 执行器（零断连劫持、利用 UptimeMs16）。"""

    def __init__(
        self,
        session: Any,
        *,
        cancel_event: Optional[threading.Event] = None,
        clock: Callable[[], float] = time.monotonic,
        sleep: Callable[[float], None] = time.sleep,
    ) -> None:
        self.session = session
        self.cancel_event = cancel_event
        self._clock = clock
        self._sleep = sleep
        self._tel_q: "queue.Queue[Any]" = queue.Queue(maxsize=256)
        self._err_msg: Optional[str] = None
        self._need_rearm = False
        self._consec_stalls = 0
        self._attached = False

    def _on_event(self, ev_type: str, payload: Any) -> None:
        if ev_type == "telemetry":
            if self._tel_q.full():
                try:
                    self._tel_q.get_nowait()
                except queue.Empty:
                    pass
            self._tel_q.put_nowait(payload)
        elif ev_type == "error":
            self._err_msg = str(payload)

    def _check_cancel(self) -> None:
        if self._err_msg:
            raise RuntimeError(f"通信异常: {self._err_msg}")
        if not self.session.connected:
            raise RuntimeError("连接已断开，中止 Auto-Tune")
        if self.cancel_event is not None and self.cancel_event.is_set():
            self.stop()
            raise InterruptedError("Auto-Tune 已由操作员急停取消")

    def _req_ok(self, dev: int, cmd: int, payload: bytes = b"", timeout_s: float = 1.5) -> None:
        self._check_cancel()
        rsp = self.session.request_frame(dev, cmd, payload, timeout_s=timeout_s)
        code = rsp["payload"][0] if rsp.get("payload") else -1
        if code != proto.RESULT_OK:
            rname = proto.RESULT_NAMES.get(code, str(code))
            raise RuntimeError(f"固件拒绝命令 dev={dev} cmd={cmd}: {rname}")

    def connect(self) -> None:
        self._check_cancel()
        self.session.set_keepalive_suspended(True)
        self.session.add_observer(self._on_event)
        self._attached = True
        if self.session.is_udp:
            try:
                self.session.request_agent_cmd({"op": relay.OP_SET_OWNER, "owner": relay.OWNER_PC}, timeout_s=1.0)
            except Exception:
                pass
        self._req_ok(proto.DEV_SYSTEM, proto.CMD_SYSTEM_PING)
        self._req_ok(proto.DEV_SYSTEM, proto.CMD_SYSTEM_SET_TELEMETRY, bytes([1]))
        self._req_ok(proto.DEV_SYSTEM, proto.CMD_SYSTEM_SET_MODE, bytes([proto.MODE_OFFBOARD]))
        self._req_ok(proto.DEV_SYSTEM, proto.CMD_SYSTEM_SET_READY, bytes([1]))
        self._need_rearm = False
        self._consec_stalls = 0

    def stop(self) -> None:
        if self.session.connected:
            try:
                self.session.send_frame(proto.DEV_CHASSIS, proto.CMD_CHASSIS_WHEEL, proto.pack_wheel(0, 0))
                self.session.send_frame(proto.DEV_SYSTEM, proto.CMD_SYSTEM_STOP)
            except Exception:
                pass

    def close(self) -> None:
        try:
            self.stop()
        finally:
            if self._attached:
                self.session.remove_observer(self._on_event)
                self._attached = False
            self.session.set_keepalive_suspended(False)

    def _ensure_armed(self) -> None:
        if self._need_rearm:
            self._req_ok(proto.DEV_SYSTEM, proto.CMD_SYSTEM_SET_MODE, bytes([proto.MODE_OFFBOARD]))
            self._req_ok(proto.DEV_SYSTEM, proto.CMD_SYSTEM_SET_READY, bytes([1]))
            self._need_rearm = False

    def _drain_tel_queue(self) -> list[Any]:
        out = []
        while True:
            try:
                out.append(self._tel_q.get_nowait())
            except queue.Empty:
                break
        return out

    def _collect_step(self, wheel_pct: int, duration_s: float) -> tuple[list[float], list[float], list[float], bool]:
        # 静止 0.3s 归零并保活
        for _ in range(3):
            self._check_cancel()
            self.session.send_frame(proto.DEV_CHASSIS, proto.CMD_CHASSIS_WHEEL, proto.pack_wheel(0, 0))
            self._sleep(0.1)
        self._drain_tel_queue()

        times: list[float] = []
        yl: list[float] = []
        yr: list[float] = []
        stalled = False

        t0 = self._clock()
        last_tx = t0 - 1.0
        payload = proto.pack_wheel(wheel_pct, wheel_pct)

        # 使用固件本地 UptimeMs16 消除蓝牙/UDP 传输时延抖动污染
        prev_u16: Optional[int] = None
        accum_ms = 0
        fw_time_ok = False

        try:
            while True:
                self._check_cancel()
                now = self._clock()
                elapsed = now - t0
                if elapsed >= duration_s:
                    break
                if now - last_tx >= 0.10:
                    self.session.send_frame(proto.DEV_CHASSIS, proto.CMD_CHASSIS_WHEEL, payload)
                    last_tx = now
                for snap in self._drain_tel_queue():
                    if snap.failsafe or snap.mode != proto.MODE_OFFBOARD or not snap.armed:
                        if snap.failsafe_reason == proto.FAILSAFE_STALL:
                            stalled = True
                            self._consec_stalls += 1
                            self._need_rearm = True
                            if self._consec_stalls >= 2:
                                raise RuntimeError("连续触发堵转保护 (FAILSAFE_STALL)，请确认车轮已架空")
                            break
                        raise InterruptedError(
                            f"固件触发保护/退出 Offboard ({snap.failsafe_reason_name})，中止 Auto-Tune"
                        )
                    prev_u16, accum_ms = unwrap_uptime_ms16(prev_u16, snap.uptime_ms16, accum_ms)
                    if accum_ms > 0:
                        fw_time_ok = True
                    t_sample = round(accum_ms / 1000.0, 3) if fw_time_ok else round(elapsed, 3)
                    if times and t_sample < times[-1]:
                        t_sample = times[-1]
                    times.append(t_sample)
                    yl.append(snap.speed_l / CPS_TO_50MS)
                    yr.append(snap.speed_r / CPS_TO_50MS)
                if stalled:
                    break
                self._sleep(0.01)
        finally:
            if self.session.connected:
                try:
                    self.session.send_frame(proto.DEV_CHASSIS, proto.CMD_CHASSIS_WHEEL, proto.pack_wheel(0, 0))
                except Exception:
                    pass

        if not stalled:
            if not times:
                raise RuntimeError("未收到编码器遥测帧，中止 Auto-Tune")
            self._consec_stalls = 0
        return times, yl, yr, stalled

    def run_open_loop_step(self, wheel_pct: int, duration_s: float) -> tuple[list[float], list[float], list[float]]:
        self._ensure_armed()
        self._req_ok(proto.DEV_CHASSIS, proto.CMD_CHASSIS_SET_CLOSED_LOOP, bytes([0]))
        t, yl, yr, stalled = self._collect_step(wheel_pct, duration_s)
        if stalled:
            raise RuntimeError("开环阶段触发堵转或保护，中止辨识")
        return t, yl, yr

    def run_closed_loop_step(
        self, max_l: int, max_r: int, kp: int, ki: int, kd: int, wheel_pct: int, duration_s: float
    ) -> tuple[list[float], list[float], list[float], bool]:
        self._ensure_armed()
        self._req_ok(proto.DEV_CHASSIS, proto.CMD_CHASSIS_SET_MAX_PULSES, proto.pack_max_pulses(max_l, max_r))
        self._req_ok(proto.DEV_CHASSIS, proto.CMD_CHASSIS_SET_SPEED_PID, proto.pack_pid3(kp, ki, kd))
        self._req_ok(proto.DEV_CHASSIS, proto.CMD_CHASSIS_SET_CLOSED_LOOP, bytes([1]))
        return self._collect_step(wheel_pct, duration_s)


def run_autotune(
    target: TuneTarget,
    open_step_pct: int = 60,
    closed_step_pct: int = 50,
    duration_s: float = 2.0,
) -> dict:
    """执行三阶段速度环自动整定：开环 FOPDT 辨识 → IMC 初值综合 → 闭环坐标下降微调。"""
    try:
        target.connect()
        t_open, yl_open, yr_open = target.run_open_loop_step(open_step_pct, duration_s)
        model_l = identify_fopdt(t_open, yl_open, float(open_step_pct))
        model_r = identify_fopdt(t_open, yr_open, float(open_step_pct))

        avg_model = FOPDTModel(
            gain_k=0.5 * (model_l.gain_k + model_r.gain_k),
            tau_s=max(model_l.tau_s, model_r.tau_s),
            theta_s=max(model_l.theta_s, model_r.theta_s),
            steady_pulses_50ms=0.5 * (model_l.steady_pulses_50ms + model_r.steady_pulses_50ms),
            max_pulses_50ms=int(round(0.5 * (model_l.max_pulses_50ms + model_r.max_pulses_50ms))),
        )

        kp0, ki0, kd0 = synthesize_imc_pid(avg_model)
        sp_avg = closed_step_pct * (model_l.max_pulses_50ms + model_r.max_pulses_50ms) / 200.0
        trials: list[StepMetrics] = []

        def eval_candidate(kp: int, ki: int, kd: int) -> tuple[StepMetrics, list[float], list[float]]:
            t, yl, yr, stalled = target.run_closed_loop_step(
                model_l.max_pulses_50ms, model_r.max_pulses_50ms, kp, ki, kd, closed_step_pct, duration_s
            )
            y_avg = [0.5 * (a + b) for a, b in zip(yl, yr)]
            m = evaluate_step(t, y_avg, sp_avg, kp, ki, kd, stalled=stalled)
            trials.append(m)
            return m, t, y_avg

        best, best_t, best_y = eval_candidate(kp0, ki0, kd0)
        base_kp = best.kp
        for scale in (0.6, 1.5, 2.2):
            cand_kp = max(50, min(5000, int(round(base_kp * scale))))
            m, t_c, y_c = eval_candidate(cand_kp, best.ki, best.kd)
            if m.cost < best.cost:
                best, best_t, best_y = m, t_c, y_c

        base_ki = best.ki
        for scale in (0.5, 1.5, 2.2):
            cand_ki = max(20, min(5000, int(round(base_ki * scale))))
            m, t_c, y_c = eval_candidate(best.kp, cand_ki, best.kd)
            if m.cost < best.cost:
                best, best_t, best_y = m, t_c, y_c

        return {
            "model_left": asdict(model_l),
            "model_right": asdict(model_r),
            "imc_initial": {"kp": kp0, "ki": ki0, "kd": kd0},
            "best": asdict(best),
            "best_curve": {
                "t": [round(x, 3) for x in best_t],
                "y": [round(y, 2) for y in best_y],
                "sp": round(sp_avg, 1),
            },
            "trials": [asdict(x) for x in trials],
            "go_snippet": exporter.format_speed_config(
                model_l.max_pulses_50ms,
                model_r.max_pulses_50ms,
                best.kp,
                best.ki,
                best.kd,
                enabled=True,
            ),
        }
    finally:
        target.close()


def format_speed_config(
    max_l: int, max_r: int, kp: int, ki: int, kd: int, enabled: bool = True, slew_limit: int = 25
) -> str:
    return exporter.format_speed_config(max_l, max_r, kp, ki, kd, enabled=enabled, slew_limit=slew_limit)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="STM32 速度环自动 PID 调参工具（Protocol v2）")
    ap.add_argument("--simulate", action="store_true", help="使用离线仿真电机模型运行")
    ap.add_argument("--port", default="/dev/rfcomm0", help="端点：/dev/rfcomm0、/dev/ttyUSB0、udp://IP:9000 或 demo://akeman")
    ap.add_argument("--baud", type=int, default=115200, help="串口波特率")
    ap.add_argument("--report", default="", help="可选：保存 JSON 调参分析报告路径")
    args = ap.parse_args(argv)

    sess = None
    try:
        if args.simulate:
            target: TuneTarget = SimulatedPlant()
            mode = "OFFLINE SIMULATION"
        else:
            from session import CarSession

            sess = CarSession()
            sess.connect(args.port, args.baud)
            target = SessionTarget(sess)
            mode = f"SESSION ({args.port})"

        print(f"=== TinyGo STM32 速度环自动 PID 调参 [{mode}] ===")
        result = run_autotune(target)
        ml, mr, best = result["model_left"], result["model_right"], result["best"]
        print(f"[Stage 1] 左轮 FOPDT: K={ml['gain_k']:.2f} tau={ml['tau_s']:.3f}s theta={ml['theta_s']:.3f}s MaxPulsesL={ml['max_pulses_50ms']}")
        print(f"[Stage 1] 右轮 FOPDT: K={mr['gain_k']:.2f} tau={mr['tau_s']:.3f}s theta={mr['theta_s']:.3f}s MaxPulsesR={mr['max_pulses_50ms']}")
        print(f"[Stage 2] IMC 初值: Kp={result['imc_initial']['kp']} Ki={result['imc_initial']['ki']} Kd={result['imc_initial']['kd']}")
        print(f"[Stage 3] 最优: Kp={best['kp']} Ki={best['ki']} Kd={best['kd']} Mp={best['overshoot_pct']:.1f}% ess={best['steady_err_pct']:.1f}% cost={best['cost']:.1f}")
        print("\n可粘贴到 firmware/app/{akeman,arcade}/config.go 的配置块：\n")
        print(result["go_snippet"])
        if args.report:
            Path(args.report).write_text(json.dumps(result, indent=2, ensure_ascii=False), encoding="utf-8")
        return 0
    finally:
        if sess is not None:
            sess.close()


if __name__ == "__main__":
    raise SystemExit(main())
