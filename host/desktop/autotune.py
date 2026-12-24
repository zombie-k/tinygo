#!/usr/bin/env python3
"""上位机联动编码器速度环自动 PID 调参工具（FOPDT 辨识 + IMC 综合 + 闭环寻优）。

================================================================================
联动架构（完全复用 pkg/protocol v1，无需重烧固件）
================================================================================
  autotune.py (Host)                              STM32 生产固件 (akeman/arcade)
  ──────────────────                              ────────────────────────────────────
  1. SetMode(Offboard) + SetReady(1)    ───────▶  进入 Offboard 并武装
  2. SetClosedLoop(0) + SetWheel(U,U)   ───────▶  开环阶跃（测极性、MaxPulses、FOPDT）
     ◀──── 100ms Telemetry EVT (speed_l/speed_r)
  3. Smith 两点法辨识 (K, τ, θ) → IMC 算出保守初值 (Kp, Ki, Kd=0)
  4. SetMaxPulses + SetSpeedPID + SetClosedLoop(1)
     + SetWheel(50,50)                  ───────▶  闭环阶跃验证与坐标下降微调
     ◀──── 100ms Telemetry EVT (speed_l/speed_r, flags)
  5. SetWheel(0,0) + System.Stop        ───────▶  安全停车并打印 control.SpeedConfig

用法：
  # 无需硬件：使用内置一阶电机+死区仿真器验证算法并查看分析报告
  python3 host/desktop/autotune.py --simulate

  # 连接真实 STM32 小车（必须先架起车轮！）
  python3 host/desktop/autotune.py --port /dev/rfcomm0 --baud 115200 --report /tmp/pid.json
"""
from __future__ import annotations

import argparse
import json
import math
import struct
import sys
import time
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Callable, Protocol

# 允许从仓库根目录直接执行 `python3 host/desktop/autotune.py`
_THIS_DIR = Path(__file__).resolve().parent
if str(_THIS_DIR) not in sys.path:
    sys.path.insert(0, str(_THIS_DIR))

import protocol as proto
import relay
from client import SerialClient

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
    rise_time_s: float       # 10% → 90% 上升时间
    overshoot_pct: float     # 超调百分比
    settling_time_s: float   # 进入并保持在 ±5% 误差带的时间
    steady_err_pct: float    # 后 40% 窗口平均绝对稳态误差百分比
    zero_crossings: int      # 误差过零次数（衡量高频振荡）
    iae: float               # 积分绝对误差
    itae: float              # 时间加权积分绝对误差
    cost: float              # 综合代价（越小越好）
    stalled: bool = False


def _interp_crossing_time(times: list[float], values: list[float], target: float) -> float | None:
    """线性插值求曲线首次穿越 target 的时刻。"""
    for i in range(len(values)):
        if values[i] >= target:
            if i == 0:
                return times[0]
            v0, v1 = values[i - 1], values[i]
            t0, t1 = times[i - 1], times[i]
            if v1 <= v0:
                return t1
            frac = (target - v0) / (v1 - v0)
            return t0 + frac * (t1 - t0)
    return None


def identify_fopdt(times_s: list[float], pulses_50ms: list[float], step_u: float) -> FOPDTModel:
    """使用 Smith 两点法（t_28.3% 与 t_63.2%）辨识开环阶跃 FOPDT 模型。

    推导：对 y(t) = y_inf * (1 - exp(-(t-theta)/tau))，
      y(t1) = 0.283 * y_inf => (t1 - theta)/tau = 1/3
      y(t2) = 0.632 * y_inf => (t2 - theta)/tau = 1
    联立解得：tau = 1.5 * (t2 - t1)，theta = t2 - tau。
    """
    if len(times_s) < 5 or len(times_s) != len(pulses_50ms):
        raise ValueError("开环采样点不足，无法辨识 FOPDT 模型")
    if not math.isfinite(step_u) or step_u <= 0:
        raise ValueError("step_u 必须为有限正数")
    if not all(math.isfinite(x) for x in times_s) or not all(math.isfinite(x) for x in pulses_50ms):
        raise ValueError("开环采样数据包含非有限数值 (NaN/Inf)")
    if any(times_s[i] < times_s[i - 1] for i in range(1, len(times_s))):
        raise ValueError("开环采样时间戳必须单调非减")

    # 取最后 35% 样本均值作为稳态响应 y_inf
    tail_start = max(1, int(len(pulses_50ms) * 0.65))
    y_inf = sum(pulses_50ms[tail_start:]) / len(pulses_50ms[tail_start:])
    if not math.isfinite(y_inf) or y_inf <= 1.0:
        raise ValueError(f"稳态脉冲过小 ({y_inf:.2f})，请检查编码器接线或 EncoderSign 极性")

    t28 = _interp_crossing_time(times_s, pulses_50ms, 0.283 * y_inf)
    t63 = _interp_crossing_time(times_s, pulses_50ms, 0.632 * y_inf)
    if t28 is None or t63 is None:
        tau_s = 0.20
        theta_s = 0.05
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
    """根据 FOPDT 模型用 IMC（内模控制）规则综合保守 PI 初值（固件 ×1000 单位）。

    公式：
      lambda = max(0.5 * tau, 1.0 * theta, 0.10)
      Kp_cont = tau / (K * (lambda + theta))
      Ki_cont = 0.65 * Kp_cont * dt_s / max(0.05, tau)
      Kp_fw = clamp(round(1000 * Kp_cont), 50, 5000)
      Ki_fw = clamp(round(1000 * Ki_cont), 20, 5000)
    """
    if not all(math.isfinite(v) for v in (model.gain_k, model.tau_s, model.theta_s, dt_s)):
        raise ValueError("FOPDT 模型参数或控制周期包含非有限数值")
    if model.gain_k <= 0.0 or model.tau_s <= 0.0 or model.theta_s < 0.0 or dt_s <= 0.0:
        raise ValueError("FOPDT 模型参数必须满足 gain_k > 0, tau_s > 0, theta_s >= 0, dt_s > 0")
    lam = max(0.5 * model.tau_s, 1.0 * model.theta_s, 0.10)
    denom = model.gain_k * (lam + model.theta_s)
    if denom <= 0.0 or not math.isfinite(denom):
        raise ValueError("IMC 分母非法 (gain_k * (lambda + theta) <= 0)")
    kp_cont = model.tau_s / denom
    # 固件已含前馈项 target，积分项取 0.65 保守系数抑制起步积分饱和，比例项保持足够阻尼
    ki_cont = 0.65 * kp_cont * (dt_s / max(0.05, model.tau_s))

    kp_fw = max(50, min(5000, int(round(kp_cont * 1000.0))))
    ki_fw = max(20, min(5000, int(round(ki_cont * 1000.0))))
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
    """计算闭环阶跃响应性能指标与综合代价。"""
    if (
        not times_s
        or len(times_s) != len(actual_50ms)
        or not math.isfinite(setpoint_50ms)
        or setpoint_50ms <= 0
        or not all(math.isfinite(x) for x in times_s)
        or not all(math.isfinite(x) for x in actual_50ms)
        or any(times_s[i] < times_s[i - 1] for i in range(1, len(times_s)))
    ):
        return StepMetrics(kp, ki, kd, setpoint_50ms if math.isfinite(setpoint_50ms) else 0.0, 9.9, 100.0, 9.9, 100.0, 99, 1e6, 1e6, 1e9, stalled)

    t10 = _interp_crossing_time(times_s, actual_50ms, 0.10 * setpoint_50ms)
    t90 = _interp_crossing_time(times_s, actual_50ms, 0.90 * setpoint_50ms)
    rise_time = (t90 - t10) if (t10 is not None and t90 is not None and t90 >= t10) else times_s[-1]

    peak = max(actual_50ms)
    overshoot_pct = max(0.0, (peak - setpoint_50ms) / setpoint_50ms * 100.0)

    # 调节时间：最后一次离开 ±5% 误差带的下一时刻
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

    # IAE、ITAE、过零次数
    iae = 0.0
    itae = 0.0
    zc = 0
    prev_sign = 0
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

    # 综合代价：兼顾快速性（ITAE）、平稳性（超调 + 过零）与无静差（稳态误差）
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
    """被调参对象抽象（支持真实 STM32 串口与离线仿真器）。"""

    def connect(self) -> None: ...
    def close(self) -> None: ...
    def stop(self) -> None: ...
    def run_open_loop_step(self, wheel_pct: int, duration_s: float) -> tuple[list[float], list[float], list[float]]: ...
    def run_closed_loop_step(
        self, max_l: int, max_r: int, kp: int, ki: int, kd: int, wheel_pct: int, duration_s: float
    ) -> tuple[list[float], list[float], list[float], bool]: ...


class SimulatedPlant:
    """高保真离线仿真对象：内置与 firmware/control/speed.go 同构的增量式 PID + 一阶直流电机。"""

    def __init__(
        self,
        max_pulses_l: float = 360.0,
        max_pulses_r: float = 345.0,
        tau_s: float = 0.22,
        dead_time_s: float = 0.05,
        load_factor: float = 0.85,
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
        corr = 0
        e1 = 0
        prev_pwm = 0
        slew = 30
        min_pwm = 5

        times: list[float] = []
        ys: list[float] = []
        alpha = math.exp(-dt / self.tau_s)

        # 与 firmware/control/speed.go 对齐：前馈 + 位置式 P/D + ×1000 精度条件积分抗饱和
        for k in range(1, steps + 1):
            actual = int(round(y))
            if closed_loop:
                sp = int(target * cfg_max_p / 100)
                e = sp - actual
                d = (e - e1) if k > 1 else 0
                e1 = e
                p_m = kp * e
                i_m = ki * e
                d_m = kd * d
                max_allowed = min(100, prev_pwm + slew)
                min_allowed = max(-100, prev_pwm - slew)
                tentative = target * 1000 + corr + p_m + i_m + d_m
                if (tentative > max_allowed * 1000 and i_m > 0) or (tentative < min_allowed * 1000 and i_m < 0):
                    i_m = 0
                corr = max((-100 - target) * 1000, min((100 - target) * 1000, corr + i_m))
                out = max(-100, min(100, int((target * 1000 + p_m + corr + d_m) / 1000)))
            else:
                out = max(-100, min(100, target))

            if out > prev_pwm + slew:
                out = prev_pwm + slew
            elif out < prev_pwm - slew:
                out = prev_pwm - slew
            if 0 < out < min_pwm:
                out = min_pwm
            elif -min_pwm < out < 0:
                out = -min_pwm
            prev_pwm = out

            pwm_hist.append(float(out))
            u_eff = pwm_hist.pop(0)
            if abs(u_eff) < self.deadzone_pwm:
                u_eff = 0.0
            steady_y = (u_eff / 100.0) * max_p * self.load_factor
            y = alpha * y + (1.0 - alpha) * steady_y

            # 模拟 100ms 遥测（每 2 个 50ms 拍上报一次）
            if k % 2 == 0:
                times.append(round(k * dt, 3))
                ys.append(y)
        return times, ys

    def run_open_loop_step(self, wheel_pct: int, duration_s: float) -> tuple[list[float], list[float], list[float]]:
        t, yl = self._sim_wheel(self.max_l, wheel_pct, False, 370, 0, 0, 0, duration_s)
        _, yr = self._sim_wheel(self.max_r, wheel_pct, False, 370, 0, 0, 0, duration_s)
        return t, yl, yr

    def run_closed_loop_step(
        self, max_l: int, max_r: int, kp: int, ki: int, kd: int, wheel_pct: int, duration_s: float
    ) -> tuple[list[float], list[float], list[float], bool]:
        t, yl = self._sim_wheel(self.max_l, wheel_pct, True, max_l, kp, ki, kd, duration_s)
        _, yr = self._sim_wheel(self.max_r, wheel_pct, True, max_r, kp, ki, kd, duration_s)
        return t, yl, yr, False


class HardwareTarget:
    """真实 STM32 生产固件串口联动执行器（pkg/protocol v1）。"""

    def __init__(
        self,
        port: str,
        baud: int = 115200,
        cancel_event=None,
        *,
        clock: Callable[[], float] = time.monotonic,
        sleep: Callable[[float], None] = time.sleep,
    ) -> None:
        self.port = port
        self.baud = baud
        self.client = SerialClient()
        self.cancel_event = cancel_event
        self._clock = clock
        self._sleep = sleep
        self._need_rearm = False
        self._consec_stalls = 0

    def _check_cancel(self) -> None:
        if self.cancel_event is not None and self.cancel_event.is_set():
            self.stop()
            raise InterruptedError("Auto-Tune 已由操作员急停取消")

    def _sleep_cancelable(self, seconds: float) -> None:
        deadline = self._clock() + seconds
        while self._clock() < deadline:
            self._check_cancel()
            self._sleep(min(0.02, max(0.0, deadline - self._clock())))

    def connect(self) -> None:
        self._check_cancel()
        self.client.connect(self.port, self.baud)
        self._check_cancel()
        if self.client.is_udp:
            # 经树莓派 car-agent 连接时先请求切换控制权到 pc，避免视觉主导期 SetMode/SetReady 被拒（RESULT_BUSY）
            self.client.send_agent_cmd({"op": relay.OP_SET_OWNER, "owner": relay.OWNER_PC})
        self._sleep_cancelable(0.2)
        self._req(proto.DEV_SYSTEM, proto.CMD_SYSTEM_PING)
        self._req(proto.DEV_SYSTEM, proto.CMD_SYSTEM_SET_TELEMETRY, bytes([1]))
        self._req(proto.DEV_SYSTEM, proto.CMD_SYSTEM_SET_MODE, bytes([3]))   # MODE_OFFBOARD
        self._req(proto.DEV_SYSTEM, proto.CMD_SYSTEM_SET_READY, bytes([1]))  # ARMED
        self._need_rearm = False
        self._consec_stalls = 0

    def close(self) -> None:
        try:
            self.stop()
        finally:
            self.client.disconnect()

    def stop_async(self) -> None:
        """非阻塞急停：仅发送停车帧不调用 drain()，供 GUI 主线程安全调用避免阻塞或与工作线程争抢队列。"""
        if self.client.connected:
            try:
                self.client.send(proto.DEV_CHASSIS, proto.CMD_CHASSIS_SET_WHEEL, struct.pack(">bb", 0, 0))
                self.client.send(proto.DEV_SYSTEM, proto.CMD_SYSTEM_STOP)
            except Exception:
                pass

    def stop(self) -> None:
        if self.client.connected:
            try:
                self.client.send(proto.DEV_CHASSIS, proto.CMD_CHASSIS_SET_WHEEL, struct.pack(">bb", 0, 0))
                seq = self.client.send(proto.DEV_SYSTEM, proto.CMD_SYSTEM_STOP)
                # 短暂等待急停 RSP 或刷出，避免串口立刻 close 截断急停帧
                deadline = self._clock() + 0.3
                while self._clock() < deadline:
                    for ev in self.client.drain():
                        if ev.direction == "rx":
                            pkt = ev.packet
                            if (
                                pkt["type"] == proto.TYPE_RSP
                                and pkt["dev"] == proto.DEV_SYSTEM
                                and pkt["cmd"] == proto.CMD_SYSTEM_STOP
                                and pkt["seq"] == seq
                            ):
                                return
                    self._sleep(0.01)
            except Exception:
                pass

    def _ensure_armed(self) -> None:
        if self._need_rearm:
            self._req(proto.DEV_SYSTEM, proto.CMD_SYSTEM_SET_MODE, bytes([3]))
            self._req(proto.DEV_SYSTEM, proto.CMD_SYSTEM_SET_READY, bytes([1]))
            self._need_rearm = False

    def _poll_events(self, on_rx: Callable[[dict], Any]) -> Any:
        for ev in self.client.drain():
            if ev.direction == "err":
                raise RuntimeError(f"串口通信异常: {ev.packet.get('error', '')}")
            if ev.direction == "rx":
                res = on_rx(ev.packet)
                if res is not None:
                    return res
        return None

    def _req(self, dev: int, cmd: int, payload: bytes = b"", timeout_s: float = 1.5) -> int:
        self._check_cancel()
        seq = self.client.send(dev, cmd, payload)
        deadline = self._clock() + timeout_s

        def _on_rx(pkt: dict) -> int | None:
            if pkt["type"] == proto.TYPE_RSP and pkt["dev"] == dev and pkt["cmd"] == cmd and pkt["seq"] == seq:
                res = pkt["payload"][0] if pkt["payload"] else proto.RESULT_BAD_FRAME
                if res != proto.RESULT_OK:
                    raise RuntimeError(f"固件拒绝命令 dev={dev} cmd={cmd}: {proto.RESULT_NAMES.get(res, str(res))}")
                return res
            return None

        while self._clock() < deadline:
            self._check_cancel()
            res = self._poll_events(_on_rx)
            if res is not None:
                return res
            self._sleep(0.01)
        raise TimeoutError(f"等待固件应答超时 dev={dev} cmd={cmd}")

    def _collect_step(self, wheel_pct: int, duration_s: float) -> tuple[list[float], list[float], list[float], bool]:
        # 先静止 0.4s 清空旧速度，同时每 100ms 发 SET_WHEEL(0,0) 保活（防 500ms LinkTimeoutMs 掉线）
        for _ in range(4):
            self._check_cancel()
            self.client.send(proto.DEV_CHASSIS, proto.CMD_CHASSIS_SET_WHEEL, struct.pack(">bb", 0, 0))
            self._sleep(0.1)
        self.client.drain()

        times: list[float] = []
        yl: list[float] = []
        yr: list[float] = []
        stalled = False

        t0 = self._clock()
        last_tx = t0 - 1.0
        payload = struct.pack(">bb", wheel_pct, wheel_pct)
        try:
            while True:
                self._check_cancel()
                now = self._clock()
                elapsed = now - t0
                if elapsed >= duration_s:
                    break
                # 每 100ms 续期 Offboard（固件超时 500ms）
                if now - last_tx >= 0.10:
                    self.client.send(proto.DEV_CHASSIS, proto.CMD_CHASSIS_SET_WHEEL, payload)
                    last_tx = now
                for ev in self.client.drain():
                    if ev.direction == "err":
                        raise RuntimeError(f"串口通信异常: {ev.packet.get('error', '')}")
                    if ev.direction != "rx":
                        continue
                    pkt = ev.packet
                    if (
                        pkt["type"] == proto.TYPE_EVT
                        and pkt["dev"] == proto.DEV_SYSTEM
                        and pkt["cmd"] == proto.EVT_TELEMETRY
                    ):
                        tel = proto.decode_telemetry(pkt["payload"])
                        if tel is None:
                            continue
                        is_fs = bool(tel["flags"] & proto.FLAG_FAILSAFE)
                        is_stall = bool(
                            tel["has_ext"]
                            and (
                                tel["failsafe_reason"] == proto.FAILSAFE_STALL
                                or (tel["flags2"] & proto.FLAG2_STALL)
                            )
                        )
                        if is_fs or tel["mode"] != proto.MODE_OFFBOARD or not (tel["flags"] & proto.FLAG_ARMED):
                            if is_stall:
                                stalled = True
                                self._consec_stalls += 1
                                self._need_rearm = True
                                if self._consec_stalls >= 2:
                                    raise RuntimeError("连续触发堵转保护 (FAILSAFE_STALL)，请检查车轮是否架空，中止整定")
                                break
                            reason = (
                                proto.FAILSAFE_REASON_NAMES.get(tel["failsafe_reason"], f"R{tel['failsafe_reason']}")
                                if tel["has_ext"]
                                else f"mode={tel['mode']} flags=0x{tel['flags']:02X}"
                            )
                            raise InterruptedError(f"固件触发保护/退出 Offboard ({reason})，中止 Auto-Tune（禁止自动复武装）")
                        times.append(round(elapsed, 3))
                        yl.append(tel["speed_l"] / CPS_TO_50MS)
                        yr.append(tel["speed_r"] / CPS_TO_50MS)
                if stalled:
                    break
                self._sleep(0.01)
        finally:
            if self.client.connected:
                try:
                    self.client.send(proto.DEV_CHASSIS, proto.CMD_CHASSIS_SET_WHEEL, struct.pack(">bb", 0, 0))
                except Exception:
                    pass

        if not stalled:
            if not times:
                raise RuntimeError("未收到编码器遥测帧，中止 Auto-Tune")
            self._consec_stalls = 0
        return times, yl, yr, stalled

    def run_open_loop_step(self, wheel_pct: int, duration_s: float) -> tuple[list[float], list[float], list[float]]:
        self._ensure_armed()
        self._req(proto.DEV_CHASSIS, proto.CMD_CHASSIS_SET_CLOSED_LOOP, bytes([0]))
        t, yl, yr, stalled = self._collect_step(wheel_pct, duration_s)
        if stalled:
            raise RuntimeError("开环阶段发生 Failsafe/掉线，中止辨识")
        return t, yl, yr

    def run_closed_loop_step(
        self, max_l: int, max_r: int, kp: int, ki: int, kd: int, wheel_pct: int, duration_s: float
    ) -> tuple[list[float], list[float], list[float], bool]:
        self._ensure_armed()
        self._req(proto.DEV_CHASSIS, proto.CMD_CHASSIS_SET_MAX_PULSES, struct.pack(">HH", max_l, max_r))
        self._req(proto.DEV_CHASSIS, proto.CMD_CHASSIS_SET_SPEED_PID, struct.pack(">hhh", kp, ki, kd))
        self._req(proto.DEV_CHASSIS, proto.CMD_CHASSIS_SET_CLOSED_LOOP, bytes([1]))
        return self._collect_step(wheel_pct, duration_s)


def run_autotune(
    target: TuneTarget,
    open_step_pct: int = 60,
    closed_step_pct: int = 50,
    duration_s: float = 2.0,
) -> dict:
    """执行三阶段自动调参：开环 FOPDT 辨识 → IMC 初值综合 → 闭环坐标微调。"""
    try:
        target.connect()
        # Stage 1: 开环阶跃辨识
        t_open, yl_open, yr_open = target.run_open_loop_step(open_step_pct, duration_s)
        model_l = identify_fopdt(t_open, yl_open, float(open_step_pct))
        model_r = identify_fopdt(t_open, yr_open, float(open_step_pct))

        # 使用两轮较慢/保守的一侧作为综合模型
        avg_model = FOPDTModel(
            gain_k=0.5 * (model_l.gain_k + model_r.gain_k),
            tau_s=max(model_l.tau_s, model_r.tau_s),
            theta_s=max(model_l.theta_s, model_r.theta_s),
            steady_pulses_50ms=0.5 * (model_l.steady_pulses_50ms + model_r.steady_pulses_50ms),
            max_pulses_50ms=int(round(0.5 * (model_l.max_pulses_50ms + model_r.max_pulses_50ms))),
        )

        # Stage 2: IMC 理论初值
        kp0, ki0, kd0 = synthesize_imc_pid(avg_model)

        # Stage 3: 闭环在线验证 + 坐标下降微调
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
        # 围绕 IMC 初值做两轮有界坐标寻优（先扩扫 Kp 寻找最佳阻尼，再精调 Ki 消除静差）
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
            "go_snippet": format_speed_config(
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
    max_l: int, max_r: int, kp: int, ki: int, kd: int, enabled: bool = True, slew_limit: int = 30
) -> str:
    """生成固件 firmware/control.SpeedConfig Go 结构体片段（供 autotune 与地面站共用）。"""
    en = "true" if enabled else "false"
    slew = int(slew_limit)
    return (
        "Speed: control.SpeedConfig{\n"
        f"\tEnabled:         {en},\n"
        f"\tMaxPulsesL:      {max_l},\n"
        f"\tMaxPulsesR:      {max_r},\n"
        "\tEncoderSignL:    1,\n"
        "\tEncoderSignR:    1,\n"
        "\tMinPWM:          5,\n"
        f"\tKp:              {kp},\n"
        f"\tKi:              {ki},\n"
        f"\tKd:              {kd},\n"
        f"\tSlewLimit:       {slew},\n"
        "\tStallPWM:        60,\n"
        "\tStallCycles:     20,\n"
        "},"
    )


def main() -> int:
    ap = argparse.ArgumentParser(description="STM32 速度环上位机联动自动 PID 调参工具")
    ap.add_argument("--simulate", action="store_true", help="使用内置一阶电机仿真器离线运行")
    ap.add_argument("--port", default="/dev/rfcomm0", help="串口路径（默认 /dev/rfcomm0）")
    ap.add_argument("--baud", type=int, default=115200, help="波特率")
    ap.add_argument("--report", default="", help="可选：保存 JSON 调参分析报告路径")
    args = ap.parse_args()

    target: TuneTarget = SimulatedPlant() if args.simulate else HardwareTarget(args.port, args.baud)
    mode = "OFFLINE SIMULATION" if args.simulate else f"HARDWARE ({args.port}@{args.baud})"
    print(f"=== TinyGo STM32 速度环自动 PID 调参 [{mode}] ===")

    result = run_autotune(target)
    ml, mr = result["model_left"], result["model_right"]
    best = result["best"]

    print(f"[Stage 1] 左轮 FOPDT: K={ml['gain_k']:.2f} tau={ml['tau_s']:.3f}s theta={ml['theta_s']:.3f}s MaxPulsesL={ml['max_pulses_50ms']}")
    print(f"[Stage 1] 右轮 FOPDT: K={mr['gain_k']:.2f} tau={mr['tau_s']:.3f}s theta={mr['theta_s']:.3f}s MaxPulsesR={mr['max_pulses_50ms']}")
    init = result["imc_initial"]
    print(f"[Stage 2] IMC 初始 PID: Kp={init['kp']} Ki={init['ki']} Kd={init['kd']}")
    print("[Stage 3] 闭环候选评估:")
    for tr in result["trials"]:
        mark = " <= BEST" if (tr["kp"] == best["kp"] and tr["ki"] == best["ki"] and tr["cost"] == best["cost"]) else ""
        print(
            f"  Kp={tr['kp']:4d} Ki={tr['ki']:4d} | "
            f"tr={tr['rise_time_s']:.2f}s Mp={tr['overshoot_pct']:4.1f}% "
            f"ts={tr['settling_time_s']:.2f}s ess={tr['steady_err_pct']:4.1f}% "
            f"zc={tr['zero_crossings']} cost={tr['cost']:.1f}{mark}"
        )
    print("\n可粘贴到 firmware/app/{akeman,arcade}/config.go 的配置块：\n")
    print(result["go_snippet"])

    if args.report:
        Path(args.report).write_text(json.dumps(result, indent=2, ensure_ascii=False), encoding="utf-8")
        print(f"\n分析报告已写入: {args.report}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
