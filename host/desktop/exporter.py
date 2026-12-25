"""host/desktop/exporter.py — 统一 Go 固件 config.go 片段生成与 60s 遥测 CSV 导出。"""
from __future__ import annotations

import csv
from pathlib import Path
from typing import Any, Dict, Iterable, Tuple


def format_speed_config(
    max_l: int,
    max_r: int,
    kp: int,
    ki: int,
    kd: int,
    *,
    enabled: bool = True,
    slew_limit: int = 25,
) -> str:
    """生成固件 firmware/control.SpeedConfig Go 结构体片段（供 Auto-Tune 与驾驶舱共用）。"""
    en = "true" if enabled else "false"
    return (
        "Speed: control.SpeedConfig{\n"
        f"\tEnabled:      {en},\n"
        f"\tMaxPulsesL:   {int(max_l)},\n"
        f"\tMaxPulsesR:   {int(max_r)},\n"
        "\tEncoderSignL: 1,\n"
        "\tEncoderSignR: 1,\n"
        "\tMinPWM:       5,\n"
        f"\tKp:           {int(kp)},\n"
        f"\tKi:           {int(ki)},\n"
        f"\tKd:           {int(kd)},\n"
        f"\tSlewLimit:    {int(slew_limit)},\n"
        "\tStallPWM:     60,\n"
        "\tStallCycles:  20,\n"
        "},"
    )


def build_go_config_snippet(
    *,
    car_name: str = "akeman",
    steer_pulse: int = 1550,
    line_pid: Tuple[int, int, int] = (300, 0, 800),
    heading_pi: Tuple[int, int, int] = (85, 15, 150),
    speed_pid: Tuple[int, int, int] = (750, 200, 0),
    max_pulses: Tuple[int, int] = (422, 418),
    closed_loop: bool = True,
) -> str:
    """汇总当前上位机标定参数为可直接粘贴至 firmware/app/{akeman,arcade}/config.go 的 Go 代码片段。"""
    trim_us = int(steer_pulse) - 1500
    slew = 25 if car_name == "akeman" else 30
    parts = [
        f"// 由 host/desktop 自动导出（目标车型：{car_name}，可直接粘贴至 firmware/app/{car_name}/config.go）",
        f"// 转向中位实测脉宽 {int(steer_pulse)} µs => TrimUs: {trim_us}",
        "",
        "Line: control.LineConfig{",
        f"\tKp: {int(line_pid[0])},",
        f"\tKi: {int(line_pid[1])},",
        f"\tKd: {int(line_pid[2])},",
        "},",
        "",
        "Heading: control.HeadingHoldConfig{",
        f"\tKp:               {int(heading_pi[0])},",
        f"\tKi:               {int(heading_pi[1])},",
        f"\tDeadbandCentiDeg: {int(heading_pi[2])},",
        "},",
        "",
        format_speed_config(
            max_pulses[0],
            max_pulses[1],
            speed_pid[0],
            speed_pid[1],
            speed_pid[2],
            enabled=closed_loop,
            slew_limit=slew,
        ),
    ]
    return "\n".join(parts) + "\n"


CSV_COLUMNS = (
    "t_s",
    "uptime_ms16",
    "mode",
    "armed",
    "failsafe",
    "throttle",
    "turn",
    "speed_l",
    "speed_r",
    "distance_mm",
    "yaw_deg",
    "steer_deg",
    "sonar_deg",
    "gimbal_yaw_deg",
    "gimbal_pitch_deg",
    "odom_delta",
    "odom_total",
    "maneuver_state",
)


def export_telemetry_csv(path: str | Path, rows: Iterable[Dict[str, Any]]) -> int:
    """将 60s 遥测历史导出为 UTF-8 CSV，返回写入行数。"""
    out_path = Path(path)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    count = 0
    with out_path.open("w", newline="", encoding="utf-8") as fp:
        writer = csv.DictWriter(fp, fieldnames=CSV_COLUMNS, extrasaction="ignore")
        writer.writeheader()
        for row in rows:
            writer.writerow(row)
            count += 1
    return count
