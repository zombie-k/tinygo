#!/usr/bin/env python3
"""
vision/sim/sim3d.py — 3D 可视化交互仿真器（支持 2D 云台 Yaw/Pitch、C1 传感器融合与阿克曼/差速底盘）。
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path
from typing import Optional

_SIM_DIR = Path(__file__).resolve().parent
if str(_SIM_DIR) not in sys.path:
    sys.path.insert(0, str(_SIM_DIR))

from sim_core import BridgeClient, Params, PinholeCamera, SimWorld  # noqa: E402


def main() -> int:
    parser = argparse.ArgumentParser(description="TinyGo Follow 3D Simulator (SSE bridge & standalone)")
    parser.add_argument("--scenario", default="circle", choices=["circle", "zigzag", "approach", "cross", "manual", "live"])
    parser.add_argument("--track-mode", default="cascade", choices=["chassis", "gimbal", "cascade"])
    parser.add_argument("--steer-mode", default="ackermann", choices=["arcade", "ackermann"])
    parser.add_argument("--c1-sensors", action="store_true", help="Enable C1 sonar/IR SensorFeedback injection")
    parser.add_argument("--bridge", default="", help="SSE bridge URL (e.g. http://127.0.0.1:8765)")
    parser.add_argument("--steps", type=int, default=60, help="Headless simulation step count")
    parser.add_argument("--dump-params", action="store_true", help="Print canonical JSON Params and exit")
    args = parser.parse_args()

    p = Params(
        track_mode=args.track_mode,
        yaw_enabled=(args.track_mode != "chassis"),
        chassis_follow_enabled=(args.track_mode != "gimbal"),
        steer_mode=args.steer_mode,
        inject_c1_sensors=args.c1_sensors,
    )
    if args.dump_params:
        print(json.dumps(SimWorld(args.scenario, p).tracker._params_patch(), indent=2))
        return 0

    world = SimWorld(scenario="live" if args.bridge else args.scenario, params=p)
    client: Optional[BridgeClient] = None
    if args.bridge:
        client = BridgeClient(args.bridge)
        client.start()

    try:
        for _ in range(args.steps):
            world.step(0.05, bridge_client=client)
        d = math.hypot(world.car.x, world.car.y)
        print(
            f"[sim3d] scenario={world.scenario} mode={world.params.track_mode} steer={world.params.steer_mode} "
            f"pos=({world.car.x:.2f},{world.car.y:.2f}) dist={d:.2f}m "
            f"gimbal=(P:{world.car.pitch_deg} Y:{world.car.yaw_deg}) state={world.decision.state}"
        )
    finally:
        if client is not None:
            client.stop()
        world.tracker.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
