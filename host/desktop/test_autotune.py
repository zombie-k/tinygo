"""host/desktop/autotune.py 单元测试：验证 FOPDT 辨识、IMC 综合、闭环仿真寻优与硬件急停安全边界。"""
import math
import threading
import time
import unittest

import autotune
import protocol as proto
from client import FrameEvent


class AutotuneTest(unittest.TestCase):
    def test_fopdt_identification_accuracy(self):
        # 合成真实一阶加纯滞后响应：K=3.0, tau=0.25s, theta=0.05s, U=50% => y_inf=150
        k_true, tau_true, theta_true, u_step = 3.0, 0.25, 0.05, 50.0
        y_inf = k_true * u_step
        times = [round(i * 0.05, 3) for i in range(1, 51)]
        ys = [
            0.0 if t <= theta_true else y_inf * (1.0 - math.exp(-(t - theta_true) / tau_true))
            for t in times
        ]
        m = autotune.identify_fopdt(times, ys, u_step)
        self.assertAlmostEqual(m.gain_k, k_true, delta=0.15)
        self.assertAlmostEqual(m.tau_s, tau_true, delta=0.05)
        self.assertAlmostEqual(m.theta_s, theta_true, delta=0.04)
        self.assertAlmostEqual(m.max_pulses_50ms, 300, delta=10)

    def test_imc_pid_bounds(self):
        m = autotune.FOPDTModel(gain_k=3.0, tau_s=0.25, theta_s=0.05, steady_pulses_50ms=180.0, max_pulses_50ms=300)
        kp, ki, kd = autotune.synthesize_imc_pid(m)
        self.assertGreaterEqual(kp, 50)
        self.assertLessEqual(kp, 5000)
        self.assertGreaterEqual(ki, 20)
        self.assertLessEqual(ki, 5000)
        self.assertEqual(kd, 0)

    def test_simulated_autotune_converges_with_low_error(self):
        plant = autotune.SimulatedPlant(max_pulses_l=360.0, max_pulses_r=350.0, tau_s=0.22, load_factor=0.82)
        res = autotune.run_autotune(plant)
        best = res["best"]
        self.assertFalse(best["stalled"])
        self.assertLess(best["steady_err_pct"], 5.0)
        self.assertLess(best["overshoot_pct"], 20.0)
        self.assertIn("MaxPulsesL:", res["go_snippet"])
        self.assertIn("Kp:", res["go_snippet"])
        ak = autotune.format_speed_config(422, 418, 180, 50, 0, enabled=True, slew_limit=25)
        self.assertIn("SlewLimit:       25,", ak)
        ar = autotune.format_speed_config(370, 370, 150, 50, 0, enabled=True, slew_limit=30)
        self.assertIn("SlewLimit:       30,", ar)

    def test_hardware_target_aborts_on_operator_failsafe_without_rearm(self):
        sent = []
        events = []

        class FakeClient:
            connected = True
            is_udp = False
            drain_calls = 0

            def send(self, dev, cmd, payload=b""):
                sent.append((dev, cmd, bytes(payload)))
                return len(sent) & 0xFF

            def drain(self):
                self.drain_calls += 1
                # 第 1 次 drain 是 0.4s 静止期清旧缓存；第 2 次在阶跃测量循环内注入急停遥测
                if self.drain_calls == 1:
                    return []
                out, events[:] = list(events), []
                return out

        vt = [0.0]
        def _vclock():
            return vt[0]
        def _vsleep(dt):
            vt[0] += max(0.0, float(dt))

        ht = autotune.HardwareTarget("/dev/null", clock=_vclock, sleep=_vsleep)
        ht.client = FakeClient()
        # 注入一条 PS2 SELECT / 协议急停触发的 24B 遥测（非堵转）：必须直接中止且禁止置 _need_rearm
        tel_payload = proto.encode_telemetry_payload(
            mode=0, flags=proto.FLAG_FAILSAFE, throttle=0, turn=0,
            dist=500, ir=0, line=0, yaw=0, speed_l=0, speed_r=0,
            failsafe_reason=proto.FAILSAFE_DISARMED,
        )
        events.append(FrameEvent(
            "rx",
            {"type": proto.TYPE_EVT, "dev": proto.DEV_SYSTEM, "cmd": proto.EVT_TELEMETRY, "seq": 1, "payload": tel_payload},
            time.time(),
        ))
        with self.assertRaises(InterruptedError):
            ht._collect_step(50, 0.2)
        self.assertFalse(ht._need_rearm)
        # 退出前必须发零轮速帧停车
        self.assertEqual(sent[-1], (proto.DEV_CHASSIS, proto.CMD_CHASSIS_SET_WHEEL, b"\x00\x00"))

    def test_hardware_target_aborts_on_zero_telemetry_and_cancel_in_connect(self):
        cancel = threading.Event()
        cancel.set()
        ht = autotune.HardwareTarget("/dev/nonexistent", cancel_event=cancel)
        with self.assertRaises(InterruptedError):
            ht.connect()

        sent = []

        class QuietClient:
            connected = True
            is_udp = False

            def send(self, dev, cmd, payload=b""):
                sent.append((dev, cmd, bytes(payload)))
                return 1

            def drain(self):
                return []

        vt2 = [0.0]
        def _vclock2():
            return vt2[0]
        def _vsleep2(dt):
            vt2[0] += max(0.0, float(dt))

        ht2 = autotune.HardwareTarget("/dev/null", clock=_vclock2, sleep=_vsleep2)
        ht2.client = QuietClient()
        with self.assertRaises(RuntimeError):
            ht2._collect_step(50, 0.05)
        self.assertEqual(sent[-1], (proto.DEV_CHASSIS, proto.CMD_CHASSIS_SET_WHEEL, b"\x00\x00"))


if __name__ == "__main__":
    unittest.main()
