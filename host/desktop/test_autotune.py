"""host/desktop/autotune.py 单元测试：验证 FOPDT 辨识、IMC 综合与闭环仿真自动寻优。"""
import math
import unittest

import autotune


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


if __name__ == "__main__":
    unittest.main()
