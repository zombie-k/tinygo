import math
import unittest

from sim_core import (
    Box,
    Command,
    Params,
    PinholeCamera,
    SimWorld,
    Tracker,
    arcade_mix,
    sonar_forward_gate,
)


class SimCoreTest(unittest.TestCase):
    def test_arcade_mix_scales_proportionally(self):
        l, r = arcade_mix(80, 50)
        self.assertEqual(l, 100)
        self.assertEqual(r, int(round(30 * 100 / 130)))

    def test_sonar_gate_stops_forward_only(self):
        thr, turn, hit = sonar_forward_gate(Command(20, 15, 90), 280.0, 350.0)
        self.assertTrue(hit)
        self.assertEqual((thr, turn), (0, 0))
        thr2, turn2, hit2 = sonar_forward_gate(Command(20, 15, 90), 350.0, 350.0)
        self.assertFalse(hit2)
        self.assertEqual((thr2, turn2), (20, 15))

    def test_iou_lock_keeps_target_when_distractor_larger(self):
        p = Params()
        tr = Tracker(p)
        b0 = Box(x=260, y=140, w=80, h=180, score=0.9)
        tr.update(1000.0, [b0])
        # 第二帧出现一个更大的干扰框，但 b0_next 与 b0 重叠度高
        b_big = Box(x=40, y=100, w=120, h=240, score=0.95)
        b0_next = Box(x=270, y=142, w=80, h=180, score=0.88)
        _, dec = tr.update(1100.0, [b_big, b0_next])
        self.assertTrue(dec.track_locked)
        self.assertEqual(dec.selected_index, 1)

    def test_bottom_clipped_bypasses_pitch_veto(self):
        p = Params()
        tr = Tracker(p)
        tr.pitch = 75  # 抬头 15 度，pitch_dist 约 2426mm
        # 框底边贴近画面底部 (>= 0.96 * 480 = 460.8)，但框高较小会造成距离冲突
        b = Box(x=280, y=340, w=80, h=138, score=0.9)  # y+h=478 >= 460.8
        cmd, dec = tr.update(1000.0, [b])
        self.assertTrue(dec.bottom_clipped)
        self.assertEqual(dec.state, "TRACK")
        self.assertGreater(cmd.throttle, 0)

    def test_top_clipped_bypasses_pitch_veto(self):
        p = Params()
        tr = Tracker(p)
        tr.pitch = 75
        # 框顶边贴近画面顶部 (<= 0.04 * 480 = 19.2)，高度被上沿截断
        b = Box(x=280, y=4, w=80, h=138, score=0.9)
        cmd, dec = tr.update(1000.0, [b])
        self.assertTrue(dec.top_clipped)
        self.assertEqual(dec.state, "TRACK")
        self.assertGreater(cmd.throttle, 0)

    def test_turn_pd_damping_reduces_turn_on_converging_target(self):
        p_pd = Params(turn_gain=40.0, turn_kd=10.0)
        p_p = Params(turn_gain=40.0, turn_kd=0.0)
        tr_pd = Tracker(p_pd)
        tr_p = Tracker(p_p)
        # 目标从右侧向画面中心快速收敛：D 项应产生阻尼（负贡献）减小转向
        b1 = Box(x=460, y=140, w=80, h=180, score=0.9)
        b2 = Box(x=390, y=140, w=80, h=180, score=0.9)
        tr_pd.update(1000.0, [b1])
        tr_p.update(1000.0, [b1])
        cmd_pd, dec_pd = tr_pd.update(1100.0, [b2])
        cmd_p, _ = tr_p.update(1100.0, [b2])
        self.assertLess(dec_pd.turn_d, 0.0)
        self.assertLess(cmd_pd.turn, cmd_p.turn)

    def test_pitch_slew_rate_is_framerate_independent(self):
        # 5fps (dt=200ms) 与 20fps (4x 50ms) 在相同 200ms 内云台转动应接近
        p = Params(pitch_max_deg_per_sec=25.0, pitch_gain=100.0, vert_deadzone=0.02)
        b_high = Box(x=280, y=20, w=80, h=140, score=0.9)  # 目标偏上，需要抬头（减小 pitch）
        tr_slow = Tracker(p)
        tr_slow.update(1000.0, [b_high])
        cmd_slow, _ = tr_slow.update(1200.0, [b_high])  # dt=0.2s -> max 5 deg

        tr_fast = Tracker(p)
        tr_fast.update(1000.0, [b_high])
        cmd_fast = None
        for i in range(1, 5):
            cmd_fast, _ = tr_fast.update(1000.0 + i * 50.0, [b_high])
        self.assertLess(cmd_slow.pitch, 90)
        self.assertLessEqual(abs(cmd_slow.pitch - cmd_fast.pitch), 2)

    def test_velocity_prediction_keeps_fast_moving_target(self):
        p = Params()
        tr = Tracker(p)
        # Frame 1: x=200, w=80
        b1 = Box(x=200, y=140, w=80, h=180, score=0.9)
        tr.update(1000.0, [b1])
        # Frame 2 (+50ms): +20px -> 400 px/s，原始 IoU > 0.20，建立速度估计
        b2 = Box(x=220, y=140, w=80, h=180, score=0.9)
        _, dec2 = tr.update(1050.0, [b2])
        self.assertTrue(dec2.track_locked)
        # Frame 3 (+100ms): +55px -> raw IoU < 0.20，但预测框中心前移拉高 IoU 保持锁定，击败左侧更大的干扰框
        b_big = Box(x=30, y=80, w=140, h=280, score=0.95)
        b3 = Box(x=275, y=140, w=80, h=180, score=0.88)
        _, dec3 = tr.update(1150.0, [b_big, b3])
        self.assertTrue(dec3.track_locked)
        self.assertEqual(dec3.selected_index, 1)
        self.assertIsNotNone(dec3.pred_box)

    def test_stale_camera_freeze_recovers_to_return(self):
        w = SimWorld("circle")
        # 先跑几步锁定目标
        for _ in range(15):
            w.step(0.05)
        # 模拟摄像头卡死：1.25s 处于 REACQUIRE，超过 3.0s（LostAfter 0.5s + Reacquire 2.5s）后进入 RETURN 归中
        w.toggle_camera_freeze()
        for _ in range(25):
            w.step(0.05)
        self.assertEqual(w.decision.state, "REACQUIRE")
        self.assertEqual(w.cmd.throttle, 0)
        self.assertEqual(w.cmd.turn, 0)
        for _ in range(45):
            w.step(0.05)
        self.assertEqual(w.decision.state, "RETURN")
        self.assertEqual(w.cmd.throttle, 0)
        self.assertEqual(w.cmd.turn, 0)

    def test_3d_simulation_and_live_bridge_backprojection(self):
        w = SimWorld("circle")
        for _ in range(30):
            w.step(0.05)
        self.assertGreater(math.hypot(w.car.x, w.car.y), 0.05)

        # 验证 live 桥接帧消费与 3D 反投影
        w.reset("live")
        frame = {
            "frame_w": 640,
            "frame_h": 480,
            "fps": 15.0,
            "infer_ms": 25.0,
            "cmd": {"throttle": 18, "turn": 12, "pitch": 82},
            "decision": {
                "state": "TRACK",
                "has_selected": True,
                "selected_index": 0,
                "selected": {"x": 310, "y": 130, "w": 85, "h": 190, "score": 0.91},
                "track_locked": True,
                "horiz_err": 0.10,
                "vert_err": -0.06,
                "height_ratio": 0.395,
                "box_dist_mm": 2800.0,
                "pitch_dist_mm": 2750.0,
                "dist_disagree": False,
                "bottom_clipped": False,
                "pitch_moved": False,
            },
            "boxes": [{"x": 310, "y": 130, "w": 85, "h": 190, "score": 0.91}],
            "params": {"cam_height_mm": 200, "person_height_mm": 1700, "vfov_deg": 67},
        }
        w.apply_bridge_frame(frame, 0.05)
        self.assertEqual(w.car.pitch_deg, 82)
        self.assertEqual(len(w.people), 1)
        self.assertGreater(w.people[0].x, 1.5)


    def test_export_go_default_params(self):
        p = Params(cam_height_mm=240.0, person_height_mm=1760.0, vfov_deg=65.0, max_throttle=22)
        snippet = p.to_go_default_params()
        for expected in (
            "func DefaultParams(frameW, frameH float64) Params",
            "const personMM = 1760",
            "CamHeightMM:       240",
            "TorsoCenterMM:     880",
            "VFOVDeg:           65.0",
            "MaxThrottle:          22",
            "StopDistMM:           1150",
            "TurnKd:",
            "PitchMaxDegPerSec:",
            "LevelPitch:        90",
        ):
            self.assertIn(expected, snippet)

if __name__ == "__main__":
    unittest.main()
