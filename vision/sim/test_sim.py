"""vision/sim/test_sim.py — 3D 行人跟随物理仿真核心单元测试（纯 Python，无 GUI 依赖）。"""

import math
import unittest

from sim_core import (
    Box,
    Command,
    Params,
    Person,
    PinholeCamera,
    SensorFeedback,
    SimWorld,
    Tracker,
    ackermann_mix,
    arcade_mix,
    sonar_forward_gate,
)


class SimCoreTest(unittest.TestCase):
    def test_default_forward_pitch_aligned_75_and_no_drifted_exporter(self):
        p = Params()
        self.assertEqual(p.forward_pitch, 75)
        self.assertFalse(hasattr(p, "to_go_default_params"))

    def test_arcade_and_ackermann_kinematics(self):
        l, r = arcade_mix(80, 50)
        self.assertEqual(l, 100)
        self.assertEqual(r, int(round(30 * 100 / 130)))

        # 阿克曼满舵内轮不得拖死为 0，且产生正向前轮转角
        al, ar, steer = ackermann_mix(40, 100)
        self.assertEqual(al, 40)
        self.assertGreater(ar, 0)
        self.assertAlmostEqual(steer, 30.0, places=2)

        # 阿克曼零油门纯转向自动回正前轮并切差速原地转
        sl, sr, steer0 = ackermann_mix(0, 40)
        self.assertEqual((sl, sr, steer0), (40, -40, 0.0))

        # 完整世界阿克曼行驶产生向右弯曲轨迹（turn > 0 -> yaw 减小）
        w = SimWorld("circle", Params(steer_mode="ackermann", track_mode="cascade", yaw_enabled=True))
        for _ in range(40):
            w.step(0.05)
        self.assertGreater(math.hypot(w.car.x, w.car.y), 0.05)

    def test_2d_gimbal_projection_and_cascade_yaw_tracking(self):
        p = Params(track_mode="cascade", yaw_enabled=True, chassis_follow_enabled=True)
        w = SimWorld("manual", p)
        # 将目标放在小车右前方（右手系 -Y 为右）
        w.people = [Person(x=2.2, y=-0.8, height_m=1.70, label="P0")]
        for _ in range(20):
            w.step(0.05)
        # 云台水平轴应向右转动（yaw_deg > 90），且 2D 投影随 yaw_deg 转动把目标拉向画面中心
        self.assertGreater(w.car.yaw_deg, 90)
        self.assertEqual(w.decision.mode, "cascade")

        # 验证 PinholeCamera 2D 云台 yaw 旋转对称可逆
        pt = (2.5, -0.6, 0.9)
        cam_pt = PinholeCamera.world_to_cam(pt, w.car, p)
        back = PinholeCamera.cam_to_world(cam_pt, w.car, p)
        for a, b in zip(pt, back):
            self.assertAlmostEqual(a, b, places=5)

    def test_c1_sensor_feedback_sonar_and_ir_injection(self):
        p = Params(inject_c1_sensors=True, steer_mode="ackermann")
        tr = Tracker(p)
        tr.pitch = 90
        far_box = Box(x=280, y=180, w=80, h=120, score=0.9)

        # 1. C1 前向 IR 触发 -> BLOCKED(ir) 且油门归零
        fb_ir = SensorFeedback(valid=True, sonar_valid=True, sonar_mm=1500, ir_left=True, steer_ackermann=True)
        cmd, dec = tr.update(1000.0, [far_box], fb_ir)
        self.assertEqual(dec.state, "BLOCKED")
        self.assertEqual(dec.block_reason, "ir")
        self.assertEqual(cmd.throttle, 0)

        # 2. C1 超声 420mm（<= 500mm 软刹阈值）-> BLOCKED(sonar)
        tr2 = Tracker(p)
        tr2.pitch = 90
        fb_sonar = SensorFeedback(valid=True, sonar_valid=True, sonar_mm=420, steer_ackermann=True)
        cmd2, dec2 = tr2.update(1000.0, [far_box], fb_sonar)
        self.assertEqual(dec2.state, "BLOCKED")
        self.assertEqual(dec2.block_reason, "sonar")
        self.assertEqual(cmd2.throttle, 0)

        # 3. C1 超声 650mm 减速带且 AK 模式不击穿 MinMoveThrottle=18 地板
        tr3 = Tracker(p)
        tr3.pitch = 90
        fb_slow = SensorFeedback(valid=True, sonar_valid=True, sonar_mm=650, steer_ackermann=True)
        cmd3, dec3 = tr3.update(1000.0, [far_box], fb_slow)
        self.assertEqual(dec3.state, "TRACK")
        self.assertGreaterEqual(cmd3.throttle, p.min_move_throttle)

    def test_sonar_gate_stops_forward_only(self):
        thr, turn, hit = sonar_forward_gate(Command(20, 15, 75), 280.0, 350.0)
        self.assertTrue(hit)
        self.assertEqual((thr, turn), (0, 0))
        thr2, turn2, hit2 = sonar_forward_gate(Command(20, 15, 75), 350.0, 350.0)
        self.assertFalse(hit2)
        self.assertEqual((thr2, turn2), (20, 15))

    def test_iou_lock_and_clipping_and_pd_and_velocity(self):
        p = Params()
        tr = Tracker(p)
        b0 = Box(x=260, y=140, w=80, h=180, score=0.9)
        tr.update(1000.0, [b0])
        b_big = Box(x=40, y=100, w=120, h=240, score=0.95)
        b0_next = Box(x=270, y=142, w=80, h=180, score=0.88)
        _, dec = tr.update(1100.0, [b_big, b0_next])
        self.assertTrue(dec.track_locked)
        self.assertEqual(dec.selected_index, 1)

        # BottomClipped / TopClipped 绕过 VETO
        tr_clip = Tracker(p)
        tr_clip.pitch = 75
        cmd_b, dec_b = tr_clip.update(1000.0, [Box(x=280, y=340, w=80, h=138, score=0.9)])
        self.assertTrue(dec_b.bottom_clipped)
        self.assertEqual(dec_b.state, "TRACK")
        self.assertGreater(cmd_b.throttle, 0)

        # PD 阻尼减小收敛中目标转向
        tr_pd = Tracker(Params(turn_gain=40.0, turn_kd=10.0))
        tr_p = Tracker(Params(turn_gain=40.0, turn_kd=0.0))
        b1, b2 = Box(x=460, y=140, w=80, h=180, score=0.9), Box(x=390, y=140, w=80, h=180, score=0.9)
        tr_pd.update(1000.0, [b1])
        tr_p.update(1000.0, [b1])
        cmd_pd, dec_pd = tr_pd.update(1100.0, [b2])
        cmd_p, _ = tr_p.update(1100.0, [b2])
        self.assertLess(dec_pd.turn_d, 0.0)
        self.assertLess(cmd_pd.turn, cmd_p.turn)

    def test_stale_camera_freeze_recovers_to_return_and_live_bridge(self):
        w = SimWorld("circle")
        for _ in range(15):
            w.step(0.05)
        w.toggle_camera_freeze()
        for _ in range(25):
            w.step(0.05)
        self.assertEqual(w.decision.state, "REACQUIRE")
        self.assertEqual((w.cmd.throttle, w.cmd.turn), (0, 0))
        for _ in range(45):
            w.step(0.05)
        self.assertEqual(w.decision.state, "RETURN")
        self.assertEqual(w.car.pitch_deg, 75)

        w.reset("live")
        frame = {
            "frame_w": 640, "frame_h": 480, "fps": 15.0, "infer_ms": 20.0,
            "cmd": {"throttle": 18, "turn": 12, "pitch": 75, "yaw": 96, "yaw_set": True},
            "decision": {
                "state": "TRACK", "mode": "cascade", "has_selected": True, "selected_index": 0,
                "selected": {"x": 310, "y": 130, "w": 85, "h": 190, "score": 0.91},
                "track_locked": True, "box_dist_mm": 2400.0,
            },
            "boxes": [{"x": 310, "y": 130, "w": 85, "h": 190, "score": 0.91}],
            "params": {"cam_height_mm": 200, "person_height_mm": 1700, "vfov_deg": 33.1, "forward_pitch": 75},
        }
        w.apply_bridge_frame(frame, 0.05)
        self.assertEqual((w.car.pitch_deg, w.car.yaw_deg), (75, 96))
        self.assertEqual(len(w.people), 1)
        self.assertGreater(w.people[0].x, 1.5)


if __name__ == "__main__":
    unittest.main()
