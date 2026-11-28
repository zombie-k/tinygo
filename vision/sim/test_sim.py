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
        self.assertFalse(dec.dist_disagree)
        self.assertGreater(cmd.throttle, 0)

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
            "CamHeightMM:    240",
            "TorsoCenterMM:  880",
            "VFOVDeg:        65.0",
            "MaxThrottle: 22",
            "LevelPitch:     90",
        ):
            self.assertIn(expected, snippet)

if __name__ == "__main__":
    unittest.main()
