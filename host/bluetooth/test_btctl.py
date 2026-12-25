"""btctl.py 无硬件单元测试（Protocol v2）。"""
import unittest

import btctl


class BtctlTest(unittest.TestCase):
    def test_normalize_mac(self):
        self.assertEqual(btctl.normalize_mac("aa:bb:cc:dd:ee:ff"), "AA:BB:CC:DD:EE:FF")
        with self.assertRaises(Exception):
            btctl.normalize_mac("AA:BB:CC:DD:EE")

    def test_rfcomm_plan_order(self):
        plan = btctl.rfcomm_plan("AA:BB:CC:DD:EE:FF", device=0, channel=1)
        self.assertEqual(plan[0], ["rfcomm", "release", "0"])
        self.assertEqual(plan[1], ["rfcomm", "bind", "0", "AA:BB:CC:DD:EE:FF", "1"])
        self.assertEqual(btctl.format_command(plan[1]), "rfcomm bind 0 AA:BB:CC:DD:EE:FF 1")

    def test_unbind_plan(self):
        self.assertEqual(btctl.rfcomm_unbind_plan(0), [["rfcomm", "release", "0"]])
        with self.assertRaises(ValueError):
            btctl.rfcomm_plan("AA:BB:CC:DD:EE:FF", channel=0)

    def test_desktop_protocol_v2_available(self):
        proto = btctl.load_protocol()
        self.assertEqual(proto.VERSION, 2)
        self.assertEqual(proto.CMD_SYSTEM_SET_READY, 0x11)
        self.assertEqual(proto.CMD_SYSTEM_SET_TELEMETRY, 0x12)
        self.assertEqual(proto.crc8(b"123456789"), 0xF4)

    def test_self_test_passes(self):
        self.assertEqual(btctl.main(["--self-test"]), 0)


if __name__ == "__main__":
    unittest.main()
