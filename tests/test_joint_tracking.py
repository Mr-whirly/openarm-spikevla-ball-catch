"""Run in the workbench ROS image to exercise its control tick with injected feedback."""
import sys
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
try:
    import rclpy
except ModuleNotFoundError:
    rclpy = None
else:
    from rclpy.clock import Clock
    from joint_control_worker import MAX_LEAD, PERIOD, Session, next_reference


@unittest.skipUnless(rclpy, "requires the ROS workbench image")
class Tracking(unittest.TestCase):
    def setUp(self):
        node = Mock()
        node.get_clock.return_value = Clock()
        session = Session(node, "mock", [], {"left": {}, "right": {}})
        session.q = [0.0] * 14
        session.hold("active", "")
        session.ready = lambda: True
        self.session = session

    def tick(self, i):
        self.session.last_beat = i * PERIOD
        with patch("joint_control_worker.time.monotonic", return_value=i * PERIOD):
            self.session.tick()

    def test_bounded_ramp_and_reversal(self):
        for sign in (-1, 1):
            q = 0
            for _ in range(200):
                q = next_reference(q, sign, 0)
            self.assertLessEqual(abs(q), MAX_LEAD)
            self.assertLess(abs(next_reference(q, -sign, 0)), abs(q))

    def test_stall_withdraws_one_axis_without_ending_manual_control(self):
        self.session.goal[0] = -2.537
        self.session.goal[1] = 0.2
        for i in range(100):
            self.session.q[1] = self.session.ref[1]
            self.tick(i)
        fault = self.session.tracking_fault
        self.assertEqual(self.session.phase, "active")
        self.assertEqual((fault["goal"], fault["measured"]), (-2.537, 0))
        self.assertGreaterEqual(abs(fault["reference"]), 0.06)
        self.assertLessEqual(abs(fault["reference"]), MAX_LEAD)
        self.assertEqual(self.session.ref[:2], [0.0, 0.2])
        self.session.bounds = [[-3, 3]] * 14
        self.session.command({"op":"joint", "index":0, "rad":0.02})
        self.assertEqual(self.session.goal[0], 0.02)
        self.assertIsNone(self.session.tracking_fault)

    def test_slow_return_continues_while_encoders_advance(self):
        self.session.bounds = [[-3, 3]] * 14
        self.session.q[0] = 0.22
        self.session.home = [0.0] * 14
        with patch("joint_control_worker.time.monotonic", return_value=0):
            self.session.command({"op":"return"})
        for i in range(450):
            self.session.q[0] = max(0, 0.22 - i*0.00055)
            self.tick(i)
        self.assertEqual(self.session.phase, "parked")

    def test_hard_guard_and_normal_motion(self):
        self.session.goal[0] = -0.3
        for i in range(100):
            self.session.q = self.session.ref.copy()
            self.tick(i)
        self.assertEqual(self.session.phase, "active")
        self.assertEqual(self.session.ref[0], -0.3)
        self.session.q[3] += 0.121
        self.tick(100)
        self.assertEqual(self.session.phase, "fault")
        self.assertEqual(self.session.tracking_fault["joint"], "openarm_left_joint4")


if __name__ == "__main__":
    unittest.main()
