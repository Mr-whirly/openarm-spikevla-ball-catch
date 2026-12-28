"""The HTTP control preflight must only accept measured, stationary arm joints."""
import copy
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from joint_control import load_gripper_points, measured_home, save_gripper_points


class TestGripperCalibration(unittest.TestCase):
    def test_saved_endpoints_survive_restart_and_preserve_can_mapping(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "gripper_positions.json"
            self.assertEqual(load_gripper_points(path), {"left": {}, "right": {}})
            points = {"left": {"open": 1.5, "close": 0.01},
                      "right": {"open": -1.47, "close": 0.08}}
            save_gripper_points(path, points)
            self.assertEqual(load_gripper_points(path), points)
            points["right"].pop("open")
            save_gripper_points(path, points)
            self.assertEqual(load_gripper_points(path), points)


class TestHomeMeasurement(unittest.TestCase):
    def setUp(self):
        self.limits = [(-1, 1)] * 14
        entry = {"up": True, "source": "live read-only 0xCC", "updated_ms": 10000,
                 "motors": [dict(id=i, status_code=0, routing_verified=True, scale_verified=True,
                                 position_rad=i/10, velocity_rad_s=0) for i in range(1, 8)]}
        self.frames = {bus: copy.deepcopy(entry) for bus in ("can0", "can1")}

    def read(self):
        return measured_home(self.frames, 10100, self.limits)

    def test_physical_order_and_gripper_exclusion(self):
        self.frames["can1"]["motors"][0]["position_rad"] = -0.2
        self.frames["can0"]["motors"].append(dict(id=8, status_code=0))
        pose = self.read()
        self.assertEqual((len(pose), pose[0], pose[7]), (14, 0.1, -0.2))

    def test_zero_boundary_accepts_only_nearest_encoder_code(self):
        self.limits[3] = (0, 2.4435)
        joint = self.frames["can0"]["motors"][3]
        joint["position_rad"] = -0.0001907377737087046
        self.assertEqual(self.read()[3], 0)
        self.assertLess(joint["position_rad"], 0)
        joint["position_rad"] *= 3
        with self.assertRaises(ValueError):
            self.read()

    def test_rejects_unusable_motor_states(self):
        motor = self.frames["can1"]["motors"][2]
        for key, value in (("position_rad", 2), ("position_rad", float("nan")), ("velocity_rad_s", 1),
                           ("status_code", 1), ("routing_verified", False), ("scale_verified", False)):
            with self.subTest(key=key):
                original = motor[key]
                motor[key] = value
                with self.assertRaises(ValueError):
                    self.read()
                motor[key] = original

    def test_rejects_recorded_or_stale_feedback(self):
        self.frames["can0"]["source"] = "last measured report"
        with self.assertRaises(ValueError):
            self.read()
        self.frames["can0"].update(source="live read-only 0xCC", updated_ms=0)
        with self.assertRaises(ValueError):
            self.read()
