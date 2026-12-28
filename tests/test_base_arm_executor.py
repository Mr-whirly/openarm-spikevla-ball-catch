import os
import json
from pathlib import Path
import subprocess
import sys
import time
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))

from base_arm_executor import BaseArmExecutor
from base_arm_executor import docker_command
from joint_control import IMAGE


class ExecutorInputs(unittest.TestCase):
    def test_invalid_pose_never_starts_driver(self):
        arm = BaseArmExecutor("hardware")
        with patch("base_arm_executor.check_interface") as check:
            for q in ([0.]*6, [False]*7, [float("nan")]*7):
                with self.assertRaises(ValueError):
                    arm.start(q)
            check.assert_not_called()

    def test_stale_telemetry_is_not_published(self):
        arm = BaseArmExecutor("mock")
        arm.last_report = time.monotonic()
        arm.state.update(fresh=True, motors=[{"id": 1, "stamp_s": time.time()-.5},
                                             {"id": 2, "stamp_s": time.time()}])
        self.assertEqual([m["id"] for m in arm.snapshot()["motors"]], [2])
        arm.last_report -= 1.
        self.assertEqual(arm.snapshot()["motors"], [])


@unittest.skipUnless(os.environ.get("OPENARM_BASE_ROS_TEST") == "1", "opt-in: isolated Docker ROS2 mock")
class IsolatedROS(unittest.TestCase):
    """Uses the same launch and action path with network disabled and mock_components."""

    def setUp(self):
        self.arm = BaseArmExecutor("mock")

    def tearDown(self):
        try:
            self.arm.stop()
        except RuntimeError:
            if self.arm.snapshot()["phase"] != "fault":
                raise

    def wait_phase(self, desired, timeout=25):
        deadline = time.monotonic()+timeout
        while time.monotonic() < deadline:
            state = self.arm.snapshot()
            if state["phase"] == desired:
                return state
            if state["phase"] == "fault":
                self.fail(state["note"])
            time.sleep(.01)
        self.fail(self.arm.snapshot())

    def ready(self):
        self.arm.start([0.]*7)
        q = self.wait_phase("ready")["q_rad"]
        self.assertEqual(q, [0.]*7)

    def trajectory(self, lead=.15, duration=.5):
        t = time.monotonic()+lead
        self.arm.submit({"joint_trajectory": [
            {"q_rad": [0.]*7, "t_s": t},
            {"q_rad": [0., 0., 0., .1, 0., 0., 0.], "t_s": t+duration}
        ]}, .06, .02)

    def test_deadline_and_feedback(self):
        self.ready()
        self.arm.claim_gripper()
        self.assertTrue(self.arm.snapshot()["gripper_claimed"])
        self.trajectory()
        self.assertAlmostEqual(self.wait_phase("succeeded")["q_rad"][3], .1, delta=.02)

    def test_past_timestamp_rejected(self):
        self.ready()
        self.trajectory(lead=-.1)
        self.assertIn("首点已过期", self.wait_phase("fault")["note"])

    def test_cancel_running_action(self):
        self.ready()
        self.trajectory(lead=.05, duration=2.)
        self.wait_phase("executing")
        time.sleep(.25)
        self.arm.cancel()
        self.wait_phase("cancelled")
        time.sleep(.1)
        held = self.arm.snapshot()["q_rad"][3]
        time.sleep(.25)
        self.assertLess(held, .05)
        self.assertAlmostEqual(self.arm.snapshot()["q_rad"][3], held, delta=.003)

    def test_halted_host_watchdog(self):
        self.ready()
        with patch.object(self.arm, "_send") as send:
            self.wait_phase("stopped", timeout=18)
            self.assertTrue(send.called)

    def test_production_model_only_exposes_right_arm(self):
        path = ROOT/"scripts/base_right.launch.py"
        # Expand the hardware description only. The container has no hardware/network access.
        program = (
            "import json,runpy,xml.etree.ElementTree as E; "
            "robot=E.fromstring(runpy.run_path('/model.py')['right_model'](False,[0.]*7)); "
            "print(json.dumps([[s.get('name'),s.findtext('hardware/plugin'),"
            "[j.get('name') for j in s.findall('joint')]] for s in robot.findall('ros2_control')]))"
        )
        result = subprocess.check_output(docker_command([
            "run", "--rm", "--pull=never", "--network", "none", "--cap-drop", "ALL",
            "-v", f"{path}:/model.py:ro", IMAGE, "python3", "-c", program]), text=True, timeout=15)
        self.assertEqual(json.loads(result), [["openarm_right_hardware_interface", "openarm_hardware/OpenArmHW",
                                                [f"openarm_right_joint{i}" for i in range(1, 8)]]])


if __name__ == "__main__":
    unittest.main()
