import importlib.util
from pathlib import Path
import sys
import unittest


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
from openarm_ui_server import MODEL_XML, VISUAL_BUNDLE
from workbench_model import ModelRenderer


@unittest.skipUnless(importlib.util.find_spec("mujoco") and importlib.util.find_spec("cv2"),
                     "requires the workbench rendering environment")
class WorkbenchModelTest(unittest.TestCase):
    def test_r680_binds_by_name_with_lift_and_wheel_joints_present(self):
        renderer = ModelRenderer(MODEL_XML, VISUAL_BUNDLE)
        self.assertTrue(renderer.assembled, renderer.load_error)
        self.assertFalse(renderer.error)

        def position(name):
            joint = renderer.joint_id(name)
            return renderer.data.qpos[renderer.model.jnt_qposadr[joint]]

        for finger in (1, 2):
            self.assertAlmostEqual(position(f"openarm_right_finger_joint{finger}"), -0.05)
        renderer.apply_feedback({
            "can0": {"motors": [{"id": 1, "position_rad": 0.4}, {"id": 8, "position_rad": 0.5}]},
            "can1": {"motors": [{"id": 7, "position_rad": -0.7}, {"id": 8, "position_rad": -0.15}]},
        }, {"left": {"close": 0.0, "open": 1.0}, "right": {"close": 0.1, "open": -0.4}})

        self.assertAlmostEqual(position("openarm_left_joint1"), 0.4)
        self.assertAlmostEqual(position("openarm_right_joint7"), -0.7)
        self.assertAlmostEqual(position("openarm_right_joint1"), 0.0)
        for finger in (1, 2):
            self.assertAlmostEqual(position(f"openarm_left_finger_joint{finger}"), 0.3927)
            self.assertAlmostEqual(position(f"openarm_right_finger_joint{finger}"), -0.4177)
        for name in ("lift_joint", "front_wheel_joint", "rear_left_wheel_joint", "rear_right_wheel_joint"):
            self.assertAlmostEqual(position(name), 0.0)

        renderer.apply_feedback({}, {})
        self.assertAlmostEqual(position("openarm_left_joint1"), 0.4)


if __name__ == "__main__":
    unittest.main()
