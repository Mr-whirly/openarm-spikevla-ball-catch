import json
from pathlib import Path
import sys
import tempfile
import time
import unittest
from unittest.mock import patch

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
from base_stereo_capture import ROLES, StereoCalibrationCapture
from experiment_cameras import BOOT_ID, RGBWorker


class StereoCalibrationTest(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.cams = {r: RGBWorker(r, {"device": "/dev/fake-" + r}) for r in ROLES}
        self.capture = StereoCalibrationCapture(self.root, self.cams)
        self.image = np.arange(16*12*3, dtype=np.uint8).reshape(12,16,3)
        for role in ROLES:
            self.publish(role, 1.)

    def publish(self, role, stamp):
        ns = time.monotonic_ns()
        self.cams[role].publish(self.image, b"jpeg", ns, 0, driver_timestamp_s=stamp)
        return ns

    def finish(self):
        self.capture.stop()
        end = time.monotonic() + 3
        while time.monotonic() < end:
            state = self.capture.snapshot()
            if not state["active"]:
                return state
            time.sleep(.005)
        self.fail("capture did not finalize")

    def test_two_workers_save_native_frames_and_exact_metadata(self):
        self.capture.start()
        with self.assertRaisesRegex(ValueError, "正在进行"):
            self.capture.start()
        expected = {}
        for index in range(3):
            for role in ROLES:
                stamp = 10. + index + int(role[-1]) * .1
                ns = self.publish(role, stamp)
                expected[role,index+2] = (stamp, ns)
        result = self.finish()
        self.assertEqual(result["phase"], "complete", result)
        self.assertEqual(result["frames"], {"fixed1":3, "fixed2":3})
        dest = self.root/result["directory"]
        rows = [json.loads(line) for line in (dest/"frames.jsonl").read_text().splitlines()]
        self.assertEqual(len(rows), 6)
        for row in rows:
            role = row["role"]
            self.assertEqual(expected.pop((role,row["frame_number"])),
                             (row["driver_timestamp_s"],row["received_monotonic_ns"]))
            self.assertEqual(row["boot_id"], BOOT_ID)
            self.assertEqual(row["stream_id"], self.cams[role].info()["stream_id"])
            self.assertIsNotNone(row["stream_id"])
            np.testing.assert_array_equal(cv2.imread(str(dest/row["image"])), self.image)
        self.assertEqual(json.loads((dest/"capture.json").read_text()), result)
        self.assertFalse(expected)

    def test_missing_binding_and_reconnect(self):
        with self.assertRaises(ValueError):
            self.capture.start(11)
        self.cams["fixed2"].offline("unplugged")
        with self.assertRaisesRegex(ValueError, "fixed2"):
            self.capture.start()
        self.assertIsNone(self.cams["fixed1"].capture_sink)
        self.publish("fixed2", 1.5)
        self.capture.start()
        self.publish("fixed1", 0.5)
        state = self.finish()
        self.assertEqual(state["phase"], "failed")
        self.assertIn("重连", state["message"])
        for role in ROLES:
            self.assertIsNone(self.cams[role].capture_sink)

    def test_self_stops_at_deadline_and_disk_bound(self):
        self.capture.start(duration_s=.08)
        for role in ROLES:
            self.publish(role, 2.)
        deadline = time.monotonic() + 2
        while self.capture.snapshot()["active"] and time.monotonic() < deadline:
            time.sleep(.01)
        self.assertEqual(self.capture.snapshot()["phase"], "complete")
        with patch("base_stereo_capture.MAX_CAPTURE_BYTES", 64):
            self.capture.start()
            for role in ROLES:
                self.publish(role, 3.)
            state = self.finish()
        self.assertEqual(state["phase"], "limited")
        self.assertEqual(state["bytes"], 0)
        self.assertFalse(list((self.root/state["directory"]).rglob("*.png")))


if __name__ == "__main__":
    unittest.main()
