from pathlib import Path
import struct
import sys
from tempfile import TemporaryDirectory
import time
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from experiment_cameras import EVK4Worker, Preview, load_event_hal, profiles


class Image:
    shape = (480, 848, 3)


class CameraRoleTest(unittest.TestCase):
    def test_binding_same_physical_node_twice_is_rejected(self):
        with patch.dict("os.environ", OPENARM_FIXED1_CAMERA="/dev/video9", OPENARM_FIXED2_CAMERA="/dev/video9"):
            with self.assertRaisesRegex(ValueError, "同一视频节点"):
                profiles()

    def test_preview_and_raw_sample_share_capture_but_not_preview_rate(self):
        worker = Preview("fixed1", "/dev/fake")
        first = time.monotonic_ns()
        worker.publish(Image(), b"jpeg", first, 500)
        latest = Image()
        worker.publish(latest, None, first + 1, 512)
        self.assertEqual(worker.jpeg(), b"jpeg")
        self.assertEqual(worker.latest_rgb(), (latest, first + 1))
        state = worker.info()
        self.assertTrue(state["connected"])
        self.assertEqual((state["frames"], state["last_frame_ms"]), (2, 512))
        self.assertEqual(state["clock_sync"], "uncalibrated")
        worker.offline("断开")
        self.assertIsNone(worker.jpeg())
        self.assertIsNone(worker.latest_rgb())

    def test_vendor_hal_decodes_raw_coordinates_and_device_time(self):
        try:
            discovery = load_event_hal()
            import cv2
            import numpy as np
        except (OSError, ImportError) as exc:
            self.skipTest(str(exc))
        header = (b"% evt 2.0\n% format EVT2;width=1280;height=720\n"
                  b"% integrator_name Prophesee\n% plugin_name hal_plugin_prophesee\n% end\n")
        records = b"".join(struct.pack("<II", 0x80000000 | high, 0x10000000 | (5 << 11) | 6 | (3 << 22))
                           for high in range(125))
        with TemporaryDirectory() as directory:
            path = Path(directory) / "fixture.raw"
            path.write_bytes(header + records)
            worker = EVK4Worker("")
            device = discovery.open_raw_file(str(path))
            worker.stream_device(device)
            events, _ = worker.latest_events()
            self.assertEqual((int(events["x"][0]), int(events["y"][0]), int(events["p"][0])), (5, 6, 1))
            self.assertEqual(int(events["t"][-1]), 7939)
            view = cv2.imdecode(np.frombuffer(worker.jpeg(), dtype=np.uint8), cv2.IMREAD_GRAYSCALE)
            self.assertEqual(view.shape, (720, 1280))

    def test_stale_and_event_samples_do_not_become_rgb(self):
        worker = Preview("evk4", "serial")
        events = object()
        stamp = time.monotonic_ns()
        worker.publish(Image(), b"event preview", stamp, 100, events=events)
        self.assertEqual(worker.latest_events(), (events, stamp))
        self.assertIsNone(worker.latest_rgb())
        with patch("experiment_cameras.time.monotonic_ns", return_value=stamp + 3_000_000_000):
            self.assertFalse(worker.info()["connected"])
            self.assertIsNone(worker.jpeg())
            self.assertIsNone(worker.latest_events())


if __name__ == "__main__":
    unittest.main()
