import sys
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
from event_fusion import EventFusion


class FakeEventWorker:
    def __init__(self, events, received_ns, info=None):
        self.events = events
        self.received_ns = received_ns
        self._info = {"connected": True, "event_clock_offset_ns": 1_000_000_000,
                      "clock_sync": "软件到达时钟对时"}
        if info:
            self._info.update(info)

    def info(self):
        return dict(self._info)

    def latest_events(self):
        return self.events, self.received_ns


def events(rows):
    return np.array(rows, dtype=[("t", "i8"), ("x", "i2"), ("y", "i2"), ("p", "i1")])


class EventFusionTest(unittest.TestCase):
    def test_accumulates_events_on_host_time_axis(self):
        worker = FakeEventWorker(events([(1_000_000, 10, 20, 1), (1_001_000, 12, 22, 0)]), 2_001_000_000)
        fusion = EventFusion(worker, {"min_events": 1, "max_sync_error_s": .02})
        state = fusion.observe(2.001)
        self.assertEqual(state["mode"], "fused")
        self.assertEqual(state["event_count"], 2)
        self.assertEqual(state["centroid_px"], [11.0, 21.0])

    def test_reports_rgb_only_when_window_has_no_events(self):
        worker = FakeEventWorker(events([(1_000_000, 10, 20, 1)]), 2_001_000_000)
        fusion = EventFusion(worker, {"min_events": 1})
        state = fusion.observe(2.100)
        self.assertEqual(state["mode"], "rgb_only")
        self.assertEqual(state["event_count"], 0)

    def test_missing_worker_is_unavailable(self):
        state = EventFusion(None).observe(1.0)
        self.assertEqual(state["mode"], "unavailable")


if __name__ == "__main__":
    unittest.main()
