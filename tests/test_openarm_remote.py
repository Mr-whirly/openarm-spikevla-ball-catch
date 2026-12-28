"""Jetson observer tests with synthetic ROS values, CAN replies and camera frames."""
import base64
from pathlib import Path
import struct
import sys
from types import SimpleNamespace
import time
import unittest
from unittest.mock import MagicMock, patch

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import jetson_observer as jetson
import openarm_remote as remote
import openarm_ui_server as ui


class RemoteTest(unittest.TestCase):
    def setUp(self):
        self.state = SimpleNamespace(valid=[True]*16, age_ns=[1]*16,
                                     position=list(range(16)), velocity=[0.]*16, effort=[0.]*16)
        self.now = time.monotonic_ns()
        self.codes = {name:{i:(self.now,0,30,29) for i in range(1,9)} for name in ("can1","can2")}
        self.worker = remote.JetsonObserver()

    def publish(self):
        self.worker.consume(dict(sent_ns=self.now, phase="monitor_only",enabled=False,
            buses=jetson.telemetry(self.state,self.codes,self.now)))
        return self.worker.sample()

    def test_jetson_order_and_freshness(self):
        self.assertFalse(self.worker.sample()["can1"]["up"])
        result = self.publish()
        self.assertEqual(result["can2"]["motors"][0]["position_rad"],0)
        self.assertEqual(result["can1"]["motors"][0]["position_rad"],8)
        self.worker.last_sample -= 1
        self.assertFalse(self.worker.sample()["can1"]["up"])

    def test_passive_status_no_send_or_parameter_as_feedback(self):
        wire = MagicMock()
        def packet(address,data):
            return struct.pack("=IB3x8s",address,8,bytes.fromhex(data))
        wire.recv.side_effect=[packet(0x11,"0100331500004841"),packet(0x12,"0180008008002020"),
                               packet(0x18,"e880008008002020"),BlockingIOError()]
        cache={}
        jetson.status_frames(wire,cache)
        self.assertEqual(list(cache),[8])
        self.assertEqual(cache[8][1],14)
        wire.send.assert_not_called()

    def test_invalid_joint_and_stale_status_are_hidden(self):
        self.state.valid[0] = False
        self.state.age_ns[1] = 300_000_000
        self.codes['can2'][3] = (self.now-500_000_000,0,30,30)
        self.assertEqual([m['id'] for m in self.publish()['can2']['motors']],list(range(4,9)))

    def test_fault_visible_even_when_driver_suppresses_position(self):
        self.state.valid[0]=False
        self.codes['can2'][1]=(self.now,14,30,29)
        m=self.publish()['can2']['motors'][0]
        self.assertEqual(m["status"],"OVERLOAD")
        self.assertTrue(m["fault"])
        self.assertNotIn("position_rad",m)

    def test_no_local_takeover_and_real_bus_names(self):
        cameras = {name: MagicMock() for name in ("evk4","left","fixed1","fixed2")}
        for cam in cameras.values():
            cam.info.return_value = {"connected": False}
        cameras["right"] = self.worker
        result = self.publish()
        with patch.object(ui,"start_cameras",return_value=cameras), patch.object(ui,"ModelRenderer"), \
                patch.object(ui.DashboardState,"_poll_can_once") as local:
            dash = ui.DashboardState(live_can=True,remote=True)
            try:
                with dash.lock:
                    dash.can=result
                snap=dash.snapshot()
                self.assertTrue(snap["safety"]["read_only"])
                self.assertFalse(snap["control"]["live_can"])
                self.assertFalse(dash.live_base.live_can)
                self.assertEqual(snap["arms"]["right"]["interface"],"can2")
                self.assertTrue(snap["arms"]["right"]["connected"])
                self.assertEqual(snap["arms"]["left"]["joints"][0]["position_rad"],8)
                local.assert_not_called()
            finally:
                dash.monitor_stop.set()
                dash.monitor.join(2)

    def test_wrist_rotation_only_in_preview(self):
        raw=np.zeros((32,48,3),np.uint8)
        raw[:16]=240
        jpeg=cv2.imencode(".jpg",raw)[1].tobytes()
        msg=dict(sent_ns=self.now,jpeg=base64.b64encode(jpeg).decode(),speed=480,seq=1,
                 camera_ns=self.now,device_ts=33)
        self.worker.consume(msg)
        self.assertTrue(self.worker.info()["connected"])
        self.assertGreater(self.worker.latest_rgb()[0][0].mean(),200)
        preview=cv2.imdecode(np.frombuffer(self.worker.jpeg(),np.uint8),cv2.IMREAD_COLOR)
        self.assertLess(preview[0].mean(),20)
        self.worker.consume(dict(msg,sent_ns=self.now-900_000_000,seq=2))
        self.assertEqual(self.worker.info()["sequence"],1)
