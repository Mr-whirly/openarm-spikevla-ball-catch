import importlib.util
import json
import os
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
os.environ.setdefault("MUJOCO_GL", "egl")
DEPS = all(importlib.util.find_spec(n) for n in ("numpy","cv2","mujoco"))


@unittest.skipUnless(DEPS, "requires workbench vision dependencies")
class LiveStereoTest(unittest.TestCase):
    def setUp(self):
        import numpy as np
        from experiment_cameras import RGBWorker, BOOT_ID
        from base_live_vision import LiveStereoPlanner, FIXED
        self.names = FIXED
        self.np = np
        self.base = 9000.
        self.rig = json.loads((ROOT/"configs/base_live_vision.example.json").read_text())
        self.rig.update(source="physical",calibration_id="fixture")
        self.rig["planning"] = dict(plane_x_m=.45,lift_m=0.,tcp_in_ee_m=[0,0,-.14],
                                     ready_q_rad=[1.6,.6,-.7,1.3,-.7,.33,.44],
                                     joint_speed_rad_s=[3]*7,joint_accel_rad_s2=[30]*7,
                                     close_lead_s=.07,command_latency_s=.020)
        self.rig["exposure_sync"].update(boot_id=BOOT_ID, valid_until_monotonic_s=self.base+3)
        self.workers = {}
        self.black = np.zeros((240,320,3),dtype=np.uint8)
        for i,k in enumerate(FIXED):
            path = "/dev/v4l/by-id/test-"+k
            worker = RGBWorker(k, {"device":path})
            worker.publish(self.black, b"x", int(self.base*1e9), 0, driver_timestamp_s=10.)
            self.workers[k] = worker
            self.rig["cameras"][k] = dict(device=path,size=[320,240],K=[[300,0,160],[0,300,120],[0,0,1]],
                                          R=np.eye(3).tolist(),t=[-.7-.40*i,.20,.25],dist=[0.]*5)
            self.rig["exposure_sync"][k].update(stream_id=worker.info()["stream_id"],driver_anchor_s=10.,
                                                 exposure_monotonic_anchor_s=self.base,rate=1.,max_error_s=.0002)
        self.live = LiveStereoPlanner(self.rig, self.workers)
        self.now = patch("base_live_vision.time.monotonic", return_value=self.base+.002).start()
        self.addCleanup(patch.stopall)

    def pair(self, ts, position=None, skew=0.):
        import cv2
        for i,k in enumerate(self.names):
            frame = self.black.copy()
            if position is not None:
                cam=self.live.tracker.cameras[i]
                uv=cam.K @ (cam.R @ position+cam.t)
                cv2.circle(frame, tuple(self.np.rint(uv[:2]/uv[2]).astype(int)), 4,(0,145,255),-1)
            stamp=ts+i*skew
            self.workers[k].publish(frame,b"x",int((self.base+stamp+.001)*1e9),0,driver_timestamp_s=10.+stamp)
        self.now.return_value = self.base+ts+skew+.002

    def test_ready_without_ball_distinct_pair_and_flight_reset(self):
        self.assertTrue(self.live.readiness()[0])
        self.assertIsNone(self.live.poll())
        self.assertEqual(self.live.last_pair_s, self.base)
        self.assertIsNone(self.live.last_ball_s)
        self.live.reset_track()
        self.assertIsNone(self.live.poll())
        self.assertIsNone(self.live.last_pair_s)
        self.pair(.010)
        self.live.observe()
        self.assertAlmostEqual(self.live.last_pair_s,self.base+.010)

    def test_reject_stale_skewed_reconnected_and_expired_input(self):
        self.live.reset_track()
        self.pair(.1,skew=.005)
        self.assertFalse(self.live.readiness()[0])
        self.assertIsNone(self.live.poll())
        self.pair(.2)
        self.now.return_value+=.04
        self.assertFalse(self.live.readiness()[0])
        self.pair(.3)
        self.assertTrue(self.live.readiness()[0])
        self.workers["fixed1"].offline("unplugged")
        self.pair(.4)
        self.assertFalse(self.live.readiness()[0])
        self.now.return_value+=7
        self.assertIn("过期", self.live.readiness()[1])

    def test_driver_reset_and_simulation_calibration_are_rejected(self):
        from base_live_vision import LiveStereoPlanner
        self.pair(.020)
        self.pair(.010)
        self.assertFalse(self.live.readiness()[0])
        self.rig["source"] = "simulation"
        with self.assertRaisesRegex(ValueError, "source=physical"):
            LiveStereoPlanner(self.rig,self.workers)

    def test_clock_fit_checks_independent_trigger(self):
        from fit_base_clocks import fit
        from experiment_cameras import BOOT_ID
        rows=[]
        for role in self.names:
            for j, split in enumerate(("fit", "fit", "check")):
                rows.append(dict(role=role,boot_id=BOOT_ID,stream_id=role,driver_timestamp_s=100+j,
                                 exposure_monotonic_s=self.base-10+j*1.0001,split=split))
        fitted=fit(rows,self.base+2,.0009,.0001)
        self.assertAlmostEqual(fitted["fixed1"]["rate"],1.0001)
        rows[-1]["exposure_monotonic_s"]+=.020
        with self.assertRaisesRegex(ValueError,"residual"):
            fit(rows,self.base+2,.0009,.0001)

    def test_real_clock_plan_with_rendered_or_captured_bgr(self):
        # Same buffer API as the V4L2 worker. Position truth only generates image pixels.
        np = self.np
        goal = self.live.arm.set_pose(self.live.arm.ready).copy()
        self.live.arm.plane = goal[0]
        vel = np.array([-1.5, 0., 1.6])
        gravity = np.array([0.,0.,-9.81])
        start = goal - .3*vel - .5*gravity*.3**2
        plan = None
        for i in range(1,20):
            t=i*.010
            self.pair(t,start+t*vel+.5*gravity*t**2)
            plan = self.live.poll()
            if plan:
                break
        self.assertIsNotNone(plan)
        self.assertGreater(plan["joint_trajectory"][0]["t_s"],self.now.return_value)
        self.assertLess(plan["close_command_s"],plan["intercept_s"])
        self.assertAlmostEqual(plan["intercept_s"]-plan["close_command_s"],self.live.arm.lead)
        self.assertAlmostEqual(plan["arm_arrival_s"],plan["close_command_s"])
        self.assertLess(abs(plan["intercept_s"] - (self.base+.3)),.04)
        miss, dt = self.live.intercept_error(plan)
        self.assertAlmostEqual(miss,0,places=6)
        # Newer NumPy/OpenCV combinations can retain a float32 timestamp through
        # the triangulation path. One millisecond is below the planner's 35 ms
        # freshness window and is the appropriate numerical tolerance here.
        self.assertLessEqual(abs(float(dt)), 1e-3)
        altered = dict(plan, target_in_base_m=np.array(plan["target_in_base_m"])+[0,.010,0],
                       intercept_s=plan["intercept_s"]+.015)
        miss, dt = self.live.intercept_error(altered)
        self.assertAlmostEqual(miss,.010,places=6)
        self.assertAlmostEqual(dt,.015,places=6)
        self.now.return_value+=.04
        self.assertIsNone(self.live.intercept_error(plan))

if __name__=="__main__":
    unittest.main()
