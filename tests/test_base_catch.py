"""Regression checks for causal stereo and the R680 joint-space shadow planner."""
import os
from pathlib import Path
import sys
import unittest

import importlib.util
ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT/"src"),str(ROOT/"sources/taucatch")]
os.environ.setdefault("MUJOCO_GL","egl")
DEPS = all(importlib.util.find_spec(pkg) is not None for pkg in ("numpy","cv2","mujoco"))


@unittest.skipUnless(DEPS,"OpenCV, NumPy and MuJoCo required")
class BaseTests(unittest.TestCase):
    def setUp(self):
        import cv2
        import numpy as np
        from openarm_ball_catch.base_vision import Camera, StereoFlight
        self.np, self.cv2 = np, cv2
        cameras = []
        for translation in ([0,0,0],[-.24,0,0]):
            cameras.append(Camera.from_dict(dict(K=[[300,0,160],[0,300,120],[0,0,1]],
                dist=[0.]*5,R=np.eye(3).tolist(),t=translation,size=[320,240])))
        self.track = StereoFlight(cameras)

    def pair(self, t):
        np, cv2 = self.np, self.cv2
        position = np.array([.30-1.25*t,.02,1.45+1.15*t-.5*9.81*t*t])
        frames = []
        for camera in self.track.cameras:
            projected = camera.K @ (camera.R @ position+camera.t)
            frame = np.zeros((240,320,3),np.uint8)
            centre = np.rint(projected[:2]/projected[2]).astype(int)
            cv2.circle(frame,tuple(centre),5,(0,140,255),-1)
            frames.append(frame)
        return frames, position

    def test_calibrated_ball_measurements_and_stale_rejection(self):
        for i in range(12):
            t = i*.01
            frames, position = self.pair(t)
            point = self.track.observe([t,t],frames)
            self.assertLess(self.np.linalg.norm(point-position),.032)
        estimate = self.track.state(t)
        self.assertAlmostEqual(estimate[1][0], -1.25,delta=.13)
        self.assertIsNone(self.track.state(t+.10))

    def test_static_ball_does_not_create_flight(self):
        frames, _ = self.pair(0)
        for i in range(25):
            t = i*.01
            self.track.observe((t,t),frames)
            self.assertIsNone(self.track.state(t))

    def test_reject_skew_ambiguous_ball_and_out_of_order(self):
        frames,_ = self.pair(.02)
        self.assertIsNone(self.track.observe([.02,.03],frames))
        self.cv2.circle(frames[0],(24,40),4,(0,140,255),-1)
        self.assertIsNone(self.track.observe([.04,.04],frames))
        with self.assertRaises(ValueError):
            self.track.observe([.03,.05],frames)
        self.assertEqual(self.track.accepted,0)

    def test_right_arm_plan_and_speed_gate(self):
        from openarm_ball_catch.base_replay import ShadowArm
        arm = ShadowArm(ROOT/"assets/r680_v2_visual.zip",dict(plane_x_m=.4,lift_m=0.,
            tcp_in_ee_m=[0,0,-.14],ready_q_rad=[1.6,.6,-.7,1.3,-.7,.33,.44],
            joint_speed_rad_s=[3]*7,joint_accel_rad_s2=[30]*7,close_lead_s=.07,command_latency_s=.012))
        goal = arm.set_pose(arm.ready).copy()+[0,.015,0]
        arm.plane = goal[0]
        v = self.np.array([-2.,0.,1.])
        p = goal - .4*v - .5*self.np.array([0.,0.,-9.81])*.4**2
        plan = arm.intercept(1.,p,v)
        self.assertIsNotNone(plan)
        self.assertAlmostEqual(plan['intercept_s'],1.4)
        self.assertAlmostEqual(plan['close_command_s'],1.318)
        self.assertLess(self.np.linalg.norm(arm.set_pose(plan["joint_trajectory"][-1]["q_rad"])-goal),.005)
        arm.speed[:] = .0001
        self.assertIsNone(arm.intercept(1.,p,v))
        self.assertIsNone(arm.intercept(1.,p,-v))
