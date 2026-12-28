"""Relative synchronization only. Synthetic tests do not access cameras or motors."""
import sys
import unittest
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from calibrate_rgb_time import estimate, light_center, angle
from openarm_ball_catch.stereo_time import IDENTITY, aligned_samples, check_identity


class TimingTests(unittest.TestCase):
    def test_offset_sign_and_spatial_bias(self):
        a = np.arange(380)/90+100.
        b = a+.004
        def trace(t):
            return 120*np.sin(t*6.8)+15*np.cos(t*15)
        for shift in (.0022,-.00033,.009):
            self.assertAlmostEqual(estimate(a,trace(a),b,trace(b+shift)+.51),shift*1000,delta=.002)

    def test_depth_invariant_geometry(self):
        K = np.array([[435.,0,420],[0,434,235],[0,0,1]])
        lens = (K,np.zeros(5))
        r = cv2.Rodrigues(np.array([.1,-.4,.02]))[0]
        t = np.array([.45,-.27,.033])
        p = np.array([[.3,.2,1.2],[.5,-.1,1.8],[-.1,-.2,1.5]])
        xy = [cv2.projectPoints(z,np.zeros(3),np.zeros(3),*lens)[0][:,0] for z in (p,p@r.T+t)]
        np.testing.assert_allclose(angle(xy[0],'fixed1',lens,r,t),angle(xy[1],'fixed2',lens,r,t),atol=1e-8)

    def test_no_extrapolation_or_gap_fill(self):
        a = np.array([.001,.009,.014,.022,.038,.049,.060])
        b = np.array([.003,.014,.037,.048])
        x = np.column_stack([a,a])
        y = np.column_stack([b+.001,b+.001])
        i,j,k,w,z = aligned_samples(a,x,b,y,.001)
        np.testing.assert_array_equal(i,[1,2,4,5])
        np.testing.assert_allclose(z,x[i])
        self.assertTrue(np.all((w>=0)&(w<=1)))
        y[0] = np.nan
        self.assertNotIn(1,aligned_samples(a,x,b,y,.001)[0])

    def test_inadequate_motion_and_clock_reset(self):
        t = np.arange(180)/90
        for x in (t*0,t*100):
            with self.assertRaises(ValueError):
                estimate(t,x,t,x)
        with self.assertRaises(ValueError):
            aligned_samples([.1,.1],np.zeros((2,2)),t,np.zeros((180,2)),0)

    def test_reconnect_and_setting_changes(self):
        ident = dict.fromkeys(IDENTITY, 'same')
        profile = dict(source='relative_optical',streams=dict(fixed1=ident))
        check_identity(profile,'fixed1',ident)
        for key in IDENTITY:
            with self.assertRaises(ValueError):
                check_identity(profile,'fixed1',{**ident,key:'changed'})

    def test_reject_reflections(self):
        image = np.zeros((72,80),np.uint8)
        cv2.circle(image,(25,37),5,255,-1)
        np.testing.assert_allclose(light_center(image),[25,37])
        cv2.circle(image,(50,50),5,255,-1)
        self.assertIsNone(light_center(image))

    def test_index_handles_large_skew_and_rejects_session_reset(self):
        from align_rgb_capture import build_index
        streams={k:dict.fromkeys(IDENTITY,k) for k in ('fixed1','fixed2')}
        profile=dict(source='relative_optical',streams=streams,correction_s=-.00033)
        rows=[dict(**streams[k],role=k,driver_timestamp_s=20+i*.011+dt,image=f'{k}/{i}')
              for k,dt in [('fixed1',0.),('fixed2',.00533)] for i in range(8)]
        result=build_index(rows,profile)
        self.assertFalse(result['motion_ready'])
        self.assertEqual(result['summary']['nearest_within_3ms'],0)
        self.assertEqual(result['summary']['bracketed'],7)
        self.assertAlmostEqual(result['observations'][1]['bracket']['second_weight'],6/11)
        rows[-1]['stream_id']='reconnected'
        with self.assertRaises(ValueError):
            build_index(rows,profile)
