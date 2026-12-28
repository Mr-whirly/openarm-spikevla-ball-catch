"""Synthetic checks for the offline R680 registration, independent of motor control."""
import json
import sys
from tempfile import TemporaryDirectory
from unittest.mock import patch
import unittest
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
import calibrate_r680_base as base


class R680RegistrationTests(unittest.TestCase):
    def setUp(self):
        k = np.array([[435.,0,420],[0,434,235],[0,0,1]])
        self.lenses = [(k, np.array([-.05,.05,-.001,.001,-.02]))] * 2
        self.rot = cv2.Rodrigues(np.array([.88,1.92,-1.51]))[0]
        self.origin = np.array([2.31,.34,1.27])
        self.shift = -self.rot @ self.origin
        self.r = cv2.Rodrigues(np.array([-.21,-.48,-.06]))[0]
        self.t = np.array([.453,-.276,.033])
        self.world = base.board([246.75,0,360.])
        p = self.world @ self.rot.T + self.shift
        self.uv = np.stack([cv2.projectPoints(w, np.zeros(3), np.zeros(3), *lens)[0][:,0]
                            for w,lens in zip([p, p @ self.r.T + self.t], self.lenses)])

    def test_coordinate_axes_and_lift(self):
        np.testing.assert_allclose(self.world[0], [.24675,-.05,.395])
        np.testing.assert_allclose(self.world[-1], [.24675,.05,.325])
        self.assertAlmostEqual(base.lift_m(1000), .271377743)
        self.assertIsNone(base.lift_m(None))
        for h in (1200, 42, float('nan')):
            with self.assertRaises(ValueError):
                base.lift_m(h)

    def test_pose_and_units(self):
        poses, rms = base.solve(self.world, self.uv, self.lenses, self.r, self.t)
        self.assertLess(max(rms), 1e-6)
        r, t = poses[0]
        np.testing.assert_allclose(-r.T @ t, self.origin, atol=1e-6)
        np.testing.assert_allclose(poses[1][0], self.r @ self.rot, atol=1e-6)
        np.testing.assert_allclose(poses[1][1], self.r @ self.shift + self.t, atol=1e-6)

    def test_reversed_corner_order(self):
        self.uv[1] = self.uv[1,::-1].copy()
        with self.assertRaises(ValueError):
            base.solve(self.world, self.uv, self.lenses, self.r, self.t)

    def test_known_displacement_is_not_absorbed(self):
        (r,t), _ = base.solve(self.world, self.uv, self.lenses, self.r, self.t)[0]
        points = base.reconstruct(self.uv, self.lenses, self.r, self.t)
        shifted = self.world.mean(0) + [.02,.01,0]
        error = ((points.mean(0)-t) @ r - shifted) * 1000
        np.testing.assert_allclose(error, [-20,-10,0], atol=1e-4)

    def test_survey_repeat_and_unmeasured_board(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            model = dict(frame_id='fixed1_optical', square_mm=10, inner_corners=[11,8],
                         factory='optics.json', views=[dict(directory='training')],
                         fixed1_to_fixed2=dict(R=self.r.tolist(), t_m=self.t.tolist()))
            (root/'model.json').write_text(json.dumps(model))
            (root/'optics.json').write_text(json.dumps({name: dict(size=[848,480]) for name in base.ROLES}))
            captures = [dict(directory=name, split='repeat', roi=[[10,10],[10,10]]) for name in ('a','b')]
            spec = dict(stereo='model.json', captures=captures)
            with patch.object(base, 'ROOT', root), patch.object(base, 'optics', return_value=self.lenses[0]), \
                    patch.object(base, 'stationary', return_value=(np.stack([self.uv]*2), {})):
                result = base.run(spec)
                self.assertIsNone(result['transforms'])
                self.assertFalse(result['motion_ready'])
                captures[0]['split'] = 'fit'
                for item in captures:
                    item['offset_from_edge_mm'] = [0,0,360-base.EDGE_MM[2]]
                result = base.run(spec)
                self.assertEqual(result['frame_id'], 'base_footprint')
                self.assertNotEqual(result['source'], 'physical')
                self.assertNotIn('planning', result)
                self.assertEqual(result['independent_holdouts'], 0)
                cameras = [base.Camera.from_dict(result['cameras'][k]) for k in base.ROLES]
                np.testing.assert_allclose(base.triangulate(cameras, self.uv[:,0]), self.world[0], atol=1e-6)
                self.assertLess(result['checks'][1]['center_error_mm'], .001)
                self.assertFalse(result['motion_ready'])
                captures[1]['split'] = 'holdout'
                with self.assertRaisesRegex(ValueError, 'Same position'):
                    base.run(spec)
                captures[1]['offset_from_edge_mm'][0] = 20.
                self.assertAlmostEqual(base.run(spec)['checks'][1]['center_error_mm'], 20., places=3)
                captures[1]['directory'] = 'training'
                with self.assertRaisesRegex(ValueError, 'Duplicate'):
                    base.run(spec)

    def test_landmarks_are_reported_without_realigning(self):
        cams = [base.Camera(*lens, r, t, (848,480)) for lens, (r,t) in zip(self.lenses,
            [(self.rot, self.shift), (self.r @ self.rot, self.r @ self.shift + self.t)])]
        marks = dict(names=['point'], xyz_base_mm=self.world[:1] * 1000,
                     pixels=self.uv[:,:1] + [3.,4.], method='test', directory='test')
        result = base.landmark_check(cams, marks)
        for k in base.ROLES:
            self.assertAlmostEqual(result[k]['rms_px'], 5., places=5)

    def test_static_halves_do_not_certify_exposure_sync(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            refs = {role: dict(device=role, serial=role, size=[100,100]) for role in base.ROLES}
            cv2.imwrite(str(root/'test.png'), np.zeros((100,100), np.uint8))
            for delay, expected in ((.002, 8), (.004, 0)):
                rows = [dict(role=k, device=k, stream_id=k, camera_serial=k, width=100, height=100,
                             image='test.png', driver_timestamp_s=i*.011 + j*delay)
                        for j,k in enumerate(base.ROLES) for i in range(8)]
                (root/'frames.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in rows))
                with patch.object(base, 'grid', return_value=self.uv[0]):
                    _, meta = base.stationary(root, [[50,50]]*2, refs)
                    self.assertEqual(meta['driver_pairing']['eligible_3ms'], expected)
                    self.assertFalse(meta['driver_pairing']['exposure_sync_verified'])
