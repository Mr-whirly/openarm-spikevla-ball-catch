"""Known-baseline geometry and failures. No connection to the workbench or motors."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch
import sys
import unittest

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import calibrate_stereo_session as stereo


class StereoCalibrationTests(unittest.TestCase):
    def setUp(self):
        self.k = np.array([[435.,0.,420.],[0.,434.,240.],[0.,0.,1.]])
        self.lenses = [(self.k, np.zeros(5))]*2
        self.r = cv2.Rodrigues(np.array([.05,-.25,.01]))[0]
        self.t = np.array([[.25],[-.08],[.01]])

    def pair(self, i):
        rot = cv2.Rodrigues(np.array([.035*i,.18-.06*i,.01]))[0]
        points = stereo.OBJECT@rot.T+np.array([-.04,.012*i-.09,.55+.08*i])
        return np.array([cv2.projectPoints(p,np.zeros(3),np.zeros(3),self.k,None)[0][:,0]
                         for p in (points,points@self.r.T+self.t.ravel())])

    def test_optical_frame_direction_and_scale(self):
        fit = stereo.fit([self.pair(i) for i in range(5)],self.lenses)
        r,t = fit[5:7]
        np.testing.assert_allclose(r, self.r, atol=1e-5)
        np.testing.assert_allclose(t, self.t, atol=1e-5)
        checked = stereo.validate(self.pair(6), self.lenses, r, t)
        self.assertAlmostEqual(checked["span_100mm_mean_mm"], 100., places=3)
        self.assertLess(checked["epipolar_rms_px"], .001)
        self.assertLess(checked["board_shape_rms_mm"], .001)

    def test_relative_translation_error_cannot_be_hidden_by_fitting_scale(self):
        checked = stereo.validate(self.pair(5),self.lenses,self.r,1.1*self.t)
        self.assertAlmostEqual(checked["span_100mm_mean_mm"],110.,places=5)
        self.assertAlmostEqual(checked["span_70mm_mean_mm"],77.,places=5)
        self.assertGreater(checked["board_shape_rms_mm"],2.)

    def test_small_dim_board_and_empty_view(self):
        image = np.full((220,260),37,np.uint8)
        image[70:124,80:152] = np.kron(np.indices((9,12)).sum(0)%2,np.ones((6,6)))*30+7
        uv = stereo.detect(image,(116,97))
        self.assertEqual(uv.shape,(88,2))
        self.assertAlmostEqual(uv[10,0]-uv[0,0],60.,delta=.4)
        self.assertIsNone(stereo.detect(np.zeros_like(image),(116,97)))

    def test_holdout_excludes_fit_and_duplicate_inputs(self):
        with TemporaryDirectory() as temp:
            root = Path(temp)
            model = root / 'stereo_fit.json'
            model.write_text(json.dumps(dict(views=[dict(directory=str(root/'original'))])))
            before = model.read_bytes()
            for paths in ([root/'original'], [root/'another']*2, []):
                with self.assertRaisesRegex(ValueError,'distinct'):
                    stereo.check_captures(model,paths,[(40,40)]*2)
            self.assertEqual(model.read_bytes(),before)

    def test_single_frames_count_failures_and_ignore_unpaired_times(self):
        with TemporaryDirectory() as temp:
            path = Path(temp)
            rows = [dict(role=role, driver_timestamp_s=t, image='frame.png')
                    for role,times in zip(stereo.ROLES,([0,.01,.02],[.001,.011,.026]))
                    for t in times]
            (path/'frames.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in rows))
            cv2.imwrite(str(path/'frame.png'),np.zeros((80,80),np.uint8))
            uv = self.pair(5)
            with patch.object(stereo,'detect',side_effect=[uv[0],uv[1],None]):
                check=stereo.native_pairs(path,[(40,40)]*2,self.lenses,self.r,self.t)
            self.assertEqual((check['attempted'],check['complete']),(2,1))
            self.assertAlmostEqual(check['pairs'][0]['span_70mm_mean_mm'],70.,places=5)
