"""Offline only. Synthetic frames and locks, no CAN or ROS connection."""
import json
from pathlib import Path
import struct
import sys
import unittest
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts'))
import jetson_right as right


class JetsonRight(unittest.TestCase):
    @staticmethod
    def audit_profile():
        # Keep this protocol test independent of ignored field reports. The
        # values are the published CAN2 range used by the example configuration.
        return {'limits': [
            [-1.3, 2.0], [-0.174533, 2.0], [-1.570796, 1.570796],
            [0.0, 2.443461], [-1.570796, 1.570796], [-0.785398, 0.785398],
            [-0.9075712110370514, 0.9075712110370514],
            [-1.0698751987487598, 1.4052128012512404],
        ]}

    def test_state(self):
        d = bytes.fromhex('08 80 6b 7f f7 ff 1a 18')
        self.assertAlmostEqual(right.state(8, d)[1], .04100862)
        for bad in (bytes.fromhex('08 00 33 0a 01 00 00 00'), bytes(8), b''):
            with self.assertRaises(RuntimeError):
                right.state(8, bad)

    def test_allowlisted_parameter_reads(self):
        s = Mock()
        s.recv.return_value = struct.pack('=IB3x8s', 24, 8, bytes.fromhex('0800330a01000000'))
        self.assertEqual(right.read_param(s, 8, 10), 1)
        self.assertEqual(s.send.call_args.args[0][8:16].hex(), '0800330a00000000')
        for i, rid in [(0, 10), (9, 10), (7, 80)]:
            with self.assertRaises(RuntimeError):
                right.read_param(s, i, rid)
        s.send.assert_called_once()

    def test_exclusivity(self):
        with patch.object(right.subprocess, 'check_output', return_value='active'), \
                patch.object(right, 'connect') as connect:
            with self.assertRaisesRegex(RuntimeError, 'busy'):
                right.handoff()
            connect.assert_not_called()

    def test_no_can1_refresh(self):
        s = Mock()
        s.getsockname.return_value = ('can1',)
        with self.assertRaises(RuntimeError):
            right.refresh(s, 8)
        s.send.assert_not_called()

    def test_refuse_wrong_mode_or_scale(self):
        values = [17, 1, 0, 1, 12.5, 45., 54.]
        for index in (0, 1, 3, 4, 5, 6):
            bad = values.copy()
            bad[index] += 1
            with patch.object(right, 'read_param', side_effect=bad), self.assertRaises(RuntimeError):
                right.verify(None)

    def test_static_points(self):
        c = json.loads((ROOT/'configs/jetson_v5.json').read_text())
        self.assertEqual((c['interface'], c['motor_id']), ('can2', 8))
        p = c['points']
        self.assertLess(p['open_work']['q_rad'], p['ball_contact']['q_rad'])
        self.assertLess(p['ball_contact']['q_rad'], p['closed']['q_rad'])
        for row in p.values():
            self.assertAlmostEqual(row['encoder_count']*25/65535-12.5, row['q_rad'])

    def test_jog_scope_and_margin(self):
        cal = json.loads((ROOT/'configs/jetson_v5.json').read_text())
        profile = self.audit_profile()
        q = [0., 0., 0., .15, 1.5589, .09, -.05, -.16]
        self.assertAlmostEqual(right.plan(8, q, profile, cal)-q[-1], .024)
        for i in (1,2,3,4,5,6):
            with self.assertRaises(RuntimeError):
                right.plan(i, q, profile, cal)
        q[4] = 1.
        self.assertAlmostEqual(right.plan(7, q, profile, cal)-q[6], .012)
        q[6] = 1.36854
        with self.assertRaises(RuntimeError):
            right.plan(8, q, profile, cal)
        for i in (0, 1, 6, 9, 0x308):
            with self.assertRaises(RuntimeError):
                right.motor_frame(i, bytes(8))
        with self.assertRaises(RuntimeError):
            right.motor_frame(8, bytes.fromhex('fffffffffffffffe'))

    def test_stop_after_lost_enable_ack(self):
        cal = json.loads((ROOT/'configs/jetson_v5.json').read_text())
        profile = self.audit_profile()
        sock = Mock()
        sock.getsockname.return_value = ('can2',)
        q = [0., 0., 0., .15, 1.55, .09, -.05, -.16]
        with patch.object(right, 'guard', return_value=(123, Mock())), \
                patch.object(right.os,'waitpid', return_value=(123, 0)), \
                patch.object(right.select, 'select', return_value=([],[],[])), \
                patch.object(right, 'refresh', side_effect=[(0,-.16,0,0,22), TimeoutError()]), \
                patch.object(right, 'disable') as disable, self.assertRaises(TimeoutError):
            right.jog(sock, 8, q, profile, cal)
        disable.assert_called_once_with(sock, 8)

    def test_tail_compensation_has_no_persistent_bias(self):
        for k in range(150):
            for error in (-.027,-.024,-.01,0,.01,.024,.027):
                kp = right.grip_stiffness(k, error, .0073)
                self.assertLessEqual(kp,16.)
                self.assertLessEqual(kp*(abs(error)+.0004), .2500001)
        self.assertEqual(right.grip_stiffness(145,.005,.1),9.)
