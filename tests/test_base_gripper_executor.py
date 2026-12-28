import json
from pathlib import Path
import sys
import time
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'scripts'))
from base_gripper_executor import CatchGripper, validate_calibration


POINTS = {'open': -.20, 'close': .05}
# Synthetic fixture deliberately independent of actual jaw endpoints and forces.
SETTINGS = dict(calibration_id='fixture', ball_diameter_mm=40, contact_position_rad=[-.16, -.12],
                contact_torque_min_nm=.08, hold_torque_nm=.15, close_effort_budget_nm=.20,
                move_rate_rad_s=4., contact_dwell_s=.025, closing_timeout_s=.35,
                release_timeout_s=.35, close_late_tolerance_s=.10)


class BenchIO:
    def __init__(self, ball=True):
        self.ball = ball
        self.position = POINTS['open']
        self.enabled = self.closed = False
        self.hold_packets = 0
        self.bad_disable = False
        self.inject_torque = None

    def state(self, torque=0.):
        return dict(position=self.position, code=int(self.enabled), mos=30,
                    torque=self.inject_torque if self.inject_torque is not None else torque, velocity=0.)

    def preflight(self):
        return self.state()

    def enable(self, q):
        self.enabled = True
        return self.state()

    def exchange(self, q, kp, kd, torque):
        if torque > 0 and kp == 0:
            self.hold_packets += 1
        self.position = min(q, -.14) if self.ball else q
        return self.state(.15 if self.ball and self.position == -.14 else 0.)

    def disable(self):
        if self.bad_disable:
            raise RuntimeError('测试用例：驱动未确认下使能')
        self.enabled = False
        return self.state()

    def close(self):
        self.closed = True


def wait_phase(grip, expected):
    end = time.monotonic()+1.0
    while time.monotonic()<end:
        info=grip.snapshot()
        if info['phase']==expected:
            return info
        if info['phase']=='fault':
            raise AssertionError(info)
        time.sleep(.004)
    raise AssertionError(grip.snapshot())


class BaseGripperTest(unittest.TestCase):
    def test_missing_and_inconsistent_measured_inputs(self):
        example=json.loads((ROOT/'configs/base_gripper.example.json').read_text())
        for cfg in [example, dict(SETTINGS, hold_torque_nm=.50), dict(SETTINGS, close_late_tolerance_s=None),
                    dict(SETTINGS, contact_position_rad=[.035,.04])]:
            with self.assertRaises(ValueError):
                validate_calibration(cfg, POINTS)

    def test_preflight_blocks_nonopen_before_enable(self):
        io=BenchIO()
        io.position=-.14
        g=CatchGripper(SETTINGS, POINTS, io)
        with self.assertRaisesRegex(RuntimeError,'张开位'):
            g.prepare()
        self.assertFalse(io.enabled)
        self.assertTrue(io.closed)

    def test_contact_dwell_hold_and_active_release(self):
        io=BenchIO()
        g=CatchGripper(SETTINGS, POINTS, io)
        try:
            g.prepare()
            close_at=time.monotonic()+.04
            g.schedule_close(close_at)
            held=wait_phase(g, 'contact_candidate')
            self.assertGreaterEqual(held['close_sent_s'],close_at)
            self.assertTrue(io.enabled)
            time.sleep(.035)
            self.assertGreater(io.hold_packets, 0)
            g.release()
            wait_phase(g,'released')
            self.assertAlmostEqual(io.position,POINTS['open'],delta=.015)
        finally:
            g.stop()
        self.assertFalse(io.enabled)
        self.assertTrue(g.snapshot()['disabled_confirmed'])
        self.assertEqual(g.snapshot()['feedback']['code'], 0)

    def test_lost_contact_stops_hold_and_confirms_disable(self):
        io = BenchIO()
        grip = CatchGripper(SETTINGS, POINTS, io)
        try:
            grip.prepare()
            grip.schedule_close(time.monotonic() + .02)
            wait_phase(grip, 'contact_candidate')
            io.ball = False
            failed = wait_phase(grip, 'fault')
            self.assertTrue(failed['disabled_confirmed'])
            self.assertIn('夹持反馈丢失', failed['note'])
        finally:
            grip.stop()

    def test_empty_jaw_and_feedback_overload_never_report_catch(self):
        for overload in [False, True]:
            io=BenchIO(ball=False)
            g=CatchGripper(SETTINGS, POINTS, io)
            try:
                g.prepare()
                g.schedule_close(time.monotonic()+.02)
                if overload:
                    io.inject_torque=.85
                state=wait_phase(g,'fault')
                self.assertIsNone(state['contact_since_s'])
                self.assertTrue(state['disabled_confirmed'])
            finally:
                g.stop()

    def test_stop_cancels_scheduled_close_and_unconfirmed_disable_surfaces(self):
        for with_failure in [False, True]:
            io=BenchIO()
            g=CatchGripper(SETTINGS,POINTS,io)
            g.prepare()
            with self.assertRaises(ValueError):
                g.schedule_close(time.monotonic()-.01)
            g.schedule_close(time.monotonic()+10)
            io.bad_disable=with_failure
            if with_failure:
                with self.assertRaisesRegex(RuntimeError,'驱动未确认'):
                    g.stop()
            else:
                self.assertTrue(g.stop()['disabled_confirmed'])
            self.assertEqual(g.snapshot()['release_unknown'],with_failure)
            self.assertIsNone(g.snapshot()['close_sent_s'])
            self.assertTrue(io.closed)
