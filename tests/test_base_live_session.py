"""Exercise a single Base trial without creating a SocketCAN socket or ROS device."""
import json
import os
from pathlib import Path
import sys
import tempfile
import time
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts'))
sys.path.insert(0, str(ROOT / 'tests'))
from base_gripper_executor import CatchGripper
from base_live_session import LiveCatchSession
from test_base_gripper_executor import BenchIO, POINTS, SETTINGS


class Camera:
    def info(self):
        return {'connected': True}


class Vision:
    def __init__(self):
        self.last_ball_s = None
        self.tracking = False
        self.throw = False
        self.target = [0.4, 0.0, 0.45]
        self.fresh = True
        self.ball_visible = True
        self.residual = (0., 0.)
        self.plan_count = 0
        self.duration_s = .24
        self.command_lead_s = .05

    def reset_track(self):
        self.tracking = True
        self.last_ball_s = None

    def readiness(self):
        return self.fresh, '测试双目无新鲜图像'

    def observe(self):
        if self.ball_visible:
            self.last_ball_s = time.monotonic()

    def poll(self):
        self.observe()
        if not (self.tracking and self.throw):
            return None
        self.throw = False
        self.plan_count += 1
        now = time.monotonic()
        intercept = now + self.duration_s
        arrival = intercept - .06
        return dict(ready_q_rad=[0.] * 7, target_in_base_m=self.target,
                    intercept_s=intercept, arm_arrival_s=arrival, close_command_s=arrival,
                    calibration_id='fixture', observed_monotonic_s=now, joint_trajectory=[
                        {'t_s': now + self.command_lead_s, 'q_rad': [0.] * 7},
                        {'t_s': arrival, 'q_rad': [0., 0., 0., .10, 0., 0., 0.]}])

    def snapshot(self):
        return {'last_ball_s': self.last_ball_s, 'ready': self.fresh}

    def intercept_error(self, plan):
        return self.residual


class Arm:
    def __init__(self, actuator):
        self.actuator = actuator
        self.calls = []
        self.plan = None
        self.fresh = True
        self.note = ''
        self.accept = True
        self.gripper_claimed = False

    def start(self, ready):
        self.calls.append('start')

    def claim_gripper(self):
        self.gripper_claimed = True
        self.calls.append('claim_gripper')

    def submit(self, plan, tracking_tolerance_rad, goal_tolerance_rad):
        self.calls.append('submit')
        self.plan = plan

    def snapshot(self):
        phase = 'ready'
        if self.plan:
            if not self.accept:
                phase = 'pending'
            else:
                phase = 'succeeded' if time.monotonic() >= self.plan['intercept_s'] else 'executing'
        return dict(phase=phase, fresh=self.fresh, note=self.note, q_rad=[0.] * 7,
                    gripper_claimed=self.gripper_claimed)

    def cancel(self):
        self.calls.append('cancel')

    def stop(self):
        self.calls.append('stop')
        if self.actuator.enabled:
            raise RuntimeError('测试断言：右爪仍使能时释放了右臂总线')


class LiveSessionTest(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.root = Path(directory.name)
        (self.root / 'configs').mkdir()
        self.vision = Vision()
        self.io = BenchIO()
        self.arm = Arm(self.io)
        self.grip = None
        self.execution = dict(source='physical', right_can='can1', calibration_id='fixture',
                              joint_corridor_rad=[[-1., 1.]] * 7, intercept_box_m=[[-1., 1.]] * 3,
                              tracking_tolerance_rad=.04, goal_tolerance_rad=.02, max_ball_loss_s=.04,
                              max_intercept_error_m=.02, max_intercept_time_error_s=.015)
        self.write('base_execution', self.execution)
        self.write('base_live_vision', dict(source='physical', calibration_id='fixture',
                                            planning={'ready_q_rad': [0.] * 7, 'close_lead_s': .06,
                                                      'command_latency_s': .02}))
        self.write('gripper_working_positions', {'can1': POINTS})
        self.write('base_gripper', SETTINGS)
        self.session = LiveCatchSession(self.root, {'fixed1': Camera(), 'fixed2': Camera()}, False,
                                       vision_factory=lambda *_: self.vision, arm_factory=lambda: self.arm,
                                       grip_factory=self.make_gripper)
        self.addCleanup(self.session.shutdown)

    def make_gripper(self, settings, points):
        self.grip = CatchGripper(settings, points, io=self.io)
        return self.grip

    def write(self, name, value):
        (self.root / 'configs' / f'{name}.json').write_text(json.dumps(value))

    def until(self, condition, timeout=2.):
        until = time.monotonic() + timeout
        while time.monotonic() < until:
            if condition():
                return
            time.sleep(.005)
        self.fail(f'timed out: {self.session.snapshot()}')

    def phase(self, name):
        self.until(lambda: self.session.snapshot()['phase'] == name)

    def observe(self):
        self.session.command('observe', 'operator')
        self.until(lambda: self.session.snapshot().get('pair_ready'))

    def arm_session(self):
        self.observe()
        # Only substitute the physical CAN interface and camera presence probe.
        self.session.prerequisites = lambda: []
        self.session.command('arm', 'operator', confirmed=True)
        self.phase('waiting')

    def log(self):
        filename, = (self.root / 'reports/live_base').glob('*.jsonl')
        return [json.loads(line) for line in filename.read_text().splitlines()]

    def test_takeover_to_contact_and_explicit_release(self):
        self.arm_session()
        self.assertTrue(self.io.enabled)
        self.vision.throw = True
        self.phase('holding')
        self.assertTrue(self.io.enabled)
        self.until(lambda: self.io.hold_packets > 0)
        with self.assertRaises(ValueError):
            self.session.command('release', 'operator')
        self.session.command('release', 'operator', confirmed=True)
        self.phase('released')
        self.assertFalse(self.io.enabled)
        self.assertFalse(self.session.snapshot()['active'])
        self.assertEqual(self.arm.calls, ['start', 'claim_gripper', 'submit', 'cancel', 'stop'])
        events = [line['event'] for line in self.log()]
        ordered = ['operator_takeover', 'ready', 'submit', 'schedule_close', 'contact_candidate', 'release', 'end']
        self.assertEqual([e for e in events if e in ordered], ordered)
        self.assertTrue(self.grip.snapshot()['disabled_confirmed'])
        self.assertGreaterEqual(self.grip.snapshot()['close_sent_s'], self.arm.plan['close_command_s'])

    def test_offline_unconfirmed_and_foreign_operators_cannot_actuate(self):
        self.observe()
        with self.assertRaises(ValueError):
            self.session.command('arm', 'operator')
        with self.assertRaises(ValueError):
            self.session.command('arm', 'unrelated-tab', confirmed=True)
        with self.assertRaisesRegex(ValueError, 'can1'):
            self.session.command('arm', 'operator', confirmed=True)
        self.session.command('stop', 'unrelated-tab')
        self.phase('stopped')
        self.assertEqual(self.arm.calls, [])
        self.assertIsNone(self.grip)

    def test_outside_workspace_is_rejected_and_cancel_releases_actuators(self):
        self.arm_session()
        self.vision.target[0] = 3.
        self.vision.throw = True
        self.until(lambda: self.vision.plan_count == 1)
        self.session.command('stop', 'operator')
        self.phase('stopped')
        self.assertIsNone(self.arm.plan)
        self.assertIsNone(self.grip.snapshot()['close_sent_s'])
        self.assertTrue(self.grip.snapshot()['disabled_confirmed'])
        self.assertEqual(self.arm.calls[-2:], ['cancel', 'stop'])

    def test_sync_loss_after_scheduling_cancels_before_close(self):
        self.arm_session()
        self.vision.throw = True
        self.until(lambda: self.grip.snapshot()['phase'] == 'scheduled')
        self.vision.fresh = False
        self.phase('fault')
        self.assertIn('双目', self.session.snapshot()['note'])
        self.assertIsNone(self.grip.snapshot()['close_sent_s'])
        self.assertTrue(self.grip.snapshot()['disabled_confirmed'])

    def test_controller_failure_and_lost_heartbeat_end_session(self):
        self.arm_session()
        self.arm.note, self.arm.fresh = '七轴反馈过期', False
        self.phase('fault')
        self.assertIn('反馈', self.session.snapshot()['note'])
        self.assertTrue(self.grip.snapshot()['disabled_confirmed'])
        self.observe()
        with self.session.lock:
            self.session.last_beat = time.monotonic() - 4.
        self.phase('fault')
        self.assertIn('心跳', self.session.snapshot()['note'])
        self.assertEqual(self.arm.calls.count('start'), 1)

    def test_unaccepted_trajectory_never_triggers_gripper(self):
        self.arm_session()
        self.arm.accept = False
        self.vision.throw = True
        self.phase('fault')
        self.assertIn('截止', self.session.snapshot()['note'])
        self.assertIsNone(self.grip.snapshot()['close_sent_s'])
        self.assertTrue(self.grip.snapshot()['disabled_confirmed'])

    def test_updated_intercept_outside_committed_candidate_cancels(self):
        self.arm_session()
        self.vision.throw = True
        self.until(lambda: self.grip.snapshot()['phase'] == 'scheduled')
        self.vision.residual = (.15, .25)
        self.phase('fault')
        self.assertIsNone(self.grip.snapshot()['close_sent_s'])
        self.assertTrue(self.grip.snapshot()['disabled_confirmed'])

    @unittest.skipUnless(os.environ.get('OPENARM_BASE_ROS_TEST') == '1', 'opt-in: isolated ROS2 mock')
    def test_ros_trajectory_feedback_and_id8_release(self):
        from base_arm_executor import BaseArmExecutor
        self.session.make_arm = lambda: BaseArmExecutor(mode='mock')
        self.vision.command_lead_s = .12
        self.vision.duration_s = .65
        self.observe()
        self.session.prerequisites = lambda: []
        self.session.command('arm', 'operator', confirmed=True)

        def await_phase(name, timeout):
            state = self.session.snapshot()
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline and state['phase'] != name:
                if state['phase'] == 'fault':
                    self.fail(state['note'])
                if state['active']:
                    try:
                        state = self.session.command('beat', 'operator')
                    except ValueError:
                        # Normal completion can occur just before a final heartbeat.
                        state = self.session.snapshot()
                time.sleep(.03)
            self.assertEqual(state['phase'], name, state)

        await_phase('waiting', 30.)
        self.vision.throw = True
        await_phase('holding', 4.)
        self.assertTrue(self.io.enabled)
        self.session.command('release', 'operator', confirmed=True)
        await_phase('released', 20.)
        self.assertFalse(self.io.enabled)
        rows = self.log()
        plan = next(r['plan'] for r in rows if r['event'] == 'submit')
        reached = [r for r in rows if r['event'] == 'feedback' and r['arm']['phase'] == 'succeeded']
        self.assertTrue(reached)
        self.assertAlmostEqual(reached[-1]['arm']['q_rad'][3], plan['joint_trajectory'][-1]['q_rad'][3], delta=.02)
        self.assertTrue(self.grip.snapshot()['disabled_confirmed'])
        report = os.environ.get('OPENARM_BASE_MOCK_REPORT')
        if report:
            verification = dict(scope='Synthetic stereo planner output; Docker isolated ROS2/JTC mock arm; '
                                'production ID8 control loop with in-memory encoder/ball contact fixture.',
                                can_io=False, camera_io=False, result=rows[-1]['phase'],
                                arm_goal_rad=plan['joint_trajectory'][-1]['q_rad'],
                                arm_observed_rad=reached[-1]['arm']['q_rad'],
                                close_schedule_error_ms=1000*(self.grip.snapshot()['close_sent_s']-plan['close_command_s']),
                                final_id8=self.grip.snapshot(), events=rows)
            Path(report).write_text(json.dumps(verification, ensure_ascii=False, indent=2)+'\n')


if __name__ == '__main__':
    unittest.main()
