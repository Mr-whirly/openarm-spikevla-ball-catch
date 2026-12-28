"""One throw with the right ID8. The owning Base session locks can1 around this object.

Times are absolute host CLOCK_MONOTONIC seconds. Contact evidence here is only
encoder angle, signed motor torque and velocity; a wrist image can confirm retention.
"""
from __future__ import annotations

import math
import threading
import time

import gripper_control as dm

PERIOD_S = 0.01


def measured_number(value):
    return type(value) in (int, float) and math.isfinite(value)


def validate_calibration(settings, points):
    if not isinstance(settings, dict) or not isinstance(points, dict) or not dm.valid_points(points):
        raise ValueError("右爪缺少有效的实测工作位与夹球标定")
    if not isinstance(settings.get('calibration_id'), str) or not settings['calibration_id'].strip():
        raise ValueError("请填写右爪实测 calibration_id")
    if settings.get('ball_diameter_mm') != 40:
        raise ValueError("此 Base 夹持参数须对应 40 mm 球")
    band = settings.get('contact_position_rad')
    low, high = sorted(points.values())
    if (not isinstance(band, (list, tuple)) or len(band) != 2 or not all(map(measured_number, band))
            or not low + dm.POSITION_TOLERANCE < band[0] < band[1] < high - dm.POSITION_TOLERANCE):
        raise ValueError("球接触角窗须严格位于空爪实测开闭位之间，并与空爪端点可分辨")
    for key in ('contact_torque_min_nm', 'hold_torque_nm', 'close_effort_budget_nm', 'move_rate_rad_s',
                'contact_dwell_s', 'closing_timeout_s', 'release_timeout_s', 'close_late_tolerance_s'):
        if not measured_number(settings.get(key)) or settings[key] <= 0:
            raise ValueError(f"右爪需正的实测参数 {key}")
    min_effort = settings['contact_torque_min_nm']
    hold_effort = settings['hold_torque_nm']
    if not min_effort <= hold_effort <= settings['close_effort_budget_nm'] <= dm.CLOSING_EFFORT_BUDGET:
        raise ValueError("实测接触阈值、维持力矩、闭爪力矩预算需依次递增且在本机已验证范围内")
    if not 2 * PERIOD_S <= settings['contact_dwell_s'] < settings['closing_timeout_s']:
        raise ValueError("接触确认时间需覆盖多个反馈周期且短于闭爪超时")


class RightID8:
    def __init__(self):
        self.sock = None

    def preflight(self):
        dm.status.check_interface('can1')
        self.sock = dm.open_socket('can1')
        _, self.limits, baseline = dm.preflight(self.sock)
        return baseline

    def enable(self, q):
        neutral = dm.mit(q, self.limits, kp=0, kd=0)
        dm.command(self.sock, neutral)
        dm.command(self.sock, b'\xff' * 7 + b'\xfc')
        dm.command(self.sock, neutral)
        return dm.wait_code(self.sock, self.limits, 1, 3)

    def exchange(self, q, kp, kd, torque):
        dm.command(self.sock, dm.mit(q, self.limits, kp, kd, torque))
        return dm.fresh(self.sock, self.limits, timeout=0.06)

    def disable(self):
        for _ in range(4):
            try:
                dm.command(self.sock, b'\xff' * 7 + b'\xfd')
                return dm.wait_code(self.sock, self.limits, 0, 1)
            except (OSError, RuntimeError):
                continue
        raise RuntimeError('can1 ID8 下使能回读失败，请现场核对')

    def close(self):
        if self.sock is not None:
            self.sock.close()


class CatchGripper:
    def __init__(self, settings, points, io=None):
        validate_calibration(settings, points)
        self.settings = dict(settings, contact_position_rad=tuple(settings['contact_position_rad']))
        self.open_q, self.closed_q = points['open'], points['close']
        self.direction = 1 if self.closed_q > self.open_q else -1
        self.io = io if io is not None else RightID8()
        self.lock = threading.RLock()
        self.stop_event = threading.Event()
        self.prepared = threading.Event()
        self.thread = None
        self.close_at = None
        self.release_requested = False
        self.data = dict(phase='idle', note='', feedback=None, feedback_s=None, close_sent_s=None,
                         contact_since_s=None, disabled_confirmed=None, release_unknown=False)

    def snapshot(self):
        with self.lock:
            return self.data.copy()

    def _set(self, **fields):
        with self.lock:
            self.data.update(fields)

    def prepare(self):
        """Caller owns the bus lease. Start only from an already open, stationary, empty gripper."""
        with self.lock:
            if self.thread is not None or self.stop_event.is_set():
                raise RuntimeError('此夹爪会话已使用')
            self.data['phase'] = 'preparing'
            self.thread = threading.Thread(target=self._run, name='catch-right-id8')
            self.thread.start()
        self.prepared.wait()
        info = self.snapshot()
        if info['phase'] != 'ready':
            raise RuntimeError(info['note'] or '夹爪准备被取消')
        return info

    def schedule_close(self, close_command_s):
        with self.lock:
            if self.data['phase'] != 'ready' or self.stop_event.is_set() or self.release_requested:
                raise RuntimeError('夹爪当前不能接受拦截请求')
            if not measured_number(close_command_s) or close_command_s <= time.monotonic():
                raise ValueError('闭爪下发时刻已过或时钟无效')
            self.close_at = close_command_s
            self.data['phase'] = 'scheduled'

    def release(self):
        with self.lock:
            if self.data['phase'] not in ('ready', 'scheduled', 'closing', 'contact_candidate', 'releasing'):
                raise RuntimeError('夹爪当前不能主动释放')
            self.release_requested = True

    def stop(self):
        with self.lock:
            self.stop_event.set()
            thread = self.thread
        if thread is not None:
            thread.join()
        info = self.snapshot()
        if info['release_unknown']:
            raise RuntimeError(info['note'])
        return info

    def _check_feedback(self, state, reference, trip):
        if not all(measured_number(state.get(key)) for key in ('position', 'velocity', 'torque', 'mos', 'code')):
            raise RuntimeError('can1 ID8 反馈字段无效')
        why = dm.feedback_violation(state, reference, min(self.open_q, self.closed_q), max(self.open_q, self.closed_q),
                                    torque_trip=trip, speed_limit=None)
        if why:
            raise RuntimeError('can1 ID8 ' + why)

    def _contact(self, state):
        low, high = self.settings['contact_position_rad']
        return (low <= state['position'] <= high and abs(state['velocity']) <= dm.SETTLE_SPEED and
                self.direction * state['torque'] >= self.settings['contact_torque_min_nm'])

    def _run(self):
        claimed = False
        phase = 'stopped'
        note = ''
        unknown = False
        try:
            baseline = self.io.preflight()
            if abs(baseline['position'] - self.open_q) > dm.POSITION_TOLERANCE:
                raise RuntimeError('请将空右爪置于已标定张开位后重新接管')
            self._set(disabled_confirmed=True)
            if self.stop_event.is_set():
                return
            claimed = True  # Also disable after a partial/failed enable sequence.
            self._set(disabled_confirmed=False)
            state = self.io.enable(baseline['position'])
            self._check_feedback(state, self.open_q, dm.CLOSING_TORQUE_TRIP)
            if abs(state['position'] - self.open_q) > dm.POSITION_TOLERANCE or abs(state['velocity']) > dm.SETTLE_SPEED:
                raise RuntimeError('使能后未处于静止张开位')
            self._set(phase='ready', feedback=state, feedback_s=time.monotonic())
            self.prepared.set()
            phase = self._control_loop(state)
        except Exception as exc:
            phase, note = 'fault', str(exc)
        finally:
            if claimed:
                try:
                    disabled = self.io.disable()
                    if disabled.get('code') != 0:
                        raise RuntimeError('can1 ID8 下使能回读状态异常')
                    self._set(disabled_confirmed=True, feedback=disabled, feedback_s=time.monotonic())
                except Exception as exc:
                    phase, unknown = 'fault', True
                    note = '；'.join(filter(None, [note, str(exc)]))
            try:
                self.io.close()
            finally:
                self._set(phase=phase, note=note, release_unknown=unknown)
                self.prepared.set()

    def _control_loop(self, state):
        cfg = self.settings
        phase, ref = 'ready', self.open_q
        began = last = time.monotonic()
        contact_since = loss_since = release_since = None
        while not self.stop_event.is_set():
            now = time.monotonic()
            with self.lock:
                close_at, release = self.close_at, self.release_requested
            if release and phase != 'releasing':
                phase, began, ref = 'releasing', now, state['position']
                self._set(phase=phase)
            if phase == 'ready' and close_at is not None and now >= close_at:
                if now - close_at > cfg['close_late_tolerance_s']:
                    raise RuntimeError('已错过标定闭爪时刻')
                phase, began = 'closing', now
                self._set(phase=phase, close_sent_s=now)

            opening = phase == 'releasing'
            goal = self.open_q if opening or phase == 'ready' else self.closed_q
            budget = dm.OPENING_EFFORT_BUDGET if opening else cfg['close_effort_budget_nm']
            # Do not allow accumulated reference lead to build an unbounded impact after a stall.
            step = cfg['move_rate_rad_s'] * max(0, min(now - last, 2 * PERIOD_S))
            remaining = goal - ref
            ref += math.copysign(min(abs(remaining), step), remaining)
            pos = state['position']
            ref = min(max(ref, pos - .8 * dm.TRACK_LIMIT), pos + .8 * dm.TRACK_LIMIT)
            max_gain = dm.OPENING_KP if opening else max(dm.RIGHT_KP, budget / (.8 * dm.TRACK_LIMIT))
            kp = dm.motion_gain(ref, state, self.direction, max_gain, budget, speed_brake=False)
            torque = 0.0
            if phase == 'contact_candidate':
                kp, ref = 0.0, pos
                torque = self.direction * min(cfg['hold_torque_nm'], max(0., budget - abs(state['velocity']) * dm.MOVING_KD))
            state = self.io.exchange(ref, kp, dm.MOVING_KD, torque)
            stamp = time.monotonic()
            self._check_feedback(state, ref, dm.OPENING_TORQUE_TRIP if opening else dm.CLOSING_TORQUE_TRIP)
            self._set(feedback=state, feedback_s=stamp)
            if phase == 'ready' and abs(state['position'] - self.open_q) > dm.POSITION_TOLERANCE:
                raise RuntimeError('右爪离开张开待命位')
            if phase == 'closing':
                if self._contact(state):
                    contact_since = stamp if contact_since is None else contact_since
                    if stamp - contact_since >= cfg['contact_dwell_s']:
                        phase = 'contact_candidate'
                        self._set(phase=phase, contact_since_s=contact_since)
                else:
                    contact_since = None
                if phase == 'closing' and (stamp - began > cfg['closing_timeout_s'] or
                        abs(state['position'] - self.closed_q) <= dm.RIGHT_CLOSED_TOLERANCE):
                    raise RuntimeError('闭爪结束但未获得 40 mm 球接触反馈')
            elif phase == 'contact_candidate':
                if abs(state['position'] - self.closed_q) <= dm.RIGHT_CLOSED_TOLERANCE:
                    raise RuntimeError('夹持过程中到达空爪闭合位')
                if self._contact(state):
                    loss_since = None
                else:
                    loss_since = stamp if loss_since is None else loss_since
                    if stamp - loss_since >= cfg['contact_dwell_s']:
                        raise RuntimeError('持续夹持反馈丢失')
            elif opening:
                if abs(state['position'] - self.open_q) <= dm.POSITION_TOLERANCE and abs(state['velocity']) <= dm.SETTLE_SPEED:
                    release_since = stamp if release_since is None else release_since
                    if stamp - release_since >= cfg['contact_dwell_s']:
                        return 'released'
                else:
                    release_since = None
                if stamp - began > cfg['release_timeout_s']:
                    raise RuntimeError('右爪释放超时')
            last = now
            until = now + PERIOD_S
            if phase == 'ready' and close_at is not None:
                until = min(until, close_at)
            self.stop_event.wait(max(0.,until - time.monotonic()))
        return 'stopped'
