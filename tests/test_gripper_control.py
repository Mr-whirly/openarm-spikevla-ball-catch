import contextlib
import struct
import sys
import time
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import gripper_control as gr


class TestGripper(unittest.TestCase):
    def test_endpoint_directions_and_invalid_pairs(self):
        for closed in (-0.4, 0.4):
            self.assertTrue(gr.valid_points({"open": 0, "close": closed}))
        for closed in (0.00076, 2, float("nan")):
            self.assertFalse(gr.valid_points({"open": 0, "close": closed}))

    def test_percentage_maps_both_encoder_directions(self):
        for opened, closed in ((0.7, 0.1), (-0.6, -0.1)):
            g = gr.Gripper("right", "hardware", {"open": opened, "close": closed})
            with patch.object(g, "hardware_move") as move:
                g.run("position", 35)
                self.assertAlmostEqual(move.call_args.args[0], closed + (opened - closed) * 0.35)

    def test_motion_packets_only_go_to_motor_eight(self):
        sock = Mock()
        gr.command(sock, gr.mit(0.1, (12.5, 30, 10), torque=0.11))
        frame, = sock.send.call_args.args
        self.assertEqual(struct.unpack_from("=IBB", frame), (8, 8, 1))
        raw = ((frame[14] & 15) << 8) | frame[15]
        self.assertEqual(raw, gr.encode(0.11, -10, 10, 12))

    def hardware_error(self, confirm_disable):
        sock = Mock()
        g = gr.Gripper("right", "hardware", {"open": 0.12, "close": 0.0})
        g.permitted_at = time.monotonic()
        initial = dict(position=0.12, velocity=0.0)
        def reply(sock, limits, code, attempts):
            if code or confirm_disable:
                return initial
            raise TimeoutError("no feedback")
        with patch.object(gr, "open_socket", return_value=contextlib.nullcontext(sock)), \
             patch.object(gr, "preflight", return_value=({}, (12.5, 30, 10), initial)), \
             patch.object(gr, "wait_code", side_effect=reply), \
             patch.object(gr, "fresh", return_value=dict(code=1, position=0.12, velocity=0, torque=0.6, mos=25)):
            g.run("close")
        last, = sock.send.call_args.args
        self.assertEqual(last[8:16], b"\xff"*7 + b"\xfd")
        motion_frame = next(call.args[0] for call in reversed(sock.send.call_args_list)
                            if call.args[0][8:15] != b"\xff"*7)
        kp_raw = ((motion_frame[11] & 15) << 8) | motion_frame[12]
        self.assertEqual(kp_raw, gr.encode(6.3, 0, 500, 12))
        return g.snapshot()

    def test_distinct_feedback_reasons(self):
        ok = dict(code=1, position=0.5, velocity=0.0, torque=0.1, mos=25)
        for key, value, expected in (("code", 8, "驱动状态"), ("mos", 60, "MOS"),
                                     ("velocity", -0.31, "速度"), ("torque", 0.36, "力矩"),
                                     ("position", 1.03, "允许范围"), ("position", 0.44, "跟踪偏差")):
            with self.subTest(key=key):
                self.assertIn(expected, gr.feedback_violation(dict(ok, **{key:value}), 0.5, 0, 1))
        self.assertIsNone(gr.feedback_violation(ok, 0.5, 0, 1))

    def test_opening_gain_brakes_after_breakaway_and_reserves_damping_effort(self):
        for direction in (-1, 1):
            reference = 0.5 + direction * 0.047
            stopped = dict(position=0.5, velocity=0.0)
            self.assertGreater(gr.motion_gain(reference, stopped, direction, gr.OPENING_KP, gr.OPENING_EFFORT_BUDGET), 8.8)
            moving = dict(position=0.5, velocity=direction * 0.26)
            self.assertEqual(gr.motion_gain(reference, moving, direction, gr.OPENING_KP, gr.OPENING_EFFORT_BUDGET), 0.0)
            moving["velocity"] *= -1
            gain = gr.motion_gain(reference, moving, direction, gr.OPENING_KP, gr.OPENING_EFFORT_BUDGET)
            self.assertAlmostEqual(gain * 0.047 + gr.MOVING_KD * 0.26, gr.OPENING_EFFORT_BUDGET)

    def test_velocity_resolution_does_not_trip_for_first_code_near_limit(self):
        state = dict(code=1, position=0.5, velocity=0.300366, torque=0.32, mos=29)
        self.assertIsNone(gr.feedback_violation(state, 0.5, 0, 1))
        state["velocity"] = -0.32967
        self.assertIn("速度", gr.feedback_violation(state, 0.5, 0, 1))

    def test_slow_and_stationary_encoder(self):
        for speed, stalled in ((0.075, False), (0.03, False), (0.0, True)):
            g = gr.Gripper("left", "mock", {})
            clock, pos, peak_lead = 0.0, 0.12, 0.0
            def sample(ref):
                nonlocal pos, peak_lead
                peak_lead = max(peak_lead, abs(ref-pos))
                pos = max(ref, pos-speed*gr.PERIOD)
                return dict(code=1, position=pos, velocity=-speed if pos > 0 else 0.0, torque=0.1, mos=25)
            def step(t):
                nonlocal clock
                clock += t
                g.permitted_at = clock
            with patch("gripper_control.time.monotonic", side_effect=lambda: clock), \
                 patch.object(g.cancel, "wait", side_effect=step):
                if stalled:
                    with self.assertRaisesRegex(ValueError, "位置持续无进展"):
                        g.move(pos, 0, sample)
                    self.assertEqual(g.snapshot()["last_fault"]["position"], 0.12)
                else:
                    g.move(pos, 0, sample)
                    self.assertLess(pos, 0.015)
            self.assertLess(peak_lead, gr.TRACK_LIMIT)

    def test_speed_spike_gets_one_braking_cycle_only_away_from_goal(self):
        cases = [
            (True, 0.32967, 0.13, 0.12, False),
            (True, 0.32967, 0.32967, 0.12, True),
            (False, 0.373626, 0.13, 0.12, False),
            (False, 0.373626, 0.373626, 0.12, True),
            (False, 0.373626, 0.13, 0.02, True),
            (False, 0.381, 0.13, 0.12, True),
        ]
        for opening, first, second, goal, stops in cases:
            with self.subTest(opening=opening, second=second, goal=goal, first=first):
                points = {"open": 0.12, "close": 0.0} if opening else {"open": 0.0, "close": 0.12}
                g = gr.Gripper("left", "hardware", points)
                g.permitted_at = time.monotonic()
                pending = iter([first, second])

                def exchange(reference):
                    g.permitted_at = time.monotonic()
                    return dict(position=reference, velocity=next(pending, 0.10 if reference < goal else 0.0),
                                torque=0.3, code=1, mos=25)

                with patch.object(g.cancel, "wait"):
                    if stops:
                        with self.assertRaisesRegex(ValueError, "速度过限"):
                            g.move(0, goal, exchange, opening=opening)
                    else:
                        g.move(0, goal, exchange, opening=opening)
                        self.assertEqual(g.snapshot()["actual"], goal)

    def test_right_move_does_not_trip_on_travel_speed(self):
        for direction in (-1, 1):
            with self.subTest(direction=direction):
                goal = direction * 0.3769
                g = gr.Gripper("right", "hardware", {"open": goal, "close": 0.0})
                g.permitted_at = time.monotonic()

                def exchange(reference):
                    g.permitted_at = time.monotonic()
                    return dict(position=reference, velocity=direction * 0.358974 if reference != goal else 0,
                                torque=direction * 0.173382, code=1, mos=31)

                with patch.object(g.cancel, "wait"):
                    g.move(0.0, goal, exchange, opening=True)
                self.assertEqual(g.snapshot()["actual"], goal)
                self.assertNotIn("last_fault", g.snapshot())

    def test_right_gain_remains_within_effort_budget_through_reported_speed(self):
        reference = -0.1013602655
        state = dict(position=-0.0627527276, velocity=-0.358974359)
        gain = gr.motion_gain(reference, state, -1, gr.OPENING_KP, gr.OPENING_EFFORT_BUDGET, speed_brake=False)
        self.assertGreater(gain, 0.0)
        effort = gain * abs(reference - state["position"]) + gr.MOVING_KD * abs(state["velocity"])
        self.assertLessEqual(effort, gr.OPENING_EFFORT_BUDGET)

    def test_can1_reference_follows_encoder_progress_in_both_directions(self):
        fixed_step = gr.SPEED * gr.PERIOD
        for side, direction in (("left", 1), ("right", 1), ("right", -1)):
            with self.subTest(side=side, direction=direction):
                goal = direction * 0.12
                g = gr.Gripper(side, "hardware", {"open": goal, "close": 0.0})
                g.permitted_at = time.monotonic()
                position = 0.0
                references = [position]

                def exchange(reference):
                    nonlocal position
                    g.permitted_at = time.monotonic()
                    lead = direction * (reference-position)
                    self.assertLessEqual(lead, gr.TRACK_LIMIT - 0.003 + 1e-9)
                    self.assertLessEqual(direction * reference, abs(goal))
                    references.append(reference)
                    travel = min(lead, 0.006)
                    position += direction * travel
                    return dict(position=position, velocity=direction * travel / gr.PERIOD,
                                torque=0.20, code=1, mos=25)

                with patch.object(g.cancel, "wait"):
                    g.move(position, goal, exchange, opening=True)
                steps = [abs(b-a) for a, b in zip(references, references[1:])]
                self.assertAlmostEqual(steps[0], fixed_step)
                if side == "right":
                    self.assertGreater(max(steps), fixed_step)
                else:
                    self.assertAlmostEqual(max(steps), fixed_step)
                self.assertEqual(g.snapshot()["actual"], goal)

    def test_recorded_closing_sample_commands_damping_without_position_drive(self):
        measurements = dict(position=-0.255779, velocity=0.373626)
        gain = gr.motion_gain(-0.226931, measurements, 1, gr.RIGHT_KP, gr.CLOSING_EFFORT_BUDGET)
        self.assertEqual(gain, 0.0)
        # At the same position while stationary the controller may close gently.
        measurements["velocity"] = 0.0
        self.assertGreater(gr.motion_gain(-0.226931, measurements, 1,
                                          gr.RIGHT_KP, gr.CLOSING_EFFORT_BUDGET), 0.0)

    def test_approach_closes_residual_with_static_friction_and_bounded_effort(self):
        drive_budget = gr.CLOSING_EFFORT_BUDGET
        final_budget = gr.RIGHT_CLOSING_FINAL_BUDGET
        for direction in (-1, 1):
            goal = direction * 0.083352
            q = direction * 0.044442
            assist = 0.0
            for _ in range(100):
                state = dict(position=q, velocity=0.0)
                gain = gr.motion_gain(goal, state, direction, gr.RIGHT_KP, drive_budget)
                assist = gr.final_approach_torque(goal, goal, state, direction, gain, final_budget, assist)
                effort = gain * (goal-q) + assist
                self.assertLessEqual(abs(effort), final_budget + 1e-10)
                if abs(effort) > 0.285:
                    q += direction * 0.001
                if abs(goal-q) <= gr.POSITION_TOLERANCE:
                    break
            self.assertLessEqual(abs(goal-q), gr.POSITION_TOLERANCE)
            for reference, measured, speed in (
                (goal-direction*0.003, q-direction*0.03, 0.0),
                (goal, q-direction*0.03, direction*0.07),
                (goal, goal+direction*0.01, 0.0),
                (goal, q, 0.0),
            ):
                self.assertEqual(gr.final_approach_torque(reference, goal,
                                 dict(position=measured, velocity=speed), direction, gain, final_budget, assist), 0.0)

    def test_right_closed_approach_does_not_finish_with_visible_gap_residual(self):
        goal = 0.0833524
        q = 0.0688563
        tolerance = gr.RIGHT_CLOSED_TOLERANCE
        budget = gr.RIGHT_CLOSING_FINAL_BUDGET
        assist = 0.0
        for _ in range(100):
            state = dict(position=q, velocity=0.0)
            kp = gr.motion_gain(goal, state, 1, gr.RIGHT_KP, gr.CLOSING_EFFORT_BUDGET)
            assist = gr.final_approach_torque(goal, goal, state, 1, kp, budget, assist,
                                              tolerance, gr.RIGHT_CLOSED_ASSIST_MAX)
            self.assertLessEqual(kp*(goal-q)+assist, budget + 1e-10)
            if kp*(goal-q)+assist > 0.285:
                q += 0.0005
            if goal-q <= tolerance:
                break
        self.assertLessEqual(goal-q, tolerance)
        self.assertEqual(gr.final_approach_torque(goal, goal, dict(position=q, velocity=0),
                                                  1, kp, budget, assist, tolerance,
                                                  gr.RIGHT_CLOSED_ASSIST_MAX), 0.0)

    def test_right_close_reserves_effort_for_transmitted_position_and_velocity(self):
        limits = (12.5, 30.0, 10.0)
        budget = gr.RIGHT_CLOSING_FINAL_BUDGET
        for direction in (1, -1):
            with self.subTest(direction=direction):
                goal = direction * 0.08335240711070391
                q = direction * 0.0707637140459294
                velocity = -30.0 / 4095
                torque = gr.final_approach_torque(
                    goal, goal, dict(position=q, velocity=velocity), direction, gr.RIGHT_KP,
                    budget, gr.RIGHT_CLOSED_ASSIST_MAX, gr.RIGHT_CLOSED_TOLERANCE,
                    gr.RIGHT_CLOSED_ASSIST_MAX, right_endstop_limits=limits)
                p0, p1, v0, v1, kp, d0, d1, t0 = gr.mit(goal, limits, kp=gr.RIGHT_KP, kd=gr.MOVING_KD, torque=torque)
                wire_pos = 25 * ((p0 << 8) | p1) / 65535 - 12.5
                wire_vel = 60 * ((v0 << 4) | (v1 >> 4)) / 4095 - 30
                wire_kp = 500 * (((v1 & 15) << 8) | kp) / 4095
                wire_kd = 5 * ((d0 << 4) | (d1 >> 4)) / 4095
                wire_torque = 20 * (((d1 & 15) << 8) | t0) / 4095 - 10
                effort = (wire_kp * abs(wire_pos-q) + wire_kd * abs(wire_vel-velocity)
                          + abs(wire_torque))
                self.assertGreater(effort, 0.325)
                self.assertLessEqual(effort, budget)

    def test_right_close_keeps_assist_during_small_forward_speed_recovery(self):
        goal = 0.0833524

        def assist(residual, velocity):
            return gr.final_approach_torque(
                goal, goal, dict(position=goal-residual, velocity=velocity), 1, gr.RIGHT_KP,
                gr.RIGHT_CLOSING_FINAL_BUDGET, 0.18, gr.RIGHT_CLOSED_TOLERANCE,
                gr.RIGHT_CLOSED_ASSIST_MAX, right_endstop_limits=(12.5, 30, 10))

        self.assertGreater(assist(0.012589, 0.0513), 0.10)
        self.assertLess(assist(0.012589, 0.08), assist(0.012589, 0.0513))
        self.assertLess(assist(0.004, 0.0513), assist(0.012589, 0.0513))
        self.assertEqual(assist(0.012589, 0.1245), 0.0)
        self.assertEqual(assist(0.012589, -0.0513), 0.0)
        self.assertEqual(assist(0.002, 0.0), 0.0)

    def test_obstruction_stops_and_disables(self):
        state = self.hardware_error(True)
        self.assertFalse(state["busy"])
        self.assertIn("力矩过限", state["note"])
        self.assertEqual(state["last_fault"]["torque"], 0.6)
        self.assertEqual(state["last_fault"]["target"], 0.0)

    def test_missing_disable_ack_locks_channel(self):
        state = self.hardware_error(False)
        self.assertFalse(state["available"])
        self.assertTrue(state["release_unknown"])
