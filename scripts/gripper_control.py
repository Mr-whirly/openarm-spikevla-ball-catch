"""Bounded ID8 position moves using the previously exercised DM MIT jog protocol."""
import math
from pathlib import Path
import socket
import struct
import threading
import time

import read_motor_status as status

MOTOR, REPLY = 8, 0x18
KP, KD = 5.0, 0.15
RIGHT_KP = 6.3  # can1 startup test moved at 0.300 N·m peak feedback
SPEED, PERIOD = 0.10, 0.035
TRACK_LIMIT = 0.05  # maximum measured motor-to-reference error, rad
CLOSING_TORQUE_TRIP = 0.35
OPENING_TORQUE_TRIP = 0.48
CLOSING_EFFORT_BUDGET = 0.30
RIGHT_CLOSING_FINAL_BUDGET = 0.33  # estimate before encoding, below the 0.35 feedback trip
OPENING_EFFORT_BUDGET = 0.42
OPENING_KP, MOVING_KD = 9.0, 0.65
SLOW_SPEED, BRAKE_SPEED = 0.14, 0.26
# One half of a 12-bit feedback step at the verified ±30 rad/s scale.
VELOCITY_HALF_COUNT = 30.0 / 4095
VELOCITY_LIMIT = 0.30 + VELOCITY_HALF_COUNT
OPENING_TRANSIENT_LIMIT = 0.35
CLOSING_TRANSIENT_LIMIT = 0.38
PROGRESS_STEP = 0.0012
POSITION_TOLERANCE = 0.015
RIGHT_CLOSED_TOLERANCE = 0.003
SETTLE_SPEED = 0.045
RIGHT_CLOSED_ASSIST_CUTOFF = 0.10  # taper out closing assistance at this speed
FINAL_ASSIST_STEP = 0.015  # N·m per feedback cycle
FINAL_ASSIST_MAX = 0.20
RIGHT_CLOSED_ASSIST_MAX = 0.28
SIDES = {"left": "can0", "right": "can1"}


def encode(value, low, high, bits):
    return int((min(max(value, low), high) - low) / (high - low) * ((1 << bits) - 1))


def wire_value(value, low, high, bits):
    return low + encode(value, low, high, bits) * (high - low) / ((1 << bits) - 1)


def mit(position, limits, kp=KP, kd=KD, torque=0.0):
    pmax, vmax, tmax = limits
    p = encode(position, -pmax, pmax, 16)
    v = encode(0, -vmax, vmax, 12)
    stiffness = encode(kp, 0, 500, 12)
    damping = encode(kd, 0, 5, 12)
    effort = encode(torque, -tmax, tmax, 12)
    return bytes((p >> 8, p & 255, v >> 4, ((v & 15) << 4) | (stiffness >> 8),
                  stiffness & 255, damping >> 4, ((damping & 15) << 4) | (effort >> 8), effort & 255))


def command(sock, payload):
    if len(payload) != 8:
        raise ValueError("Expected 8 bytes")
    # Only the gripper motor ID can receive commands.
    sock.send(struct.pack("=IBBBB64s", MOTOR, 8, 1, 0, 0, payload))


def gripper_reply(sock, limits, timeout=0.06):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        sock.settimeout(max(0.001, deadline - time.monotonic()))
        raw = sock.recv(72)
        can_id, length = struct.unpack_from("=IB", raw)
        if can_id & socket.CAN_ERR_FLAG:
            raise RuntimeError("CAN reported a bus error")
        if can_id != REPLY or length != 8:
            continue
        b = raw[8:16]
        if b[0] & 15 != MOTOR:
            continue
        pmax, vmax, tmax = limits
        return {
            "code": b[0] >> 4,
            "position": ((b[1] * 256 + b[2]) * 2 / 65535 - 1) * pmax,
            "velocity": ((b[3] * 16 + (b[4] >> 4)) * 2 / 4095 - 1) * vmax,
            "torque": (((b[4] & 15) * 256 + b[5]) * 2 / 4095 - 1) * tmax,
            "mos": b[6],
        }
    raise TimeoutError("No fresh response from ID8/0x18")


def fresh(sock, limits, timeout=0.1):
    # Discard unconsumed replies, including status packets from UI polling.
    sock.setblocking(False)
    for _ in range(64):
        try:
            sock.recv(72)
        except BlockingIOError:
            break
    sock.settimeout(timeout)
    sock.send(status.packet(status.payload(MOTOR), fd=True))
    return gripper_reply(sock, limits, timeout)


def wait_code(sock, limits, code, attempts):
    for _ in range(attempts):
        try:
            state = fresh(sock, limits)
        except (TimeoutError, OSError):
            continue
        if state["code"] == code:
            return state
        if code == 1 and state["code"] not in (0, 1):
            raise RuntimeError(f"Fault status during enable: {state['code']}")
    raise RuntimeError(f"No confirmed status {code} from ID8/0x18")


def open_socket(interface):
    if interface not in ("can0", "can1"):
        raise ValueError("未知夹爪通道")
    if (Path("/sys/class/net") / interface / "mtu").read_text().strip() != "72":
        raise RuntimeError("夹爪接口未配置为 CAN FD")
    sock = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    try:
        sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FD_FRAMES, 1)
        sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER, struct.pack("=II", REPLY, 0xc00007ff))
        sock.setsockopt(socket.SOL_CAN_RAW, getattr(socket, "CAN_RAW_ERR_FILTER", 2), struct.pack("=I", 0x1fffffff))
        sock.bind((interface,))
        return sock
    except BaseException:
        sock.close()
        raise


def read_gripper_mode(sock):
    return status.read_control_mode(sock, MOTOR)


def preflight(sock):
    values = {"CTRL_MODE": read_gripper_mode(sock)}
    for rid in (7, 8, 21, 22, 23):
        response = status.transact(sock, MOTOR, [], rid=rid)
        if response is None or response["response_can_id"] != REPLY:
            raise RuntimeError(f"Readback failed for {status.RIDS[rid]}")
        values[status.RIDS[rid]] = response["value"]
    if (values["MST_ID"], values["ESC_ID"], values["CTRL_MODE"]) != (REPLY, MOTOR, 1):
        raise RuntimeError(f"Unexpected motor routing or mode: {values}")
    limits = tuple(values[key] for key in ("PMAX", "VMAX", "TMAX"))
    if limits != (12.5, 30.0, 10.0):
        raise RuntimeError(f"Unexpected encoder ranges: {limits}")
    baseline = [fresh(sock, limits) for _ in range(3)]
    if any(sample["code"] != 0 or abs(sample["velocity"]) > 0.06 or sample["mos"] >= 60 for sample in baseline):
        raise RuntimeError(f"Gripper is not disabled and stationary: {baseline}")
    if max(s["position"] for s in baseline) - min(s["position"] for s in baseline) > 0.008:
        raise RuntimeError(f"Gripper position was changing before enable: {baseline}")
    return values, limits, baseline[-1]


def valid_points(points):
    if set(points) != {"open", "close"}:
        return False
    return (all(type(q) in (float, int) and math.isfinite(q) and abs(q) < 12.5 for q in points.values())
            and 0.04 <= abs(points["open"] - points["close"]) <= 1.65)


def capture_point(side):
    with open_socket(SIDES[side]) as sock:
        _, _, measured = preflight(sock)
        return measured["position"]


def feedback_violation(state, ref, low, high, torque_trip=CLOSING_TORQUE_TRIP,
                       speed_limit=VELOCITY_LIMIT):
    """Return the first tripped check from this sample in priority order."""
    q, velocity, torque = state["position"], state["velocity"], state["torque"]
    if state["code"] != 1:
        return f"驱动状态 {state['code']}（预期 1）"
    if state["mos"] >= 60:
        return f"MOS 温度 {state['mos']} °C ≥ 60 °C"
    if abs(torque) > torque_trip:
        return f"力矩过限：|{torque:.3f}| > {torque_trip:.3f} N·m"
    if speed_limit is not None and abs(velocity) > speed_limit:
        return f"速度过限：|{velocity:.3f}| rad/s（本次检查上限 {speed_limit:.3f} rad/s）"
    if not low-0.02 <= q <= high+0.02:
        return f"位置 {q:.4f} rad 超出允许范围 [{low-0.02:.4f}, {high+0.02:.4f}]"
    if abs(q-ref) > TRACK_LIMIT:
        return f"跟踪偏差 {abs(q-ref):.4f} rad > {TRACK_LIMIT:.3f} rad"
    return None


def motion_gain(reference, state, direction, base_gain, effort_budget, *, speed_brake=True):
    """Budget position drive and damping, optionally reducing gain by forward speed."""
    velocity = state["velocity"]
    if speed_brake:
        forward_speed = direction * velocity
        speed_fraction = (BRAKE_SPEED-forward_speed) / (BRAKE_SPEED-SLOW_SPEED)
        base_gain *= max(0.0, min(1.0, speed_fraction))
    # Reserve effort for the damper using the last measured state. The feedback
    # trip remains separate because the state can change before the next reply.
    position_budget = max(0.0, effort_budget - MOVING_KD * abs(velocity))
    error = abs(reference - state["position"])
    return min(base_gain, position_budget / max(error, 1e-6))


def final_approach_torque(reference, goal, state, direction, kp, effort_budget, previous,
                          tolerance=POSITION_TOLERANCE, max_assist=FINAL_ASSIST_MAX,
                          *, right_endstop_limits=None):
    """Briefly add drive near the goal while keeping the estimated effort bounded."""
    error = direction * (goal - state["position"])
    speed = abs(state["velocity"])
    if abs(goal-reference) >= 0.001 or error <= tolerance:
        return 0.0
    reserved = kp * abs(reference-state["position"]) + MOVING_KD * speed
    taper = 1.0
    if speed >= SETTLE_SPEED:
        forward_speed = direction * state["velocity"]
        if right_endstop_limits is None or not 0 < forward_speed < RIGHT_CLOSED_ASSIST_CUTOFF:
            return 0.0
        # Let damping take over as the claw accelerates or approaches the target.
        taper = min((RIGHT_CLOSED_ASSIST_CUTOFF-forward_speed) / (RIGHT_CLOSED_ASSIST_CUTOFF-SETTLE_SPEED),
                    (error-tolerance) / (2 * PERIOD * forward_speed))
    if right_endstop_limits is not None:
        pmax, vmax, tmax = right_endstop_limits
        pos = wire_value(reference, -pmax, pmax, 16)
        vel = wire_value(0, -vmax, vmax, 12)
        reserved = (wire_value(kp, 0, 500, 12) * abs(pos-state["position"])
                    + wire_value(MOVING_KD, 0, 5, 12) * abs(vel-state["velocity"]))
        # MIT truncates toward the negative end of the effort range. Reserve
        # one count so rounding cannot add effort in the closing direction.
        if direction < 0:
            reserved += 2 * tmax / 4095
    headroom = max(0.0, effort_budget - reserved)
    return direction * min(abs(previous) + FINAL_ASSIST_STEP, taper * min(max_assist, headroom))


class Gripper:
    def __init__(self, side, mode, points):
        self.bus = SIDES[side]
        self.kp = RIGHT_KP if side == "right" else KP
        self.mock = mode == "mock"
        self.points = ({"open": 0.12, "close": 0.0} if self.mock else dict(points))
        self.cancel = threading.Event()
        self.thread = None
        self.permitted_at = 0.0
        self.lock = threading.Lock()
        self.data = dict(busy=False, available=valid_points(self.points), points=self.points.copy(),
                         actual=self.points["open"] if self.mock else None, note="待命")

    def update(self, **changes):
        with self.lock:
            self.data.update(changes)

    def snapshot(self):
        with self.lock:
            return self.data.copy()

    def start(self, action, percent=None):
        if action not in ("open", "close", "position") or not self.snapshot()["available"]:
            return
        if self.thread and self.thread.is_alive():
            return
        if action == "position" and (type(percent) not in (int, float) or not 0 <= percent <= 100):
            return
        self.cancel.clear()
        percent = 100 if action == "open" else 0 if action == "close" else percent
        self.update(busy=True, target_percent=percent, last_fault=None, note=f"正在定位至 {percent:g}%")
        self.thread = threading.Thread(target=self.run, args=(action, percent))
        self.thread.start()

    def check_lease(self):
        if self.cancel.is_set() or time.monotonic() - self.permitted_at > 0.35:
            raise InterruptedError("夹爪动作已停止")

    def move(self, initial, goal, exchange, opening=False, tolerance=POSITION_TOLERANCE):
        low, high = sorted(self.points.values())
        ref = q = previous_q = initial
        direction = 1 if goal >= initial else -1
        right = self.bus == SIDES["right"]
        startup_step = SPEED * PERIOD
        started = time.monotonic()
        travel_time = abs(goal-initial) / SPEED
        deadline = started + 2 * travel_time + 3
        torque_trip = OPENING_TORQUE_TRIP if opening else CLOSING_TORQUE_TRIP
        transient_limit = OPENING_TRANSIENT_LIMIT if opening else CLOSING_TRANSIENT_LIMIT
        braking_room = 0.03 if opening else 0.04
        progress_q, progress_at = initial, started
        overspeed = False
        settled = 0
        while True:
            self.check_lease()
            lead = direction * (ref-q)
            lead_room = max(0.0, TRACK_LIMIT - 0.003 - lead)
            # On CAN1, carry forward the last measured advance and add a small
            # increment to build the reference lead gradually from a standstill.
            advance = max(0.0, direction * (q-previous_q)) if right else 0.0
            step = min(startup_step + advance, lead_room)
            ref += direction * min(abs(goal-ref), step)
            state = exchange(ref)
            now = time.monotonic()
            previous_q, q = q, state["position"]
            self.update(actual=q)
            speed_limit = None
            if not right:
                # Give the damper one feedback cycle to arrest a forward
                # spike when the left gripper is still away from its target.
                can_brake = (not overspeed and direction * state["velocity"] > 0
                             and direction * (goal-q) >= braking_room)
                speed_limit = transient_limit if can_brake else VELOCITY_LIMIT
                overspeed = abs(state["velocity"]) > VELOCITY_LIMIT
            reason = feedback_violation(state, ref, low, high, torque_trip, speed_limit)
            if not reason:
                if direction * (q-progress_q) >= PROGRESS_STEP:
                    progress_q, progress_at = q, now
                elif direction * (ref-q) >= 0.04 and now-progress_at >= 0.8:
                    reason = "位置持续无进展"
            at_goal = abs(goal-ref) < 0.001 and abs(q-goal) <= tolerance
            settled = settled + 1 if at_goal and abs(state["velocity"]) < SETTLE_SPEED else 0
            if not reason and settled >= 3:
                return
            if not reason and (now >= deadline or (abs(goal-q) > tolerance and now-progress_at >= 2)):
                reason = "到位超时"
            if reason:
                self.update(last_fault=dict(bus=self.bus, motor=MOTOR, reason=reason,
                                            timestamp=time.time(), elapsed=now-started,
                                            start=initial, reference=ref, target=goal, **state))
                raise ValueError(f"{self.bus} ID8 {reason} · 已移动 {q-initial:+.4f} / "
                                 f"目标 {goal-initial:+.4f} rad · 力矩 {state['torque']:+.3f} N·m")
            self.cancel.wait(PERIOD)

    def hardware_move(self, goal):
        with open_socket(self.bus) as sock:
            _, limits, state = preflight(sock)
            initial = state["position"]
            low, high = sorted(self.points.values())
            if not low-0.015 <= initial <= high+0.015:
                raise ValueError("当前位置超出已记录工作范围，请复核端点")
            self.check_lease()
            open_direction = 1 if self.points["open"] > self.points["close"] else -1
            direction = 1 if goal >= initial else -1
            opening = direction == open_direction and goal != initial
            base_gain = OPENING_KP if opening else self.kp
            effort_budget = OPENING_EFFORT_BUDGET if opening else CLOSING_EFFORT_BUDGET
            right = self.bus == SIDES["right"]
            right_closing = right and not opening
            right_endstop = right_closing and goal == self.points["close"]
            final_budget = RIGHT_CLOSING_FINAL_BUDGET if right_closing else effort_budget
            tolerance = RIGHT_CLOSED_TOLERANCE if right_endstop else POSITION_TOLERANCE
            max_assist = RIGHT_CLOSED_ASSIST_MAX if right_endstop else FINAL_ASSIST_MAX
            assist = 0.0

            def exchange(q):
                nonlocal state, assist
                kp = motion_gain(q, state, direction, base_gain, effort_budget, speed_brake=not right)
                assist = final_approach_torque(q, goal, state, direction, kp, final_budget, assist,
                                               tolerance, max_assist,
                                               right_endstop_limits=limits if right_endstop else None)
                command(sock, mit(q, limits, kp=kp, kd=MOVING_KD, torque=assist))
                state = fresh(sock, limits)
                return state

            try:
                command(sock, mit(initial, limits, kp=0, kd=0))
                command(sock, b"\xff"*7 + b"\xfc")
                command(sock, mit(initial, limits, kp=0, kd=0))
                state = wait_code(sock, limits, 1, attempts=3)
                if abs(state["position"]-initial) > 0.025 or abs(state["velocity"]) > 0.2:
                    raise ValueError("使能后位置或速度异常")
                self.move(initial, goal, exchange, opening, tolerance)
            finally:
                for _ in range(4):
                    try:
                        command(sock, b"\xff"*7 + b"\xfd")
                        wait_code(sock, limits, 0, attempts=1)
                        break
                    except (OSError, RuntimeError):
                        continue
                else:
                    self.update(available=False, release_unknown=True)
                    raise RuntimeError("下使能未获确认，请核对现场并使用实体急停")

    def run(self, action, percent=None):
        try:
            goal = (self.points["close"] + (self.points["open"] - self.points["close"]) * percent / 100
                    if action == "position" else self.points[action])
            if self.mock:
                def simulate(q):
                    return dict(position=q, torque=0, velocity=0, code=1, mos=25)
                self.move(self.snapshot()["actual"], goal, simulate)
            else:
                self.hardware_move(goal)
            note = (f"已到 {percent:g}% 开度" if action == "position" else
                    "已到张开位" if action == "open" else "已到闭合位") + " · 已下使能"
        except Exception as exc:
            note = str(exc) or type(exc).__name__
        self.update(busy=False, note=note)

    def stop(self, join=False):
        self.cancel.set()
        if join and self.thread:
            self.thread.join()
