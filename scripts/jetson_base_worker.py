"""Jetson can2 worker for the real Base catch session.

The local workbench owns the session. This process owns the CAN2 socket and
drives the seven right-arm joints from a time-parameterised trajectory. ID8 is
kept disabled until the gripper RPC explicitly enables it. Every exit path
disables IDs 1..8.
"""
from __future__ import annotations
import json, math, os, select, socket, struct, subprocess, sys, time

BUS = "can2"
IDS = tuple(range(1, 9))
ARM_IDS = tuple(range(1, 8))
SCALES = [(12.5,45.,54.), (12.5,45.,54.), (12.5,10.,28.),
          (12.5,10.,28.), (12.5,30.,10.), (12.5,30.,10.),
          (12.5,30.,10.), (12.5,30.,10.)]
LIMITS = [(-1.3,2.0), (-0.174533,2.0), (-1.570796,1.570796),
          (0.,2.443461), (-1.570796,1.570796), (-0.785398,0.785398),
          (-0.907571211,0.907571211), (-1.0698751987,1.4052128013)]
# SSH/USB startup can briefly block while the 14 CAN mode acknowledgements are
# exchanged. Keep a bounded disconnect watchdog, but avoid treating a short
# transport hiccup as a motion fault.
HEARTBEAT_TIMEOUT = 5.0
FEEDBACK_TIMEOUT = .12


def emit(**msg):
    print(json.dumps(msg, ensure_ascii=False, allow_nan=False, separators=(",", ":")), flush=True)


def require(ok, message):
    if not ok:
        raise RuntimeError(message)


def frame(can_id, data):
    require(len(data) == 8, "CAN payload length")
    return struct.pack("=IBB2x8s56x", can_id, 8, 1, data)


def unpack(raw):
    require(len(raw) == 72, "unexpected CAN frame size")
    can_id, length = struct.unpack_from("=IB", raw)
    require(length == 8 and 0 <= can_id <= 0x7ff, "unexpected CAN frame")
    return can_id, raw[8:16]


def decode(mid, data):
    require(len(data) == 8 and data[0] & 15 == mid, "wrong motor feedback")
    p, v, t = SCALES[mid - 1]
    return {"code": data[0] >> 4,
            "q": ((data[1] << 8 | data[2]) / 65535. * 2 - 1) * p,
            "v": ((data[3] << 4 | data[4] >> 4) / 4095. * 2 - 1) * v,
            "tau": (((data[4] & 15) << 8 | data[5]) / 4095. * 2 - 1) * t,
            "mos": data[6], "rotor": data[7]}


def mit(mid, q, kp=8., kd=.45, torque=0.):
    pmax, vmax, tmax = SCALES[mid - 1]
    def enc(x, lo, hi, bits):
        return int((min(max(x, lo), hi) - lo) / (hi - lo) * ((1 << bits) - 1))
    qv = enc(q, -pmax, pmax, 16)
    vv = enc(0., -vmax, vmax, 12)
    kv = enc(kp, 0., 500., 12)
    dv = enc(kd, 0., 5., 12)
    tv = enc(torque, -tmax, tmax, 12)
    return bytes((qv >> 8, qv & 255, vv >> 4,
                  ((vv & 15) << 4) | kv >> 8, kv & 255, dv >> 4,
                  ((dv & 15) << 4) | tv >> 8, tv & 255))


def request(sock, mid):
    sock.send(frame(0x7ff, bytes((mid, 0, 0xcc, 0, 0, 0, 0, 0))))
    deadline = time.monotonic() + FEEDBACK_TIMEOUT
    while time.monotonic() < deadline:
        sock.settimeout(max(.001, deadline-time.monotonic()))
        can_id, data = unpack(sock.recv(72))
        if can_id == 0x10+mid and data[0] & 15 == mid and data[:3] != bytes((mid,0,0x33)):
            return decode(mid, data)
    raise RuntimeError(f"ID{mid} 反馈超时")


def set_mode(sock, mid, enabled):
    sock.send(frame(mid, bytes.fromhex("fffffffffffffffc" if enabled else "fffffffffffffffd")))
    deadline = time.monotonic() + .15
    while time.monotonic() < deadline:
        try:
            state = request(sock, mid)
            if state["code"] == (1 if enabled else 0):
                return state
        except (OSError, RuntimeError):
            pass
    raise RuntimeError(f"ID{mid} 未确认{'使能' if enabled else '失能'}")


def validate_pose(q, feedback_margin=0.0):
    require(isinstance(q, list) and len(q) == 7 and all(type(x) in (int,float) and math.isfinite(x) for x in q), "七轴目标无效")
    require(type(feedback_margin) in (int, float) and math.isfinite(feedback_margin) and feedback_margin >= 0,
            "目标范围参数无效")
    require(all(lo - feedback_margin <= x <= hi + feedback_margin
                for x,(lo,hi) in zip(q, LIMITS[:7])), "七轴目标越限")


def validate_gains(values, name, default):
    if values is None:
        return [default] * 7
    require(isinstance(values, list) and len(values) == 7
            and all(type(x) in (int, float) and math.isfinite(x) for x in values),
            f"{name} 参数无效")
    require(all(0.0 <= float(x) <= (60.0 if name == "kp" else 5.0) for x in values),
            f"{name} 超出受控范围")
    return list(map(float, values))


def run():
    require(socket.gethostname() == "lucid-atlas", "不是 OpenArm Jetson")
    require(subprocess.run(["systemctl","is-active","--quiet","luxi-robot.service"]).returncode != 0,
            "检测到整机控制服务仍在运行")
    sockets = {}
    for bus in ("can1", "can2"):
        s = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        s.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FD_FRAMES, 1)
        s.bind((bus,)); sockets[bus] = s
    sock = sockets[BUS]
    enabled = set()
    initial = {"can1": {}, "can2": {}}
    try:
        for bus, current_sock in sockets.items():
            for mid in IDS:
                state = request(current_sock, mid)
                require(state["code"] == 0 and state["mos"] < 70, f"{bus} ID{mid} 未失能或温度异常")
                initial[bus][mid] = state["q"]
        emit(phase="starting", note="can1/can2 已核验，等待工作台接管", q_rad=[initial[BUS][i] for i in ARM_IDS],
             motors=[], initial=initial[BUS])
        heartbeat = time.monotonic()
        phase = "starting"
        trajectory = None
        left_goal = None
        left_started = None
        manual_from = None
        manual_target = None
        manual_started = None
        manual_command_q = None
        manual_duration = .55
        manual_kp = [8.0] * 7
        manual_kd = [.45] * 7
        grip_feedback = None
        grip_command_q = None
        grip_from = None
        grip_target = None
        grip_started = None
        grip_kp, grip_kd, grip_torque = 8.0, .45, 0.0
        grip_duration = .35
        last_grip = 0.0
        # The preparation-hold mode uses the exact disabled feedback captured
        # by the workbench. Keep refreshing that pose after the one-time
        # enable, so the arms do not rely on a stale last CAN command.
        hold_right = [initial[BUS][i] for i in ARM_IDS]
        hold_left = None
        last_feedback = 0.
        last_emit = 0.
        try:
            while True:
                readable, _, _ = select.select([sys.stdin], [], [], .003)
                if readable:
                    line = sys.stdin.readline()
                    if not line:
                        raise RuntimeError("工作台连接断开")
                    msg = json.loads(line)
                    op = msg.get("op")
                    if op == "beat":
                        heartbeat = time.monotonic()
                    elif op == "start":
                        require(msg.get("confirmed") is True, "缺少真机确认")
                        # Enabling both arms requires a short sequence of
                        # CAN acknowledgements. Heartbeats are already queued
                        # on stdin during this startup section, so refresh the
                        # watchdog when the request is accepted instead of
                        # measuring the enable sequence as a dead connection.
                        heartbeat = time.monotonic()
                        left_goal = msg.get("left_q_rad")
                        if left_goal is not None:
                            validate_pose(left_goal)
                            for mid in ARM_IDS:
                                enabled.add(("can1", mid)); set_mode(sockets["can1"], mid, True)
                                # Refresh the exact pre-enable feedback as
                                # soon as each motor is enabled. This avoids a
                                # transient gap while the remaining joints are
                                # being acknowledged on CAN.
                                sockets["can1"].send(frame(mid, mit(mid, initial["can1"][mid])))
                        for mid in ARM_IDS:
                            enabled.add((BUS, mid)); set_mode(sock, mid, True)
                            sock.send(frame(mid, mit(mid, initial[BUS][mid])))
                        hold_right = [initial[BUS][i] for i in ARM_IDS]
                        manual_command_q = list(hold_right)
                        grip_feedback = None
                        grip_command_q = None
                        grip_from = grip_target = grip_started = None
                        hold_left = list(left_goal) if left_goal is not None else None
                        left_started = time.monotonic() if left_goal is not None else None
                        phase = "preparing" if left_goal is not None else "ready"
                        emit(phase=phase, note="双臂准备姿态执行中" if left_goal is not None else "右臂七轴已使能，等待轨迹",
                             q_rad=[request(sock,i)["q"] for i in ARM_IDS], motors=[])
                        heartbeat = time.monotonic()
                    elif op == "trajectory":
                        require(phase in ("ready", "succeeded"), "右臂当前不能接收轨迹")
                        points = msg.get("points")
                        require(isinstance(points,list) and 2 <= len(points) <= 1000, "轨迹路点无效")
                        clean=[]; previous=-1.
                        for point in points:
                            delay=point.get("t_rel_s"); q=point.get("q_rad")
                            validate_pose(q)
                            require(type(delay) in (int,float) and math.isfinite(delay) and delay > previous and delay <= 5., "轨迹时间无效")
                            clean.append((float(delay), list(map(float,q)))); previous=float(delay)
                        require(max(abs(a-b) for a,b in zip(initial[BUS].values(), clean[0][1])) <= .08, "轨迹起点偏离接管位")
                        start_delay = msg.get("start_delay_s", 0.)
                        require(type(start_delay) in (int,float) and .02 <= start_delay <= 2., "轨迹起始延迟无效")
                        trajectory=(time.monotonic()+float(start_delay), clean)
                        hold_right = list(clean[-1][1])
                        phase="pending"
                    elif op == "manual_joint":
                        require(phase in ("ready", "succeeded", "manual"), "右臂当前不能接收手动目标")
                        target = msg.get("q_rad")
                        # The encoder feedback can carry a small zero-offset
                        # around a URDF boundary. Keep that measured pose
                        # holdable during manual editing, while the UI still
                        # clamps new targets to the nominal CAN2 range.
                        validate_pose(target, feedback_margin=0.05)
                        if manual_command_q is None:
                            manual_command_q = [request(sock, i)["q"] for i in ARM_IDS]
                        manual_from = list(manual_command_q)
                        manual_target = list(map(float, target))
                        manual_kp = validate_gains(msg.get("kp"), "kp", 8.0)
                        manual_kd = validate_gains(msg.get("kd"), "kd", .45)
                        requested_duration = msg.get("duration_s", .55)
                        require(type(requested_duration) in (int, float) and math.isfinite(requested_duration)
                                and .3 <= requested_duration <= 4.0, "手动目标时长无效")
                        manual_duration = float(requested_duration)
                        manual_started = time.monotonic()
                        hold_right = list(manual_target)
                        trajectory = None
                        phase = "manual"
                    elif op == "cancel":
                        trajectory = None
                        if phase in ("pending", "executing", "succeeded"):
                            phase = "ready"
                    elif op == "rpc":
                        rpc_id=msg.get("rpc_id"); kind=msg.get("kind")
                        try:
                            if kind == "grip_preflight":
                                response=request(sock,8); require(response["code"]==0, "ID8 未失能")
                                grip_feedback = response
                            elif kind == "grip_enable":
                                response=set_mode(sock,8,True); enabled.add((BUS, 8))
                                grip_feedback = response
                                grip_command_q = response["q"]
                                grip_target = None
                            elif kind == "grip_disable":
                                response=set_mode(sock,8,False); enabled.discard((BUS, 8))
                                grip_feedback = response
                                grip_command_q = None
                                grip_target = None
                            elif kind == "grip_exchange":
                                q=float(msg["q"]); kp=float(msg["kp"]); kd=float(msg["kd"]); torque=float(msg["torque"])
                                require((BUS, 8) in enabled, "ID8 尚未使能")
                                require(LIMITS[7][0] <= q <= LIMITS[7][1], "ID8 目标越限")
                                if grip_command_q is None:
                                    grip_command_q = request(sock, 8)["q"]
                                grip_from = grip_command_q
                                grip_target = q
                                grip_started = time.monotonic()
                                grip_kp, grip_kd, grip_torque = kp, kd, torque
                                sock.send(frame(8,mit(8,q,kp,kd,torque))); response=request(sock,8)
                                grip_feedback = response
                                grip_command_q = response["q"]
                            else:
                                raise RuntimeError("未知 RPC")
                            emit(rpc_id=rpc_id, ok=True, state=response)
                        except Exception as exc:
                            emit(rpc_id=rpc_id, ok=False, error=str(exc))
                    elif op == "end":
                        return
                    else:
                        raise RuntimeError("未知工作台操作")
                now=time.monotonic()
                require(now-heartbeat <= HEARTBEAT_TIMEOUT, "工作台心跳超时")
                if phase == "preparing" and left_goal is not None:
                    elapsed = now - left_started
                    u = min(1., max(0., elapsed / 2.0))
                    for mid, target in zip(ARM_IDS, left_goal):
                        q = initial["can1"][mid] + (target - initial["can1"][mid]) * u
                        sockets["can1"].send(frame(mid, mit(mid, q)))
                    if u >= 1.:
                        phase = "ready"
                        emit(phase=phase, note="双臂已到待命姿态，等待轨迹", q_rad=[request(sock,i)["q"] for i in ARM_IDS], motors=[])
                if trajectory and phase in ("pending","executing"):
                    start, points=trajectory; t=now-start
                    if t < 0: continue
                    if t >= points[-1][0]:
                        q=points[-1][1]
                    else:
                        phase="executing"
                        for (ta,qa),(tb,qb) in zip(points,points[1:]):
                            if ta <= t <= tb:
                                u=(t-ta)/(tb-ta); q=[a+(b-a)*u for a,b in zip(qa,qb)]; break
                    for mid, target in zip(ARM_IDS,q):
                        sock.send(frame(mid,mit(mid,target)))
                if phase == "manual" and manual_target is not None:
                    elapsed = now - (manual_started or now)
                    u = min(1., max(0., elapsed / manual_duration))
                    q = [a + (b-a)*u for a,b in zip(manual_from, manual_target)]
                    manual_command_q = q
                    for mid, target in zip(ARM_IDS, q):
                        sock.send(frame(mid, mit(mid, target, manual_kp[mid-1], manual_kd[mid-1])))
                    if u >= 1.:
                        phase = "ready"
                        manual_from = None
                        manual_started = None
                if grip_target is not None and (BUS, 8) in enabled and now-last_grip >= .02:
                    u = min(1., max(0., (now - (grip_started or now)) / grip_duration))
                    q = grip_from + (grip_target - grip_from) * u
                    sock.send(frame(8, mit(8, q, grip_kp, grip_kd, grip_torque)))
                    grip_command_q = q
                    try:
                        grip_feedback = request(sock, 8)
                    except (OSError, RuntimeError):
                        pass
                    if u >= 1.:
                        grip_target = None
                    last_grip = now
                # Preparation-hold and post-trajectory refresh. This keeps the
                # motor controller supplied with a current command while the
                # workbench heartbeat remains present.
                if phase in ("ready", "succeeded") and hold_right is not None:
                    for mid, target in zip(ARM_IDS, hold_right):
                        sock.send(frame(mid, mit(mid, target, manual_kp[mid-1], manual_kd[mid-1])))
                if left_goal is not None and phase in ("ready", "succeeded"):
                    for mid, target in zip(ARM_IDS, hold_left):
                        sockets["can1"].send(frame(mid, mit(mid, target)))
                if now-last_feedback >= .05:
                    states=[request(sock, i) for i in ARM_IDS]
                    if trajectory and phase in ("pending", "executing") and time.monotonic()-trajectory[0] >= trajectory[1][-1][0]:
                        goal = trajectory[1][-1][1]
                        if max(abs(s["q"]-g) for s,g in zip(states,goal)) > .10:
                            raise RuntimeError("右臂轨迹到时但未到位")
                        phase = "succeeded"
                    if any(s["code"] != 1 for s in states) and phase not in ("starting",):
                        raise RuntimeError("右臂反馈显示有电机失能或故障")
                    if now-last_emit >= .1:
                        gripper = None
                        if grip_feedback is not None:
                            gripper = {"available": (BUS, 8) in enabled,
                                       "busy": grip_target is not None,
                                       "actual": grip_feedback.get("q"),
                                       "target": grip_target if grip_target is not None else grip_command_q,
                                       "code": grip_feedback.get("code"),
                                       "velocity": grip_feedback.get("v"),
                                       "torque": grip_feedback.get("tau"),
                                       "mos": grip_feedback.get("mos"),
                                       "note": "执行右夹爪目标" if grip_target is not None else "右夹爪保持"}
                        emit(phase=phase, note={"ready":"等待手动目标或轨迹","manual":"执行手动目标","pending":"轨迹已接收","executing":"右臂执行轨迹","succeeded":"轨迹已到位"}.get(phase,phase),
                             q_rad=[s["q"] for s in states], motors=states, gripper=gripper)
                        last_emit=now
                    last_feedback=now
        finally:
            for bus, mid in reversed(sorted(enabled)):
                try: set_mode(sockets[bus],mid,False)
                except Exception: pass
            emit(phase="idle", note="can2 右臂已全部失能", q_rad=[], motors=[])
    finally:
        for current_sock in sockets.values(): current_sock.close()


if __name__ == "__main__":
    try: run()
    except Exception as exc:
        emit(phase="fault", note=str(exc), error=str(exc))
        raise
