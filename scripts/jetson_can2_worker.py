"""Bounded Jetson can2 single-joint pilot.

The worker permits only right-arm motor ID7. It requires every other motor to
be disabled and stationary, has a heartbeat watchdog, and disables ID7 on every
exit path. It is intentionally separate from the vendor monitor service.
"""
import json, math, os, select, socket, struct, subprocess, sys, time

BUS = "can2"
MOTOR = 7
LIMITS = [(-1.3, 2.0), (-0.174533, 2.0), (-1.570796, 1.570796),
          (0.0, 2.443461), (-1.570796, 1.570796), (-0.785398, 0.785398),
          (-0.907571211, 0.907571211), (-1.0698751987, 1.4052128013)]
SCALES = [(12.5, 45., 54.), (12.5, 45., 54.), (12.5, 10., 28.),
          (12.5, 10., 28.), (12.5, 30., 10.), (12.5, 30., 10.),
          (12.5, 30., 10.), (12.5, 30., 10.)]
PERIOD = .035
# Browser background scheduling can briefly delay a 300 ms UI poll. Keep the
# watchdog short enough for a controlled pilot while allowing one delayed poll.
HEARTBEAT_TIMEOUT = 1.5
MAX_DELTA = .03
NON_TARGET_DRIFT = .005


def emit(**fields):
    print(json.dumps(fields, allow_nan=False, separators=(",", ":")), flush=True)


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


def request(sock, mid):
    payload = bytes((mid, 0, 0xcc, 0, 0, 0, 0, 0))
    sock.send(frame(0x7ff, payload))
    deadline = time.monotonic() + .08
    while time.monotonic() < deadline:
        sock.settimeout(max(.001, deadline - time.monotonic()))
        can_id, data = unpack(sock.recv(72))
        if can_id == 0x10 + mid and data[0] & 15 == mid and data[:3] != bytes((mid, 0, 0x33)):
            return decode(mid, data)
    raise RuntimeError(f"ID{mid} 反馈超时")


def mit(q, kp=8., kd=.45):
    pmax, vmax, tmax = SCALES[MOTOR - 1]
    def enc(x, lo, hi, bits):
        x = min(max(x, lo), hi)
        return int((x - lo) / (hi - lo) * ((1 << bits) - 1))
    qv = enc(q, -pmax, pmax, 16); vv = enc(0., -vmax, vmax, 12)
    kv = enc(kp, 0., 500., 12); dv = enc(kd, 0., 5., 12); tv = enc(0., -tmax, tmax, 12)
    return bytes((qv >> 8, qv & 255, vv >> 4, ((vv & 15) << 4) | kv >> 8,
                  kv & 255, dv >> 4, ((dv & 15) << 4) | tv >> 8, tv & 255))


def set_mode(sock, mid, enabled):
    sock.send(frame(mid, bytes.fromhex("fffffffffffffffc" if enabled else "fffffffffffffffd")))
    deadline = time.monotonic() + .12
    while time.monotonic() < deadline:
        try:
            got = request(sock, mid)
            if got["code"] == (1 if enabled else 0):
                return got
        except (OSError, RuntimeError):
            pass
    raise RuntimeError(f"ID{mid} 未确认{'使能' if enabled else '失能'}")


def run():
    require(socket.gethostname() == "lucid-atlas", "不是 OpenArm Jetson")
    require(subprocess.run(["systemctl", "is-active", "--quiet", "luxi-openarm-monitor.service"]).returncode == 0, "只读监测服务未运行，拒绝控制")
    require(subprocess.check_output(["systemctl", "show", "-p", "ActiveState", "--value", "luxi-robot.service"], text=True).strip() == "inactive", "检测到其他整机控制器")
    with socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW) as sock:
        sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FD_FRAMES, 1)
        sock.bind((BUS,))
        initial = {}
        for mid in range(1, 9):
            m = request(sock, mid)
            require(m["code"] == 0 and m["mos"] < 70, f"ID{mid} 未失能或温度异常")
            initial[mid] = m["q"]
        require(LIMITS[MOTOR - 1][0] < initial[MOTOR] < LIMITS[MOTOR - 1][1], "J7 越限")
        emit(phase="starting", note="can2 已独占，等待工作台目标", actual=initial[MOTOR], target=initial[MOTOR],
             motor=MOTOR, initial=initial)
        goal = initial[MOTOR]
        ref = goal
        enabled = False
        last_beat = time.monotonic()
        last_cmd = 0.
        try:
            while True:
                readable, _, _ = select.select([sys.stdin], [], [], .005)
                if readable:
                    line = sys.stdin.readline()
                    if not line:
                        raise RuntimeError("工作台连接断开")
                    msg = json.loads(line)
                    op = msg.get("op")
                    if op == "beat":
                        last_beat = time.monotonic()
                    elif op == "start":
                        require(msg.get("confirmed") is True, "缺少真机确认")
                        try:
                            set_mode(sock, MOTOR, True)
                            enabled = True
                        except Exception:
                            # A partial enable must never escape the start path.
                            try:
                                set_mode(sock, MOTOR, False)
                            finally:
                                enabled = False
                            raise
                        last_beat = time.monotonic()
                        emit(phase="active", note="右臂 J7 已接管", actual=request(sock, MOTOR)["q"], target=goal,
                             motor=MOTOR, initial=initial)
                    elif op == "joint":
                        q = msg.get("rad")
                        require(enabled and isinstance(q, (int, float)) and math.isfinite(q), "J7 目标无效")
                        require(abs(q - initial[MOTOR]) <= MAX_DELTA, "单次目标超过 0.03 rad")
                        require(LIMITS[MOTOR - 1][0] <= q <= LIMITS[MOTOR - 1][1], "J7 目标越限")
                        goal = float(q)
                    elif op == "end":
                        emit(phase="ending", note="正在失能 J7", actual=request(sock, MOTOR)["q"], target=goal,
                             motor=MOTOR, initial=initial)
                        return
                    else:
                        raise RuntimeError("未知远程控制操作")
                now = time.monotonic()
                if enabled:
                    require(now - last_beat <= HEARTBEAT_TIMEOUT, "工作台心跳超时")
                    current = request(sock, MOTOR)
                    for mid in range(1, 9):
                        if mid == MOTOR:
                            continue
                        m = request(sock, mid)
                        require(m["code"] == 0 and abs(m["q"] - initial[mid]) <= NON_TARGET_DRIFT,
                                f"非目标 ID{mid} 发生漂移")
                    # Advance the commanded reference toward the requested
                    # target. Using the measured q here can keep adding steps
                    # while a stiff or slow joint has not yet moved, eventually
                    # tripping the bounded reference window.
                    err = goal - ref
                    step = max(-.004, min(.004, err))
                    ref += step
                    require(abs(ref - initial[MOTOR]) <= MAX_DELTA, "J7 参考越界")
                    sock.send(frame(MOTOR, mit(ref)))
                    if now - last_cmd > .1:
                        emit(phase="active", note="右臂 J7 受控运行", actual=current["q"], target=goal,
                             motor=MOTOR, initial=initial, velocity=current["v"], torque=current["tau"])
                        last_cmd = now
                else:
                    if now - last_cmd > .25:
                        emit(phase="starting", note="等待工作台确认", actual=initial[MOTOR], target=goal,
                             motor=MOTOR, initial=initial)
                        last_cmd = now
        finally:
            if enabled:
                try:
                    set_mode(sock, MOTOR, False)
                finally:
                    emit(phase="idle", note="J7 已失能", actual=request(sock, MOTOR)["q"], target=goal,
                         motor=MOTOR, initial=initial)


if __name__ == "__main__":
    try:
        run()
    except Exception as exc:
        emit(phase="fault", note=str(exc), error=str(exc))
        raise
