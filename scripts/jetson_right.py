"""R680 commissioning on lucid-atlas. Audit sends only CAN FD 0x7ff read requests."""
import argparse
from contextlib import ExitStack
from datetime import datetime
import fcntl
import json
from pathlib import Path
import runpy
import os
import select
import socket
import statistics
import struct
import subprocess
import time

from read_motor_status import decode_state, payload, packet

PROFILE = Path.home() / 'lift_robot_ros2/Project/robot_bringup/config/arms.json'
VENDOR = '/usr/local/libexec/luxi-openarm-can'
SCALES = [(12.5, 45, 54)] * 2 + [(12.5, 10, 28)] * 2 + [(12.5, 30, 10)] * 4
IDS = range(1, 9)


def require(ok, reason):
    if not ok:
        raise RuntimeError(reason)


def identify():
    require(socket.gethostname() == 'lucid-atlas', 'wrong computer')
    vendor = runpy.run_path(VENDOR)
    require(vendor['identify'](PROFILE) == ['can1', 'can2'], 'unexpected PCAN mapping')
    for bus in ['can1', 'can2']:
        require(vendor['ready'](vendor['link'](bus), False), 'bus not ready: ' + bus)
    cfg = json.loads(PROFILE.read_text())['right']
    require(cfg['offsets'] == [0]*8 and len(cfg['limits']) == 8, 'review new arm profile')
    return cfg


def connect(bus, stack):
    sock = stack.enter_context(socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW))
    sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FD_FRAMES, 1)
    sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_ERR_FILTER, struct.pack('=I', 0x1fffffff))
    sock.settimeout(.03)
    sock.bind((bus,))
    return sock


def state(mid, d):
    require(mid in IDS and len(d) == 8 and d[0] & 15 == mid, 'wrong motor')
    require(d[:3] != bytes([mid, 0, 0x33]), 'parameter reply is not feedback')
    raw = decode_state(d)
    p, v, t = SCALES[mid-1]
    return (raw['status_code'], (raw['position_raw']*2/65535-1)*p,
            (raw['velocity_raw']*2/4095-1)*v, (raw['torque_raw']*2/4095-1)*t,
            max(d[6:]))


def unpack(frame):
    address, n = struct.unpack_from('=IB', frame)
    require(len(frame) in (16, 72) and n == 8 and address <= 0x7ff, 'unexpected CAN frame')
    return address, frame[8:16]


def passive(sockets):
    # Independent kernel frames, not repeated UI cache samples.
    rows = {(bus, i): [] for bus in sockets.values() for i in IDS}
    start = time.monotonic()
    while time.monotonic() - start < 1.6:
        for s in select.select(list(sockets), [], [], .1)[0]:
            a, d = unpack(s.recv(72))
            if a == 0x7ff and d[2] in (0x33, 0xcc):
                continue
            i = a-16
            require(i in IDS, 'other controller active')
            if d[:3] == bytes([i, 0, 0x33]):
                continue
            code, q, _, _, temp = state(i, d)
            require(code == 0 and temp < 55, 'motor enabled, hot or in fault')
            rows[sockets[s], i].append((time.monotonic(), q))
    result = {}
    for (bus, i), data in rows.items():
        require(len(data) >= 16 and data[-1][0]-data[0][0] > 1.3 and
                max(b[0]-a[0] for a, b in zip(data, data[1:])) < .18, 'stale feedback')
        qs = [r[1] for r in data]
        require(max(qs)-min(qs) < .002, 'pose was not stationary')
        result.setdefault(bus, []).append(round(statistics.median(qs), 8))
    return dict(q_rad=result, min_frames=min(map(len, rows.values())), all_disabled=True)


def read_param(sock, mid, rid, exclusive=False):
    require(mid in IDS and rid in (7, 8, 9, 10, 21, 22, 23), 'unknown read')
    data = bytes((mid, 0, 0x33, rid, 0, 0, 0, 0))
    sock.send(struct.pack('=IBB2x8s56x', 0x7ff, 8, 1, data))
    deadline = time.monotonic()+.03
    while time.monotonic() < deadline:
        a, d = unpack(sock.recv(72))
        if a == mid+16 and d[:4] == data[:4]:
            return struct.unpack_from('<f' if rid >= 21 else '<I', d, 4)[0]
        require(not exclusive and (a == 0x7ff and d[2] in (51, 204) or
                                   17 <= a <= 24 and d[0] == a-16), 'unexpected traffic')
    raise TimeoutError(f'ID{mid} RID{rid}')


def verify(sock, exclusive=False):
    rows = []
    for i in IDS:
        master, esc, timeout, mode, *scales = [
            read_param(sock, i, rid, exclusive) for rid in (7, 8, 9, 10, 21, 22, 23)]
        require((master, esc, mode, tuple(scales)) == (16+i, i, 1, SCALES[i-1]),
                f'ID{i} check feedback ID, mode and ranges')
        rows.append(dict(id=i, reply=master, mode='MIT', timeout_raw=timeout, scales=scales))
    return rows


def audit():
    cfg = identify()
    with ExitStack() as stack:
        right = connect('can2', stack)
        snap = passive({right:'can2', connect('can1', stack):'can1'})
        motors = verify(right)
        return dict(time=datetime.now().astimezone().isoformat(), host=socket.gethostname(),
                    right='can2', profiles=motors, limits=cfg['limits'], **snap)


def exclusive(stack):
    for unit in ('luxi-robot', 'luxi-openarm-monitor'):
        status = subprocess.check_output(['systemctl', 'show', '-p', 'ActiveState', '--value', unit], text=True)
        require(status.strip() == 'inactive', 'busy: ' + unit)
    # Same nonblocking locks as openarm_adapter. Do not send any frames on can1.
    for bus in ('can2', 'can1'):
        fd = os.open('/tmp/luxi-' + bus + '.lock', os.O_RDWR | os.O_NOFOLLOW)
        stack.callback(os.close, fd)
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
    cfg = identify()
    sock = connect('can2', stack)
    require(not select.select([sock], [], [], .25)[0], 'other can2 owner detected')
    return sock, cfg, verify(sock, exclusive=True)


def exchange(sock, mid, frame):
    require(mid in IDS and sock.getsockname()[0] == 'can2', 'invalid interface or ID')
    start = time.monotonic()
    require(sock.send(frame) == len(frame), 'short CAN write')
    a, d = unpack(sock.recv(72))
    require(a == 16+mid and time.monotonic()-start < .02, 'late or mismatched response')
    return state(mid, d)


def refresh(sock, mid):
    return exchange(sock, mid, packet(payload(mid), True))


def resting(sock, cfg):
    readings, intervals = [], []
    for _ in range(20):
        row = []
        for i in IDS:
            start = time.monotonic()
            code, q, v, tau, temp = refresh(sock, i)
            intervals.append((time.monotonic()-start)*1000)
            lo, hi = cfg['limits'][i-1]
            require(code == 0 and temp < 55 and abs(v) < .06 and abs(tau) < .25
                    and lo < q < hi, f'ID{i} not at rest or out of range')
            row.append(q)
        readings.append(row)
        time.sleep(.01)
    require(all(max(col)-min(col)<.002 for col in zip(*readings)), 'arm moved')
    return dict(q=readings[-1], responses=len(intervals), max_rtt_ms=round(max(intervals), 3),
                median_rtt_ms=round(statistics.median(intervals), 3))


def handoff():
    with ExitStack() as stack:
        sock, cfg, motors = exclusive(stack)
        return dict(time=datetime.now().astimezone().isoformat(), owner='can2', enabled=False,
                    motors=motors, **resting(sock, cfg))


# Commissioning movements only. This path cannot command a whole-arm trajectory.
def plan(mid, qs, cfg, cal):
    require(mid in (7, 8) and len(qs) == 8, 'distal test only')
    require((cal['host'], cal['interface'], cal['motor_id'], cal['mode']) ==
            ('lucid-atlas', 'can2', 8, 'MIT'), 'wrong calibration')
    for i, (q, (lo, hi)) in enumerate(zip(qs, cfg['limits'])):
        # J5 is near its upper stop in the parked pose. It is not commanded for a J7 jog.
        # Keep the check tight and rely on the live non-target-joint hold check below.
        margin = .008 if (mid == 7 and i == 4) else (.04 if mid == 7 and i < 7 else .008)
        require(lo+margin < q < hi-margin, f'ID{i+1} too close to limit')
    p = cal['points']
    opened, touch, closed = [p[k]['q_rad'] for k in ('open_work','ball_contact','closed')]
    require(-1.1 < opened < touch-.03 < touch < closed-.02 < .1, 'invalid V5 order')
    require(opened-.005 <= qs[7] <= closed+.005, 'outside observed V5 range')
    if mid == 8:
        target = qs[7] + (.024 if qs[7] < (opened+touch)/2 else -.024)
        require(opened+.01 < target < closed-.01, 'target outside working interval')
    else:
        target = qs[6] + (.012 if qs[6] <= 0 else -.012)
    return target


def motor_frame(mid, data):
    require(mid in (7, 8) and len(data) == 8, 'invalid distal command')
    require(data[:7] != b'\xff'*7 or data[-1] in (0xfc, 0xfd), 'unsupported command')
    return struct.pack('=IBB2x8s56x', mid, 8, 1, data)


def disable(sock, mid):
    require(sock.getsockname()[0] == 'can2', 'wrong interface')
    for _ in range(4):
        try:
            sock.send(motor_frame(mid, b'\xff'*7+b'\xfd'))
            time.sleep(.01)
            # Drain ACKs before a separate, fresh status request.
            for _ in range(32):
                if not select.select([sock], [], [], 0)[0]:
                    break
                sock.recv(72)
            if refresh(sock, mid)[0] == 0 and refresh(sock, mid)[0] == 0:
                return
        except (RuntimeError, OSError):
            continue
    raise RuntimeError('STOP: disable unconfirmed, use physical stop')


def guard(sock, mid):
    # A separate Jetson process also sends disable on parent death or lost heartbeat.
    rx, tx = socket.socketpair()
    child = os.fork()
    if child:
        rx.close()
        tx.settimeout(.1)
        require(tx.recv(1) == b'R', 'no watchdog')
        return child, tx
    try:
        tx.close()
        os.setsid()
        rx.settimeout(.12)
        rx.sendall(b'R')
        end = time.monotonic()+1.5
        while time.monotonic() < end:
            b = rx.recv(1)
            if b == b'D':
                os._exit(0)
            if b != b'.':
                break
    except BaseException:
        pass
    try:
        disable(sock, mid)
    finally:
        os._exit(1)


def grip_stiffness(k, error, velocity):
    # Raise position gain only near standstill. No persistent torque bias on link loss.
    rise = min(1., max(0., (k-62)/60))
    slow = min(1., max(0., (.06-abs(velocity))/.04))
    return min(9.+7.*rise*slow, .25/(abs(error)+.0004))


def jog(sock, mid, qs, cfg, cal):
    from gripper_control import mit
    goal = plan(mid, qs, cfg, cal)
    q0 = qs[mid-1]
    delta = goal-q0
    # No current feed-forward, no mode or zero writes. One short smooth ramp.
    require(sock.getsockname()[0] == 'can2', 'wrong interface')
    child, tx = guard(sock, mid)
    trace = []
    try:
        now = time.monotonic
        start = now()
        initial = refresh(sock, mid)
        require(initial[0] == 0 and abs(initial[1]-q0) < .002 and abs(initial[2]) < .04, 'start changed')
        tx.sendall(b'.')
        sock.send(motor_frame(mid, b'\xff'*7+b'\xfc'))
        time.sleep(.005)
        if select.select([sock], [], [], 0)[0]:
            a, d = unpack(sock.recv(72))
            require(a == mid+16 and state(mid, d)[0] == 1, 'enable ACK')
        code, q, v, tau, temp = refresh(sock, mid)
        require(code == 1 and abs(q-q0)<.003 and abs(v)<.12 and abs(tau)<.28 and temp < 55,
                'enable not stationary')
        prev = start
        for k in range(150 if mid == 8 else 90):
            t = now()
            require(t-start < (1.2 if mid == 8 else .85) and t-prev<.035, 'servo timing')
            prev = t
            tx.sendall(b'.')
            x = min(1., k/70.)
            ref = q0 + delta*x*x*(3-2*x)
            kp = grip_stiffness(k, ref-q, v) if mid == 8 else 9.
            data = mit(ref, SCALES[mid-1], kp=kp, kd=.45)
            code, q, v, tau, temp = exchange(sock, mid, motor_frame(mid, data))
            trace.append((round(now()-start, 5), q, v, tau))
            require(code == 1 and abs(q-q0) < abs(delta)+.004 and abs(v)<.32 and
                    abs(tau)<.32 and temp<55 and abs(ref-q)<.027, 'distal feedback limit')
            if k % 3 == 0:
                i = (k//3)%8+1
                if i != mid:
                    other = refresh(sock, i)
                    require(other[0] == 0 and abs(other[1]-qs[i-1]) < .005, f'ID{i} moved')
            time.sleep(max(0, .006-(now()-t)))
    finally:
        try:
            disable(sock, mid)
            tx.sendall(b'D')
        finally:
            tx.close()
            _, rc = os.waitpid(child, 0)
            require(rc == 0, 'watchdog tripped, verify disable')
    after = resting(sock, cfg)
    return dict(time=datetime.now().astimezone().isoformat(), id=mid, start_rad=q0, goal_rad=goal,
                finish_rad=after['q'][mid-1], disabled=True, samples=len(trace),
                duration_s=trace[-1][0], control='bounded_kp_v2' if mid == 8 else 'fixed_kp_v1',
                reached=all(abs(r[1]-goal) < .004 and abs(r[2]) < .05 for r in trace[-6:]),
                trajectory_t_q_v_tau=trace[::5]+trace[-1:],
                peak_torque_nm=max(abs(r[3]) for r in trace),
                peak_speed_rad_s=max(abs(r[2]) for r in trace), last_enabled_rad=trace[-1][1])


def one_test(mid):
    require(os.isatty(0) and os.environ.get('OPENARM_ONESHOT') == str(mid), 'local operator required')
    require(0 <= time.time()-int(os.environ['OPENARM_CONFIRMED']) < 12, 'confirmation expired')
    cal = json.loads(Path(__file__).with_name('jetson_v5.json').read_text())
    with ExitStack() as stack:
        sock, cfg, _ = exclusive(stack)
        q = resting(sock,cfg)['q']
        require(0 <= time.time()-int(os.environ['OPENARM_CONFIRMED']) < 12, 'confirmation expired')
        require(abs(q[mid-1]-float(os.environ['OPENARM_START'])) < .002, 'start pose changed')
        return jog(sock, mid, q, cfg, cal)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    actions = {'audit':audit, 'handoff':handoff, 'grip':lambda: one_test(8), 'wrist':lambda: one_test(7)}
    parser.add_argument('action', choices=actions)
    args = parser.parse_args()
    print(json.dumps(actions[args.action](), allow_nan=False))
