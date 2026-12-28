"""Runs in memory on lucid-atlas via SSH. Subscribe to ROS; only receive on SocketCAN."""
import base64
import json
import math
import os
from pathlib import Path
import select
import signal
import socket
import struct
import subprocess
import sys
import time

WRIST = "00DA8573792"
TOPIC = "/luxi/cameras/right_wrist_rgb"
ORDER = (("right", "can2"), ("left", "can1"))  # openarm_adapter.cpp: right_then_left


def emit(**msg):
    print(json.dumps(dict(msg, sent_ns=time.monotonic_ns()), separators=(",", ":"), allow_nan=False), flush=True)


def status_frames(sock, cache):
    # ArmState has no per-motor error code. Listen to the vendor monitor's replies only.
    for _ in range(256):
        try:
            raw = sock.recv(72)
        except BlockingIOError:
            break
        address, length = struct.unpack_from("=IB", raw)
        data = raw[8:16]
        motor = address - 0x10
        if not 1 <= motor <= 8 or length != 8 or data[0] & 15 != motor:
            continue
        if data[:3] == bytes([motor, 0, 0x33]):
            continue
        cache[motor] = (time.monotonic_ns(), data[0] >> 4, data[6], data[7])


def telemetry(state, codes, now):
    buses = {}
    for offset, (_, bus) in enumerate(ORDER):
        motors = buses[bus] = []
        for motor in range(1, 9):
            i = offset * 8 + motor - 1
            cached = codes[bus].get(motor)
            if cached is not None:
                at, code, mos, rotor = cached
                if not 0 <= now - at < 200_000_000:
                    continue
            else:
                # Some vendor monitor builds publish ArmState continuously but
                # do not mirror the 0xCC status replies on a second raw CAN
                # socket. In monitor_only with all drives disabled, ArmState is
                # still a valid read-only source for position. Mark the code
                # disabled and leave temperatures unknown instead of showing a
                # false offline arm.
                if state.phase != "monitor_only" or state.enabled or not state.valid[i] or not 0 <= state.age_ns[i] <= 150_000_000:
                    continue
                code, mos, rotor = 0, None, None
            motor_data = dict(id=motor, status_code=code, temperature_mos_c=mos,
                              temperature_rotor_c=rotor, fault=code not in (0, 1))
            if code in (0, 1):
                if not state.valid[i] or not 0 <= state.age_ns[i] <= 150_000_000:
                    continue
                q, v, tau = state.position[i], state.velocity[i], state.effort[i]
                if not all(math.isfinite(x) for x in (q, v, tau)):
                    continue
                motor_data.update(position_rad=q, velocity_rad_s=v, torque_nm=tau,
                                  feedback_age_ms=round(state.age_ns[i]/1e6, 2))
            motors.append(motor_data)
    return buses


def attached_speed():
    for path in Path("/sys/bus/usb/devices").glob("*/serial"):
        try:
            if path.read_text().strip() == WRIST:
                return float((path.parent / "speed").read_text())
        except OSError:
            continue
    return None


def main():
    import rclpy
    from luxi_interfaces.msg import ArmState, CameraFrame
    config = json.loads(Path("Project/robot_bringup/config/arms.json").read_text())
    if socket.gethostname() != "lucid-atlas" or any(config[s]["interface"] != b for s,b in ORDER):
        raise RuntimeError("主机或双臂通道配置已改变，请重新核对")
    rclpy.init()
    node = rclpy.create_node("spikevla_observer")
    socks, codes = {}, {b:{} for _,b in ORDER}
    for _, bus in ORDER:
        s = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        s.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FD_FRAMES, 1)
        s.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER, struct.pack("=II", 0x10, 0xc00007f0))
        s.setblocking(False)
        s.bind((bus,))
        socks[bus] = s
    child = None
    speed = attached_speed()
    last_frame = last_arm = 0
    received = 0
    last_state = None

    def on_arm(msg):
        nonlocal last_state
        last_state = msg

    def on_frame(msg):
        nonlocal last_frame
        now = time.monotonic_ns()
        if (msg.camera_id != "right_wrist_rgb" or msg.encoding != "jpeg"
                or msg.timestamp_quality != "host_receive_device_unmapped"
                or not 0 <= now - msg.receive_mono_ns < 250_000_000 or msg.receive_mono_ns <= last_frame):
            return
        last_frame = msg.receive_mono_ns
        emit(jpeg=base64.b64encode(msg.data).decode("ascii"), seq=msg.sequence, speed=speed,
             camera_ns=msg.receive_mono_ns, device_ts=msg.device_timestamp)

    node.create_subscription(ArmState, "/luxi/arms/state", on_arm, 1)
    node.create_subscription(CameraFrame, TOPIC, on_frame, 1)
    started = 0
    attempted = False
    retry_after = 0
    last_emit = 0
    def stop_camera():
        nonlocal child
        if child and child.poll() is None:
            child.send_signal(signal.SIGINT)
            try:
                child.wait(timeout=2)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait()
        child = None

    try:
        while rclpy.ok() and not select.select([sys.stdin], [], [], 0)[0]:
            rclpy.spin_once(node, timeout_sec=.025)
            for bus, sock in socks.items():
                status_frames(sock, codes[bus])
            now = time.monotonic_ns()
            if now - last_emit < 85_000_000:
                continue
            last_emit = now
            if last_state is not None and 0 <= now - last_state.receive_mono_ns < 150_000_000:
                buses = telemetry(last_state, codes, now)
                emit(buses=buses, phase=last_state.phase, enabled=last_state.enabled,
                     ros_ns=last_state.receive_mono_ns)
                healthy = (last_state.phase == "monitor_only" and not last_state.enabled and
                           all(len(ms) == 8 and all(m["status_code"] == 0 for m in ms) for ms in buses.values()))
                if healthy:
                    last_arm = now
                    received += 1
                else:
                    received = 0
            else:
                emit(buses={}, phase="missing", enabled=None)
                received = 0
            # The wrist camera is independent of CAN actuation. Start it as
            # soon as the remote ROS graph is alive, including while the arm
            # is enabled for a manual or Base session. The previous condition
            # required five all-disabled monitor samples, which made the
            # camera disappear exactly when the robot entered active control.
            fresh_arm = (last_state is not None and
                         0 <= now - last_state.receive_mono_ns < 150_000_000)
            if not attempted and now >= retry_after and attached_speed():
                speed = attached_speed()
                attempted = True
                if not node.count_publishers(TOPIC):
                    child = subprocess.Popen(["bash", "Project/luxi_web_ctrl/scripts/run_rgb_camera.sh","right_wrist_rgb"],
                        stdin=subprocess.DEVNULL, stdout=sys.stderr, start_new_session=True,
                        env=dict(os.environ, CAMERA_SERIAL=WRIST, CAMERA_BACKEND="hikrobot"))
                    started = now
            # Do not stop the camera merely because the arm is enabled or the
            # monitor phase changes. Only a real camera frame timeout should
            # restart the camera process.
            if child and now-max(last_frame,started) > 7_000_000_000:
                attempted = False
                retry_after = now + 3_000_000_000
                stop_camera()
                emit(error="右腕相机无新帧，请检查 USB 连接和相机进程")
    finally:
        stop_camera()
        for sock in socks.values():
            sock.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
