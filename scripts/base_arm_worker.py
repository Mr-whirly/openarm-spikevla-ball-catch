"""ROS Jazzy container worker for one right-arm trajectory at a time."""
import fcntl
import json
import math
import os
import queue
import signal
import socket
import struct
import subprocess
import sys
import threading
import time
from contextlib import ExitStack
from xml.etree import ElementTree

import rclpy
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTolerance
from controller_manager_msgs.msg import ControllerManagerActivity
from lifecycle_msgs.msg import State
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectoryPoint

import gripper_control as dm
from read_motor_status import decode_state, read_control_mode, transact

NAMES = [f"openarm_right_joint{i}" for i in range(1, 8)]
START_TOL = .025
MAX_AGE = .15
SCALES = [(12.5, 45., 54.)]*2 + [(12.5, 10., 28.)]*2 + [(12.5, 30., 10.)]*3


def emit(phase, note, q=(), fresh=False, gripper_claimed=False, motors=()):
    report = dict(phase=phase, note=note, q_rad=list(q), fresh=fresh,
                  gripper_claimed=gripper_claimed, motors=list(motors))
    # Backpressure from a suspended/disconnected host must not delay cleanup of the driver.
    payload = json.dumps(report, ensure_ascii=False, allow_nan=False, separators=(",", ":")).encode()
    try:
        os.write(sys.stdout.fileno(), b"\n" + payload + b"\n")
    except (BrokenPipeError, BlockingIOError):
        pass


def arm_socket():
    sock = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    try:
        sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FD_FRAMES, 1)
        sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_RECV_OWN_MSGS, 0)
        sock.bind(("can1",))
    except Exception:
        sock.close()
        raise
    return sock


class DriverFeedback:
    """Passively observe the bus independently of ROS /joint_states timestamps."""
    timestamp_option = getattr(socket, "SO_TIMESTAMPNS", 35)  # Linux 64-bit ABI

    def __init__(self):
        self.sock = arm_socket()
        filters = b"".join(struct.pack("=II", 0x10+i, 0xE00007FF) for i in range(1, 8))
        self.sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER, filters)
        self.sock.setsockopt(socket.SOL_SOCKET, self.timestamp_option, 1)
        self.sock.setblocking(False)
        self.seen = {}
        self.alert = None

    def check(self, active):
        while True:
            try:
                frame, stamps, _, _ = self.sock.recvmsg(72, socket.CMSG_SPACE(16))
            except BlockingIOError:
                break
            can_id, size = struct.unpack_from("=IB", frame)
            motor = can_id - 0x10
            if size != 8 or frame[8] & 15 != motor:
                continue
            data = decode_state(frame[8:16])
            code = data["status_code"]
            for level, kind, timestamp in stamps:
                if level == socket.SOL_SOCKET and kind == self.timestamp_option:
                    seconds, nanos = struct.unpack("=qq", timestamp)
                    stamp = seconds+nanos*1e-9
                    pmax, vmax, tmax = SCALES[motor-1]
                    self.seen[motor] = dict(
                        id=motor, **data, position_rad=(2*data["position_raw"]/65535-1)*pmax,
                        velocity_rad_s=(2*data["velocity_raw"]/4095-1)*vmax,
                        torque_nm=(2*data["torque_raw"]/4095-1)*tmax,
                        stamp_s=stamp)
                    if (active and code != 1) or code >= 8:
                        self.alert = f"can1 J{motor} 实机驱动状态 {code}"
        if self.alert:
            raise RuntimeError(self.alert)
        if active:
            recent = {r["id"]: r for r in self.motors()}
            for i in range(1, 8):
                if i not in recent or recent[i]["status_code"] != 1:
                    raise RuntimeError(f"can1 J{i} 缺少新鲜的已使能反馈")

    def motors(self):
        now = time.time()
        return [self.seen[i] for i in sorted(self.seen) if -.005 <= now-self.seen[i]["stamp_s"] <= MAX_AGE]

    def close(self):
        self.sock.close()


def preflight(ready, stopping):
    """Verify the IDs and scales used by the pinned ROS hardware plugin, then two static readings."""
    with arm_socket() as sock:
        for i, (pmax, vmax, tmax) in enumerate(SCALES, 1):
            if read_control_mode(sock, i) != 1:
                raise RuntimeError(f"can1 J{i} 控制模式不符合 MIT 驱动")
            for rid, expected in ((7, 0x10+i), (8, i), (21, pmax), (22, vmax), (23, tmax)):
                if stopping.is_set():
                    raise RuntimeError("取消使能")
                reply = transact(sock, i, [], rid=rid, expected_response_id=0x10+i)
                if not reply or reply["value"] != expected:
                    raise RuntimeError(f"can1 J{i} 的驱动参数 {rid} 与控制镜像不一致")
        previous = None
        for _ in range(2):
            pose = []
            for i, (pmax, vmax, _) in enumerate(SCALES, 1):
                if stopping.is_set():
                    raise RuntimeError("取消使能")
                state = transact(sock, i, [], fd=True, expected_response_id=0x10+i)
                if not state or state["status_code"] != 0:
                    raise RuntimeError(f"can1 J{i} 未确认静止且下使能")
                q = pmax * (2 * state["position_raw"]/65535 - 1)
                v = vmax * (2 * state["velocity_raw"]/4095 - 1)
                if abs(q-ready[i-1]) > START_TOL or abs(v) > .06:
                    raise RuntimeError(f"can1 J{i} 偏离标定起姿或非静止，保持未使能")
                pose.append(q)
            if previous and max(abs(a-b) for a,b in zip(previous,pose)) > .012:
                raise RuntimeError("连续测量显示右臂仍在移动")
            previous = pose


def confirm_disabled():
    pending = set(range(1, 8))
    with arm_socket() as sock:
        for attempt in range(3):
            for i in sorted(pending):
                if attempt:
                    # Fallback if the hardware plugin crashed before on_deactivate().
                    frame = struct.pack("=IBBBB64s", i, 8, 1, 0, 0, bytes.fromhex("fffffffffffffffd"))
                    sock.send(frame)
                state = transact(sock, i, [], fd=True, expected_response_id=0x10+i)
                if state and state["status_code"] == 0:
                    pending.remove(i)
            if not pending:
                return
    raise RuntimeError(f"未收到 can1 电机 {sorted(pending)} 下使能确认")


def disable_claimed_gripper():
    # This path can only disable ID8, including after an abrupt host process death.
    limits = (12.5, 30., 10.)
    with dm.open_socket("can1") as sock:
        for _ in range(4):
            try:
                dm.command(sock, bytes.fromhex("fffffffffffffffd"))
                dm.wait_code(sock, limits, 0, 1)
                return
            except (RuntimeError, OSError):
                continue
    raise RuntimeError("未收到 can1 ID8 下使能确认")


def inbox_reader(messages, stop, lease):
    try:
        for line in sys.stdin:
            msg = json.loads(line)
            if msg["op"] == "stop":
                break
            if msg["op"] == "heartbeat":
                sent = msg["at"]
                if 0 <= time.monotonic() - sent < 1.0:
                    lease[0] = sent
            else:
                messages.put(msg)
    finally:
        stop.set()


def watch_owner(lease, stop):
    while not stop.wait(.05):
        if time.monotonic() - lease[0] > 1.0:
            stop.set()


def wait_driver(stack):
    try:
        stack.wait(timeout=12)
    except subprocess.TimeoutExpired:
        os.killpg(stack.pid, signal.SIGKILL)
        stack.wait(timeout=2)
        raise RuntimeError("驱动退出超时，请现场检查右臂")


class ArmAction:
    def __init__(self, node, ready):
        self.node = node
        self.ready_pose = ready
        self.phase = "starting"
        self.note = "等待七轴状态、限位和控制器"
        self.q = []
        self.at = 0.
        self.limits = []
        self.handle = None
        self.sending = self.result = None
        self.goal_end = self.accept_until = 0.
        self.cancel_pending = False
        self.cancel_request = None
        self.cancel_until = 0.
        self.goal_q = []
        self.goal_tol = 0.
        self.controller_active = False
        self.server = ActionClient(node, FollowJointTrajectory, "/right_joint_trajectory_controller/follow_joint_trajectory")
        node.create_subscription(JointState, "/joint_states", self.feedback, qos_profile_sensor_data)
        node.create_subscription(String, "/robot_description", self.description,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        node.create_subscription(ControllerManagerActivity, "/controller_manager/activity", self.activity,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def activity(self, msg):
        controllers = {c.name: c.state.id for c in msg.controllers}
        hardware = {h.name: h.state.id for h in msg.hardware_components}
        self.controller_active = all(
            value == State.PRIMARY_STATE_ACTIVE for value in (
                controllers.get("joint_state_broadcaster"), controllers.get("right_joint_trajectory_controller"),
                hardware.get("openarm_right_hardware_interface")))

    def feedback(self, msg):
        age = (self.node.get_clock().now().nanoseconds * 1e-9 -
               msg.header.stamp.sec - msg.header.stamp.nanosec*1e-9)
        if not -.005 <= age < MAX_AGE or len(msg.position) != len(msg.name):
            return
        if set(msg.name) != set(NAMES):
            return
        positions = dict(zip(msg.name, msg.position))
        q = [positions[n] for n in NAMES]
        if all(math.isfinite(val) for val in q):
            self.at, self.q = time.monotonic(), q

    def description(self, msg):
        robot = ElementTree.fromstring(msg.data)
        joints = {j.get("name"): j.find("limit") for j in robot.findall("joint")}
        self.limits = [(float(joints[n].get("lower")), float(joints[n].get("upper"))) for n in NAMES]

    def fresh(self):
        return bool(self.q and time.monotonic()-self.at < MAX_AGE)

    def cancel(self):
        if not self.cancel_pending:
            self.cancel_pending, self.cancel_until = True, time.monotonic()+.5
        if self.handle is not None and self.cancel_request is None:
            self.cancel_request = self.handle.cancel_goal_async()
        if self.phase != "fault":
            if self.handle is not None or self.sending is not None:
                self.phase, self.note = "cancelling", "等待控制器撤销轨迹"
            else:
                self.phase, self.note = "cancelled", "已结束轨迹接收"

    def fail(self, reason):
        self.cancel()
        self.phase, self.note = "fault", reason

    def submit(self, msg):
        if self.phase != "ready" or not self.fresh() or not self.server.server_is_ready():
            raise ValueError("右臂控制器或状态未就绪")
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = NAMES
        raw = msg["points"]
        path_tol, goal_tol = msg["path_tol"], msg["goal_tol"]
        if not all(isinstance(x,(int,float)) and math.isfinite(x) and 0 < x <= math.pi for x in (path_tol,goal_tol)):
            raise ValueError("关节跟踪容差无效")
        if not 2 <= len(raw) <= 1000:
            raise ValueError("轨迹路点数无效")
        first = raw[0]["t_s"]
        now = time.monotonic()
        if not .001 <= first-now <= 2:
            raise ValueError("轨迹首点已过期或不在本机单调时钟域")
        if len(self.limits) != 7:
            raise ValueError("未取得七轴关节限位")
        if len(raw[0]["q_rad"]) != 7 or max(abs(a-b) for a,b in zip(self.q,raw[0]["q_rad"])) > START_TOL:
            raise ValueError("轨迹起点与实测位置不符")
        previous_ns = -1
        for point in raw:
            q = point["q_rad"]
            offset = point["t_s"]-first
            if not math.isfinite(offset) or offset > 5:
                raise ValueError("轨迹时间无效")
            ns = round(offset*1e9)
            if ns <= previous_ns or len(q)!=7 or not all(math.isfinite(x) and lo<=x<=hi for x,(lo,hi) in zip(q,self.limits)):
                raise ValueError("路点时间非递增或关节超界")
            previous_ns = ns
            goal.trajectory.points.append(JointTrajectoryPoint(positions=q,
                time_from_start=Duration(nanoseconds=ns).to_msg()))
        now = time.monotonic()
        if first <= now:
            raise ValueError("轨迹超出调度时限")
        goal.trajectory.header.stamp = (self.node.get_clock().now()+Duration(seconds=first-now)).to_msg()
        goal.path_tolerance = [JointTolerance(name=n,position=float(path_tol)) for n in NAMES]
        goal.goal_tolerance = [JointTolerance(name=n,position=float(goal_tol)) for n in NAMES]
        goal.goal_time_tolerance = Duration(seconds=.10).to_msg()
        self.goal_q, self.goal_tol = raw[-1]["q_rad"], goal_tol
        self.goal_end = raw[-1]["t_s"]
        self.accept_until = min(self.goal_end, first+.075)
        self.sending = self.server.send_goal_async(goal)
        self.phase, self.note = "pending", "已提交右臂七轴轨迹"

    def tick(self):
        now = time.monotonic()
        if (self.phase == "starting" and self.fresh() and self.limits
                and self.controller_active and self.server.server_is_ready()):
            if max(abs(a-b) for a,b in zip(self.q,self.ready_pose)) > START_TOL:
                self.fail("接管后实测待命位不一致")
            else:
                self.phase, self.note = "ready", "右臂已保持标定起姿"
        if self.phase in ("ready","pending","executing","succeeded") and not self.fresh():
            self.fail("右臂实时反馈中断")
        if self.phase in ("ready", "pending", "executing", "succeeded") and not self.controller_active:
            self.fail("右臂驱动或实时控制器已停用")
        if self.sending is not None and self.sending.done():
            handle = self.sending.result()
            self.sending = None
            if not handle or not handle.accepted:
                self.fail("右臂轨迹被控制器拒绝")
            else:
                self.handle, self.result = handle, handle.get_result_async()
                if self.cancel_pending:
                    self.cancel()
                elif now > self.accept_until:
                    self.fail("轨迹接收确认超时")
                else:
                    self.phase, self.note = "executing", "右臂控制器已接收轨迹"
        if self.result is not None and self.result.done():
            response = self.result.result()
            self.result = self.handle = None
            if self.cancel_pending:
                if self.phase != "fault" and response.status in (
                        GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_ABORTED):
                    self.phase, self.note = "cancelled", "控制器已结束轨迹"
            else:
                if (response.status == GoalStatus.STATUS_SUCCEEDED and response.result.error_code == 0
                        and self.fresh() and max(abs(a-b) for a,b in zip(self.q,self.goal_q)) <= self.goal_tol):
                    self.phase, self.note = "succeeded", "右臂轨迹完成，已核验末端关节反馈"
                else:
                    self.fail(f"右臂未按容差到位 (ROS {response.result.error_code})")
        if self.phase == "pending" and now > self.accept_until:
            self.fail("控制器响应超时")
        elif self.phase == "executing" and now > self.goal_end+.30:
            self.fail("右臂轨迹到位超时")
        elif self.phase == "cancelling" and now > self.cancel_until:
            self.fail("控制器撤销超时，结束驱动")


def main():
    os.set_blocking(sys.stdout.fileno(), False)
    ready = json.loads(os.environ["OPENARM_BASE_ARM_READY"])
    if len(ready)!=7 or not all(type(x) in (float,int) and math.isfinite(x) for x in ready):
        raise ValueError("无效的待命位")
    stop = threading.Event()
    # Docker attaches stdin. EOF handles parent exit; timestamped pulses also handle a stalled host.
    lease = [time.monotonic()]
    queue_ = queue.Queue()
    threading.Thread(target=inbox_reader, args=(queue_, stop, lease), daemon=True).start()
    threading.Thread(target=watch_owner, args=(lease, stop), daemon=True).start()
    bus_lock = None
    feedback = None
    if os.environ["OPENARM_BASE_ARM_MODE"] == "hardware":
        bus_lock = open("/tmp/openarm-control-can1.lock", "r")
        fcntl.flock(bus_lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        preflight(ready,stop)
        feedback = DriverFeedback()
    if stop.is_set():
        return
    rclpy.init()
    node = rclpy.create_node("openarm_base_right_executor")
    session = ArmAction(node,ready)
    stack = subprocess.Popen(["ros2","launch","/workbench/base_right.launch.py"], stdout=sys.stderr,
                             start_new_session=True)
    since = time.monotonic()
    reported = ""
    last_report = 0
    gripper_claimed = False
    try:
        while not stop.is_set() and rclpy.ok():
            if stack.poll() is not None:
                raise RuntimeError("右臂 ROS 控制栈已退出")
            rclpy.spin_once(node,timeout_sec=.002)
            while not queue_.empty():
                msg = queue_.get_nowait()
                if msg["op"] == "cancel":
                    session.cancel()
                elif msg["op"] == "claim_gripper" and session.phase == "ready":
                    gripper_claimed = True
                elif msg["op"] == "trajectory":
                    try:
                        session.submit(msg)
                    except (ValueError,TypeError,KeyError) as exc:
                        session.fail(str(exc))
            session.tick()
            if feedback:
                feedback.check(session.phase in ("ready", "pending", "executing", "succeeded"))
            if session.phase=="starting" and time.monotonic()-since>20:
                raise RuntimeError("右臂控制器启动超时")
            if reported!=session.phase or time.monotonic()-last_report>=.025:
                emit(session.phase, session.note, session.q, session.fresh(), gripper_claimed,
                     feedback.motors() if feedback else ())
                reported, last_report = session.phase, time.monotonic()
            if session.phase == "fault":
                raise RuntimeError(session.note)
    finally:
        # Release the lease last; final readback remains available after a controller crash.
        with ExitStack() as cleanup:
            if bus_lock is not None:
                cleanup.callback(bus_lock.close)
                cleanup.callback(confirm_disabled)
                cleanup.callback(feedback.close)
            cleanup.callback(rclpy.try_shutdown)
            cleanup.callback(node.destroy_node)
            cleanup.callback(wait_driver, stack)
            if bus_lock is not None and gripper_claimed:
                cleanup.callback(disable_claimed_gripper)
            session.cancel()
            if stack.poll() is None:
                os.killpg(stack.pid, signal.SIGINT)


if __name__ == "__main__":
    try:
        main()
    except Exception as exc:
        emit("fault", str(exc))
        sys.exit(1)
