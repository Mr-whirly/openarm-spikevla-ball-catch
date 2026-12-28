"""ROS-side operator session. Run inside the reviewed OpenArm ROS image."""
import fcntl
import json
import math
import os
import queue
import signal
import subprocess
import sys
import threading
import time
from xml.etree import ElementTree

from joint_feedback import command_position
from gripper_control import Gripper, SIDES as GRIPPER_BUSES

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import String

SIDES = ("left", "right")
NAMES = [f"openarm_{side}_joint{i}" for side in SIDES for i in range(1, 8)]
PERIOD = 0.05
SPEED = 0.12  # operator commands, rad/s; downstream policy bridge also limits speed


# All distances refer to the motor encoder in radians.
SLOW_ERROR = 0.04
MAX_LEAD = 0.08
TRIP_ERROR = 0.12
STALL_PROGRESS = 0.0015
STALL_SECONDS = 1.5


def next_reference(ref, goal, measured):
    distance = goal - ref
    direction = math.copysign(1.0, distance)
    lead = direction * (ref - measured)
    scale = max(0.0, min(1.0, (MAX_LEAD - lead) / (MAX_LEAD - SLOW_ERROR)))
    return ref + direction * min(abs(distance), SPEED * PERIOD * scale)


def emit(**fields):
    print(json.dumps(fields, allow_nan=False), flush=True)


def read_commands(inbox):
    try:
        for line in sys.stdin:
            inbox.put(json.loads(line))
    finally:
        inbox.put({"op": "disconnect"})


class Session:
    def __init__(self, node, mode, rest, points, bounds=None):
        self.working_bounds = bounds
        self.grippers = {s: Gripper(s, mode, points[s]) for s in GRIPPER_BUSES}
        self.node = node
        self.mode = mode
        self.home = rest
        self.phase = "starting"
        self.note = "等待双臂控制器和新鲜反馈"
        self.bounds = []
        self.q = []
        self.ref = []
        self.goal = []
        self.at = 0
        self.last_beat = time.monotonic()
        self.start = self.last_beat
        self.settled = 0
        self.deadline = 0
        self.return_distance = 0
        self.progress = {}
        self.tracking_fault = None
        if mode == "grippers":
            self.phase, self.note = "active", "仅夹爪已接管，请选择张开或闭合"
            return
        self.pubs = [node.create_publisher(JointState, f"/policy/{s}/joint_target", 1) for s in SIDES]
        node.create_subscription(JointState, "/joint_states", self.observe, qos_profile_sensor_data)
        node.create_subscription(String, "/robot_description", self.description,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def observe(self, msg):
        age = (self.node.get_clock().now().nanoseconds * 1e-9
               - msg.header.stamp.sec - msg.header.stamp.nanosec * 1e-9)
        if not -0.005 <= age <= 0.15:
            return
        positions = dict(zip(msg.name, msg.position))
        if all(n in positions and math.isfinite(positions[n]) for n in NAMES):
            self.q = [positions[n] for n in NAMES]
            self.at = time.monotonic()

    def description(self, msg):
        joints = {j.get("name"): j.find("limit") for j in ElementTree.fromstring(msg.data).findall("joint")}
        model = [[float(joints[n].get(k)) for k in ("lower", "upper")] for n in NAMES]
        self.bounds = model if self.working_bounds is None else [
            [max(a, lo), min(b, hi)] for (a, b), (lo, hi) in zip(model, self.working_bounds)]


    def ready(self):
        if self.mode == "grippers":
            return True
        return (len(self.q) == len(self.bounds) == 14 and time.monotonic() - self.at < 0.15
                and all(p.get_subscription_count() == 1 for p in self.pubs)
                and all(self.node.count_subscribers(f"/{s}_joint_trajectory_controller/joint_trajectory")
                        for s in SIDES))

    def measured_pose(self):
        if len(self.bounds) != len(self.q):
            return self.q.copy()
        return [command_position(q, bounds) for q, bounds in zip(self.q, self.bounds)]

    def valid(self, values):
        return len(values) == 14 and all(lo <= q <= hi for q, (lo, hi) in zip(values, self.bounds))

    def hold(self, phase, note):
        if phase != "active":
            for grip in self.grippers.values():
                grip.stop()
        self.progress.clear()
        self.phase, self.note = phase, note
        pose = self.measured_pose()
        self.goal, self.ref = pose, pose.copy()

    def command(self, msg):
        op = msg.get("op")
        if op == "beat":
            self.last_beat = time.monotonic()
        elif op == "grip" and self.phase == "active" and self.ready():
            grip = self.grippers[msg["side"]]
            if msg["action"] == "stop":
                grip.stop()
            elif time.monotonic() - self.last_beat < 2:
                grip.start(msg["action"], msg.get("percent"))
        elif op == "disconnect" and self.phase in ("active", "returning"):
            self.hold("paused", "工作台连接中断，已停止发送目标")
        elif op == "pause" and self.phase in ("active", "returning"):
            self.hold("paused", "轨迹已暂停")
        elif op == "resume" and self.phase in ("paused", "parked") and self.ready() and (self.mode == "grippers" or (self.valid(self.measured_pose()) and self.valid(self.home))):
            self.hold("active", "已从当前反馈位置接管")
            self.last_beat = time.monotonic()
        elif op == "return" and self.phase in ("active", "paused") and self.ready():
            for grip in self.grippers.values():
                grip.stop()
            self.progress.clear()
            if not self.valid(self.measured_pose()):
                self.hold("fault", "实测姿态超出关节范围，回位已暂停")
                return
            self.ref, self.goal = self.measured_pose(), self.home.copy()
            self.phase, self.note = "returning", "双臂正在返回本次下垂姿态"
            self.settled = 0
            self.return_distance = max(abs(q-home) for q, home in zip(self.q, self.home))
            self.deadline = time.monotonic() + 8
        elif op == "joint" and self.phase == "active" and self.ready():
            i, q = msg["index"], msg["rad"]
            if type(i) is int and 0 <= i < 14 and math.isfinite(q) and self.bounds[i][0] <= q <= self.bounds[i][1]:
                self.goal[i] = q
                self.progress.pop(i, None)
                self.tracking_fault = None
                self.note = "已接管，执行关节目标"
            else:
                self.hold("paused", "目标超出关节限位，已暂停")

    def tick(self):
        now = time.monotonic()
        if self.phase == "starting":
            if self.ready():
                if self.mode == "mock":
                    self.home = self.measured_pose()
                if not self.valid(self.home) or not self.valid(self.measured_pose()) or max(
                        abs(a-b) for a,b in zip(self.q,self.home)) > 0.05:
                    self.hold("fault", "起姿与记录不符或超出模型限位，请支撑双臂并结束会话")
                elif now - self.last_beat > 2:
                    self.hold("paused", "页面连接中断，等待重新接管")
                else:
                    self.hold("active", "已接管，拖动滑条设定关节角")
            elif now - self.start > 20:
                self.hold("fault", "双臂控制器或反馈启动超时")
            return
        if self.phase != "fault" and any(g.snapshot().get("release_unknown") for g in self.grippers.values()):
            self.hold("fault", "夹爪下使能未获确认，请检查现场和急停")
            return
        if self.phase not in ("active", "returning"):
            return
        if not self.ready():
            self.hold("fault", "控制器或关节反馈中断，请查看机械臂")
            return
        if now - self.last_beat > 2:
            self.hold("paused", "页面心跳中断，已暂停轨迹")
            return
        if self.phase == "active":
            for grip in self.grippers.values():
                grip.permitted_at = now
        if self.mode == "grippers":
            return
        if self.phase == "returning" and any(g.snapshot()["busy"] for g in self.grippers.values()):
            return
        errors = [ref - actual for ref, actual in zip(self.ref, self.q)]
        for i, error in enumerate(errors):
            hard_error = abs(error) > TRIP_ERROR
            reason = None
            if hard_error:
                reason = "跟踪偏差超限"
            elif abs(error) >= 0.06 and error * (self.goal[i] - self.q[i]) > 0:
                direction = math.copysign(1, error)
                since, start, last_direction = self.progress.get(i, (now, self.q[i], direction))
                if direction != last_direction or (self.q[i] - start) * direction >= STALL_PROGRESS:
                    since, start = now, self.q[i]
                self.progress[i] = (since, start, direction)
                if now - since >= STALL_SECONDS:
                    reason = "持续跟踪滞后，进展不足"
            else:
                self.progress.pop(i, None)
            if reason:
                self.tracking_fault = dict(joint=NAMES[i], reference=self.ref[i], measured=self.q[i],
                                           error=error, goal=self.goal[i], reason=reason)
                side = "左臂" if i < 7 else "右臂"
                detail = f"{side} J{i%7+1} {reason} · 参考 {self.ref[i]:.3f} / 实测 {self.q[i]:.3f} rad"
                if hard_error or not self.valid(self.measured_pose()):
                    self.hold("fault", f"{detail} · 已暂停轨迹")
                    return
                if self.phase == "returning":
                    self.hold("paused", f"{detail} · 回位已暂停")
                    return
                # Withdraw just this manual target through the existing rate limiter.
                self.goal[i] = self.measured_pose()[i]
                self.progress.pop(i, None)
                self.note = f"{detail} · 已撤回本轴目标，可重新发送"
        self.ref = [next_reference(ref, goal, q) for ref, goal, q in zip(self.ref, self.goal, self.q)]
        for side, pub in enumerate(self.pubs):
            sl = slice(side*7, (side+1)*7)
            msg = JointState()
            msg.header.stamp = self.node.get_clock().now().to_msg()
            msg.name, msg.position = NAMES[sl], self.ref[sl]
            pub.publish(msg)
        if self.phase == "returning":
            distance = max(abs(q-home) for q, home in zip(self.q, self.home))
            if self.return_distance - distance >= 0.005:
                self.return_distance = distance
                self.deadline = now + 8
            reached = self.ref == self.home and all(abs(a-b) < 0.025 for a,b in zip(self.q,self.home))
            self.settled = self.settled + 1 if reached else 0
            if self.settled >= 10:
                self.hold("parked", "双臂已到下垂位，驱动保持姿态")
            elif now > self.deadline:
                self.hold("fault", "回位连续 8 秒无足够进展，请检查支撑及关节反馈")

    def report(self):
        return dict(phase=self.phase, note=self.note, actual=self.q, target=self.goal,
                    tracking_fault=self.tracking_fault,
                    limits=self.bounds, home=self.home, fresh=self.mode == "grippers" or time.monotonic()-self.at < 0.15,
                    grippers={s: g.snapshot() for s,g in self.grippers.items()})


def main():
    mode = sys.argv[1]
    home = json.loads(sys.argv[2])
    locks = []
    if mode != "mock":
        for bus in ("can0", "can1"):
            lock = open(f"/tmp/openarm-control-{bus}.lock", "r")
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            locks.append(lock)
    rclpy.init()
    node = rclpy.create_node("openarm_workbench")
    session = Session(node, mode, home, json.loads(sys.argv[3]),
                      json.loads(sys.argv[4]) if len(sys.argv) > 4 else None)
    inbox = queue.Queue()
    threading.Thread(target=read_commands, args=(inbox,), daemon=True).start()
    stack = None if mode == "grippers" else subprocess.Popen(["ros2","launch","/control/control.launch.py",f"mode:={mode}"],
                             stdout=sys.stderr, start_new_session=True)
    last_report = last_tick = 0
    try:
        while (stack is None or stack.poll() is None) and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.01)
            while not inbox.empty():
                msg = inbox.get_nowait()
                if msg["op"] == "end":
                    return
                session.command(msg)
            now = time.monotonic()
            if now - last_tick >= PERIOD:
                session.tick()
                last_tick = now
            if now - last_report >= 0.1:
                emit(**session.report())
                last_report = now
        raise RuntimeError("ROS 控制进程已退出")
    finally:
        for grip in session.grippers.values():
            grip.stop(join=True)
        if stack and stack.poll() is None:
            os.killpg(stack.pid, signal.SIGINT)
            stack.wait(timeout=12)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
