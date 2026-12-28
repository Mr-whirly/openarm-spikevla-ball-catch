"""Local HTTP-to-ROS session management. All motor transport belongs to OpenArm."""
import grp
import json
import math
import os
from pathlib import Path
import secrets
import shlex
import subprocess
import tempfile
import threading
import time
from xml.etree import ElementTree

from gripper_control import SIDES as BUS, capture_point, valid_points
from read_motor_status import check_interface
from joint_feedback import command_position, capture_joint_limit

# This exact local build includes hold-on-activate and the arm-only preset.
IMAGE = "sha256:3baaea05bb67ff23158c5a60876dbf259e54b333da2f8458b805c7817ac52475"
WORKER = Path(__file__).with_name("joint_control_worker.py").resolve()
GRIPPER_POSITIONS = WORKER.parents[1] / "configs" / "gripper_working_positions.json"


def load_gripper_points(path):
    points = {side: {} for side in BUS}
    try:
        saved = json.loads(path.read_text(encoding="utf-8"))
        if not isinstance(saved, dict):
            raise ValueError("工作位文件应按 CAN 通道保存")
        for side, bus in BUS.items():
            endpoints = saved.get(bus, {})
            if not isinstance(endpoints, dict) or not set(endpoints) <= {"open", "close"}:
                raise ValueError(f"{bus} 工作位键错误")
            if any(type(q) not in (int, float) or not -12.5 < q < 12.5 for q in endpoints.values()):
                raise ValueError(f"{bus} 工作位超出编码器范围")
            if len(endpoints) == 2 and not valid_points(endpoints):
                raise ValueError(f"{bus} 张开与闭合的间距无效")
            points[side] = endpoints
    except FileNotFoundError:
        pass
    except (OSError, ValueError) as exc:
        print(f"夹爪工作位未加载：{exc}", flush=True)
        return {side: {} for side in BUS}
    return points


def save_gripper_points(path, points):
    with tempfile.NamedTemporaryFile(mode="w", encoding="utf-8", dir=path.parent, delete=False) as handle:
        staged = Path(handle.name)
        try:
            json.dump({bus: points[side] for side, bus in BUS.items()}, handle, indent=2, allow_nan=False)
            handle.write("\n")
            handle.close()
            staged.replace(path)
        finally:
            staged.unlink(missing_ok=True)


def measured_home(frames, now_ms, limits):
    pose = []
    for side, bus in BUS.items():
        entry = frames.get(bus, {})
        age = now_ms - (entry.get("updated_ms") or 0)
        if not (entry.get("up") and entry.get("source") == "live read-only 0xCC" and 0 <= age < 5500):
            raise ValueError(f"{bus} 缺少新鲜的实机反馈")
        by_id = {m["id"]: m for m in entry["motors"]}
        for i in range(1, 8):
            motor = by_id.get(i, {})
            q, v = motor.get("position_rad"), motor.get("velocity_rad_s")
            if q is not None:
                q = command_position(q, limits[len(pose)])
            if (motor.get("status_code") != 0 or not motor.get("routing_verified")
                    or not motor.get("scale_verified") or q is None or v is None or not math.isfinite(v) or abs(v) > 0.06
                    or not limits[len(pose)][0] <= q <= limits[len(pose)][1]):
                raise ValueError(f"{side} J{i} 需确认未使能、静止、反馈路由和限位")
            pose.append(q)
    return pose


def docker_run(mode, home, points, bounds=None):
    args = ["docker", "run", "--pull=never", "--rm", "-i", "--init", "--name", "openarm-workbench",
            "--network", "none" if mode == "mock" else "host", "--cap-drop", "ALL",
            "-e", "ROS_LOCALHOST_ONLY=1", "-e", "ROS_DOMAIN_ID=41" if mode == "mock" else "ROS_DOMAIN_ID=73",
            "-v", f"{WORKER}:/workbench/worker.py:ro"]
    for module in ("gripper_control.py", "read_motor_status.py", "joint_feedback.py"):
        args.extend(["-v", f"{WORKER.with_name(module)}:/workbench/{module}:ro"])
    if mode != "mock":
        args.extend(["--cap-add", "NET_RAW"])
        for bus in BUS.values():
            path = Path(f"/tmp/openarm-control-{bus}.lock")
            path.touch(exist_ok=True)
            args.extend(["-v", f"{path}:{path}:rw"])
    args.extend([IMAGE, "python3", "-u", "/workbench/worker.py", mode, json.dumps(home), json.dumps(points), json.dumps(bounds)])
    if grp.getgrnam("docker").gr_gid not in os.getgroups():
        args = ["sg", "docker", "-c", "exec " + shlex.join(args)]
    return args


class JointControl:
    def __init__(self, sample, model, live_can=True, gripper_positions=GRIPPER_POSITIONS):
        self.live_can = live_can
        self.gripper_positions = gripper_positions
        self.points = load_gripper_points(gripper_positions)
        self.sample = sample
        joints = {j.get("name"): j for j in ElementTree.parse(model).iter("joint")}
        self.limits = [list(map(float, joints[f"openarm_{s}_joint{i}"].get("range").split()))
                       for s in BUS for i in range(1, 8)]
        self.model_limits = [pair.copy() for pair in self.limits]
        self.recorded = [[False, False] for _ in self.limits]
        self.lock = threading.RLock()
        self.proc = None
        self.owner = None
        self.revision = -1
        self.seen = 0
        self.mode = None
        self.data = dict(phase="idle", note="选择模拟或真机接管", actual=[], target=[], limits=self.limits)

    def snapshot(self):
        with self.lock:
            snap = dict(self.data, mode=self.mode, gripper_points={s: p.copy() for s, p in self.points.items()}, live_can=self.live_can)
            snap["recorded_limits"] = self.recorded if self.mode != "mock" else []
            if not snap.get("limits"):
                snap["limits"] = self.model_limits if self.mode == "mock" else self.limits
            if self.proc and time.monotonic() - self.seen > 1.5:
                snap["fresh"] = False
            return snap

    def monitor(self, proc, log):
        try:
            for line in proc.stdout:
                try:
                    msg = json.loads(line)
                except ValueError:
                    continue
                if not isinstance(msg, dict) or "phase" not in msg:
                    continue
                with self.lock:
                    if self.proc is proc:
                        self.seen = time.monotonic()
                        if self.data["phase"] != "ending":
                            self.data = msg
            proc.wait()
        finally:
            with self.lock:
                log.seek(0, 2)
                size = log.tell()
                log.seek(max(0, size - 3000))
                tail = log.read().decode(errors="replace")
                log.close()
                if self.proc is proc:
                    clean = self.data["phase"] == "ending" and proc.returncode == 0
                    self.data = dict(phase="idle", note="会话已结束" if clean else
                                     "控制进程退出，请核查设备状态和服务终端日志", actual=[], target=[], limits=self.limits)
                    if not clean:
                        print(tail, flush=True)
                    self.proc = self.owner = self.mode = None

    def command(self, op, req, token):
        if not isinstance(token, str) or not 24 <= len(token) <= 100:
            raise ValueError("无效的操作会话")
        with self.lock:
            phase = self.data["phase"]
            if op == "capture_joint_limit":
                i, endpoint = req.get("index"), req.get("endpoint")
                if (self.proc or not self.live_can or type(i) is not int or not 0 <= i < 14
                        or endpoint not in ("min", "max")):
                    raise ValueError("请在实时监测模式下记录所选关节的工作限位")
                key = 0 if endpoint == "min" else 1
                q = capture_joint_limit(BUS["left" if i < 7 else "right"], i % 7 + 1, self.model_limits[i])
                bounds = self.limits[i].copy()
                bounds[key] = q
                if bounds[1] - bounds[0] < 0.001:
                    raise ValueError("上限需大于下限，请核对位置和方向")
                self.limits[i] = bounds
                self.recorded[i][key] = True
                return self.snapshot()
            if op == "capture_gripper":
                side, action = req.get("side"), req.get("action")
                if self.proc or not self.live_can or side not in BUS or action not in ("open", "close"):
                    raise ValueError("请在实时监测模式下记录所选夹爪工作位")
                check_interface(BUS[side])
                points = dict(self.points[side], **{action: capture_point(side)})
                invalid_pair = len(points) == 2 and not valid_points(points)
                if invalid_pair:
                    points.pop(action)
                saved = dict(self.points, **{side: points})
                save_gripper_points(self.gripper_positions, saved)
                self.points = saved
                if invalid_pair:
                    raise ValueError("两工作位间距需在 0.04–1.65 rad 内，请核对夹爪反馈")
                return self.snapshot()
            if op == "start":
                if self.proc:
                    raise ValueError("已有控制会话")
                mode = req.get("mode")
                if mode not in ("mock", "hardware", "grippers"):
                    raise ValueError("请选择运行模式")
                if mode != "mock" and (not self.live_can or req.get("confirmed") is not True):
                    raise ValueError("请在本机确认真机会话")
                if mode == "grippers" and not any(valid_points(p) for p in self.points.values()):
                    raise ValueError("请先记录至少一侧夹爪的张开位和闭合位")
                home = []
                if mode == "hardware":
                    if req.get("confirmed") is not True:
                        raise ValueError("请现场确认接线和双臂下垂姿态")
                    previous, current = self.sample()
                    home = measured_home(current, time.time()*1000, self.limits)
                    # The previous completed CAN scan must be distinct and consecutive.
                    for bus in BUS.values():
                        dt = current.get(bus, {}).get("updated_ms", 0) - (previous.get(bus, {}).get("updated_ms") or 0)
                        if not 0 < dt < 6000:
                            raise ValueError("等待连续两次双臂静止测量")
                    before = measured_home(previous, min(e["updated_ms"] for e in current.values()), self.limits)
                    if max(abs(a-b) for a,b in zip(home,before)) > 0.015:
                        raise ValueError("双臂仍在移动，请待下垂姿态稳定")
                log = tempfile.TemporaryFile()
                try:
                    p = subprocess.Popen(docker_run(mode, home, self.points, self.limits if mode == "hardware" else None), stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                         stderr=log, text=True, bufsize=1)
                except Exception:
                    log.close()
                    raise
                self.proc, self.owner, self.mode = p, token, mode
                self.revision = -1
                self.seen = time.monotonic()
                self.data = dict(phase="starting", note="正在启动双臂控制器", limits=self.limits,
                                 actual=[], target=[], home=home, fresh=False)
                threading.Thread(target=self.monitor, args=(p,log), daemon=True).start()
            else:
                if not self.proc:
                    raise ValueError("当前没有控制会话")
                if op == "resume" and phase in ("paused","parked"):
                    self.owner, self.revision = token, -1
                if op in ("pause", "end") and req.get("confirmed") is True:
                    pass  # local operator may pause or support and end an abandoned session
                elif not self.owner or not secrets.compare_digest(token, self.owner):
                    raise ValueError("另一页面持有会话")
                msg = {"op": op}
                allowed = {"beat": ("starting","active","paused","returning","parked","fault"),
                           "grip": ("active",), "joint": ("active",), "return": ("active","paused"), "resume": ("paused","parked"),
                           "pause": ("active","returning"), "end": ("starting","active","paused","parked","fault","returning")}
                if phase not in allowed.get(op, ()):
                    raise ValueError("当前状态无法执行该操作")
                if op in ("joint","resume","return") and not self.snapshot().get("fresh"):
                    raise ValueError("关节反馈已过期")
                if self.mode == "grippers" and op in ("joint", "return"):
                    raise ValueError("本会话仅控制夹爪")
                if op == "grip":
                    side, action = req.get("side"), req.get("action")
                    if side not in BUS or action not in ("open", "close", "stop", "position"):
                        raise ValueError("无效夹爪请求")
                    if action == "position":
                        percent = req.get("percent")
                        if type(percent) not in (int, float) or not math.isfinite(percent) or not 0 <= percent <= 100:
                            raise ValueError("夹爪开度必须在 0–100% 之间")
                        msg["percent"] = percent
                    channel = self.data.get("grippers", {}).get(side, {})
                    if action != "stop":
                        if not self.snapshot().get("fresh") or not channel.get("available") or channel.get("busy"):
                            raise ValueError("夹爪未就绪或动作进行中")
                        if self.mode != "mock":
                            if not valid_points(self.points[side]):
                                raise ValueError("请先记录夹爪工作位")
                            check_interface(BUS[side])
                    msg.update(side=side, action=action)
                if op == "joint":
                    i, q, rev = req.get("index"), req.get("rad"), req.get("revision")
                    if type(i) is not int or not 0 <= i < 14 or type(q) not in (int,float) or not math.isfinite(q):
                        raise ValueError("无效关节角")
                    lo, hi = self.data["limits"][i]
                    if not lo <= q <= hi or type(rev) is not int or rev <= self.revision:
                        raise ValueError("目标过期或超出关节限位")
                    self.revision = rev
                    msg.update(index=i, rad=q)
                if op == "end":
                    if req.get("confirmed") is not True:
                        raise ValueError("结束前请支撑双臂")
                    self.data.update(phase="ending", note="正在退出控制器")
                self.proc.stdin.write(json.dumps(msg) + "\n")
                self.proc.stdin.flush()
            return self.snapshot()
