"""Host side of the right-arm Base trajectory session, with explicit start, cancel and shutdown."""
import grp
import json
import math
import os
from pathlib import Path
import shlex
import subprocess
import threading
import time

from joint_control import IMAGE
from read_motor_status import check_interface

SCRIPT_DIR = Path(__file__).resolve().parent
LOCK_FILE = Path("/tmp/openarm-control-can1.lock")


def seven(values):
    return (isinstance(values, (list, tuple)) and len(values) == 7
            and all(type(q) in (int, float) and math.isfinite(q) for q in values))


def docker_command(args):
    cmd = ["docker", *args]
    if grp.getgrnam("docker").gr_gid not in os.getgroups():
        return ["sg", "docker", "-c", "exec " + shlex.join(cmd)]
    return cmd


class BaseArmExecutor:
    def __init__(self, mode):
        if mode not in ("hardware", "mock"):
            raise ValueError("mode must be hardware or mock")
        self.mode = mode
        self.lock = threading.RLock()
        self.process = None
        self.container = f"openarm-base-{mode}-{os.getpid()}-{id(self):x}"
        self.state = dict(phase="stopped", q_rad=[], fresh=False, note="")
        self.last_report = 0.
        self.exit_code = None

    def start(self, ready_q_rad):
        if not seven(ready_q_rad):
            raise ValueError("需提供已标定的右臂七轴待命位")
        with self.lock:
            if self.process is not None:
                raise RuntimeError("Base 右臂会话正在运行")
            cmd = ["run", "--pull=never", "--rm", "--init", "-i", "--name", self.container,
                   "--network", "host" if self.mode == "hardware" else "none", "--cap-drop", "ALL",
                   "-e", "ROS_LOCALHOST_ONLY=1", "-e", "ROS_DOMAIN_ID=84",
                   "-e", f"OPENARM_BASE_ARM_MODE={self.mode}", "-e", "OPENARM_BASE_ARM_READY="+json.dumps(ready_q_rad)]
            for name in ("base_right.launch.py", "base_arm_worker.py", "read_motor_status.py", "gripper_control.py"):
                cmd.extend(["-v", f"{SCRIPT_DIR/name}:/workbench/{name}:ro"])
            if self.mode == "hardware":
                # iproute2 is installed on the machine owning the physical link.
                check_interface("can1")
                LOCK_FILE.touch(exist_ok=True)
                cmd.extend(["--cap-add", "NET_RAW", "-v", f"{LOCK_FILE}:{LOCK_FILE}:rw"])
            p = subprocess.Popen(docker_command(cmd + [IMAGE, "python3", "-u", "/workbench/base_arm_worker.py"]),
                                 stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, bufsize=1)
            self.state = dict(phase="starting", q_rad=[], fresh=False, note="初始化右臂控制器")
            self.process = p
            self.exit_code = None
            self.monitor = threading.Thread(target=self._monitor, args=(p,), daemon=True)
            self.monitor.start()
            threading.Thread(target=self._heartbeat, args=(p,), daemon=True).start()

    def _heartbeat(self, p):
        while p.poll() is None:
            with self.lock:
                if self.process is not p:
                    return
                try:
                    self._send({"op": "heartbeat", "at": time.monotonic()})
                except (OSError, RuntimeError):
                    return
            time.sleep(.2)

    def _monitor(self, p):
        try:
            for line in p.stdout:
                try:
                    report = json.loads(line)
                except ValueError:
                    continue
                if isinstance(report, dict) and "phase" in report:
                    with self.lock:
                        self.state = report
                        self.last_report = time.monotonic()
        finally:
            code = p.wait()
            p.stdout.close()
            with self.lock:
                try:
                    p.stdin.close()
                except OSError:
                    pass
                if self.process is p:
                    self.process = None
                    self.exit_code = code
                    self.state["fresh"] = False
                    if self.state["phase"] != "fault":
                        self.state.update(phase="stopped" if code == 0 else "fault",
                                          note="控制器已结束" if code == 0 else f"控制器退出码 {code}")

    def snapshot(self):
        with self.lock:
            state = self.state.copy()
            state["fresh"] = bool(state.get("fresh") and time.monotonic()-self.last_report < .2)
            now = time.time()
            state["motors"] = [m for m in state.get("motors", ()) if state["fresh"] and -.005 <= now-m["stamp_s"] <= .15]
            return state

    def _send(self, value):
        if not self.process or self.process.poll() is not None:
            raise RuntimeError("右臂控制进程离线")
        self.process.stdin.write(json.dumps(value, allow_nan=False) + "\n")
        self.process.stdin.flush()

    def submit(self, plan, tracking_tolerance_rad, goal_tolerance_rad):
        with self.lock:
            s = self.snapshot()
            if s["phase"] != "ready" or not s["fresh"]:
                raise RuntimeError("右臂缺少待命状态与新鲜位置")
            self._send(dict(op="trajectory", points=plan["joint_trajectory"],
                            path_tol=tracking_tolerance_rad, goal_tol=goal_tolerance_rad))
            self.state.update(phase="pending", note="等待轨迹接收")

    def claim_gripper(self):
        """Register the failover disable path before the host can enable ID8."""
        with self.lock:
            state = self.snapshot()
            if state["phase"] != "ready" or not state["fresh"]:
                raise RuntimeError("右臂控制器未就绪，不能接管 ID8")
            self._send({"op": "claim_gripper"})
        until = time.monotonic()+1.
        while time.monotonic() < until:
            state = self.snapshot()
            if state["phase"] != "ready":
                raise RuntimeError(state["note"])
            if state.get("gripper_claimed") and state["fresh"]:
                return
            time.sleep(.01)
        raise RuntimeError("未收到 ID8 退出处理确认")

    def cancel(self):
        with self.lock:
            if self.process and self.process.poll() is None:
                self._send({"op":"cancel"})

    def stop(self):
        with self.lock:
            p = self.process
            if p is None:
                if self.exit_code not in (0, None):
                    raise RuntimeError(self.state.get("note") or f"右臂进程退出码 {self.exit_code}，需现场核实")
                return
            monitor = self.monitor
            if p.poll() is None:
                try:
                    self._send({"op": "stop"})
                except OSError:
                    pass
        try:
            p.wait(timeout=17)
        except subprocess.TimeoutExpired:
            # Address the daemon's container, even if the docker frontend has failed.
            subprocess.run(docker_command(["stop", "--time", "4", self.container]), timeout=9, check=True)
            p.wait(timeout=4)
        monitor.join(timeout=1)
        if p.returncode != 0:
            note = self.snapshot()["note"]
            raise RuntimeError(f"右臂执行进程异常退出 ({p.returncode})：{note}")
