"""Local bridge for the full right-arm Base executor on Jetson can2.

The bridge keeps the workbench API identical to the local ROS executor. It
translates host-monotonic trajectory times to short relative times and sends
all CAN commands to the authenticated Jetson worker.
"""
from __future__ import annotations
import itertools, json, math, os, queue, subprocess, threading, time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SSH_SOCKET = Path(os.getenv("XDG_RUNTIME_DIR", f"/run/user/{os.getuid()}")) / "openarm-ssh"
SSH = ["ssh", "-T", "-S", str(SSH_SOCKET), "-o", "BatchMode=yes", "-o", "ProxyCommand=false",
       "-o", "ForwardAgent=no", "openarm-direct"]
REMOTE_DIR = ".local/share/openarm-ball-catch"
WORKER = Path(__file__).with_name("jetson_base_worker.py")


class JetsonID8:
    def __init__(self, executor):
        self.executor = executor
        self.limits = (12.5, 30., 10.)

    @staticmethod
    def _state(value):
        if not isinstance(value, dict):
            raise RuntimeError("Jetson ID8 反馈无效")
        return {"code": value.get("code"), "position": value.get("q"), "velocity": value.get("v"),
                "torque": value.get("tau"), "mos": value.get("mos"), "rotor": value.get("rotor")}

    def preflight(self):
        return self._state(self.executor.rpc("grip_preflight"))

    def enable(self, q):
        return self._state(self.executor.rpc("grip_enable"))

    def exchange(self, q, kp, kd, torque):
        return self._state(self.executor.rpc("grip_exchange", q=q, kp=kp, kd=kd, torque=torque))

    def disable(self):
        return self._state(self.executor.rpc("grip_disable"))

    def close(self):
        return None


class JetsonBaseExecutor:
    """BaseArmExecutor-compatible remote can2 implementation."""
    mode = "hardware"

    def __init__(self):
        self.lock = threading.RLock()
        self.proc = None
        self.reader = None
        self.state = {"phase":"stopped", "note":"Jetson can2 Base 未启动", "q_rad":[], "fresh":False,
                      "gripper_claimed":False, "motors":[]}
        self.last_report = 0.
        self.rpc_results = {}
        self.rpc_counter = itertools.count(1)
        self.exit_code = None
        self._heartbeat_stop = threading.Event()
        self._heartbeat_thread = None

    def _send(self, message):
        with self.lock:
            if not self.proc or self.proc.poll() is not None:
                raise RuntimeError("Jetson can2 Base 进程离线")
            self.proc.stdin.write(json.dumps(message, ensure_ascii=False, separators=(",", ":")) + "\n")
            self.proc.stdin.flush()

    def start(self, ready_q_rad, left_q_rad=None):
        if not isinstance(ready_q_rad, (list, tuple)) or len(ready_q_rad) != 7:
            raise ValueError("需提供右臂七轴待命位")
        if not SSH_SOCKET.is_socket() or not WORKER.is_file():
            raise RuntimeError("Jetson SSH 会话或 Base 执行脚本未就绪")
        command = ("set -e; export OPENARM_JETSON_OWNER=base-catch; "
                   f"cd {REMOTE_DIR}; python3 -u jetson_base_worker.py")
        p = subprocess.Popen(SSH + ["bash", "-lc", command], stdin=subprocess.PIPE,
                             stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, bufsize=1)
        with self.lock:
            self.proc, self.exit_code = p, None
            self.state = {"phase":"starting", "note":"正在接管 Jetson can2 Base", "q_rad":[],
                          "fresh":False, "gripper_claimed":False, "motors":[]}
        self.reader = threading.Thread(target=self._monitor, args=(p,), daemon=True)
        self.reader.start()
        self._heartbeat_stop.clear()
        self._heartbeat_thread = threading.Thread(target=self._heartbeat_loop, daemon=True)
        self._heartbeat_thread.start()
        msg = {"op":"start", "confirmed":True, "ready_q_rad":list(map(float, ready_q_rad))}
        if left_q_rad is not None:
            if not isinstance(left_q_rad, (list, tuple)) or len(left_q_rad) != 7:
                raise ValueError("左臂准备姿态必须是七轴角度")
            msg["left_q_rad"] = list(map(float, left_q_rad))
        self._send(msg)

    def _monitor(self, p):
        try:
            for line in p.stdout:
                try: msg = json.loads(line)
                except (TypeError, ValueError): continue
                with self.lock:
                    if self.proc is not p: continue
                    if "rpc_id" in msg:
                        self.rpc_results[msg["rpc_id"]] = msg
                        continue
                    if "phase" in msg:
                        self.state = dict(msg, fresh=True)
                        self.last_report = time.monotonic()
        finally:
            self._heartbeat_stop.set()
            code = p.wait()
            with self.lock:
                if self.proc is p:
                    self.proc = None; self.exit_code = code
                    self.state["fresh"] = False
                    if self.state.get("phase") not in ("fault", "idle"):
                        self.state.update(phase="stopped", note="Jetson Base 已结束")

    def _heartbeat_loop(self):
        while not self._heartbeat_stop.wait(.15):
            try:
                self._send({"op": "beat"})
            except Exception:
                return

    def snapshot(self):
        with self.lock:
            state = dict(self.state)
            state["fresh"] = bool(state.get("fresh") and time.monotonic()-self.last_report < .3)
            return state

    def submit(self, plan, tracking_tolerance_rad, goal_tolerance_rad):
        points = plan.get("joint_trajectory") if isinstance(plan, dict) else None
        if not isinstance(points, list) or len(points) < 2:
            raise ValueError("缺少七轴轨迹")
        now = time.monotonic(); first = float(points[0]["t_s"])
        delays = [float(p["t_s"])-now for p in points]
        if delays[0] < .04 or delays[-1] > 5.2:
            raise ValueError("轨迹首点已过期或超出 5 秒窗口")
        payload = [{"t_rel_s": round(d-delays[0], 6), "q_rad": list(map(float,p["q_rad"]))} for d,p in zip(delays,points)]
        self._send({"op":"trajectory", "start_delay_s":round(delays[0],6), "points":payload,
                    "path_tol":float(tracking_tolerance_rad), "goal_tol":float(goal_tolerance_rad)})

    def manual_joint(self, q_rad, kp=None, kd=None, duration_s=None):
        """Move the remote right arm to a manually selected seven-axis pose.

        The Jetson worker interpolates from its current commanded pose. This
        keeps the manual console on the same authenticated CAN2 transport as
        Base instead of opening a second local CAN client.
        """
        if not isinstance(q_rad, (list, tuple)) or len(q_rad) != 7:
            raise ValueError("手动目标必须是右臂七轴角度")
        if not all(isinstance(x, (int, float)) and math.isfinite(x) for x in q_rad):
            raise ValueError("手动目标包含无效角度")
        payload = {"op": "manual_joint", "q_rad": list(map(float, q_rad))}
        if kp is not None:
            payload["kp"] = list(map(float, kp))
        if kd is not None:
            payload["kd"] = list(map(float, kd))
        if duration_s is not None:
            payload["duration_s"] = float(duration_s)
        self._send(payload)

    def claim_gripper(self):
        with self.lock: self.state["gripper_claimed"] = True

    def rpc(self, kind, **fields):
        rpc_id = next(self.rpc_counter)
        self._send(dict(op="rpc", rpc_id=rpc_id, kind=kind, **fields))
        deadline = time.monotonic() + 2.
        while time.monotonic() < deadline:
            with self.lock: result = self.rpc_results.pop(rpc_id, None)
            if result is not None:
                if not result.get("ok"): raise RuntimeError(result.get("error", "Jetson RPC 失败"))
                return result.get("state")
            time.sleep(.005)
        raise RuntimeError("Jetson ID8 RPC 超时")

    def gripper_io(self):
        return JetsonID8(self)

    def cancel(self):
        try: self._send({"op":"cancel"})
        except Exception: pass

    def stop(self):
        with self.lock: p = self.proc
        if p is None: return
        self._heartbeat_stop.set()
        try: self._send({"op":"end"})
        except Exception: p.terminate()
        try: p.wait(timeout=5)
        except subprocess.TimeoutExpired: p.kill(); p.wait(timeout=2)
        if p.returncode not in (0, None):
            raise RuntimeError(self.state.get("note") or f"Jetson Base 退出码 {p.returncode}")
