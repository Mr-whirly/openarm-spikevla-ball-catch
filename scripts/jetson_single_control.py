"""Local workbench bridge for one bounded Jetson can2 joint pilot.

The bridge does not contain a fallback to local can0/can1. It launches the
reviewed Jetson worker over the pre-authenticated SSH master and refuses to
start when sudo cannot temporarily stop the read-only monitor service.
"""
from __future__ import annotations
import json, math, os, queue, select, subprocess, threading, time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SSH_SOCKET = Path(os.getenv("XDG_RUNTIME_DIR", f"/run/user/{os.getuid()}")) / "openarm-ssh"
SSH = ["ssh", "-T", "-S", str(SSH_SOCKET), "-o", "BatchMode=yes", "-o", "ProxyCommand=false",
       "-o", "ForwardAgent=no", "openarm-direct"]
REMOTE_DIR = ".local/share/openarm-ball-catch"
WORKER = Path(__file__).with_name("jetson_can2_worker.py")
RIGHT_J7 = 13
LIMITS = [[-1.3, 2.0], [-0.174533, 2.0], [-1.570796, 1.570796], [0.0, 2.443461],
          [-1.570796, 1.570796], [-0.785398, 0.785398], [-0.907571211, 0.907571211]]


def _line(msg):
    return json.dumps(msg, ensure_ascii=False, separators=(",", ":")) + "\n"


class JetsonSingleJointControl:
    mode_name = "jetson_single"

    def __init__(self, sample):
        self.sample = sample
        self.lock = threading.RLock()
        self.proc = None
        self.reader = None
        self.owner = None
        self.seen = 0.0
        self.revision = -1
        self.data = self._idle("Jetson can2 单关节模式未启动")

    def _idle(self, note):
        return {"phase": "idle", "note": note, "actual": [], "target": [], "limits": LIMITS,
                "mode": None, "live_can": False, "remote": True, "allowed_indices": [RIGHT_J7],
                "gripper_points": {"left": {}, "right": {}}}

    def snapshot(self):
        with self.lock:
            out = dict(self.data, mode=self.data.get("mode"), live_can=False, remote=True,
                       allowed_indices=[RIGHT_J7], limits=LIMITS)
            if self.proc and time.monotonic() - self.seen > 1.5:
                out["fresh"] = False
            return out

    def _send(self, msg):
        with self.lock:
            if not self.proc or self.proc.poll() is not None:
                raise ValueError("Jetson can2 控制进程未运行")
            self.proc.stdin.write(_line(msg))
            self.proc.stdin.flush()

    def _monitor(self, proc):
        try:
            for line in proc.stdout:
                try:
                    msg = json.loads(line)
                except (TypeError, ValueError):
                    continue
                if not isinstance(msg, dict) or "phase" not in msg:
                    continue
                with self.lock:
                    if self.proc is proc:
                        self.seen = time.monotonic()
                        current = dict(msg)
                        # Worker messages are the live feedback source for this
                        # remote mode. Mark them fresh so the UI can enable the
                        # single permitted J7 target field while heartbeats are
                        # healthy.
                        current["fresh"] = True
                        current.setdefault("mode", self.mode_name)
                        current.setdefault("limits", LIMITS)
                        current.setdefault("allowed_indices", [RIGHT_J7])
                        current.setdefault("gripper_points", {"left": {}, "right": {}})
                        actual = current.get("actual")
                        target = current.get("target")
                        if isinstance(actual, (int, float)):
                            current["actual"] = [None] * 14
                            current["actual"][RIGHT_J7] = actual
                        if isinstance(target, (int, float)):
                            current["target"] = [None] * 14
                            current["target"][RIGHT_J7] = target
                        self.data = current
        finally:
            with self.lock:
                if self.proc is proc:
                    code = proc.returncode
                    if self.data.get("phase") not in ("fault", "ending") and code not in (0, None):
                        self.data = self._idle("Jetson 控制进程异常退出")
                    elif self.data.get("phase") == "ending" or code == 0:
                        self.data = self._idle("J7 已失能，控制会话结束")
                    self.proc = self.owner = None

    def command(self, op, req, token):
        if not isinstance(token, str) or len(token) < 24:
            raise ValueError("无效操作会话")
        with self.lock:
            phase = self.data.get("phase", "idle")
            if op == "start":
                if self.proc:
                    raise ValueError("已有 Jetson 控制会话")
                if req.get("mode") != self.mode_name or req.get("confirmed") is not True:
                    raise ValueError("需要确认 Jetson can2 单关节真机模式")
                if not SSH_SOCKET.is_socket():
                    raise ValueError("SSH 会话未连接")
                if not WORKER.is_file():
                    raise ValueError("Jetson 控制脚本不存在")
                command = ("set -e; "
                           f"export OPENARM_JETSON_OWNER=can2-single; cd {REMOTE_DIR}; "
                           "python3 -u jetson_can2_worker.py")
                proc = subprocess.Popen(SSH + ["bash", "-lc", command], stdin=subprocess.PIPE,
                                        stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                                        text=True, bufsize=1)
                self.proc, self.owner, self.seen = proc, token, time.monotonic()
                self.data = {"phase": "starting", "note": "正在独占 Jetson can2", "actual": [], "target": [],
                             "limits": LIMITS, "mode": self.mode_name, "live_can": False, "remote": True,
                             "allowed_indices": [RIGHT_J7], "gripper_points": {"left": {}, "right": {}}}
                threading.Thread(target=self._monitor, args=(proc,), daemon=True).start()
                self._send({"op": "start", "confirmed": True})
                return self.snapshot()
            if not self.proc:
                raise ValueError("当前没有 Jetson 控制会话")
            if not self.owner or token != self.owner:
                raise ValueError("另一页面持有会话")
            if op == "beat":
                self._send({"op": "beat"})
                return self.snapshot()
            if op == "joint":
                if req.get("index") != RIGHT_J7:
                    raise ValueError("Jetson can2 试运行只开放右臂 J7")
                q = req.get("rad")
                if not isinstance(q, (int, float)) or not math.isfinite(q):
                    raise ValueError("J7 目标无效")
                if not isinstance(req.get("revision"), int) or req["revision"] <= self.revision:
                    raise ValueError("目标版本过期")
                self.revision = req["revision"]
                self._send({"op": "joint", "rad": float(q)})
                return self.snapshot()
            if op == "end":
                if req.get("confirmed") is not True:
                    raise ValueError("结束前请确认已支撑右臂")
                self._send({"op": "end"})
                return self.snapshot()
            raise ValueError("Jetson 模式不支持该操作")

    def stop(self):
        with self.lock:
            proc = self.proc
        if proc:
            try:
                self._send({"op": "end"})
            except Exception:
                proc.terminate()
