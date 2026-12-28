"""One offline MuJoCo Base run at a time for the local experiment page."""
import json
from pathlib import Path
import subprocess
import sys
import threading


class BaseReplayJob:
    def __init__(self, root: Path):
        self.root = root
        self.lock = threading.Lock()
        self.status = {"status": "idle", "summary": "等待运行离线演练", "result": None}

    def snapshot(self):
        with self.lock:
            state = self.status.copy()
        state["sessions"] = sorted(self.sessions())
        return state

    def sessions(self):
        raw = self.root / "data/raw"
        if not raw.is_dir():
            return {}
        return {p.name: p for p in raw.iterdir() if p.is_dir() and not p.is_symlink()
                and all((p / filename).is_file() and not (p / filename).is_symlink()
                        for filename in ("rig.json", "pairs.jsonl"))}

    def start(self, session=None):
        episode = None
        if session is not None:
            available = self.sessions()
            if not isinstance(session, str) or session not in available:
                raise ValueError("实拍目录不存在或缺少 pairs.jsonl、rig.json")
            episode = available[session]
        with self.lock:
            if self.status["status"] != "running":
                summary = f"正在回放 {session}" if episode else "正在运行双目 RGB 与右臂 MuJoCo 演练"
                self.status = {"status": "running", "summary": summary, "result": None, "session": session}
                threading.Thread(target=self._run, args=(episode,), name="base-replay", daemon=True).start()
        return self.snapshot()

    def _run(self, episode):
        try:
            args = ["--demo"] if episode is None else [
                "--replay", str(episode / "pairs.jsonl"), "--calibration", str(episode / "rig.json")]
            run = subprocess.run([sys.executable, str(self.root / "scripts/run_base_catch.py"), *args],
                                 cwd=self.root, capture_output=True, text=True, timeout=120, check=True)
            result = json.loads(run.stdout.strip().splitlines()[-1])
            if not isinstance(result, dict):
                raise ValueError("结果不是 JSON 对象")
            summary = f"{episode.name} 回放完成" if episode else "离线演练已结束"
            status = {"status": "complete", "summary": summary, "result": result}
        except subprocess.CalledProcessError as exc:
            detail = (exc.stderr or exc.stdout or str(exc)).strip().splitlines()
            status = {"status": "error", "summary": (detail[-1] if detail else str(exc))[:300], "result": None}
        except (OSError, IndexError, ValueError, subprocess.TimeoutExpired) as exc:
            status = {"status": "error", "summary": str(exc)[:300], "result": None}
        status["session"] = episode.name if episode else None
        with self.lock:
            self.status = status
