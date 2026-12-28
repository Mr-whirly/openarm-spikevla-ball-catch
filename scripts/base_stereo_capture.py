"""Capture native fixed-camera BGR frames and their timestamps in the running workbench."""
from __future__ import annotations

from collections import deque
from concurrent.futures import ThreadPoolExecutor
import json
import math
from pathlib import Path
import queue
import shutil
import threading
import time
import uuid

ROLES = ("fixed1", "fixed2")
MAX_DURATION_S = 10.
MAX_CAPTURE_BYTES = 1024**3
FREE_RESERVE_BYTES = 512 * 1024**2


class StereoCalibrationCapture:
    def __init__(self, root, cameras):
        self.root = Path(root)
        self.cameras = cameras
        self.lock = threading.Lock()
        self.stop_event = threading.Event()
        self.writer = None
        self.state = {"phase": "idle", "active": False, "directory": None}

    def snapshot(self):
        with self.lock:
            return json.loads(json.dumps(self.state))

    def start(self, duration_s=5., *, include_events=False):
        if isinstance(duration_s, bool) or not isinstance(duration_s, (int, float)) or not (
                math.isfinite(duration_s) and 0 < duration_s <= MAX_DURATION_S):
            raise ValueError("duration_s 须在 0 到 10 秒之间")
        # Encoding and disk I/O run off the capture threads. Drop explicitly if disk cannot keep up.
        inbox = queue.Queue(maxsize=32)
        enabled = threading.Event()
        stop = threading.Event()
        dropped = {role: 0 for role in ROLES}
        identities = {}
        event = self.cameras.get("evk4") if include_events else None
        raw = None
        if include_events and (event is None or not event.info()["connected"]):
            raise ValueError("请确认 EVK4 已在线")

        def receive(role, stream_id, sequence, stamp, received_ns, bgr):
            if enabled.is_set() and not stop.is_set() and start_ns < received_ns <= deadline_ns:
                try:
                    inbox.put_nowait((role, stream_id, sequence, stamp, received_ns, bgr))
                except queue.Full:
                    dropped[role] += 1

        with self.lock:
            if self.state["active"]:
                raise ValueError("双目原帧采集正在进行")
            try:
                for role in ROLES:
                    identities[role] = self.cameras[role].attach_calibration_sink(receive)
                paths = [Path(identities[role]["device"]).resolve() for role in ROLES]
                if paths[0] == paths[1]:
                    raise ValueError("两个观测位绑定了同一采集节点")
                dest_root = self.root / "data/raw/calibration"
                dest_root.mkdir(parents=True, exist_ok=True)
                if shutil.disk_usage(dest_root).free < FREE_RESERVE_BYTES:
                    raise ValueError("可用磁盘不足，需至少保留 512 MiB")
                dest = dest_root / (time.strftime("stereo-%Y%m%d-%H%M%S-") + uuid.uuid4().hex[:8])
                dest.mkdir()
                for role in ROLES:
                    (dest / role).mkdir()
                if event is not None:
                    raw = event.start_recording(dest / "evk4.raw")
                self.stop_event = stop
                start_ns = time.monotonic_ns()
                deadline_ns = start_ns + round(duration_s * 1e9)
                self.state = dict(phase="recording", active=True, directory=str(dest.relative_to(self.root)),
                                  duration_s=duration_s, frames={r: 0 for r in ROLES},
                                  queue_dropped={r: 0 for r in ROLES}, bytes=0, message="")
                enabled.set()
                self.writer = threading.Thread(target=self._write, args=(dest, inbox, enabled, receive, identities,
                                               dropped, deadline_ns, stop, event, raw), name="stereo-calibration-writer")
                self.writer.start()
            except Exception:
                if raw is not None:
                    event.stop_recording(raw)
                enabled.clear()
                for role in identities:
                    self.cameras[role].detach_calibration_sink(receive)
                self.state["active"] = False
                raise
        return self.snapshot()

    def stop(self):
        with self.lock:
            if self.state["active"]:
                self.stop_event.set()
                self.state["phase"] = "finishing"
        return self.snapshot()

    def shutdown(self):
        with self.lock:
            self.stop_event.set()
            worker = self.writer
        if worker:
            worker.join()

    def _write(self, dest, inbox, enabled, sink, identities, dropped, deadline_ns, stop, event, raw):
        counts = {r: 0 for r in ROLES}
        written = 0
        previous_stamp = {}
        max_gap_ms = {r: 0. for r in ROLES}
        gap_count = {r: 0 for r in ROLES}
        phase, message = "complete", ""
        try:
            import cv2
            pending = deque()
            with ThreadPoolExecutor(max_workers=3, thread_name_prefix="png") as pool, (dest / "frames.jsonl").open(
                    "x", encoding="utf-8") as manifest:
                while True:
                    if enabled.is_set() and (stop.is_set() or time.monotonic_ns() >= deadline_ns):
                        enabled.clear()
                        for role in ROLES:
                            self.cameras[role].detach_calibration_sink(sink)
                        if raw is not None:
                            event.stop_recording(raw)
                    # Compress concurrently, then commit in acquisition order. Keep the total backlog bounded.
                    while len(pending) < 8:
                        try:
                            record = inbox.get(timeout=.008 if enabled.is_set() and not pending else 0)
                        except queue.Empty:
                            break
                        future = pool.submit(cv2.imencode, ".png", record[-1], [cv2.IMWRITE_PNG_COMPRESSION, 0])
                        pending.append((record, future))
                    if not pending:
                        if enabled.is_set():
                            continue
                        break
                    if len(pending) < 8 and enabled.is_set() and not pending[0][1].done():
                        stop.wait(.001)
                        continue
                    (role, stream_id, sequence, stamp, received_ns, bgr), future = pending.popleft()
                    if stream_id != identities[role]["stream_id"] or stamp is None:
                        raise ValueError(f"{role} 重连或帧时间戳中断，须重新采集")
                    ok, encoded = future.result()
                    if not ok:
                        raise ValueError(f"{role} 原帧 PNG 编码失败")
                    name = f"{role}/{sequence:09d}.png"
                    row = dict(role=role, **identities[role], frame_number=sequence,
                               driver_timestamp_s=stamp, received_monotonic_ns=received_ns, image=name,
                               width=bgr.shape[1], height=bgr.shape[0])
                    line = json.dumps(row, ensure_ascii=False) + "\n"
                    size = int(encoded.nbytes) + len(line.encode("utf-8"))
                    raw_size = (dest / "evk4.raw").stat().st_size if raw is not None else 0
                    if written + size + raw_size > MAX_CAPTURE_BYTES or shutil.disk_usage(dest).free < size + FREE_RESERVE_BYTES:
                        phase, message = "limited", "达到单次采集上限或磁盘剩余空间阈值"
                        break
                    output = dest / name
                    try:
                        with output.open("xb") as image:
                            image.write(memoryview(encoded))
                        manifest.write(line)
                        manifest.flush()
                    except OSError:
                        output.unlink(missing_ok=True)
                        raise
                    written += size
                    if role in previous_stamp:
                        gap = (stamp - previous_stamp[role]) * 1000
                        max_gap_ms[role] = max(gap, max_gap_ms[role])
                        fps = self.cameras[role].profile.get("fps")
                        if fps and gap > 1500 / fps:
                            gap_count[role] += 1
                    previous_stamp[role] = stamp
                    counts[role] += 1
                    with self.lock:
                        self.state.update(bytes=written, frames=counts.copy(), queue_dropped=dropped.copy())
                for role in ROLES:
                    identity, _ = self.cameras[role].fixed_samples()
                    if identity["stream_id"] != identities[role]["stream_id"]:
                        raise ValueError(f"{role} 在记录期间断开或重连")
                if phase == "complete":
                    if not all(counts.values()):
                        raise ValueError("记录期间至少一路无有效新帧")
                    if any(dropped.values()):
                        phase, message = "partial", "部分原帧因写盘队列已满而丢弃，详见 queue_dropped"
        except Exception as exc:
            phase, message = "failed", str(exc)
        finally:
            enabled.clear()
            for role in ROLES:
                self.cameras[role].detach_calibration_sink(sink)
            event_result = None
            if raw is not None:
                event_result = event.stop_recording(raw)
                try:
                    event_result["bytes"] = (dest / "evk4.raw").stat().st_size
                    written += event_result["bytes"]
                except OSError as exc:
                    event_result["error"] = str(exc)
                if event_result.get("error"):
                    phase, message = "failed", event_result["error"]
            with self.lock:
                if event_result is not None:
                    self.state["evk4"] = event_result
                self.state.update(driver_gap_count=gap_count, max_driver_gap_ms=max_gap_ms)
                self.state.update(active=False, phase=phase, message=message, bytes=written,
                                  frames=counts.copy(), queue_dropped=dropped.copy())
                try:
                    (dest / "capture.json").write_text(json.dumps(self.state, ensure_ascii=False,
                                                                 indent=2) + "\n", encoding="utf-8")
                except OSError as exc:
                    self.state.update(phase="failed", message=f"记录采集摘要失败：{exc}")
