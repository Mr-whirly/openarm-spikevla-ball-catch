"""Causal EVK4 accumulation and late fusion cue for the RGB Base planner.

The EVK4 optical extrinsic is intentionally optional. Until an event-to-base
calibration is supplied, this module fuses event activity and timing with the
RGB stereo observation as a motion cue. It never turns an uncalibrated event
pixel into a robot-frame position.
"""
from __future__ import annotations

import math
import time

import numpy as np


class EventFusion:
    def __init__(self, worker, config=None):
        self.worker = worker
        cfg = config if isinstance(config, dict) else {}
        self.enabled = bool(cfg.get("enabled", True))
        self.window_us = int(cfg.get("window_us", 40_000))
        self.min_events = int(cfg.get("min_events", 20))
        self.max_sync_error_s = float(cfg.get("max_sync_error_s", .020))
        self.required = bool(cfg.get("required", False))
        self.spatial_calibration = cfg.get("spatial_calibration")
        if self.window_us <= 0 or self.min_events < 1 or self.max_sync_error_s <= 0:
            raise ValueError("EVK4 融合参数无效")
        self.last = {"enabled": self.enabled, "mode": "disabled" if not self.enabled else "temporal_late_fusion",
                     "connected": False, "clock_sync": "待采样", "event_count": 0,
                     "activity": 0.0, "sync_error_s": None, "centroid_px": None,
                     "spatial_calibrated": bool(self.spatial_calibration)}

    def _set(self, **fields):
        self.last = dict(self.last, **fields)

    def observe(self, target_s):
        if not self.enabled:
            self._set(mode="disabled", connected=False, event_count=0, activity=0.0,
                      sync_error_s=None, centroid_px=None)
            return dict(self.last)
        if self.worker is None:
            self._set(mode="unavailable", connected=False, clock_sync="未配置")
            return dict(self.last)
        try:
            info = self.worker.info()
            latest = self.worker.latest_events()
        except Exception as exc:
            self._set(mode="unavailable", connected=False, clock_sync="读取失败", note=str(exc))
            return dict(self.last)
        connected = bool(info.get("connected"))
        if latest is None:
            self._set(mode="waiting", connected=connected, event_count=0, activity=0.0,
                      sync_error_s=None, centroid_px=None,
                      clock_sync=info.get("clock_sync", "等待事件帧"))
            return dict(self.last)
        events, received_ns = latest
        if events is None or not getattr(events, "size", 0):
            self._set(mode="waiting", connected=connected, event_count=0, activity=0.0,
                      sync_error_s=None, centroid_px=None,
                      clock_sync=info.get("clock_sync", "等待事件帧"))
            return dict(self.last)
        try:
            sensor_t = np.asarray(events["t"], dtype=np.int64)
            x = np.asarray(events["x"], dtype=np.float64)
            y = np.asarray(events["y"], dtype=np.float64)
        except (KeyError, TypeError, ValueError):
            self._set(mode="unavailable", connected=connected, clock_sync="事件格式错误")
            return dict(self.last)
        offset_ns = info.get("event_clock_offset_ns")
        if not isinstance(offset_ns, (int, float)) or not math.isfinite(offset_ns):
            offset_ns = int(received_ns) - int(sensor_t[-1]) * 1000
        host_ns = sensor_t * 1000 + int(offset_ns)
        target_ns = int(float(target_s) * 1e9)
        half = self.window_us * 500
        mask = (host_ns >= target_ns - half) & (host_ns <= target_ns + half)
        count = int(mask.sum())
        if count:
            times = host_ns[mask]
            centroid = [float(np.mean(x[mask])), float(np.mean(y[mask]))]
            sync_error = abs(float(np.median(times)) - target_ns) / 1e9
        else:
            centroid = None
            sync_error = None
        activity = min(1.0, count / max(1, self.min_events * 10))
        mode = "fused" if count >= self.min_events and sync_error is not None and sync_error <= self.max_sync_error_s else "rgb_only"
        self._set(mode=mode, connected=connected, event_count=count, activity=activity,
                  sync_error_s=sync_error, centroid_px=centroid,
                  clock_sync=info.get("clock_sync", "软件对时"),
                  sensor_time_us=int(sensor_t[-1]), received_monotonic_ns=int(received_ns))
        return dict(self.last)

    def snapshot(self):
        return dict(self.last)
