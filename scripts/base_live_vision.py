"""Pair real V4L2 buffers in calibrated exposure time and plan R680 right-arm interception.

No image acquisition or actuator access here. DashboardState.cameras owns the devices.
All returned times are in this host's CLOCK_MONOTONIC seconds.
"""
from __future__ import annotations

import math
import json
from pathlib import Path
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "src"), str(ROOT / "sources/taucatch")]
from openarm_ball_catch.base_replay import ShadowArm
from openarm_ball_catch.base_vision import Camera, StereoFlight
from event_fusion import EventFusion
from taucatch.vla_catch.sim import ballistic
from experiment_cameras import BOOT_ID

FIXED = ("fixed1", "fixed2")


def measured(config, key, *, positive=False):
    value = config.get(key)
    if type(value) not in (float, int) or not math.isfinite(value) or (positive and value <= 0):
        raise ValueError(f"{key} 缺少有效测量值")
    return float(value)


class LiveStereoPlanner:
    def __init__(self, rig, workers):
        if not isinstance(rig, dict) or rig.get("source") != "physical" or rig.get("frame_id") != "base_footprint":
            raise ValueError("真机需要 source=physical、frame_id=base_footprint 的实测配置")
        if not isinstance(rig.get("calibration_id"), str) or not rig["calibration_id"].strip():
            raise ValueError("缺少现场标定记录编号 calibration_id")
        self.id = rig["calibration_id"]
        self.workers = workers
        event_cfg = rig.get("event_fusion", {})
        self.event_fusion = EventFusion(workers.get("evk4"), event_cfg)
        self.clock = {}
        self.skew = measured(rig, "max_skew_s", positive=True)
        self.max_age = measured(rig, "max_frame_age_s", positive=True)
        if self.max_age > .035:
            raise ValueError("max_frame_age_s 超过球路拟合的 35 ms 时效窗口")
        try:
            sync = rig["exposure_sync"]
            if sync["boot_id"] != BOOT_ID:
                raise ValueError("电脑启动标识已变化，请重新核对曝光时钟")
            self.expires = measured(sync, "valid_until_monotonic_s", positive=True)
            models = []
            for side in FIXED:
                camera = rig["cameras"][side]
                models.append(Camera.from_dict(camera))
                m = sync[side]
                path = camera.get("device")
                if not isinstance(path, str) or not path.startswith("/dev/v4l/by-"):
                    raise ValueError(f"{side} 标定缺少稳定的设备路径")
                if not isinstance(m.get("stream_id"), str) or not m["stream_id"].strip():
                    raise ValueError(f"{side} 缺少当前采集会话编号")
                anchor = measured(m, "driver_anchor_s", positive=True)
                mono = measured(m, "exposure_monotonic_anchor_s", positive=True)
                rate = measured(m, "rate", positive=True)
                error = measured(m, "max_error_s", positive=True)
                if mono >= self.expires:
                    raise ValueError(f"{side} 曝光时钟的有效期早于测量锚点")
                self.clock[side] = (path, m["stream_id"], anchor, mono, rate, error)
            if self.clock["fixed1"][0] == self.clock["fixed2"][0]:
                raise ValueError("固定视角不得使用同一设备")
            if sum(self.clock[k][-1] for k in FIXED) >= self.skew:
                raise ValueError("曝光标定不确定度已超过配对容差")
            self.tracker = StereoFlight(models, rig.get("hsv", ((3,120,65),(28,255,255))), self.skew,
                                        denoise=rig.get("denoise_orange", False))
            planning = dict(rig["planning"])
            if not isinstance(planning.get("ready_q_rad"), list):
                prep_path = ROOT / "configs" / "catch_preparation.json"
                if prep_path.is_file():
                    preparation = json.loads(prep_path.read_text())
                    if isinstance(preparation.get("right_q_rad"), list):
                        planning["ready_q_rad"] = preparation["right_q_rad"]
            self.arm = ShadowArm(ROOT / "assets/r680_v2_visual.zip", planning)
        except (KeyError, TypeError) as exc:
            raise ValueError(f"现场标定记录不完整：{exc}") from exc
        self.used = [-math.inf, -math.inf]
        self.last_pair_s = self.last_ball_s = None
        self.reason = "等待同步帧对"
        self.last_event_fusion = self.event_fusion.snapshot()

    def reset_track(self):
        """Begin a new throw after the current, already buffered frames."""
        for i, side in enumerate(FIXED):
            _, samples = self.workers[side].fixed_samples()
            if samples:
                self.used[i] = max(self.used[i], samples[-1][0])
        self.tracker.history.clear()
        self.tracker.accepted = 0
        self.last_pair_s = self.last_ball_s = None
        self.reason = "等待新一球"

    def _pair(self, now, new):
        if now > self.expires:
            return None, "曝光时钟标定已过期"
        choices = []
        for i, side in enumerate(FIXED):
            identity, samples = self.workers[side].fixed_samples()
            path, session, driver_anchor, mono_anchor, rate, error = self.clock[side]
            if identity["device"] != path or identity["boot_id"] != BOOT_ID or identity["stream_id"] != session:
                return None, f"{side} 设备或采集会话与时钟标定不符"
            valid = []
            for driver, received_ns, image in samples:
                exposure = mono_anchor + (driver-driver_anchor)*rate
                received = received_ns * 1e-9
                # Never turn an arrival timestamp into exposure time. Bounds include calibration error.
                if (driver < driver_anchor or exposure-error > received or received > now
                        or now-exposure+error > self.max_age or exposure > now):
                    continue
                if not new or driver > self.used[i]:
                    valid.append((driver, exposure, image))
            if not valid:
                return None, f"{side} 等待新鲜的曝光时间戳"
            choices.append(valid)
        allowance = self.skew - sum(self.clock[k][-1] for k in FIXED)
        pairs = ((a,b) for a in choices[0] for b in choices[1] if abs(a[1]-b[1]) <= allowance)
        # Prefer a recent pair, then the nearest exposure within that frame interval.
        pair = max(pairs, key=lambda ab:(min(ab[0][1],ab[1][1]), -abs(ab[0][1]-ab[1][1])), default=None)
        return pair, "曝光时间已对齐" if pair else "两路曝光差超过配对容差"

    def readiness(self):
        """Checks a recent synchronized pair even before a ball is visible. Does not consume it."""
        pair, reason = self._pair(time.monotonic(), new=False)
        if pair is not None and any(item[2].shape != (cam.size[1],cam.size[0],3)
                                    for item,cam in zip(pair,self.tracker.cameras)):
            return False, "图像分辨率与标定不符"
        return pair is not None, reason

    def observe(self):
        """Advance on a distinct stereo pair, including during execution feedback monitoring."""
        pair, self.reason = self._pair(time.monotonic(), new=True)
        if pair is None:
            return None
        stamps = [s[1] for s in pair]
        self.used = [s[0] for s in pair]
        point = self.tracker.observe(stamps, [s[2] for s in pair])
        self.last_event_fusion = self.event_fusion.observe(sum(stamps) / 2)
        self.last_pair_s = min(stamps)
        if point is not None:
            self.last_ball_s = self.last_pair_s
        return point

    def poll(self):
        """A new causal ball measurement may yield a plan on the calibrated real clock."""
        if self.observe() is None:
            return None
        now = time.monotonic()
        estimate = self.tracker.state(now)
        if estimate is None or now-self.last_pair_s > self.max_age:
            return None
        plan = self.arm.intercept(now, *estimate)
        if plan is None:
            self.reason = "未找到时间与关节限制内的拦截点"
            return None
        # Physical close_lead_s is measured from host issue to effective grip;
        # the arm trajectory's ROS transport delay is already counted in its first point.
        plan["close_command_s"] = plan["intercept_s"] - self.arm.lead
        finished = time.monotonic()
        if (finished >= plan["close_command_s"] or finished >= plan["joint_trajectory"][0]["t_s"]
                or finished-self.last_pair_s > self.max_age):
            self.reason = "规划返回时观测或指令时间已过期"
            return None
        plan["calibration_id"] = self.id
        plan["observed_monotonic_s"] = self.last_ball_s
        plan["event_fusion"] = self.last_event_fusion
        self.reason = "已生成七轴候选轨迹"
        return plan

    def intercept_error(self, plan):
        """Spatial (m) and absolute timing (s) discrepancy of an updated crossing with the committed plane."""
        now = time.monotonic()
        if now >= plan["intercept_s"] or self.last_ball_s is None or now-self.last_ball_s > self.max_age:
            return None
        state = self.tracker.state(now)
        if state is None:
            return None
        position, velocity = state
        if velocity[0] >= -.1:
            return None
        target = plan["target_in_base_m"]
        remaining = (target[0] - position[0]) / velocity[0]
        if not 0 <= remaining < .75:
            return None
        crossing = ballistic(position, velocity, remaining)
        return math.dist(crossing, target), abs(now + remaining - plan["intercept_s"])

    def snapshot(self):
        ready, reason = self.readiness()
        return {"ready":ready, "reason": reason, "planning":self.reason, "calibration_id":self.id,
                "last_pair_s":self.last_pair_s, "last_ball_s":self.last_ball_s,
                "accepted_pairs":self.tracker.accepted, "clock":"host_monotonic_seconds",
                "event_fusion":self.last_event_fusion}
