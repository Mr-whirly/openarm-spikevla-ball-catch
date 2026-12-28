#!/usr/bin/env python3
"""OpenArm workbench with read-only diagnostics and local opt-in ROS joint control."""
from __future__ import annotations

import argparse
from contextlib import nullcontext
import json
import math
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse
from xml.etree import ElementTree

from base_live_session import LiveCatchSession
from base_stereo_capture import StereoCalibrationCapture
from base_replay_job import BaseReplayJob
from experiment_cameras import start_cameras
from joint_control import BUS, JointControl
from jetson_base_executor import JetsonBaseExecutor
from jetson_base_worker import LIMITS as JETSON_LIMITS
from base_gripper_executor import CatchGripper
from openarm_remote import REMOTE_BUS, SOURCE as REMOTE_SOURCE
from workbench_model import ModelRenderer

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "src"), str(ROOT / "sources/taucatch")]
UI_ROOT = ROOT / "ui"
MODEL_XML = ROOT / "sources/taucatch/third_party/openarm_mujoco/v2/openarm_bimanual.xml"
VISUAL_BUNDLE = ROOT / "assets/r680_v2_visual.zip"


def now_ms() -> int:
    return int(time.time() * 1000)


def read_last_report() -> dict:
    reports = sorted((ROOT / "reports").glob("motor_status_*.json"))
    if not reports:
        return {}
    try:
        return json.loads(reports[-1].read_text())
    except (OSError, json.JSONDecodeError):
        return {}


class RemoteReadOnlyControl:
    """Keep the legacy control API visible without exposing J7 actuation."""
    def snapshot(self) -> dict:
        return {
            "phase": "idle", "note": "Jetson 远端只读，真机接球请使用实验页 Base",
            "actual": [], "target": [], "limits": [], "mode": None,
            "live_can": False, "remote": True, "allowed_indices": [],
            "gripper_points": {"left": {}, "right": {}},
        }

    def command(self, *_args, **_kwargs):
        raise RuntimeError("can2 J7 单关节诊断已移除，请使用实验页 Base 接球流程")


class RemoteManualControl:
    """Right-arm CAN2 manual session backed by the authenticated Jetson worker."""
    allowed_indices = list(range(7, 14))

    def __init__(self, dashboard, model):
        self.dashboard = dashboard
        self.lock = threading.RLock()
        self.executor = None
        self.owner = None
        self.revision = -1
        self.idle_note = "Jetson CAN 只读监测，等待右臂手动接管"
        joints = {j.get("name"): j for j in ElementTree.parse(model).iter("joint")}
        self.limits = []
        for side in ("left", "right"):
            for i in range(1, 8):
                self.limits.append(list(map(float, joints[f"openarm_{side}_joint{i}"].get("range").split())))
        # The remote CAN2 worker is the final actuator contract. Its range is
        # narrower than the generic URDF range for several joints, so expose
        # exactly the same bounds in the manual console before a target can be
        # submitted.
        self.limits[7:14] = [list(pair) for pair in JETSON_LIMITS[:7]]
        self.target = [None] * 14
        self.gripper_enabled = False
        self.gripper_points = {"left": {}, "right": {}}
        try:
            saved = json.loads((ROOT / "configs/gripper_working_positions.json").read_text())
            points = saved.get("can2", {})
            if isinstance(points, dict) and all(type(points.get(k)) in (int, float) for k in ("open", "close")):
                self.gripper_points["right"] = {"open": float(points["open"]), "close": float(points["close"])}
        except (OSError, ValueError, TypeError):
            pass

    def _idle(self, note=None):
        if note is not None:
            self.idle_note = note
        return {"phase": "idle", "note": self.idle_note, "actual": [], "target": [],
                "limits": self.limits, "mode": None, "live_can": False,
                "remote": True, "remote_manual": True,
                "allowed_indices": self.allowed_indices,
                "limit_source": "Jetson CAN2 worker actuator range",
                "gripper_points": self.gripper_points,
                "grippers": {"right": {"available": False, "busy": False, "actual": None,
                                         "target_percent": None, "note": "等待右爪接管"}}}

    def _read_pose(self, bus):
        with self.dashboard.lock:
            entry = json.loads(json.dumps(self.dashboard.can.get(bus, {})))
        if now_ms() - int(entry.get("updated_ms") or 0) > 1200 or not entry.get("up"):
            raise RuntimeError(f"{bus} 反馈未刷新")
        motors = {int(m.get("id")): m for m in entry.get("motors", []) if isinstance(m, dict)}
        pose = []
        for motor_id in range(1, 8):
            motor = motors.get(motor_id)
            q = motor.get("position_rad") if motor else None
            if not motor or motor.get("status_code") != 0 or not isinstance(q, (int, float)) or not math.isfinite(q):
                raise RuntimeError(f"{bus} ID{motor_id} 未失能或没有有效位置反馈")
            pose.append(float(q))
        return pose

    def snapshot(self):
        with self.lock:
            executor, target = self.executor, list(self.target)
        if executor is None:
            return self._idle()
        remote = executor.snapshot()
        phase = remote.get("phase", "starting")
        if phase in ("ready", "manual", "succeeded"):
            display_phase = "active"
        elif phase in ("fault", "stopped", "idle"):
            display_phase = "fault" if phase == "fault" else "idle"
        else:
            display_phase = "starting"
        q = remote.get("q_rad") if isinstance(remote.get("q_rad"), list) else []
        actual = [None] * 14
        for i, value in enumerate(q[:7]):
            actual[7 + i] = value
        if any(value is not None for value in actual[7:]):
            target = [value if value is not None else actual[i] for i, value in enumerate(target)]
        raw_grip = remote.get("gripper") if isinstance(remote.get("gripper"), dict) else {}
        gp = self.gripper_points.get("right", {})
        actual_grip = raw_grip.get("actual")
        span = float(gp["open"] - gp["close"]) if set(gp) == {"open", "close"} else 0.0
        percent = None
        if isinstance(actual_grip, (int, float)) and math.isfinite(actual_grip) and span:
            percent = 100.0 * (actual_grip - gp["close"]) / span
        target_grip = raw_grip.get("target")
        target_percent = None
        if isinstance(target_grip, (int, float)) and span:
            target_percent = 100.0 * (target_grip - gp["close"]) / span
        channel = {"available": bool(raw_grip.get("available") and set(gp) == {"open", "close"}),
                   "busy": bool(raw_grip.get("busy")), "actual": actual_grip,
                   "target_percent": target_percent, "note": raw_grip.get("note", "右爪待命"),
                   "code": raw_grip.get("code"), "velocity": raw_grip.get("velocity"),
                   "torque": raw_grip.get("torque")}
        snap = {"phase": display_phase, "note": remote.get("note", "右臂 CAN2 手动会话"),
                "actual": actual, "target": target, "limits": self.limits,
                "mode": "hardware", "live_can": False, "remote": True,
                "remote_manual": True, "fresh": bool(remote.get("fresh")),
                "allowed_indices": self.allowed_indices,
                "limit_source": "Jetson CAN2 worker actuator range",
                "gripper_points": self.gripper_points, "grippers": {"right": channel}}
        if display_phase == "idle":
            with self.lock:
                self.executor = None
                self.owner = None
        return snap

    def command(self, op, req, token):
        if not isinstance(token, str) or len(token) < 24:
            raise ValueError("无效操作会话")
        with self.lock:
            if op == "start":
                if self.executor is not None:
                    raise ValueError("已有右臂手动会话")
                if req.get("mode") != "hardware" or req.get("confirmed") is not True:
                    raise ValueError("需要确认右臂 CAN2 手动接管")
                if self.dashboard.live_base.snapshot().get("active") or self.dashboard.prepare_hold.snapshot().get("active"):
                    raise ValueError("请先结束其他真机会话")
                right = self._read_pose("can2")
                executor = JetsonBaseExecutor()
                executor.start(right)
                self.executor, self.owner, self.revision = executor, token, -1
                self.target = [None] * 7 + list(right)
                self.gripper_enabled = False
                return self.snapshot()
            if self.executor is None:
                if op == "record_prepare":
                    right = self._read_pose("can2")
                    left = self._read_pose("can1")
                    path = ROOT / "configs" / "catch_preparation.json"
                    payload = {"source": "manual_remote_pose", "calibration_id": "Jetson CAN2 手动控制台记录",
                               "left_q_rad": left, "right_q_rad": right, "hold_s": 0.5,
                               "notes": "由右臂 CAN2 手动控制台记录，当前电机保持失能。"}
                    path.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n")
                    return self._idle(f"已记录接球准备姿态：{path.relative_to(ROOT)}")
                raise ValueError("当前没有右臂手动会话")
            if self.owner != token:
                raise ValueError("另一页面持有控制会话")
            if op == "beat":
                return self.snapshot()
            if op == "joint":
                current_state = self.snapshot()
                if current_state.get("phase") != "active" or not current_state.get("fresh"):
                    raise ValueError("右臂反馈尚未就绪")
                index, q, revision = req.get("index"), req.get("rad"), req.get("revision")
                if type(index) is not int or index not in self.allowed_indices:
                    raise ValueError("远端手动模式只开放右臂 J1–J7")
                if type(q) not in (int, float) or not math.isfinite(q):
                    raise ValueError("目标角度无效")
                if type(revision) is not int or revision <= self.revision:
                    raise ValueError("目标版本过期")
                lo, hi = self.limits[index]
                if not lo <= q <= hi:
                    raise ValueError("目标超出关节模型限位")
                current = [self.target[7 + i] for i in range(7)]
                actual = current_state.get("actual", [None] * 14)
                for i in range(7):
                    if current[i] is None:
                        current[i] = actual[7 + i]
                if not all(isinstance(x, (int, float)) and math.isfinite(x) for x in current):
                    raise ValueError("右臂反馈不完整")
                current[index - 7] = float(q)
                self.revision = revision
                self.target[7:] = current
                self.executor.manual_joint(current)
                return self.snapshot()
            if op == "grip":
                current_state = self.snapshot()
                if current_state.get("phase") != "active" or not current_state.get("fresh"):
                    raise ValueError("右臂反馈尚未就绪")
                if req.get("side") != "right":
                    raise ValueError("远端手动模式只开放右夹爪")
                points = self.gripper_points.get("right", {})
                if set(points) != {"open", "close"}:
                    raise ValueError("右夹爪缺少已记录的张开位和闭合位")
                action = req.get("action")
                if action == "open":
                    percent = 100.0
                elif action == "close":
                    percent = 0.0
                elif action == "position":
                    percent = req.get("percent")
                elif action == "stop":
                    self.executor.rpc("grip_disable")
                    self.gripper_enabled = False
                    return self.snapshot()
                else:
                    raise ValueError("无效右夹爪操作")
                if type(percent) not in (int, float) or not math.isfinite(percent) or not 0 <= percent <= 100:
                    raise ValueError("右夹爪开度必须在 0–100% 之间")
                if not self.gripper_enabled:
                    self.executor.rpc("grip_preflight")
                    self.executor.rpc("grip_enable")
                    self.gripper_enabled = True
                q = points["close"] + float(percent) / 100.0 * (points["open"] - points["close"])
                self.executor.rpc("grip_exchange", q=q, kp=8.0, kd=.45, torque=0.0)
                return self.snapshot()
            if op == "goto_prepare":
                if req.get("confirmed") is not True:
                    raise ValueError("移动到预备姿态前请确认现场安全")
                current_state = self.snapshot()
                if current_state.get("phase") != "active" or not current_state.get("fresh"):
                    raise ValueError("右臂反馈尚未就绪")
                path = ROOT / "configs" / "catch_preparation.json"
                try:
                    saved = json.loads(path.read_text())
                except (OSError, ValueError) as exc:
                    raise ValueError("缺少有效的接球准备姿态配置") from exc
                right = saved.get("right_q_rad") if isinstance(saved, dict) else None
                if not isinstance(right, list) or len(right) != 7:
                    raise ValueError("预备姿态缺少右臂七轴角度")
                if not all(type(q) in (int, float) and math.isfinite(q) for q in right):
                    raise ValueError("预备姿态包含无效关节角度")
                # Keep the same small feedback-zero margin as the Jetson
                # worker. The saved pose may contain a measured encoder value
                # just outside a nominal boundary, while new slider targets
                # remain constrained by the visible actuator limits.
                for q, (lo, hi) in zip(right, self.limits[7:14]):
                    if not lo - .05 <= float(q) <= hi + .05:
                        raise ValueError("已保存预备姿态超出 CAN2 执行范围")
                target = list(map(float, right))
                self.target[7:] = target
                # Start with a conservative gain increase for the saved pose.
                # J1/J2 are DM8009, J3/J4 are DM4340, and J5-J7 are DM4310.
                # The target is still ramped over two seconds and remains
                # subject to the worker's bounded gain and range checks.
                self.executor.manual_joint(
                    target,
                    kp=[32.0, 16.0, 16.0, 32.0, 10.0, 10.0, 10.0],
                    kd=[1.5, 1.0, 1.0, 1.5, .6, .6, .6],
                    duration_s=2.0,
                )
                return self.snapshot() | {"note": "正在移动到已保存的预备接球姿态"}
            if op == "record_prepare":
                current_state = self.snapshot()
                if current_state.get("phase") != "active" or not current_state.get("fresh"):
                    raise ValueError("请在右臂反馈稳定后记录")
                right = current_state.get("actual", [])[7:14]
                if not all(isinstance(x, (int, float)) and math.isfinite(x) for x in right):
                    raise ValueError("右臂反馈不完整")
                left = self._read_pose("can1")
                path = ROOT / "configs" / "catch_preparation.json"
                payload = {"source": "manual_remote_pose", "calibration_id": "Jetson CAN2 手动控制台记录",
                           "left_q_rad": left, "right_q_rad": right, "hold_s": 0.5,
                           "notes": "由右臂 CAN2 手动控制台记录，记录前保持当前目标不变。"}
                path.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n")
                return self.snapshot() | {"note": f"已记录接球准备姿态：{path.relative_to(ROOT)}"}
            if op == "end":
                if req.get("confirmed") is not True:
                    raise ValueError("结束前请确认现场安全")
                executor = self.executor
                self.executor = None
                self.owner = None
                executor.stop()
                self.target = [None] * 14
                self.gripper_enabled = False
                return self._idle("右臂已失能，手动会话结束")
            raise ValueError("右臂手动模式不支持该操作")

    def stop(self):
        with self.lock:
            executor = self.executor
            self.executor = None
            self.owner = None
            self.gripper_enabled = False
        if executor:
            try:
                executor.stop()
            except Exception:
                pass


class PreparationHoldController:
    """Hold the exact disabled feedback pose chosen by the operator.

    This is intentionally separate from the Base catch session. It never reads
    the estimated preparation target and never plans a new arm pose. The only
    accepted target is the seven-axis feedback observed from each arm at the
    moment the operator clicks the button.
    """
    def __init__(self, dashboard):
        self.dashboard = dashboard
        self.lock = threading.RLock()
        self.executor = None
        self.owner = None
        self.last_beat = 0.0
        self.phase = "idle"
        self.note = "等待手动摆好双臂后开始保持"
        self.target = None
        self.fault = None
        self.stop_event = threading.Event()
        self.watchdog = threading.Thread(target=self._watchdog, name="prepare-hold-watchdog", daemon=True)
        self.watchdog.start()

    def _watchdog(self):
        while not self.stop_event.wait(.25):
            with self.lock:
                active = self.executor is not None
                expired = active and self.last_beat and time.monotonic() - self.last_beat > 8.0
            if expired:
                self._stop("工作台连接超时，已停止保持并下使能")

    @staticmethod
    def _pose(entry, bus):
        motors = {int(m.get("id")): m for m in entry.get("motors", []) if isinstance(m, dict)}
        if not entry.get("up") or len(motors) < 7:
            raise RuntimeError(f"{bus} 反馈不完整，不能锁定当前位置")
        pose = []
        for motor_id in range(1, 8):
            item = motors.get(motor_id)
            if not item or item.get("status_code") != 0 or not isinstance(item.get("position_rad"), (int, float)):
                raise RuntimeError(f"{bus} ID{motor_id} 未失能或没有有效位置反馈")
            pose.append(float(item["position_rad"]))
        return pose

    def _read_disabled_pose(self):
        if not self.dashboard.remote:
            raise RuntimeError("当前位置保持仅支持 Jetson 远端双臂")
        with self.dashboard.lock:
            can = json.loads(json.dumps(self.dashboard.can))
        # Jetson mapping is fixed by arms.json and was already verified during
        # commissioning. Require both buses to be fresh and all joint motors
        # disabled before takeover.
        for bus in ("can1", "can2"):
            entry = can.get(bus, {})
            if now_ms() - int(entry.get("updated_ms") or 0) > 1200:
                raise RuntimeError(f"{bus} 反馈已过期，请等待双臂状态刷新")
        return self._pose(can["can2"], "can2"), self._pose(can["can1"], "can1")

    def _stop(self, note):
        with self.lock:
            executor = self.executor
            self.executor = None
            self.phase = "stopping" if executor else "idle"
            self.note = note
        if executor:
            try:
                executor.stop()
            except Exception as exc:
                with self.lock:
                    self.phase = "fault"
                    self.fault = str(exc)
                    self.note = note + "；下使能反馈异常：" + str(exc)
                    return
        with self.lock:
            if self.phase != "fault":
                self.phase = "idle"
                self.target = None

    def command(self, op, token, confirmed=False):
        with self.lock:
            if not isinstance(token, str) or len(token) != 36:
                raise ValueError("无效保持会话")
            if op == "beat":
                if self.executor is not None and token != self.owner:
                    raise ValueError("当前页面未持有保持会话")
                self.last_beat = time.monotonic()
                return self.snapshot()
            if op == "stop":
                if self.executor is not None and token != self.owner:
                    raise ValueError("当前页面未持有保持会话")
                # Release the lock while waiting for the remote worker to
                # acknowledge all motor disable commands.
                pass
            elif op == "start":
                if self.executor is not None:
                    raise ValueError("当前已经在保持准备姿态")
                if self.dashboard.live_base.snapshot().get("active"):
                    raise ValueError("请先停止 Base 接球会话")
                if not confirmed:
                    raise ValueError("需要确认现场安全后才能开始保持")
                right, left = self._read_disabled_pose()
                executor = JetsonBaseExecutor()
                # Do not use catch_preparation.json here. This is the pose the
                # operator physically selected and the feedback just verified.
                executor.start(right, left)
                self.executor = executor
                self.owner = token
                self.last_beat = time.monotonic()
                self.target = {"right_q_rad": right, "left_q_rad": left}
                self.phase = "starting"
                self.note = "已读取当前 14 个角度，正在保持手动准备姿态"
                self.fault = None
                return self.snapshot()
            else:
                raise ValueError("未知保持操作")
        if op == "stop":
            self._stop("已停止保持准备姿态，双臂已请求下使能")
            return self.snapshot()

    def snapshot(self):
        with self.lock:
            executor = self.executor
            phase = self.phase
            note = self.note
            target = self.target
            fault = self.fault
        if executor:
            remote = executor.snapshot()
            phase = remote.get("phase", phase)
            note = remote.get("note", note)
            if remote.get("phase") == "fault":
                with self.lock:
                    self.phase, self.note, self.fault = "fault", note, remote.get("error") or note
            # The remote worker disables all motors in its finally block and
            # then exits. Drop the local handle as soon as that terminal state
            # is observed so the panel cannot show a stale active session.
            if remote.get("phase") in ("fault", "stopped", "idle") and not executor.proc:
                with self.lock:
                    self.executor = None
                    self.owner = None
                    self.phase = "fault" if remote.get("phase") == "fault" else "idle"
                    self.note = note
                    self.fault = remote.get("error") if remote.get("phase") == "fault" else None
                    fault = self.fault
                    executor = None
        return {"active": executor is not None, "phase": phase, "note": note,
                "target": target, "fault": fault, "arm": remote if executor else None}

    def shutdown(self):
        self.stop_event.set()
        self._stop("工作台关闭，已停止保持并下使能")
        self.watchdog.join(timeout=1)


class DashboardState:
    def __init__(self, live_can: bool, remote=False):
        self.remote = remote
        self.buses = REMOTE_BUS if remote else BUS
        if remote:
            live_can = False
        self.base_replay = BaseReplayJob(ROOT)
        self.live_can = live_can
        self.lock = threading.Lock()
        self.last_report = read_last_report()
        self.scales = self._scales_from_report(self.last_report)
        self.can = {} if remote else self._from_report(self.last_report)
        self.previous = {}
        self.control = RemoteManualControl(self, MODEL_XML) if remote else JointControl(self.samples, MODEL_XML, live_can)
        self.model_renderer = ModelRenderer(MODEL_XML, VISUAL_BUNDLE)
        self.cameras = start_cameras(remote)
        self.stereo_capture = StereoCalibrationCapture(ROOT, self.cameras)
        self.session_gate = threading.Lock()
        if remote:
            self.live_base = LiveCatchSession(
                ROOT, self.cameras, False,
                arm_factory=JetsonBaseExecutor,
                grip_factory=lambda settings, points, arm: CatchGripper(settings, points, io=arm.gripper_io()),
                remote=True, right_can="can2")
        else:
            self.live_base = LiveCatchSession(ROOT, self.cameras, live_can)
        self.prepare_hold = PreparationHoldController(self)
        self.monitor_stop = threading.Event()
        self.monitor = threading.Thread(target=self._poll_loop, name="can-monitor", daemon=True)
        self.monitor.start()

    def samples(self):
        with self.lock:
            return self.previous, self.can

    @staticmethod
    def _scales_from_report(report: dict) -> dict:
        scales = {}
        for interface, entry in report.get("interfaces", {}).items():
            for motor in entry.get("motors", []):
                params = motor.get("parameters", {})
                def value(name, default):
                    return params.get(name, {}).get("value", default)
                scales[(interface, motor.get("motor_id"))] = {
                    "verified": bool(motor.get("routing_verified") and all(
                        params.get(k, {}).get("value") for k in ("PMAX", "VMAX", "TMAX"))),
                    "pmax": float(value("PMAX", 12.5)),
                    "vmax": float(value("VMAX", 45.0)),
                    "tmax": float(value("TMAX", 54.0)),
                }
        return scales

    @staticmethod
    def _from_report(report: dict) -> dict:
        interfaces = report.get("interfaces", {})
        result = {}
        for name in ("can0", "can1"):
            entry = interfaces.get(name, {})
            motors = []
            for item in entry.get("motors", []):
                state = item.get("state") or {}
                motors.append({
                    "id": item.get("motor_id"),
                    "status": state.get("status", "NO_STATE_REPLY"),
                    "status_code": state.get("status_code"),
                    "position_rad": state.get("position_rad"),
                    "velocity_rad_s": state.get("velocity_rad_s"),
                    "torque_nm": state.get("torque_nm"),
                    "temperature_mos_c": state.get("temperature_mos_c"),
                    "temperature_rotor_c": state.get("temperature_rotor_c"),
                    "fault": bool(state.get("status_code", 0) not in (0, 1)),
                    "routing_verified": item.get("routing_verified", False),
                })
            result[name] = {
                "interface": name,
                "up": "error" not in entry,
                "error": entry.get("error", ""),
                "motors": motors,
                "source": "last measured report",
                "updated_ms": now_ms() if entry else None,
            }
        return result

    def _poll_loop(self) -> None:
        try:
            self.model_renderer.update(self.can, self.control.snapshot()["gripper_points"])
            while not self.monitor_stop.is_set():
                if self.remote:
                    result = self.cameras["right"].sample()
                    with self.lock:
                        self.previous, self.can = self.can, result
                    self.model_renderer.update({BUS[side]: result[bus] for side, bus in REMOTE_BUS.items()}, {})
                elif self.live_can:
                    self._poll_can_once()
                self.monitor_stop.wait(.17 if self.remote else 2.0)
        finally:
            if self.model_renderer.renderer is not None:
                self.model_renderer.renderer.close()

    def _poll_can_once(self) -> None:
        try:
            import socket
            import sys
            sys.path.insert(0, str(ROOT / "scripts"))
            from read_motor_status import check_interface, transact
            result = {}
            for name in ("can0", "can1"):
                entry = {"interface": name, "motors": [], "source": "live read-only 0xCC"}
                try:
                    with self.live_base.can_probe_lock if name == BUS["right"] else nullcontext():
                        if name == BUS["right"] and self.live_base.hardware:
                            result[name] = self._base_feedback(self.live_base.snapshot())
                            continue
                        if not Path("/sys/class/net", name).is_dir():
                            raise RuntimeError(f"未发现 {name}")
                        check_interface(name)
                        with socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW) as sock:
                            sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FD_FRAMES, 1)
                            sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_RECV_OWN_MSGS, 0)
                            sock.bind((name,))
                            for motor_id in range(1, 9):
                                records = []
                                state = transact(sock, motor_id, records, fd=True, expected_response_id=0x10 + motor_id)
                                if state is None:
                                    state = transact(sock, motor_id, records, fd=False, expected_response_id=0x10 + motor_id)
                                state = state or {}
                                scale = self.scales.get((name, motor_id), {"pmax": 12.5, "vmax": 45.0, "tmax": 54.0})
                                if state.get("position_raw") is not None:
                                    state["position_rad"] = (state["position_raw"] / 65535 * 2 - 1) * scale["pmax"]
                                if state.get("velocity_raw") is not None:
                                    state["velocity_rad_s"] = (state["velocity_raw"] / 4095 * 2 - 1) * scale["vmax"]
                                if state.get("torque_raw") is not None:
                                    state["torque_nm"] = (state["torque_raw"] / 4095 * 2 - 1) * scale["tmax"]
                                entry["motors"].append({
                                    "id": motor_id,
                                    "status": state.get("status", "NO_STATE_REPLY"),
                                    "status_code": state.get("status_code"),
                                    "position_raw": state.get("position_raw"),
                                    "velocity_raw": state.get("velocity_raw"),
                                    "torque_raw": state.get("torque_raw"),
                                    "position_rad": state.get("position_rad"),
                                    "velocity_rad_s": state.get("velocity_rad_s"),
                                    "torque_nm": state.get("torque_nm"),
                                    "temperature_mos_c": state.get("temperature_mos_c"),
                                    "temperature_rotor_c": state.get("temperature_rotor_c"),
                                    "fault": bool(state.get("status_code", 0) not in (0, 1)),
                                    "routing_verified": state.get("response_can_id") == 0x10 + motor_id,
                                    "scale_verified": scale.get("verified", False),
                                })
                        entry["up"] = True
                except Exception as exc:
                    entry["up"] = False
                    entry["error"] = str(exc)
                entry["updated_ms"] = now_ms()
                result[name] = entry
            with self.lock:
                self.previous, self.can = self.can, result
            self.model_renderer.update(result, self.control.snapshot()["gripper_points"])
        except Exception:
            pass

    @staticmethod
    def _base_feedback(base):
        arm, grip = base.get("arm") or {}, base.get("gripper") or {}
        sampled = base.get("sampled_s", 0.)
        motors = list(arm.get("motors", [])) if arm.get("fresh") and time.monotonic()-sampled < .2 else []
        f = grip.get("feedback")
        if f and time.monotonic()-(grip.get("feedback_s") or 0) < .2:
            motors.append(dict(id=8, status_code=f["code"], position_rad=f["position"], velocity_rad_s=f["velocity"],
                               torque_nm=f["torque"], temperature_mos_c=f["mos"], fault=f["code"] not in (0, 1)))
        return dict(interface=BUS["right"], motors=motors, up=bool(motors),
                    source="Base CAN feedback", updated_ms=now_ms())

    def control_snapshot(self):
        control = self.control.snapshot()
        if self.remote:
            control["remote"] = True
        return control

    def snapshot(self) -> dict:
        with self.lock:
            can = json.loads(json.dumps(self.can))
        base = self.live_base.snapshot()
        hold = self.prepare_hold.snapshot()
        if base["hardware"]:
            can[BUS["right"]] = self._base_feedback(base)
        elif can.get(BUS["right"], {}).get("source") == "Base CAN feedback":
            can[BUS["right"]] = {}
        def arm_view(interface: str, side: str) -> dict:
            entry = can.get(interface, {})
            return {
                "interface": interface,
                "mapping_verified": self.remote,
                "remote": self.remote,
                "mapping_source": "Jetson arms.json + CAN 实测，can1 左、can2 右" if self.remote else "本机 11 月 20 日接线记录，can0 左、can1 右",
                "connected": bool(entry.get("up") and entry.get("source") in ("live read-only 0xCC", "Base CAN feedback", REMOTE_SOURCE)
                                  and now_ms() - entry["updated_ms"] < (800 if self.remote else 6000)
                                  and any(m.get("status_code") is not None for m in entry["motors"])),
                "faults": sum(1 for motor in entry.get("motors", []) if motor.get("fault")),
                "joints": entry.get("motors", []),
                "mapping": f"{side} = {interface}" if self.remote else f"{side} label is provisional; physical CAN mapping unverified",
            }
        control = self.control_snapshot()
        cameras = {name: camera.info() for name, camera in self.cameras.items()}
        # A faulted or stale control record is no longer commanding the robot.
        # Keep the safety banner aligned with the worker's actual command phase.
        driving = base["hardware"] or hold.get("active") or (
            control["mode"] in ("hardware", "grippers")
            and control["phase"] in ("starting", "active", "returning")
        )
        return {
            "control": control,
            "live_base": base,
            "prepare_hold": hold,
            "calibration_capture": self.stereo_capture.snapshot(),
            "timestamp_ms": now_ms(),
            "safety": {
                "read_only": not driving and not base.get("cleanup_unverified", False),
                "motor_commands_enabled": driving,
                "bringup_started": base["hardware"] or (driving and control["mode"] == "hardware"),
            },
            "can": can,
            "arms": {"left": arm_view(self.buses["left"], "left"), "right": arm_view(self.buses["right"], "right")},
            "cameras": cameras,
            "mapping_verified": self.remote,
            "event_camera": cameras["evk4"],
            "poll_ms": 250 if self.remote else 2000,
            "remote_monitor": self.remote,
            "events": [],
            "model": self.model_renderer.info(),
            "system": {
                "robot": "OpenArm 2.0 bimanual",
                "joints_per_arm": 7,
                "gripper": "V5 4310 right fingers / ID 8",
                "physical_arm_mapping": "Jetson: can1=left, can2=right" if self.remote else "local wiring record: can0=left, can1=right; reconfirm after rewiring",
                "event_camera": "EVK4",
            },
        }


class Handler(BaseHTTPRequestHandler):
    state: DashboardState

    def log_message(self, fmt: str, *args) -> None:
        return

    def do_GET(self) -> None:
        parsed = urlparse(self.path)
        if parsed.path == "/api/state":
            self._json(self.state.snapshot())
            return
        if parsed.path == "/api/experiment/base":
            self._json(self.state.base_replay.snapshot())
            return
        if parsed.path == "/api/experiment/live":
            self._json(self.state.live_base.snapshot())
            return
        if parsed.path == "/api/experiment/calibration-capture":
            self._json(self.state.stereo_capture.snapshot())
            return
        if parsed.path == "/api/control":
            self._json(self.state.control_snapshot())
            return
        if parsed.path == "/api/health":
            self._json({"ok": True, **self.state.snapshot()["safety"], "timestamp_ms": now_ms()})
            return
        if parsed.path == "/stream":
            camera = parse_qs(parsed.query).get("camera", ["left"])[0]
            self._stream(camera)
            return
        if parsed.path == "/model.jpg":
            self._model()
            return
        path = "/index.html" if parsed.path in ("", "/") else parsed.path
        file = (UI_ROOT / path.lstrip("/")).resolve()
        if UI_ROOT not in file.parents or not file.is_file():
            self.send_error(HTTPStatus.NOT_FOUND)
            return
        data = file.read_bytes()
        content_type = "text/html; charset=utf-8" if file.suffix == ".html" else "text/css; charset=utf-8" if file.suffix == ".css" else "application/javascript; charset=utf-8"
        self.send_response(HTTPStatus.OK)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Security-Policy", "frame-ancestors 'none'")
        self.send_header("Cache-Control", "no-cache")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_POST(self) -> None:
        if self.path not in ("/api/control", "/api/experiment/base/replay", "/api/experiment/live", "/api/experiment/calibration-capture", "/api/experiment/time-sync", "/api/experiment/time-sync/check", "/api/prepare-hold"):
            self.send_error(HTTPStatus.NOT_FOUND)
            return
        host = self.headers.get("Host", "")
        port = self.server.server_port
        if (self.client_address[0] != "127.0.0.1" or host not in (f"127.0.0.1:{port}", f"localhost:{port}")
                or self.headers.get("Origin") != f"http://{host}"
                or self.headers.get_content_type() != "application/json"):
            self._json({"error": "仅接受本机工作台请求"}, 403)
            return
        try:
            length = int(self.headers.get("Content-Length", "0"))
            if not 0 < length <= 2048:
                raise ValueError("请求长度错误")
            req = json.loads(self.rfile.read(length))
            if self.path == "/api/experiment/calibration-capture":
                if not isinstance(req, dict) or req.keys() - {"op", "duration_s", "include_events"}:
                    raise ValueError("标定采集参数无效")
                cap = self.state.stereo_capture
                if req.get("op") == "start":
                    reply = cap.start(req.get("duration_s", 3.), include_events=req.get("include_events") is True)
                elif req.get("op") == "stop":
                    reply = cap.stop()
                else:
                    raise ValueError("未知采集操作")
                self._json(reply)
                return
            if self.path == "/api/experiment/time-sync":
                if not isinstance(req, dict) or req.keys() - {"op", "directories", "roi"} or req.get("op") != "fit":
                    raise ValueError("对时拟合参数无效")
                directories = req.get("directories")
                if not isinstance(directories, list) or len(directories) != 4 or len(set(directories)) != 4:
                    raise ValueError("需要 4 段独立采集目录")
                raw_root = (ROOT / "data/raw/calibration").resolve()
                safe = []
                for item in directories:
                    path = (ROOT / str(item)).resolve()
                    if raw_root not in path.parents or not (path / "frames.jsonl").is_file():
                        raise ValueError("采集目录不在 data/raw/calibration 下")
                    safe.append(str(path.relative_to(ROOT)))
                roi = req.get("roi") or {"fixed1": [0, 0, 848, 480], "fixed2": [0, 0, 848, 480]}
                if not isinstance(roi, dict) or set(roi) != {"fixed1", "fixed2"}:
                    raise ValueError("ROI 参数无效")
                out_dir = ROOT / "data/processed" / ("stereo_" + time.strftime("%Y%m%d"))
                out_dir.mkdir(parents=True, exist_ok=True)
                session = {"stereo": "data/processed/stereo_20261222/stereo_fit.json",
                           "captures": [{"directory": d, "split": "fit" if i < 2 else "check"}
                                        for i, d in enumerate(safe)], "roi": roi}
                session_path = out_dir / "time_session_current.json"
                session_path.write_text(json.dumps(session, ensure_ascii=False, indent=2) + "\n")
                command = [sys.executable, str(ROOT / "scripts/calibrate_rgb_time.py"), str(session_path), "--update-ui"]
                run = subprocess.run(command, cwd=ROOT, capture_output=True, text=True, timeout=180)
                if run.returncode != 0:
                    raise RuntimeError((run.stderr or run.stdout or "对时拟合失败").strip()[-1200:])
                self._json({"ok": True, "session": str(session_path.relative_to(ROOT)), "output": run.stdout[-2000:]})
                return
            if self.path == "/api/experiment/time-sync/check":
                if not isinstance(req, dict) or req.keys() - {"op", "directory", "roi"} or req.get("op") != "check":
                    raise ValueError("扫掠检查参数无效")
                raw_root = (ROOT / "data/raw/calibration").resolve()
                path = (ROOT / str(req.get("directory", ""))).resolve()
                if raw_root not in path.parents or not (path / "frames.jsonl").is_file():
                    raise ValueError("采集目录不在 data/raw/calibration 下")
                from check_rgb_sweep import check
                self._json(check(path, req.get("roi")))
                return
            if self.path == "/api/prepare-hold":
                token = self.headers.get("X-Control-Session", "")
                if not isinstance(req, dict) or req.keys() - {"op", "confirmed"}:
                    raise ValueError("保持姿态参数无效")
                with self.state.session_gate:
                    reply = self.state.prepare_hold.command(req.get("op"), token, req.get("confirmed") is True)
                self._json(reply)
                return
            if self.path == "/api/experiment/base/replay":
                if not isinstance(req, dict) or req.keys() - {"session"}:
                    raise ValueError("请选择回放数据源")
                self._json(self.state.base_replay.start(req.get("session")), HTTPStatus.ACCEPTED)
                return
            token = self.headers.get("X-Control-Session", "")
            if not isinstance(req, dict) or len(token) != 36 or not token.isascii():
                raise ValueError("无效会话")
            with self.state.session_gate:
                if self.path == "/api/experiment/live":
                    if req.get("op") in ("observe", "arm") and self.state.control.snapshot()["phase"] != "idle":
                        raise ValueError("请先结束手动控制会话")
                    reply = self.state.live_base.command(req.get("op"), token, req.get("confirmed") is True)
                else:
                    if req.get("op") in ("start", "capture_gripper", "capture_joint_limit") and self.state.live_base.snapshot()["active"]:
                        raise ValueError("请先停止实验页 Base 会话")
                    reply = self.state.control.command(req.get("op"), req, token)
            self._json(reply)
        except (ValueError, OSError, KeyError, TypeError, RuntimeError, subprocess.SubprocessError) as exc:
            self._json({"error": str(exc)}, 409)

    def _json(self, value: dict, status=HTTPStatus.OK) -> None:
        data = json.dumps(value, ensure_ascii=False).encode()
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def _stream(self, camera: str) -> None:
        worker = self.state.cameras.get(camera)
        if worker is None:
            self.send_error(HTTPStatus.NOT_FOUND, "camera not configured")
            return
        frame = worker.jpeg()
        if not frame:
            self.send_error(HTTPStatus.SERVICE_UNAVAILABLE, "camera offline")
            return
        self.send_response(HTTPStatus.OK)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.send_header("Cache-Control", "no-cache")
        self.end_headers()
        previous = None
        try:
            while True:
                frame = worker.jpeg()
                if not frame:
                    break
                if frame is not previous:
                    self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: " + str(len(frame)).encode() + b"\r\n\r\n" + frame + b"\r\n")
                    self.wfile.flush()
                    previous = frame
                time.sleep(0.02)
        except (BrokenPipeError, ConnectionResetError):
            return

    def _model(self) -> None:
        frame = self.state.model_renderer.jpeg()
        if not frame:
            self.send_error(HTTPStatus.SERVICE_UNAVAILABLE, "MuJoCo model frame is not ready")
            return
        self.send_response(HTTPStatus.OK)
        self.send_header("Content-Type", "image/jpeg")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(frame)))
        self.end_headers()
        self.wfile.write(frame)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8766)
    parser.add_argument("--no-live-can", action="store_true", help="show last report without CAN polling")
    parser.add_argument("--ssh-monitor", action="store_true", help="Jetson ROS 2 只读监测，左 can1 / 右 can2 与右腕 RGB")
    args = parser.parse_args()
    if args.ssh_monitor and args.no_live_can:
        parser.error("--ssh-monitor 与 --no-live-can 不能混用")
    # Independent capture and encoder threads already run in parallel.
    import cv2
    cv2.setNumThreads(1)
    state = DashboardState(live_can=not args.no_live_can, remote=args.ssh_monitor)
    Handler.state = state
    server = ThreadingHTTPServer((args.host, args.port), Handler)
    print(f"OpenArm workbench: http://{args.host}:{args.port}", flush=True)
    print("SSH read-only monitoring." if args.ssh_monitor else "CAN diagnostics active. ROS control starts only on explicit local takeover.", flush=True)
    def stop_server(_signum, _frame):
        threading.Thread(target=server.shutdown, daemon=True).start()
    signal.signal(signal.SIGTERM, stop_server)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        state.prepare_hold.shutdown()
        state.live_base.shutdown()
        if hasattr(state.control, "stop"):
            state.control.stop()
        state.stereo_capture.shutdown()
        state.monitor_stop.set()
        for worker in state.cameras.values():
            worker.stop.set()
        for worker in state.cameras.values():
            worker.thread.join()
        state.monitor.join()
        server.server_close()


if __name__ == "__main__":
    main()
