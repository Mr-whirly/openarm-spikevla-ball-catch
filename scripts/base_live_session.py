"""One physical catch per explicit takeover. All scheduler times are host monotonic seconds."""
from __future__ import annotations

import json
import math
from pathlib import Path
import threading
import time
from uuid import uuid4


def load_site(root, name):
    path = root / "configs" / (name + ".json")
    if not path.is_file():
        raise ValueError(f"缺少实测配置 configs/{name}.json")
    cfg = json.loads(path.read_text())
    if not isinstance(cfg, dict):
        raise ValueError(f"{name} 应为 JSON 对象")
    return cfg


def finite(value):
    return type(value) in (float, int) and math.isfinite(value)


def inside(values, ranges):
    return len(values) == len(ranges) and all(finite(v) and lo <= v <= hi for v, (lo, hi) in zip(values, ranges))


def execution_settings(root, ready, right_can="can1"):
    cfg = load_site(root, "base_execution")
    if cfg.get("source") != "physical" or cfg.get("right_can") != right_can or not isinstance(cfg.get("calibration_id"), str) or not cfg["calibration_id"].strip():
        raise ValueError(f"请填写本机右臂 {right_can} 标定和已验收的工作区")
    for name, count in (("joint_corridor_rad", 7), ("intercept_box_m", 3)):
        ranges = cfg.get(name)
        if not isinstance(ranges, list) or len(ranges) != count or not all(
            isinstance(r, list) and len(r) == 2 and all(finite(x) for x in r) and r[0] < r[1] for r in ranges
        ):
            raise ValueError(f"请填写已验证范围 {name}")
    if not inside(ready, cfg["joint_corridor_rad"]):
        raise ValueError("待命关节角超出现场工作范围")
    for name in ("tracking_tolerance_rad", "goal_tolerance_rad", "max_ball_loss_s",
                 "max_intercept_error_m", "max_intercept_time_error_s"):
        if not finite(cfg.get(name)) or cfg[name] <= 0:
            raise ValueError(f"请填写实测参数 {name}")
    if max(cfg["tracking_tolerance_rad"], cfg["goal_tolerance_rad"]) > math.pi:
        raise ValueError("轨迹容差超出控制器支持范围")
    return cfg


def verify_ball(vision, plan, cfg):
    vision.observe()
    ok, why = vision.readiness()
    if not ok:
        raise RuntimeError(why)
    if vision.last_ball_s is None or time.monotonic() - vision.last_ball_s > cfg["max_ball_loss_s"]:
        raise RuntimeError("闭爪前来球观测过期")
    deviation = vision.intercept_error(plan)
    if deviation is None:
        raise RuntimeError("闭爪前无法核验球路")
    space, timing = deviation
    if (not finite(space) or not finite(timing) or space > cfg["max_intercept_error_m"]
            or timing > cfg["max_intercept_time_error_s"]):
        raise RuntimeError("来球已偏离提交的拦截位置或时刻")


def approved_plan(plan, cfg):
    return (inside(plan["target_in_base_m"], cfg["intercept_box_m"]) and
            bool(plan["joint_trajectory"]) and all(inside(p["q_rad"], cfg["joint_corridor_rad"])
                                                   for p in plan["joint_trajectory"]))


def make_vision(rig, cameras):
    from base_live_vision import LiveStereoPlanner
    return LiveStereoPlanner(rig, cameras)


def make_arm():
    from base_arm_executor import BaseArmExecutor
    return BaseArmExecutor(mode="hardware")


def make_grip(settings, points):
    from base_gripper_executor import CatchGripper
    return CatchGripper(settings, points)


class LiveCatchSession:
    def __init__(self, root, cameras, live_can, *, vision_factory=make_vision,
                 arm_factory=make_arm, grip_factory=make_grip, remote=False, right_can="can1"):
        self.root, self.cameras, self.live_can = Path(root), cameras, live_can
        self.remote, self.right_can = remote, right_can
        self.make_vision, self.make_arm, self.make_grip = vision_factory, arm_factory, grip_factory
        self.lock = threading.RLock()
        self.can_probe_lock = threading.Lock()
        self.shutdown_requested = threading.Event()
        self.phase = "idle"
        self.note = "等待现场标定"
        self.thread = self.owner = None
        self.arm_requested = self.release_requested = self.hardware = False
        self.last_beat = 0.
        self.details = {}

    def publish(self, phase, note, **details):
        with self.lock:
            self.phase, self.note = phase, note
            self.details.update(details)

    def prerequisites(self):
        missing = []
        for key, label in (("fixed1", "固定 RGB 1"), ("fixed2", "固定 RGB 2")):
            if not self.cameras[key].info()["connected"]:
                missing.append(label + " 等待图像")
        if not self.live_can and not self.remote:
            missing.append("右臂 can1 待连接")
        try:
            points = load_site(self.root, "gripper_working_positions").get(self.right_can)
            from gripper_control import valid_points
            if not isinstance(points, dict) or not valid_points(points):
                missing.append("V5 右指开闭位待实测")
        except (OSError, ValueError):
            missing.append("右指工作位配置不可用")
        for name in ("base_live_vision", "base_execution", "base_gripper"):
            if not (self.root / "configs" / (name + ".json")).is_file():
                missing.append(name + ".json 待标定")
        if self.remote:
            prep = self.root / "configs" / "catch_preparation.json"
            if not prep.is_file():
                missing.append("双臂接球准备姿态待配置")
        return missing

    def snapshot(self):
        with self.lock:
            prep = {}
            prep_path = self.root / "configs" / "catch_preparation.json"
            try:
                data = json.loads(prep_path.read_text())
                prep = {"configured": isinstance(data.get("right_q_rad"), list)
                        and len(data.get("right_q_rad")) == 7,
                        "source": data.get("source"),
                        "calibration_id": data.get("calibration_id")}
            except (OSError, ValueError, TypeError):
                prep = {"configured": False}
            return dict(phase=self.phase, note=self.note, hardware=self.hardware,
                        active=self.thread is not None, missing=self.prerequisites(),
                        preparation=prep, **self.details)

    def command(self, op, token, confirmed=False):
        with self.lock:
            if op == "observe":
                if self.thread is not None:
                    raise ValueError("已存在 Base 会话")
                rig = load_site(self.root, "base_live_vision")
                # Remote OpenArm execution always plans from the pose most
                # recently saved in the manual takeover console. Do not let a
                # stale ready_q_rad embedded in the camera rig override it.
                if self.remote:
                    prep_path = self.root / "configs" / "catch_preparation.json"
                    try:
                        preparation = json.loads(prep_path.read_text())
                    except (OSError, ValueError) as exc:
                        raise ValueError("缺少有效的真机接管预备姿态") from exc
                    ready = preparation.get("right_q_rad")
                    if not isinstance(ready, list) or len(ready) != 7:
                        raise ValueError("真机接管预备姿态缺少右臂七轴角度")
                    rig = dict(rig)
                    rig["planning"] = dict(rig.get("planning") or {}, ready_q_rad=ready)
                vision = self.make_vision(rig, self.cameras)
                self.owner, self.last_beat = token, time.monotonic()
                self.details = {"pair_ready": False}
                self.arm_requested = self.release_requested = False
                self.shutdown_requested.clear()
                self.publish("observing", "实时双目试算中")
                self.thread = threading.Thread(target=self.run, args=(rig, vision), name="physical-catch", daemon=True)
                self.thread.start()
            elif op == "stop" and self.thread:
                self.shutdown_requested.set()
            elif not self.thread or token != self.owner:
                raise ValueError("当前页面未持有 Base 会话")
            elif op == "beat":
                self.last_beat = time.monotonic()
            elif op == "arm":
                if not (confirmed and self.phase == "observing" and self.details.get("pair_ready")):
                    raise ValueError("需现场确认并先取得新鲜的同步双目帧")
                missing = self.prerequisites()
                if missing:
                    raise ValueError("；".join(missing))
                self.arm_requested = True
                self.publish("arming", "复核现场参数与待命姿态")
            elif op == "release" and self.phase == "holding" and confirmed:
                self.release_requested = True
            else:
                raise ValueError("当前阶段不接受此操作")
            return self.snapshot()

    def check_operator(self):
        if self.shutdown_requested.is_set():
            raise InterruptedError("会话已停止")
        if time.monotonic() - self.last_beat > 3:
            raise RuntimeError("操作页面心跳中断")

    def run(self, rig, vision):
        arm = grip = log = plan = None
        grip_started = False
        final_phase, note = "stopped", "已停止"
        def record(event, **values):
            if log:
                log.write(json.dumps(dict(t_s=time.monotonic(), event=event, **values), allow_nan=False) + "\n")
                log.flush()
        try:
            path = self.root / "reports/live_base" / (time.strftime("%Y%m%d-%H%M%S") + "-" + uuid4().hex[:8] + ".jsonl")
            path.parent.mkdir(exist_ok=True, parents=True)
            log = path.open("x", encoding="utf-8")
            record("observe_start", rig=rig)
            with self.lock:
                self.details["report"] = str(path.relative_to(self.root))
            previous_trial_s = None
            while not self.arm_requested:
                self.check_operator()
                candidate = vision.poll()
                ready, reason = vision.readiness()
                with self.lock:
                    if not self.arm_requested:
                        self.publish("observing", "双目就绪，等待来球" if ready else reason,
                                     pair_ready=ready, vision=vision.snapshot())
                        if candidate:
                            self.publish("observing", "已算出右臂候选轨迹", target_m=candidate["target_in_base_m"])
                if candidate:
                    now = time.monotonic()
                    if previous_trial_s is None or now-previous_trial_s > .3:
                        record("observe_candidate", plan=candidate, vision=vision.snapshot())
                    previous_trial_s = now
                self.shutdown_requested.wait(.004)
            self.check_operator()
            preparation = None
            prep_path = self.root / "configs" / "catch_preparation.json"
            if prep_path.is_file():
                preparation = json.loads(prep_path.read_text())
            ready_q = rig["planning"].get("ready_q_rad")
            if self.remote:
                ready_q = preparation.get("right_q_rad") if isinstance(preparation, dict) else None
            cfg = execution_settings(self.root, ready_q, self.right_can)
            grip_cfg = load_site(self.root, "base_gripper")
            points = load_site(self.root, "gripper_working_positions")[self.right_can]
            record("operator_takeover", rig=rig, execution=cfg, gripper=grip_cfg, points=points)
            arm = self.make_arm()
            with self.lock:
                self.hardware = True
            # Allow an already running read-only scan to finish before opening the ROS driver.
            with self.can_probe_lock:
                self.check_operator()
                ok, why = vision.readiness()
                if not ok:
                    raise RuntimeError(why)
                if self.remote:
                    left_q = preparation.get("left_q_rad") if isinstance(preparation, dict) else None
                    if not isinstance(left_q, list) or len(left_q) != 7:
                        raise RuntimeError("双臂准备姿态未配置 configs/catch_preparation.json")
                    arm.start(ready_q, left_q)
                else:
                    arm.start(ready_q)
            self.publish("arming", "双臂抬臂准备中，核对七轴反馈", report=str(path.relative_to(self.root)))
            deadline = time.monotonic() + 45
            while True:
                self.check_operator()
                arm_state = arm.snapshot()
                ok, why = vision.readiness()
                if not ok:
                    raise RuntimeError(why)
                if arm_state["phase"] == "ready" and arm_state["fresh"]:
                    break
                if arm_state["phase"] in ("fault", "stopped") or time.monotonic() > deadline:
                    raise RuntimeError(arm_state.get("note") or "右臂就绪超时")
                self.shutdown_requested.wait(.015)
            vision.observe()
            ok, why = vision.readiness()
            if not ok:
                raise RuntimeError(why)
            self.check_operator()
            arm.claim_gripper()
            if self.remote:
                grip = self.make_grip(grip_cfg, points, arm)
            else:
                grip = self.make_grip(grip_cfg, points)
            self.check_operator()
            grip_started = True
            grip.prepare()
            vision.reset_track()
            self.publish("waiting", "右臂和夹爪已就绪，可以单发", target_m=None)
            record("ready")
            scheduled = False
            released = False
            last_sample = 0.
            while True:
                self.check_operator()
                now = time.monotonic()
                a, g = arm.snapshot(), grip.snapshot()
                if not a["fresh"] or a["phase"] in ("fault", "cancelled", "stopped") or g["phase"] in ("fault", "stopped"):
                    raise RuntimeError(a.get("note") if not a["fresh"] or a["phase"] in ("fault", "cancelled", "stopped")
                                       else g.get("note", "夹爪反馈异常"))
                if now-last_sample >= .04:
                    v = vision.snapshot()
                    with self.lock:
                        self.details.update(arm=a, gripper=g, sampled_s=now, vision=v, pair_ready=v.get("ready", False))
                    record("feedback", arm=a, gripper=g, vision=v)
                    last_sample = now
                if plan is None:
                    candidate = vision.poll()
                    ok, why = vision.readiness()
                    if not ok:
                        raise RuntimeError(why)
                    if candidate and not approved_plan(candidate, cfg):
                        self.publish("waiting", "本球超出现场验收的接球范围，等待下一候选")
                    elif candidate:
                        self.check_operator()
                        if time.monotonic() >= min(candidate["joint_trajectory"][0]["t_s"], candidate["close_command_s"]):
                            continue
                        arm.submit(candidate, cfg["tracking_tolerance_rad"], cfg["goal_tolerance_rad"])
                        plan = candidate
                        self.publish("intercepting", "七轴轨迹已提交，等待控制器接收",
                                     target_m=plan["target_in_base_m"])
                        record("submit", plan=plan, vision=vision.snapshot())
                elif not scheduled:
                    verify_ball(vision, plan, cfg)
                    if now >= plan["close_command_s"]:
                        raise RuntimeError("轨迹确认或闭爪指令错过截止时刻")
                    if a["phase"] in ("executing", "succeeded"):
                        grip.schedule_close(plan["close_command_s"])
                        scheduled = True
                        record("schedule_close", close_s=plan["close_command_s"])
                elif g["phase"] in ("scheduled", "ready") and now < plan["close_command_s"]:
                    verify_ball(vision, plan, cfg)
                elif g["phase"] == "contact_candidate" and a["phase"] == "succeeded" and not released:
                    if self.phase != "holding":
                        record("contact_candidate")
                        self.publish("holding", "右爪持续接触，请现场确认是否留球")
                    if self.release_requested:
                        grip.release()
                        released = True
                        self.publish("releasing", "正在受控张开放球")
                        record("release")
                elif g["phase"] == "released" and released:
                    final_phase, note = "released", "放球完成，结束本次单发"
                    break
                self.shutdown_requested.wait(.004)
        except InterruptedError as exc:
            note = str(exc)
        except Exception as exc:
            final_phase, note = "fault", str(exc) or type(exc).__name__
        finally:
            errors = []
            # The arm worker owns the bus lock. Keep it until ID8 cleanup finishes.
            for action in (arm.cancel if arm else None, grip.stop if grip_started else None, arm.stop if arm else None):
                if action:
                    try:
                        action()
                    except Exception as exc:
                        errors.append(str(exc))
            if errors:
                final_phase, note = "fault", note + "；退出反馈异常：" + "；".join(errors)
            try:
                record("end", phase=final_phase, note=note, arm=arm.snapshot() if arm else None,
                       gripper=grip.snapshot() if grip_started else None)
            except (OSError, ValueError) as exc:
                final_phase, note = "fault", f"{note}；结束记录失败：{exc}"
            finally:
                try:
                    if log:
                        log.close()
                finally:
                    with self.lock:
                        self.phase, self.note = final_phase, note
                        self.details.update(pair_ready=False, arm=None, gripper=None, cleanup_unverified=bool(errors))
                        self.thread = self.owner = None
                        self.hardware = False

    def shutdown(self):
        self.shutdown_requested.set()
        with self.lock:
            worker = self.thread
        if worker:
            worker.join(35)
