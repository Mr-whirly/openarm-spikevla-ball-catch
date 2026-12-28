"""Render a visual model from workbench telemetry, independent of the control model."""

from __future__ import annotations

import math
import os
import threading
import time
from zipfile import BadZipFile, ZipFile

from gripper_control import SIDES, valid_points


class ModelRenderer:
    def __init__(self, arm_only_xml, visual_bundle):
        self.lock = threading.Lock()
        self.frame: bytes | None = None
        self.updated_ms = None
        self.error = ""
        self.load_error = ""
        self.renderer = None
        self.assembled = False
        self.source = arm_only_xml.name
        try:
            os.environ.setdefault("MUJOCO_GL", "egl")
            import cv2
            import mujoco
            import numpy as np

            self.cv2 = cv2
            self.mujoco = mujoco
            self.model = self.load_model(arm_only_xml, visual_bundle)
            self.data = mujoco.MjData(self.model)
            self.camera = mujoco.MjvCamera()
            self.camera.type = mujoco.mjtCamera.mjCAMERA_FREE
            self.camera.lookat[:] = (0.05, 0, 0.62) if self.assembled else (0, 0, -0.25)
            self.camera.distance = 2.17 if self.assembled else 1.2
            self.camera.azimuth = 155 if self.assembled else 0
            self.camera.elevation = -12 if self.assembled else -15
            self.arm_joints = {side: [self.joint_id(f"openarm_{side}_joint{i}") for i in range(1, 8)]
                               for side in SIDES}
            if self.assembled:
                self.tints = {0: np.array((1.0, 0.64, 0.22)), 1: np.array((0.18, 0.83, 0.60))}
                self.fault_tint = np.array((0.91, 0.24, 0.27))
                self.fingers = {side: [self.joint_id(f"openarm_{side}_finger_joint{i}") for i in (1, 2)]
                                for side in SIDES}
                # V5 fingers overlap at URDF zero. Use the drawing's near-closed pose for display only.
                for jid in self.fingers["right"]:
                    self.data.qpos[self.model.jnt_qposadr[jid]] = -0.050
                self.link_colors = {side: [self.mesh_colors(self.model.jnt_bodyid[jid]) for jid in ids[:6]]
                                    for side, ids in self.arm_joints.items()}
                for side in SIDES:
                    wrist = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, f"openarm_{side}_ee_base_link")
                    self.link_colors[side].append(self.mesh_colors(wrist))
        except Exception as exc:
            self.error = repr(exc)

    def load_model(self, arm_only_xml, bundle):
        if bundle.is_file():
            try:
                with ZipFile(bundle) as package:
                    meshes = {name: package.read(name) for name in package.namelist() if name.endswith(".stl")}
                    model = self.mujoco.MjModel.from_xml_string(package.read("model.xml").decode(), assets=meshes)
            except (OSError, ValueError, KeyError, BadZipFile) as exc:
                self.load_error = repr(exc)
            else:
                self.assembled = True
                self.source = "r680_v2.urdf"
                return model
        spec = self.mujoco.MjSpec.from_file(str(arm_only_xml))
        spec.add_texture(name="workbench_studio", type=self.mujoco.mjtTexture.mjTEXTURE_SKYBOX,
                         builtin=self.mujoco.mjtBuiltin.mjBUILTIN_GRADIENT, width=128, height=512,
                         rgb1=(.94, .96, .98), rgb2=(.89, .92, .95))
        return spec.compile()

    def joint_id(self, name):
        jid = self.mujoco.mj_name2id(self.model, self.mujoco.mjtObj.mjOBJ_JOINT, name)
        if jid < 0:
            raise ValueError(f"Display joint missing: {name}")
        return jid

    def mesh_colors(self, body):
        start = int(self.model.body_geomadr[body])
        geoms = slice(start, start + int(self.model.body_geomnum[body]))
        return geoms, self.model.geom_rgba[geoms, :3].copy()

    def apply_feedback(self, interfaces, gripper_points):
        for side, bus in SIDES.items():
            entry = interfaces.get(bus, {})
            motors = {motor["id"]: motor for motor in entry.get("motors", [])}
            live = entry.get("source") in ("live read-only 0xCC", "Base CAN feedback", "Jetson ROS 2 + passive CAN")
            for i, jid in enumerate(self.arm_joints[side], 1):
                motor = motors.get(i, {})
                position = motor.get("position_rad")
                if isinstance(position, (float, int)) and math.isfinite(position):
                    self.data.qpos[self.model.jnt_qposadr[jid]] = position
                if self.assembled:
                    geoms, original = self.link_colors[side][i-1]
                    code = motor.get("status_code") if live else None
                    tint = self.tints.get(code, self.fault_tint)
                    self.model.geom_rgba[geoms, :3] = original if code is None else 0.62 * original + 0.38 * tint
            if self.assembled:
                self.apply_gripper(side, motors.get(8, {}), gripper_points.get(side, {}))

    def apply_gripper(self, side, motor, points):
        position = motor.get("position_rad")
        if not (isinstance(position, (float, int)) and math.isfinite(position) and valid_points(points)):
            return
        fraction = (position - points["close"]) / (points["open"] - points["close"])
        fraction = min(1.0, max(0.0, fraction))
        for jid in self.fingers[side]:
            lo, hi = self.model.jnt_range[jid]
            closed = -0.050 if side == "right" else 0.
            opened = lo if hi == 0 else hi
            self.data.qpos[self.model.jnt_qposadr[jid]] = closed + fraction * (opened - closed)

    def update(self, interfaces, gripper_points):
        if self.error:
            return
        try:
            if self.renderer is None:
                # The EGL context belongs to the polling thread.
                height, width = (540, 1440) if self.assembled else (360, 640)
                self.renderer = self.mujoco.Renderer(self.model, height, width)
            self.apply_feedback(interfaces, gripper_points)
            self.mujoco.mj_forward(self.model, self.data)
            self.renderer.update_scene(self.data, self.camera)
            if not self.assembled:
                self.renderer.scene.nlight = 2
                for index, light in enumerate(self.renderer.scene.lights[:2]):
                    light.headlight = index == 0
                    light.pos[:] = (2, -2, 3) if index == 0 else (-2, 1, 2)
                    light.dir[:] = (-0.4, 0.3, -1) if index == 0 else (0.4, -0.2, -1)
                    light.ambient[:] = (0.35, 0.35, 0.35)
                    light.diffuse[:] = (0.8, 0.8, 0.8)
                    light.specular[:] = (0.2, 0.2, 0.2)
            rgb = self.renderer.render()
            bgr = self.cv2.cvtColor(rgb, self.cv2.COLOR_RGB2BGR)
            ok, encoded = self.cv2.imencode(".jpg", bgr, [int(self.cv2.IMWRITE_JPEG_QUALITY), 90])
            if ok:
                with self.lock:
                    self.frame = encoded.tobytes()
                    self.updated_ms = int(time.time() * 1000)
        except Exception as exc:
            self.error = repr(exc)

    def info(self):
        with self.lock:
            return {"source": self.source, "assembled": self.assembled, "mesh_rendered": self.frame is not None,
                    "error": self.error, "load_error": self.load_error, "updated_ms": self.updated_ms}

    def jpeg(self):
        with self.lock:
            return self.frame
