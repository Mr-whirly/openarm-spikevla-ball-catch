"""Replay synchronized stereo in base_footprint and optionally plan in R680 kinematics."""
import json
from pathlib import Path
from zipfile import ZipFile
from xml.etree import ElementTree as ET

import cv2
import mujoco
import numpy as np
from taucatch.vla_catch.sim import ballistic
from .base_vision import Camera, StereoFlight


def finite_array(values, shape, name):
    array = np.asarray(values, dtype=float)
    if array.shape != shape or not np.isfinite(array).all():
        raise ValueError(f"Invalid {name}")
    return array


class ShadowArm:
    """R680 7-DOF right-arm shadow model, stationary chassis and fixed wrist orientation."""
    def __init__(self, bundle, setup):
        with ZipFile(bundle) as archive:
            xml = ET.fromstring(archive.read("model.xml"))
        # The visual package carries the imported URDF frames/limits. IK only needs its joints.
        xml.remove(xml.find("asset"))
        for parent in xml.iter():
            for geom in parent.findall("geom"):
                parent.remove(geom)
        self.model = mujoco.MjModel.from_xml_string(ET.tostring(xml,encoding="unicode"))
        self.data = mujoco.MjData(self.model)
        self.ee = self.model.body("openarm_right_ee_base_link").id
        self.qadr = np.array([self.model.joint(f"openarm_right_joint{i}").qposadr[0] for i in range(1,8)])
        self.vadr = np.array([self.model.joint(f"openarm_right_joint{i}").dofadr[0] for i in range(1,8)])
        self.bounds = np.array([self.model.joint(f"openarm_right_joint{i}").range for i in range(1,8)])
        self.ready = finite_array(setup["ready_q_rad"], (7,), "ready pose")
        self.tcp = finite_array(setup["tcp_in_ee_m"], (3,), "TCP")
        self.speed = finite_array(setup["joint_speed_rad_s"], (7,), "joint velocity limits")
        self.accel = finite_array(setup["joint_accel_rad_s2"], (7,), "joint acceleration limits")
        self.lead = float(setup["close_lead_s"])
        self.latency = float(setup["command_latency_s"])
        self.plane = float(setup["plane_x_m"])
        lift = float(setup["lift_m"])
        lift_joint = self.model.joint("lift_joint")
        if (not np.isfinite([self.lead,self.latency,self.plane,lift]).all() or
            self.lead <= 0 or self.latency < 0 or
            not lift_joint.range[0] <= lift <= lift_joint.range[1] or
            np.any(self.speed <= 0) or np.any(self.accel <= 0) or
            np.any(self.ready < self.bounds[:,0]) or np.any(self.ready > self.bounds[:,1])):
            raise ValueError("Invalid planning pose, lift, timing or motion limits")
        self.data.qpos[lift_joint.qposadr[0]] = lift
        self.set_pose(self.ready)
        self.orientation = self.data.xmat[self.ee].reshape(3,3).copy()

    def set_pose(self, q):
        self.data.qpos[self.qadr] = q
        mujoco.mj_forward(self.model,self.data)
        return self.data.xpos[self.ee] + self.data.xmat[self.ee].reshape(3,3) @ self.tcp

    def ik(self, target):
        q = self.ready.copy()
        for _ in range(85):
            p = self.set_pose(q)
            R = self.data.xmat[self.ee].reshape(3,3)
            rotation = .5*np.cross(R.T,self.orientation.T).sum(axis=0)
            error = target-p
            angle = np.arccos(np.clip((np.trace(R.T @ self.orientation)-1)/2, -1., 1.))
            if np.linalg.norm(error) <= .005 and angle <= .025:
                return q
            jp, jr = np.zeros((3,self.model.nv)), np.zeros((3,self.model.nv))
            mujoco.mj_jac(self.model,self.data,jp,jr,p,self.ee)
            J = np.vstack((jp[:,self.vadr],.3*jr[:,self.vadr]))
            dq = J.T @ np.linalg.solve(J @ J.T + 1e-4*np.eye(6),np.r_[error,.3*rotation])
            q = np.clip(q+np.clip(dq,-.12,.12),self.bounds[:,0],self.bounds[:,1])
        return None

    def intercept(self, now, p, v):
        if v[0] >= -.1:
            return None
        tau = (self.plane - p[0])/v[0]
        if not self.latency+self.lead < tau < .75:
            return None
        target = ballistic(p,v,tau)
        q = self.ik(target)
        if q is None:
            return None
        # Minimum jerk blend, max |s'|=1.875 and max |s''|=10/sqrt(3).
        delta = np.abs(q-self.ready)
        duration = tau-self.lead-self.latency
        if (np.any(1.875*delta/duration > self.speed) or
            np.any(10/np.sqrt(3)*delta/duration**2 > self.accel)):
            return None
        start = now+self.latency
        fractions = np.linspace(0.,1.,max(2,int(np.ceil(duration/.01))+1))
        trajectory = []
        for u in fractions:
            weight = u**3*(10-15*u+6*u*u)
            trajectory.append({"t_s":float(start+duration*u),"q_rad":(self.ready+(q-self.ready)*weight).tolist()})
        return {"ready_q_rad":self.ready.tolist(), "target_in_base_m":target.tolist(),
                "intercept_s":float(now+tau), "close_command_s":float(now+tau-self.lead-self.latency),
                "arm_arrival_s":float(now+tau-self.lead),"joint_trajectory":trajectory}


def run_replay(pairs_file: Path, rig_file: Path, bundle: Path):
    rig = json.loads(rig_file.read_text())
    if rig.get("frame_id") != "base_footprint":
        raise ValueError("Extrinsics must use base_footprint (+Z up)")
    names = ("fixed1","fixed2")
    cameras = [Camera.from_dict(rig["cameras"][name]) for name in names]
    vision = StereoFlight(cameras,rig.get("hsv",((3,120,65),(28,255,255))),rig.get("max_skew_s",.003),
                          denoise=rig.get("denoise_orange",False))
    arm = ShadowArm(bundle,rig["planning"]) if "planning" in rig else None
    pairs = fits = 0
    first_plan = last_fit = None
    with pairs_file.open() as lines:
        for line in lines:
            pair = json.loads(line)
            stamps = tuple(float(pair[name]["t_s"]) for name in names)
            frames = [cv2.imread(str(pairs_file.parent/pair[name]["image"])) for name in names]
            vision.observe(stamps, frames)
            pairs += 1
            now = max(stamps)
            estimate = vision.state(now)
            if estimate is None:
                continue
            fits += 1
            p, v = estimate
            last_fit = {"t_s":now,"p_in_base_m":p.tolist(),"v_in_base_m_s":v.tolist()}
            if arm is not None and first_plan is None:
                first_plan = arm.intercept(now,p,v)
    return {"mode":"shadow_replay","stereo_pairs":pairs,"accepted_pairs":vision.accepted,
            "fitted_states":fits,"last_estimate":last_fit,"first_candidate_plan":first_plan,
            "planning_configured":"planning" in rig,"hardware_commands":0}
