"""Closed-loop rendered stereo to OpenArm v2 MuJoCo, using the pinned TauCatch expert."""
from contextlib import nullcontext
import json

import numpy as np
import cv2
import mujoco
from taucatch.vla_catch.sim import CatchSim, SCENE, GRAVITY
from taucatch.vla_catch.expert import EstimateSim, Expert
from .base_vision import Camera, StereoFlight


class PingPongSim(CatchSim):
    def load(self, gravcomp):
        scene = mujoco.MjSpec.from_file(str(SCENE))
        ball = scene.geom("ball_geom")
        ball.size[0] = .020
        ball.mass = .0027
        if gravcomp:
            for body in scene.bodies:
                if body.name.startswith("openarm_right"):
                    body.gravcomp = 1.
        return scene.compile()


def camera_calibration(sim, names, w, h):
    cams = []
    for name in names:
        i = sim.m.camera(name).id
        focal = (h/2)/np.tan(np.deg2rad(sim.m.cam_fovy[i]/2))
        K = np.array([[focal,0,(w-1)/2],[0,focal,(h-1)/2],[0,0,1.]])
        R = np.diag([1.,-1.,-1.]) @ sim.d.cam_xmat[i].reshape(3,3).T
        cams.append(Camera(K, np.zeros(5), R, -R @ sim.d.cam_xpos[i], (w,h)))
    return cams


def fingertip_contacts(sim):
    fingers = set()
    for contact in sim.d.contact:
        ids = [contact.geom1, contact.geom2]
        if sim.ball_geom not in ids or contact.dist > .001:
            continue
        other = ids[1] if ids[0] == sim.ball_geom else ids[0]
        name = sim.m.body(sim.m.geom_bodyid[other]).name
        if name in ("openarm_right_ee_inner_finger", "openarm_right_ee_outer_finger"):
            fingers.add(name)
    return len(fingers)


def export_fixture(folder, sim, cams, bundle):
    """Register the *simulated* pedestal frame to R680 using their common right J1 frame."""
    from .base_replay import ShadowArm
    folder.mkdir(parents=True, exist_ok=False)
    base = sim.m.body("openarm_right_ee_base_link").id
    tcp = sim.d.xmat[base].reshape(3,3).T @ (sim.ready_grasp-sim.d.xpos[base])
    setup = dict(plane_x_m=0., lift_m=0., tcp_in_ee_m=tcp.tolist(), ready_q_rad=sim.q_ref.tolist(),
                 joint_speed_rad_s=[3.]*7, joint_accel_rad_s2=[30.]*7,
                 close_lead_s=.08, command_latency_s=.012)
    arm = ShadowArm(bundle,setup)
    link = "openarm_right_link1"
    j1, j2 = sim.m.body(link).id, arm.model.body(link).id
    base_R = arm.data.xmat[j2].reshape(3,3) @ sim.d.xmat[j1].reshape(3,3).T
    shift = arm.data.xpos[j2]-base_R @ sim.d.xpos[j1]
    setup["plane_x_m"] = float((base_R @ sim.ready_grasp + shift)[0])
    cameras = {}
    for name, c in zip(("fixed1", "fixed2"), cams):
        R = c.R @ base_R.T
        cameras[name] = dict(K=c.K.tolist(),dist=c.dist.tolist(),R=R.tolist(),
                             t=(c.t-R@shift).tolist(),size=list(c.size))
    rig = dict(source="SIMULATION ONLY: synthetic fixture, never load as physical calibration",
               frame_id="base_footprint",cameras=cameras,planning=setup)
    (folder/"rig.json").write_text(json.dumps(rig,indent=2)+"\n")
    return (folder/"pairs.jsonl").open("w")


def write_pair(folder, stream, index, t, frames):
    pair = {}
    for name, frame in zip(("fixed1", "fixed2"), frames):
        filename = f"{index:04d}-{name}.png"
        if not cv2.imwrite(str(folder/filename),frame):
            raise OSError(f"Failed to write {filename}")
        pair[name] = dict(t_s=t,image=filename)
    stream.write(json.dumps(pair)+"\n")


def run_demo(export=None, bundle=None):
    sim = PingPongSim()
    view = EstimateSim(sim)
    expert = Expert(view, lead=.08, blend=.8, freeze=.08)
    expert.reset()
    names = ("ballcam0", "ballcam1")
    w, h = 424, 320
    tracker = StereoFlight(camera_calibration(sim, names, w, h))
    launch = np.array([1.20,-.27,.85])
    flight = .46
    hold = .28
    target = sim.ready_grasp.copy()
    velocity = (target - launch - .5*GRAVITY*flight**2)/flight
    dt = sim.m.opt.timestep
    end = hold+flight+.45
    closed_at = None
    min_distance = float("inf")
    tip_hold = 0
    contact_ever = False
    max_joint_travel = 0.
    q0 = sim.q_ref.copy()
    desired, rot = target.copy(), sim.ready_rot.copy()
    seen_frames = 0
    release_tick = round(hold/dt)
    capture = export_fixture(export,sim,tracker.cameras,bundle) if export is not None else nullcontext()
    with capture as stream, mujoco.Renderer(sim.m,h,w) as renderer:
        for tick in range(round(end/dt)):
            t = tick*dt
            if tick < release_tick:
                sim.place_ball(launch)
            elif tick == release_tick:
                sim.place_ball(launch, velocity)
            if tick % 10 == 0:
                frames = []
                for name in names:
                    renderer.update_scene(sim.d,camera=name)
                    frames.append(cv2.cvtColor(renderer.render(),cv2.COLOR_RGB2BGR))
                if stream is not None:
                    write_pair(export,stream,seen_frames,t,frames)
                tracker.observe((t,t),frames)
                seen_frames += 1
            if tick % 2 == 0:
                estimate = tracker.state(t)
                if estimate is not None and estimate[1][0] < -.1 and closed_at is None:
                    view.estimate = estimate
                    desired, rot, close = expert.act(True, t)
                    if close:
                        closed_at = float(t)
                sim.track(desired,rot,dt*2)
                sim.set_finger(closed_at is not None)
            sim.step_physics()
            max_joint_travel = max(max_joint_travel,np.max(np.abs(sim.d.qpos[sim.qadr]-q0)))
            # Ground truth below is used only for scoring after issuing commands.
            if tick >= release_tick:
                min_distance = min(min_distance,np.linalg.norm(sim.grasp_point()-sim.ball_state()[0]))
                contacts = fingertip_contacts(sim)
                contact_ever |= contacts > 0
                tip_hold = tip_hold+1 if contacts==2 else 0
    return dict(mode="simulation", source="TauCatch OpenArm v2 + calibrated rendered RGB stereo",
                ball_diameter_mm=40, ball_mass_g=2.7, stereo_pairs=seen_frames,
                accepted_pairs=tracker.accepted, close_time_s=closed_at,
                max_joint_displacement_rad=float(max_joint_travel),
                min_grasp_distance_m=float(min_distance), finger_contact=contact_ever,
                final_two_finger_contact_s=round(tip_hold*dt,4),
                caught=bool(tip_hold*dt >= .10 and sim.caught()),
                sim_catch_check=sim.caught(), weld_active=bool(np.any(sim.d.eq_active[sim.m.equality("grasp_right_ball").id])),
                hardware_commands=0)
