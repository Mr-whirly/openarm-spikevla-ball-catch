import os, sys, cv2, numpy as np
from pathlib import Path
ROOT=Path(__file__).resolve().parent
sys.path[:0]=[str(ROOT/'src'),str(ROOT/'sources/taucatch')]
os.environ.setdefault('MUJOCO_GL','egl'); os.environ.setdefault('PYOPENGL_PLATFORM','egl')
import mujoco
from openarm_ball_catch.base_sim import PingPongSim, camera_calibration, fingertip_contacts
from taucatch.vla_catch.expert import EstimateSim, Expert
from openarm_ball_catch.base_vision import StereoFlight
from taucatch.vla_catch.sim import GRAVITY

sim=PingPongSim(); view=EstimateSim(sim); expert=Expert(view,lead=.08,blend=.8,freeze=.08); expert.reset()
names=('ballcam0','ballcam1'); w,h=424,320; tracker=StereoFlight(camera_calibration(sim,names,w,h))
launch=np.array([1.20,-.27,.85]); flight=.46; hold=.28; target=sim.ready_grasp.copy(); velocity=(target-launch-.5*GRAVITY*flight**2)/flight; dt=sim.m.opt.timestep; end=hold+flight+.65; release_tick=round(hold/dt)
closed_at=None; desired,rot=target.copy(),sim.ready_rot.copy();
# render catchcam at 1280x720
sensor_renderer=mujoco.Renderer(sim.m,320,424)
renderer=mujoco.Renderer(sim.m,720,1280)
out=ROOT/'demo制作'/'generated_catch_sim.mp4'; out.parent.mkdir(exist_ok=True)
writer=cv2.VideoWriter(str(out),cv2.VideoWriter_fourcc(*'mp4v'),30,(1280,720));
next_render=0.0; frame_idx=0
for tick in range(round(end/dt)):
 t=tick*dt
 if tick<release_tick: sim.place_ball(launch)
 elif tick==release_tick: sim.place_ball(launch,velocity)
 if tick%10==0:
  small=[]
  for name in names:
   sensor_renderer.update_scene(sim.d,camera=name); small.append(cv2.cvtColor(sensor_renderer.render(),cv2.COLOR_RGB2BGR))
  tracker.observe((t,t),small)
 if tick%2==0:
  estimate=tracker.state(t)
  if estimate is not None and estimate[1][0]<-.1 and closed_at is None:
   view.estimate=estimate; desired,rot,close=expert.act(True,t)
   if close: closed_at=float(t)
  sim.track(desired,rot,dt*2); sim.set_finger(closed_at is not None)
 sim.step_physics()
 if t+1e-9 >= next_render:
  renderer.update_scene(sim.d,camera='catchcam'); fr=cv2.cvtColor(renderer.render(),cv2.COLOR_RGB2BGR)
  writer.write(fr); frame_idx+=1; next_render += 1/30
writer.release(); sensor_renderer.close(); renderer.close(); print('frames',frame_idx,'out',out)
