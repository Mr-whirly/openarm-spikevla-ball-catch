"""Read-only OpenArm monitor transport on the operator's SSH control socket."""
import base64
import select
import time
from experiment_cameras import Preview
from read_motor_status import STATUSES

import json
import os
from pathlib import Path
import subprocess

SOCKET = Path(os.getenv("XDG_RUNTIME_DIR", f"/run/user/{os.getuid()}")) / "openarm-ssh"
# Never start a second login or fall back to DNS if the master is gone.
SSH = ["ssh", "-T", "-S", str(SOCKET), "-o", "BatchMode=yes", "-o", "ProxyCommand=false",
       "-o", "ForwardAgent=no", "openarm-direct"]

INVENTORY = r'''
import json, os, socket, shutil, subprocess, sys
from pathlib import Path
def read(path):
    try: return path.read_text().strip()
    except OSError: return ""
def run(*cmd):
    try: return subprocess.check_output(cmd, timeout=3, stderr=subprocess.DEVNULL, text=True).strip()
    except (OSError, subprocess.SubprocessError): return ""
cameras = {}
for link in sorted(Path("/dev/v4l/by-path").glob("*-video-index0")):
    node = Path("/sys/class/video4linux") / link.resolve().name
    for parent in (node/"device").resolve().parents:
        if (parent/"idVendor").is_file():
            cameras[str(link)] = dict(device=str(link.resolve()), model=read(node/"name"),
                usb_id=read(parent/"idVendor")+":"+read(parent/"idProduct"), speed=read(parent/"speed"),
                allowed=os.access(link, os.R_OK|os.W_OK))
            break
for file in Path("/sys/bus/usb/devices").glob("*/serial"):
    if read(file) == "00DA8573792":
        cameras["right_wrist_rgb"] = dict(model=read(file.parent/"product"),serial=read(file),
                                          speed=read(file.parent/"speed"))
print(json.dumps(dict(host=socket.gethostname(), arch=os.uname().machine,
    product=read(Path("/sys/class/dmi/id/product_name")), python=sys.version.split()[0],
    can=run("ip","-details","link","show","type","can"), cameras=cameras,
    ros=[x.name for x in Path("/opt/ros").glob("*")],
    tools={x:shutil.which(x) for x in ("ffmpeg","v4l2-ctl","gst-launch-1.0")},
    arm_dirs=[p.name for p in Path.home().iterdir() if p.is_dir() and
              any(k in p.name.lower() for k in ("arm","robot","ros","r680","can","camera"))],
    active=[x for x in run("ps","-eo","comm=").splitlines() if
            any(k in x.lower() for k in ("robot","ros","openarm","camera","canbus","controller"))],
    usb=run("lsusb")),ensure_ascii=False))
'''

def inventory_info():
    if not SOCKET.is_socket():
        raise RuntimeError("等待工控机 SSH 登录，请运行 bash scripts/connect_openarm.sh")
    reply = subprocess.run(SSH + ["python3 -"], input=INVENTORY, text=True, check=True,
                           stdout=subprocess.PIPE, timeout=12)
    return json.loads(reply.stdout)


REMOTE_BUS = {"left": "can1", "right": "can2"}
SOURCE = "Jetson ROS 2 + passive CAN"


class JetsonObserver(Preview):
    """One SSH session for camera frames and motor samples; no network listener."""
    def __init__(self):
        super().__init__("right", "Jetson · 00DA8573792")
        self.state.update(model="Hikrobot MV-EB435i", camera_serial="00DA8573792", transport="SSH")
        self.buses = {}
        self.error = ""
        self.offset = None

    def sample(self):
        with self.lock:
            if not self.buses or time.monotonic() - self.last_sample > .65:
                return {b:dict(interface=b,up=False,motors=[],source=SOURCE,
                               updated_ms=0,error=self.error or "工控机反馈过期") for b in REMOTE_BUS.values()}
            return self.buses

    def consume(self, msg):
        ns, ms = time.monotonic_ns(), time.time_ns()//1_000_000
        delta = ns - msg["sent_ns"]
        self.offset = delta if self.offset is None else min(delta, self.offset)
        if delta - self.offset > 350_000_000:
            return
        if "error" in msg:
            self.offline(msg["error"])
        elif "buses" in msg:
            result = {}
            for bus in REMOTE_BUS.values():
                motors = msg["buses"].get(bus, [])
                for m in motors:
                    m["status"] = STATUSES.get(m["status_code"],"UNKNOWN")
                result[bus] = dict(interface=bus, source=SOURCE, up=bool(motors), updated_ms=ms,
                                   motors=motors, driver_phase=msg["phase"], driver_enabled=msg["enabled"],
                                   ros_mono_ns=msg.get("ros_ns"),
                                   error="" if motors else "未收到电机状态帧，请检查机械臂主电源和 CAN 线")
            with self.lock:
                self.buses, self.last_sample = result, time.monotonic()
        elif "jpeg" in msg:
            import cv2
            import numpy as np
            image = cv2.imdecode(np.frombuffer(base64.b64decode(msg["jpeg"]), np.uint8), cv2.IMREAD_COLOR)
            if image is None:
                return
            ok, jpg = cv2.imencode(".jpg", cv2.rotate(image, cv2.ROTATE_180), [cv2.IMWRITE_JPEG_QUALITY, 92])
            if ok:
                self.publish(image, jpg.tobytes(), ns, ms, sequence=msg["seq"], usb_speed_mbps=msg["speed"],
                             jetson_mono_ns=msg["camera_ns"], device_timestamp=msg["device_ts"])

    def run(self):
        while not self.stop.is_set():
            try:
                program = Path(__file__).with_name("jetson_observer.py").read_bytes()
                cmd = ("cd ~/lift_robot_ros2 && source /opt/ros/humble/setup.bash && source build/install/setup.bash "
                       "&& export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=1 && exec python3 -u -c "
                       f"'import sys;exec(sys.stdin.buffer.read({len(program)}))'")
                if not SOCKET.is_socket():
                    raise OSError("请先登录工控机")
                self.offset = None
                with subprocess.Popen(SSH + [cmd], stdin=subprocess.PIPE, stdout=subprocess.PIPE) as proc:
                    try:
                        proc.stdin.write(program)
                        proc.stdin.flush()
                        pending = bytearray()
                        deadline = time.monotonic()+8
                        while not self.stop.is_set():
                            if time.monotonic() > deadline:
                                raise TimeoutError("Jetson 数据流超时")
                            if not select.select([proc.stdout], [], [], .2)[0]:
                                continue
                            block = os.read(proc.stdout.fileno(), 131072)
                            if not block or len(pending) > 4*1024**2:
                                raise OSError("Jetson 数据流已断开")
                            pending.extend(block)
                            while (end := pending.find(b"\n")) >= 0:
                                packet = json.loads(pending[:end])
                                del pending[:end+1]
                                self.consume(packet)
                                deadline = time.monotonic()+3
                    finally:
                        proc.stdin.close()
                        try:
                            proc.wait(timeout=4)
                        except subprocess.TimeoutExpired:
                            proc.kill()
            except Exception as exc:
                with self.lock:
                    self.buses, self.error = {}, str(exc)
                self.offline(str(exc))
            self.stop.wait(3)


if __name__ == "__main__":
    try:
        print(json.dumps(inventory_info(), ensure_ascii=False, indent=2))
    except (OSError, RuntimeError, ValueError, subprocess.SubprocessError) as exc:
        raise SystemExit(str(exc)) from exc
