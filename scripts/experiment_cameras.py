"""One capture worker per physical camera, with shared, latest-only workbench previews."""

from __future__ import annotations

import ctypes
import json
import math
import os
import sys
import threading
import time
import uuid
from collections import deque
from pathlib import Path

CONFIG = Path(__file__).resolve().parents[1] / "configs/experiment_cameras.json"
BOOT_ID = Path("/proc/sys/kernel/random/boot_id").read_text().strip()
EVENT_WINDOW_US = 40_000
STALE_NS = 2_000_000_000


def usb_info(path):
    """Read the USB identity of this V4L2 node, including the negotiated link speed."""
    node = (Path("/sys/class/video4linux") / Path(path).resolve().name / "device").resolve()
    for parent in node.parents:
        if (parent / "idVendor").is_file():
            def read(name):
                try:
                    return (parent / name).read_text().strip()
                except OSError:
                    return ""
            speed = read("speed")
            return {"usb_id": f"{read('idVendor')}:{read('idProduct')}",
                    "model": read("product"), "serial": read("serial"),
                    "usb_speed_mbps": float(speed) if speed.replace(".", "", 1).isdigit() else None}
    return {}


def profiles():
    config = json.loads(CONFIG.read_text())
    assigned = {}
    for role in ("fixed1", "fixed2", "left", "right"):
        profile = config[role]
        override = os.getenv(f"OPENARM_{role.upper()}_CAMERA")
        if override:
            profile["device"] = override
            profile.pop("usb_id", None)
            profile.pop("d405", None)
        if role in ("left", "right"):
            for key in ("width", "height", "fps"):
                profile[key] = int(os.getenv(f"OPENARM_CAMERA_{key.upper()}", profile[key]))
        path = profile["device"]
        if path:
            canonical = Path(path).resolve()
            if canonical in assigned:
                raise ValueError(f"{role} 和 {assigned[canonical]} 绑定了同一视频节点")
            assigned[canonical] = role
    return config


class Preview:
    def __init__(self, role, device):
        self.lock = threading.Lock()
        self.stop = threading.Event()
        self.frame = None
        self.rgb = None
        self.events = None
        self.window_start = time.monotonic()
        self.window_frames = 0
        self.state = dict(name=role, device=device, model="", width=0, height=0, fps=0.,
                          frames=0, dropped=0, last_frame_ms=None, received_monotonic_ns=None,
                          usb_speed_mbps=None, error="等待相机", clock_sync="uncalibrated")

    def start(self):
        self.thread = threading.Thread(target=self.run, name="camera-" + self.state["name"], daemon=True)
        self.thread.start()

    def offline(self, reason):
        with self.lock:
            self.state.update(error=reason, fps=0.)
            self.frame = self.rgb = self.events = None
            self.window_frames = 0
            self.window_start = time.monotonic()
            if hasattr(self, "fixed_frames"):
                self.fixed_frames.clear()
                self.state.update(stream_id=None, driver_timestamp_s=None)

    def fresh(self):
        stamp = self.state["received_monotonic_ns"]
        return not self.state["error"] and stamp is not None and time.monotonic_ns() - stamp < STALE_NS

    def publish(self, rgb, jpeg, received_ns, received_ms, events=None, **fields):
        height, width = rgb.shape[:2]
        with self.lock:
            if "driver_timestamp_s" in fields:
                stamp = fields["driver_timestamp_s"]
                previous = self.state.get("driver_timestamp_s")
                if not self.state.get("stream_id") or (previous is not None and (stamp is None or stamp <= previous)):
                    self.fixed_frames.clear()
                    self.state["stream_id"] = str(uuid.uuid4())
                if stamp is not None:
                    self.fixed_frames.append((stamp, received_ns, rgb))
                if self.capture_sink is not None:
                    self.capture_sink(self.state["name"], self.state["stream_id"],
                                      self.state["frames"] + 1, stamp, received_ns, rgb)
            self.state.update(width=width, height=height, received_monotonic_ns=received_ns,
                              last_frame_ms=received_ms, error="", **fields)
            self.state["frames"] += 1
            self.window_frames += 1
            elapsed = time.monotonic() - self.window_start
            if elapsed >= 1.0:
                self.state["fps"] = round(self.window_frames / elapsed, 2)
                self.window_frames = 0
                self.window_start = time.monotonic()
            self.rgb = rgb if events is None else None
            self.events = events
            if jpeg is not None:
                self.frame = jpeg

    def info(self):
        with self.lock:
            return {**self.state, "connected": bool(self.frame and self.fresh())}

    def jpeg(self):
        with self.lock:
            return self.frame if self.fresh() else None

    def latest_rgb(self):
        """Native-orientation BGR plus host arrival monotonic ns. Consumers must not mutate the array."""
        with self.lock:
            return (self.rgb, self.state["received_monotonic_ns"]) if self.rgb is not None and self.fresh() else None

    def latest_events(self):
        """Most recent native x/y/p/t slice plus host arrival monotonic ns. Preview is lossy."""
        with self.lock:
            return (self.events, self.state["received_monotonic_ns"]) if self.events is not None and self.fresh() else None


D405_LOCK = threading.Lock()


def configure_d405(identity, settings):
    import pyrealsense2 as rs
    with D405_LOCK:
        context = rs.context()
        devices = [d for d in context.devices
                   if d.supports(rs.camera_info.firmware_update_id)
                   and d.get_info(rs.camera_info.firmware_update_id) == identity["serial"]]
        if len(devices) != 1:
            raise RuntimeError("无法按 USB 序号匹配 D405")
        sensor = devices[0].first_depth_sensor()
        controls = {rs.option.enable_auto_exposure: 0, rs.option.exposure: settings["exposure_us"],
                    rs.option.gain: settings["gain"], rs.option.enable_auto_white_balance: 0,
                    rs.option.white_balance: settings["white_balance_k"]}
        for key, value in controls.items():
            if sensor.get_option(key) != value:
                sensor.set_option(key, value)
        if any(sensor.get_option(key) != value for key, value in controls.items()):
            raise RuntimeError("D405 曝光或白平衡读回不符")
        identity.update(settings, camera_serial=devices[0].get_info(rs.camera_info.serial_number))


def mark_ball(image, hsv):
    import cv2
    from openarm_ball_catch.base_vision import ball_pixel
    pixel = ball_pixel(image, tuple(hsv[0]), tuple(hsv[1]), denoise=True)
    if pixel is None:
        return image, None
    preview = image.copy()
    centre = tuple(round(v) for v in pixel)
    cv2.circle(preview, centre, 15, (75, 245, 215), 1, cv2.LINE_AA)
    return preview, pixel


class RGBWorker(Preview):
    def __init__(self, role, profile):
        super().__init__(role, profile["device"])
        self.profile = profile
        self.rotate = role in ("left", "right")
        self.quality = int(os.getenv("OPENARM_CAMERA_JPEG_QUALITY", "95"))
        self.state.update(kind="rgb", preview_max_fps=25)
        if role in ("fixed1", "fixed2"):
            self.fixed_frames = deque(maxlen=6)
            self.capture_sink = None
            self.state.update(boot_id=BOOT_ID, stream_id=None, driver_timestamp_s=None)

    def fixed_samples(self):
        """One consistent identity and recent native BGRs; keep capture/dequeue and receive clocks separate."""
        with self.lock:
            return {key: self.state.get(key) for key in ("device", "stream_id", "boot_id")}, tuple(self.fixed_frames)

    def attach_calibration_sink(self, sink):
        """Subscribe to subsequent native frames. The sink must return without waiting for I/O."""
        with self.lock:
            role = self.state["name"]
            if not self.fresh() or not self.fixed_frames or not self.state.get("driver_timestamp_s"):
                raise ValueError(f"{role} 未接入或没有新鲜的 V4L2 帧时间戳")
            if self.capture_sink is not None:
                raise ValueError(f"{role} 已有标定采集")
            self.capture_sink = sink
            return {key: self.state.get(key) for key in ("device", "stream_id", "boot_id", "serial", "model", "usb_id",
                                                             "camera_serial", "exposure_us", "gain", "white_balance_k")}

    def detach_calibration_sink(self, sink):
        with self.lock:
            if self.capture_sink is sink:
                self.capture_sink = None

    def run(self):
        path = self.profile["device"]
        if not path:
            self.offline("待绑定彩色设备路径")
            return
        try:
            import cv2
        except ImportError:
            self.offline("当前 Python 缺少 OpenCV")
            return
        while not self.stop.is_set():
            cap = None
            try:
                if not Path(path).exists():
                    raise OSError("等待设备接入")
                identity = usb_info(path)
                if self.profile.get("usb_id") and identity.get("usb_id") != self.profile["usb_id"]:
                    raise ValueError("接口上的相机型号与绑定记录不同")
                if self.profile.get("d405"):
                    configure_d405(identity, self.profile["d405"])
                cap = cv2.VideoCapture(path, cv2.CAP_V4L2)
                if not cap.isOpened():
                    raise OSError("无法打开视频设备，请检查占用和权限")
                cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*self.profile["fourcc"]))
                cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.profile["width"])
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.profile["height"])
                cap.set(cv2.CAP_PROP_FPS, self.profile["fps"])
                with self.lock:
                    self.state.update(identity)
                    self.window_start = time.monotonic()
                next_preview = 0
                while not self.stop.is_set():
                    ok, image = cap.read()
                    ns = time.monotonic_ns()
                    ms = time.time_ns() // 1_000_000
                    if not ok or image is None:
                        raise OSError("读取失败，正在重连")
                    fields = {}
                    if hasattr(self, "fixed_frames"):
                        # OpenCV V4L2 POS_MSEC reads the last VIDIOC_DQBUF timestamp.
                        # Its relation to exposure must be measured for each camera.
                        stamp = cap.get(cv2.CAP_PROP_POS_MSEC) * .001
                        fields["driver_timestamp_s"] = stamp if math.isfinite(stamp) and stamp > 0 else None
                    jpeg = None
                    if ns >= next_preview:
                        preview = cv2.rotate(image, cv2.ROTATE_180) if self.rotate else image
                        if self.profile.get("preview_hsv"):
                            preview, fields["preview_ball_px"] = mark_ball(image, self.profile["preview_hsv"])
                        ok, encoded = cv2.imencode(".jpg", preview, [cv2.IMWRITE_JPEG_QUALITY, self.quality])
                        if not ok:
                            raise OSError("预览编码失败")
                        jpeg = encoded.tobytes()
                        next_preview = ns + 40_000_000
                    self.publish(image, jpeg, ns, ms, **fields)
            except Exception as exc:
                if cap is not None and cap.isOpened():
                    with self.lock:
                        self.state["dropped"] += 1
                self.offline(str(exc))
            finally:
                if cap is not None:
                    cap.release()
            self.stop.wait(2)


def load_event_hal():
    """Use the vendor HAL from the system installation or our relocatable Jammy prefix."""
    try:
        from metavision_hal import DeviceDiscovery
    except ModuleNotFoundError as exc:
        if exc.name != "metavision_hal":
            raise
        lib = Path(sys.prefix) / "opt/openeb-5.3.0/usr/lib"
        if not lib.is_dir():
            raise
        for dep in ("libmetavision_sdk_base.so.5", "libmetavision_hal.so.5", "libmetavision_hal_discovery.so.5"):
            ctypes.CDLL(str(lib / dep), mode=ctypes.RTLD_GLOBAL)
        os.environ.setdefault("MV_HAL_PLUGIN_PATH", str(lib / "metavision/hal/plugins"))
        sys.path.append(str(lib / "python3/dist-packages"))
        from metavision_hal import DeviceDiscovery
    return DeviceDiscovery


class EVK4Worker(Preview):
    def __init__(self, serial):
        super().__init__("evk4", serial)
        self.serial = serial
        self.raw_lock = threading.Lock()
        self.raw_stream = None
        self.recording = None
        self.clock_offsets = deque(maxlen=32)
        self.state.update(kind="events", sdk_available=False, event_window_us=EVENT_WINDOW_US,
                          event_rate_eps=None, sensor_time_us=None, dropped=None,
                          event_clock_offset_ns=None, event_clock_jitter_ns=None,
                          clock_sync="待采样")

    def run(self):
        try:
            discovery = load_event_hal()
        except (ImportError, OSError) as exc:
            self.offline(f"当前 Python 未加载 Metavision SDK ({exc})")
            return
        with self.lock:
            self.state["sdk_available"] = True
        while not self.stop.is_set():
            try:
                self.capture(discovery)
                self.offline("事件流已结束，等待重连")
            except Exception as exc:
                self.offline(str(exc))
            self.stop.wait(2)

    def capture(self, discovery):
        sources = list(discovery.list_local())
        if not sources:
            raise OSError("等待 EVK4 接入")
        if self.serial:
            sources = [s for s in sources if s == self.serial or s.rsplit(":", 1)[-1] == self.serial]
        if len(sources) != 1:
            raise OSError("请按已安装 EVK4 序列号绑定设备")
        device = discovery.open(sources[0])
        identification = device.get_i_hw_identification()
        details = identification.get_system_info()
        if not self.serial and "EVK4" not in " ".join(map(str, details.values())).upper():
            raise OSError("检测到事件设备，EVK4 型号待核对，请在配置中绑定序列号")
        with self.lock:
            speed = details.get("EVK4 Speed", "")
            self.state.update(device=identification.get_serial(), model="EVK4", sensor_time_us=None,
                              usb_speed_mbps=int(speed) if str(speed).isdigit() else None,
                              encoding=details.get("Current Data Encoding Format"))
        self.stream_device(device)

    def start_recording(self, path):
        # Serialize HAL start/stop with dequeue. Device timestamps are kept in the RAW payload.
        with self.raw_lock:
            if self.raw_stream is None or self.recording is not None:
                raise RuntimeError("EVK4 录制接口未就绪")
            if not self.raw_stream.log_raw_data(str(path)):
                raise OSError("无法开始 EVK4 RAW 采集")
            self.recording = dict(file=path.name, serial=self.serial, encoding=self.state.get("encoding"),
                                  start_monotonic_ns=time.monotonic_ns(), buffers=0,
                                  first_sensor_us=None, last_sensor_us=None)
            return self.recording

    def stop_recording(self, record):
        with self.raw_lock:
            if self.recording is record:
                self.recording = None
                try:
                    self.raw_stream.stop_log_raw_data()
                except Exception as exc:
                    record["error"] = str(exc)
                record["end_monotonic_ns"] = time.monotonic_ns()
            if not record["buffers"]:
                record.setdefault("error", "未收到事件数据块")
            return record.copy()

    def stream_device(self, device):
        # HAL owns decoding and the hardware clock. The deque is a rolling 40 ms
        # sensor-time window, while the UI refresh is paced by the host.
        import cv2
        import numpy as np
        from metavision_sdk_base import EventCD

        geo = device.get_i_geometry()
        stream = device.get_i_events_stream()
        decoder = device.get_i_events_stream_decoder()
        cd = device.get_i_event_cd_decoder()
        batches = deque()

        def receive(events):
            if events.size:
                batches.append(events.copy())

        callback = cd.add_event_buffer_callback(receive)
        next_preview = 0
        try:
            stream.start()
            with self.raw_lock:
                self.raw_stream = stream
            while not self.stop.is_set():
                status = stream.poll_buffer()
                if status < 0:
                    break
                if not status:
                    self.stop.wait(.002)
                    continue
                with self.raw_lock:
                    raw = stream.get_latest_raw_data()
                    ns = time.monotonic_ns()
                    ms = time.time_ns() // 1_000_000
                    decoder.decode(raw)
                    last_us = decoder.get_last_timestamp()
                    if self.recording is not None:
                        record = self.recording
                        if not record["buffers"]:
                            record.update(first_sensor_us=last_us, first_receive_ns=ns)
                        record.update(last_sensor_us=last_us, last_receive_ns=ns, buffers=record["buffers"]+1)
                cutoff = last_us - EVENT_WINDOW_US
                while batches and batches[0]["t"][-1] <= cutoff:
                    batches.popleft()
                if ns < next_preview:
                    continue
                if batches:
                    first = batches[0]
                    batches[0] = first[first["t"].searchsorted(cutoff, side="right"):]
                    events = np.concatenate(list(batches))
                else:
                    events = np.empty(0, dtype=EventCD)
                view = np.full((geo.get_height(), geo.get_width()), 128, dtype=np.uint8)
                view[events["y"], events["x"]] = np.where(events["p"], 245, 15)
                ok, encoded = cv2.imencode(".jpg", view, [cv2.IMWRITE_JPEG_QUALITY, 85])
                if not ok:
                    raise OSError("事件预览编码失败")
                fields = {"event_rate_eps": len(events) * 1_000_000 // EVENT_WINDOW_US}
                if events.size:
                    sensor_time_us = int(events["t"][-1])
                    fields["sensor_time_us"] = sensor_time_us
                    offset = int(ns) - sensor_time_us * 1000
                    self.clock_offsets.append(offset)
                    median = int(np.median(np.asarray(self.clock_offsets, dtype=np.int64)))
                    jitter = int(np.max(np.abs(np.asarray(self.clock_offsets, dtype=np.int64) - median)))
                    fields.update(event_clock_offset_ns=median, event_clock_jitter_ns=jitter,
                                  clock_sync="软件到达时钟对时")
                self.publish(view, encoded.tobytes(), ns, ms, events=events, **fields)
                next_preview = ns + EVENT_WINDOW_US * 1000
        finally:
            with self.raw_lock:
                self.raw_stream = None
                if self.recording is not None:
                    self.recording.update(error="录制期间 EVK4 设备断开", end_monotonic_ns=time.monotonic_ns())
                    self.recording = None
                    stream.stop_log_raw_data()
            stream.stop()
            cd.remove_callback(callback)


def start_cameras(remote=False):
    config = profiles()
    workers = {role: RGBWorker(role, config[role]) for role in ("left", "right", "fixed1", "fixed2")}
    if remote:
        from openarm_remote import JetsonObserver
        workers["right"] = JetsonObserver()
    workers["evk4"] = EVK4Worker(config["evk4"]["serial"])
    for worker in workers.values():
        worker.start()
    return workers
