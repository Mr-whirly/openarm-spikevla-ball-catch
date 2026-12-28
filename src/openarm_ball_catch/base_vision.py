"""Causal RGB stereo observations for the OpenArm Base controller (OpenCV conventions)."""
from collections import deque
from dataclasses import dataclass
import math

import cv2
import numpy as np
from taucatch.vla_catch.ball import features
from taucatch.vla_catch.sim import ballistic


@dataclass
class Camera:
    K: np.ndarray
    dist: np.ndarray
    R: np.ndarray
    t: np.ndarray
    size: tuple

    @classmethod
    def from_dict(cls, values):
        K, dist, R, t = [np.asarray(values[key], dtype=float) for key in ("K", "dist", "R", "t")]
        size = tuple(values["size"])
        if (K.shape != (3, 3) or R.shape != (3, 3) or t.shape != (3,) or
                len(size) != 2 or any(type(n) is not int or n <= 0 for n in size) or
                dist.ndim != 1 or dist.size not in (4, 5, 8, 12, 14) or
                not all(np.isfinite(a).all() for a in (K, dist, R, t)) or
                min(K[0, 0], K[1, 1]) <= 0 or not np.allclose(K[2], [0, 0, 1]) or
                not np.allclose(R.T @ R, np.eye(3), atol=1e-5) or abs(np.linalg.det(R)-1) > 1e-5):
            raise ValueError("Invalid optical calibration (base-to-camera rotation/translation in metres)")
        return cls(K, dist, R, t, size)

    def ray(self, uv):
        uv = cv2.undistortPoints(np.asarray(uv, dtype=float).reshape(1, 1, 2), self.K, self.dist).ravel()
        d = self.R.T @ np.r_[uv, 1.]
        return -self.R.T @ self.t, d / np.linalg.norm(d)


def ball_pixel(bgr, lower_hsv, upper_hsv, *, denoise=False):
    """Single unambiguous round colour component. Ambiguous clutter rejects the frame."""
    mask = cv2.inRange(cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV), lower_hsv, upper_hsv)
    if denoise:
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3)))
    min_area = 12 if denoise else 5
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    candidates = []
    for contour in contours:
        area = cv2.contourArea(contour)
        length = cv2.arcLength(contour, True)
        if area < min_area or area > .015 * mask.size or length <= 0 or 4 * math.pi * area / length**2 < .58:
            continue
        x, y, w, h = cv2.boundingRect(contour)
        if x <= 0 or y <= 0 or x + w >= bgr.shape[1] or y + h >= bgr.shape[0]:
            continue
        m = cv2.moments(contour)
        candidates.append((m["m10"]/area, m["m01"]/area))
    return candidates[0] if len(candidates) == 1 else None


def triangulate(cameras, pixels, max_gap_m=.015):
    (a, u), (b, v) = [camera.ray(uv) for camera, uv in zip(cameras, pixels)]
    if np.linalg.norm(np.cross(u, v)) < .035:
        return None
    s, t = np.linalg.lstsq(np.column_stack((u, -v)), b - a, rcond=None)[0]
    p, q = a + s*u, b + t*v
    if min(s, t) <= 0 or np.linalg.norm(p-q) > max_gap_m:
        return None
    return (p+q)/2


class StereoFlight:
    """Tracks one throw. All input times must already share the same capture clock."""
    def __init__(self, cameras, hsv=((3, 120, 65), (28, 255, 255)), max_skew_s=.003, *, denoise=False):
        self.denoise = denoise
        self.cameras = cameras
        if len(cameras) != 2 or len(hsv) != 2 or not (0 < max_skew_s <= .05):
            raise ValueError("Expected two cameras, HSV bounds and a positive pairing tolerance")
        bounds = np.asarray(hsv, dtype=float)
        if (bounds.shape != (2, 3) or not np.isfinite(bounds).all() or
                (bounds[0] < 0).any() or (bounds[1] > [179,255,255]).any() or (bounds[0] > bounds[1]).any()):
            raise ValueError("Invalid HSV bounds")
        self.hsv = tuple(tuple(map(int, bound)) for bound in bounds)
        self.max_skew_s = max_skew_s
        self.times = (-np.inf, -np.inf)
        self.history = deque(maxlen=26)
        self.accepted = 0

    def observe(self, times, bgr_frames):
        if (len(times) != 2 or not np.isfinite(times).all() or
                any(t <= previous for t, previous in zip(times, self.times))):
            raise ValueError("Capture timestamps must increase per camera")
        self.times = tuple(times)
        if abs(times[1]-times[0]) > self.max_skew_s:
            return None
        if len(bgr_frames) != 2 or any(image is None or image.shape != (c.size[1], c.size[0], 3) for image, c in zip(bgr_frames, self.cameras)):
            raise ValueError("RGB frame dimensions differ from calibration")
        pixels = [ball_pixel(frame, *self.hsv, denoise=self.denoise) for frame in bgr_frames]
        if any(uv is None for uv in pixels):
            return None
        p = triangulate(self.cameras, pixels)
        if p is None:
            return None
        t = sum(times)/2
        while self.history and self.history[0][0] < t-.15:
            self.history.popleft()
        if self.history and t-self.history[-1][0] > .05:
            self.history.clear()
        pred = self.state(t)
        if pred is not None and np.linalg.norm(p-pred[0]) > .05:
            return None
        self.history.append((t, p))
        self.accepted += 1
        return p

    def state(self, t):
        if (len(self.history) < 5 or not 0 <= t-self.history[-1][0] <= .035 or
                self.history[-1][0]-self.history[0][0] < .035):
            return None
        # A static coloured object can also yield a low residual over a short
        # gravity fit. Require observed motion before turning it into a track.
        if np.linalg.norm(self.history[-1][1] - self.history[0][1]) < .025:
            return None
        fit = features(self.history, t, np.zeros(3))
        p, v = fit[:3], fit[3:6]
        dt = np.array([ti-t for ti, _ in self.history])
        residuals = np.stack([qi for _, qi in self.history])-ballistic(p,v,dt)
        if np.sqrt(np.mean(np.sum(residuals**2,axis=1))) > .018 or np.linalg.norm(v) < .50:
            return None
        return p, v
