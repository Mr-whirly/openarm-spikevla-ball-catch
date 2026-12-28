"""Relative timing of free-running fixed D405s. Never a host exposure clock."""
from __future__ import annotations

import numpy as np

ROLES = ('fixed1', 'fixed2')
IDENTITY = ('boot_id', 'stream_id', 'camera_serial', 'device', 'width', 'height', 'exposure_us', 'gain')


def check_identity(profile, role, record):
    if profile.get('source') != 'relative_optical' or role not in ROLES:
        raise ValueError('Expected relative RGB timing for a fixed camera')
    expected = profile['streams'][role]
    for key in IDENTITY:
        if expected.get(key) is None or record.get(key) != expected[key]:
            raise ValueError(f'{role} {key} changed, repeat the optical check')


def time_axis(values):
    values = np.asarray(values, dtype=float)
    if (values.ndim != 1 or not len(values) or not np.isfinite(values).all()
            or np.any(np.diff(values) <= 0)):
        raise ValueError('Timestamps must be finite, nonempty and increasing')
    return values


def aligned_samples(t1, uv1, t2, uv2, correction_s, max_interval_s=.015):
    """Align corresponding detections, not images, at fixed1 times.

    t2 + correction_s is on the fixed1 driver time axis. Uses one enclosing
    interval only; no extrapolation or bridging a missing 90 Hz frame. Each
    estimate becomes available only when the later fixed2 sample has arrived.
    """
    a, b = time_axis(t1), time_axis(t2) + correction_s
    if not np.isfinite([correction_s, max_interval_s]).all() or max_interval_s <= 0:
        raise ValueError('Invalid timing parameters')
    x, y = np.asarray(uv1, float), np.asarray(uv2, float)
    if x.shape != (len(a), 2) or y.shape != (len(b), 2):
        raise ValueError('Expected one 2D keypoint per timestamp')
    hi = np.searchsorted(b, a)
    lo = np.maximum(0, hi-1)
    hi = np.minimum(hi, len(b)-1)
    lo = np.where(a == b[hi], hi, lo)
    dt = b[hi]-b[lo]
    keep = ((a >= b[lo]) & (a <= b[hi]) & (dt <= max_interval_s)
            & np.isfinite(x).all(1) & np.isfinite(y[lo]).all(1) & np.isfinite(y[hi]).all(1))
    i = np.flatnonzero(keep)
    j, k = lo[i], hi[i]
    w = np.divide(a[i]-b[j], dt[i], out=np.zeros(len(i)), where=dt[i]>0)
    interp = y[j] + w[:,None]*(y[k]-y[j])
    return i, j, k, w, interp
