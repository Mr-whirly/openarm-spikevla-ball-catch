"""Offline R680 v1.1 base registration from surveyed, upright, forward-facing boards.

Coordinates are expressed in metres. No network, executor or runtime config writes.
"""
import argparse
import hashlib
import json
from pathlib import Path
from itertools import product

import cv2
import numpy as np
from scipy.optimize import least_squares

from calibrate_stereo_session import ROOT, ROLES, OBJECT, optics, validate, detect
from openarm_ball_catch.base_vision import Camera, triangulate

# v1.1 base_link_body.stl, midpoint of the top front edge. +X forward, +Y robot left.
EDGE_MM = np.array([246.75, 0., 285.122257])
SHOULDER_ZERO_MM = 728.62225705


def board(center_mm):
    center = np.asarray(center_mm, float)
    if center.shape != (3,) or not np.isfinite(center).all() or center[2] <= 0:
        raise ValueError('Invalid surveyed center in mm')
    x, y, _ = (OBJECT - OBJECT.mean(0)).T
    return center / 1000 + np.column_stack((np.zeros_like(x), x, -y))


def lift_m(height_mm):
    if height_mm is None:
        return None
    q = (height_mm - SHOULDER_ZERO_MM) / 1000
    if not -.3 <= q <= .3:
        raise ValueError('Measured shoulder height outside URDF lift travel. Check reference.')
    return q


def reconstruct(uv, lenses, r, t):
    rays = [cv2.undistortPoints(p[:, None], *l).reshape(-1, 2) for p, l in zip(uv, lenses)]
    h = cv2.triangulatePoints(np.eye(3, 4), np.column_stack((r, t)), *[p.T for p in rays])
    points = (h[:3] / h[3]).T
    if not np.isfinite(points).all() or min(points[:, 2].min(), (points @ r.T + t)[:, 2].min()) <= 0:
        raise ValueError('Invalid stereo depth')
    return points


def solve(world, uv, lenses, r, t):
    """Fit one 6-DoF base-to-fixed1 pose. Stereo transform and scale remain fixed."""
    points = reconstruct(uv, lenses, r, t)
    a, b = world.mean(0), points.mean(0)
    u, _, vt = np.linalg.svd((world-a).T @ (points-b))
    seed = (u @ np.diag([1, 1, np.linalg.det(u @ vt)]) @ vt).T

    def residual(x):
        p = world @ cv2.Rodrigues(x[:3])[0].T + x[3:]
        return np.stack([cv2.projectPoints(q, np.zeros(3), np.zeros(3), *lens)[0][:, 0]
                         for q, lens in zip((p, p @ r.T + t), lenses)]) - uv

    x0 = np.r_[cv2.Rodrigues(seed)[0].ravel(), b - seed @ a]
    res = least_squares(lambda x: residual(x).ravel(), x0, loss='soft_l1', f_scale=.3)
    rot, shift = cv2.Rodrigues(res.x[:3])[0], res.x[3:]
    poses = [(rot, shift), (r @ rot, r @ shift + t)]
    if not res.success or any((world @ R.T + T)[:, 2].min() <= 0 or
                              (-R.T @ T)[0] <= a[0] or R[1, 2] >= 0 for R, T in poses):
        raise ValueError('Invalid pose or board orientation')
    rms = np.sqrt(np.mean(np.sum(residual(res.x)**2, axis=2), axis=1))
    if max(rms) > 1.:
        raise ValueError(f'Inconsistent board survey or corner ordering, RMS {rms} px')
    return poses, rms


def grid(crop, center):
    """Limit contrast normalization to the small distant board, in native pixel units."""
    x, y = center
    a, b = max(0, x-22), max(0, y-22)
    patch = crop[b:y+22, a:x+22].astype('f')
    modes = (cv2.CALIB_CB_ACCURACY, cv2.CALIB_CB_EXHAUSTIVE)
    for mode, amount in product(modes, (0, 1, 2)):
        gray = patch + amount * (patch - cv2.GaussianBlur(patch, (7,7), 1.3))
        low, high = np.percentile(gray, [5, 94])
        contrast = np.clip((gray-low)*235/max(1, high-low), 0, 255).astype('uint8')
        image = cv2.resize(contrast, None, fx=3, fy=3, interpolation=cv2.INTER_CUBIC)
        ok, corners = cv2.findChessboardCornersSB(image, (11,8),
            flags=mode | cv2.CALIB_CB_NORMALIZE_IMAGE)
        if ok:
            points = (corners.reshape(8,11,2).astype(float)+.5)/3-.5 + [a,b]
            if points[0,:,1].mean() > points[-1,:,1].mean():
                points = points[::-1]
            if points[:,0,0].mean() > points[:,-1,0].mean():
                points = points[:,::-1]
            if np.all(np.diff(points[:,:,0], axis=1)>0) and np.all(np.diff(points[:,:,1], axis=0)>0):
                return points.reshape(-1,2)
    return detect(crop, center)


def stationary(folder, centers, refs):
    """Require complete grids in two disjoint time windows. For static targets only."""
    rows = [json.loads(s) for s in (folder/'frames.jsonl').read_text().splitlines()]
    if len(centers) != 2:
        raise ValueError('Two search centers required')
    windows, meta, times = [], {}, []
    for role, (x, y) in zip(ROLES, centers):
        ref = refs[role]
        items = [s for s in rows if s['role'] == role]
        ts = np.array([s['driver_timestamp_s'] for s in items])
        if (len(items) < 6 or len({s['stream_id'] for s in items}) != 1 or
                not np.isfinite(ts).all() or np.any(np.diff(ts) <= 0)):
            raise ValueError(f'{role}: incomplete static capture')
        w, h = ref['size']
        if not (0 <= x < w and 0 <= y < h):
            raise ValueError('Invalid search center')
        a, b = max(0, x-42), max(0, y-42)
        crops = []
        for s in items:
            if (s['device'] != ref['device'] or s['camera_serial'] != ref['serial']
                    or [s['width'],s['height']] != [w,h]):
                raise ValueError(f'{role}: camera or resolution mismatch')
            im = cv2.imread(str(folder/s['image']), 0)
            if im is None or im.shape != (h,w):
                raise ValueError(f'{role}: missing or resized frame')
            crops.append(im[b:y+42, a:x+42])
        halves = []
        for part in np.array_split(np.stack(crops), 2):
            corners = grid(part.mean(0), (x-a, y-b))
            if corners is None:
                raise ValueError(f'{role}: no complete grid in static half {len(halves)+1}')
            halves.append(corners + [a,b])
        drift = float(np.linalg.norm(halves[1]-halves[0], axis=1).mean())
        if drift > .5:
            raise ValueError(f'{role}: inconsistent static halves ({drift:.3f} px)')
        windows.append(halves)
        times.append(ts)
        meta[role] = dict(frames=len(items), half_drift_px=drift, time_range_s=[ts[0], ts[-1]])
    start, end = zip(*(s['time_range_s'] for s in meta.values()))
    if max(start) >= min(end):
        raise ValueError('Static camera recordings do not overlap')
    # Static averaging does not imply synchronized exposures. Match each frame at most once.
    indices = np.searchsorted(times[1], times[0])
    prev = np.maximum(indices-1, 0)
    nxt = np.minimum(indices, len(times[1])-1)
    best = np.where(abs(times[1][prev]-times[0]) <= abs(times[1][nxt]-times[0]), prev, nxt)
    gap = abs(times[0]-times[1][best])
    meta['driver_pairing'] = dict(eligible_3ms=int(len(np.unique(best[gap <= .003]))),
                                  fixed1_count=len(gap), p95_ms=float(1000*np.percentile(gap,95)),
                                  exposure_sync_verified=False)
    return np.stack(windows).transpose(1, 0, 2, 3), meta


def landmark_check(cameras, marks):
    """Compare hand-picked silhouettes with projections. Never use them for fitting."""
    xyz = np.asarray(marks['xyz_base_mm'], float) / 1000
    uv = np.asarray(marks['pixels'], float)
    if xyz.shape != (len(marks['names']), 3) or uv.shape != (2, len(xyz), 2):
        raise ValueError('Expected 3D landmarks and two sets of image observations')
    result = dict(method=marks['method'], names=marks['names'], directory=marks['directory'])
    for name, cam, pixels in zip(ROLES, cameras, uv):
        p = xyz @ cam.R.T + cam.t
        if np.any(p[:,2] <= 0):
            raise ValueError('Landmark behind camera')
        prediction = cv2.projectPoints(p, np.zeros(3), np.zeros(3), cam.K, cam.dist)[0][:,0]
        errors = np.linalg.norm(prediction - pixels, axis=1)
        result[name] = dict(predicted_px=prediction.tolist(), error_px=errors.tolist(),
                            rms_px=float(np.sqrt(np.mean(errors**2))))
    return result


def run(spec):
    raw = (ROOT/spec['stereo']).read_bytes()
    model = json.loads(raw)
    if (model['frame_id'] != 'fixed1_optical' or model['square_mm'] != 10 or
            model['inner_corners'] != [11,8]):
        raise ValueError('Unexpected stereo model or board')
    refs = json.loads((ROOT/model['factory']).read_text())
    lenses = [optics(refs[k])[:2] for k in ROLES]
    stereo = model['fixed1_to_fixed2']
    r, t = np.array(stereo['R']), np.array(stereo['t_m'])
    seen = {(ROOT/v['directory']).resolve() for v in model['views']}
    points, pixels, checks, observations = [], [], [], []
    for entry in spec['captures']:
        folder = (ROOT/entry['directory']).resolve()
        if folder in seen or entry['split'] not in ('fit', 'repeat', 'holdout'):
            raise ValueError('Duplicate capture or invalid split')
        seen.add(folder)
        center = entry.get('center_base_mm')
        if 'offset_from_edge_mm' in entry:
            offset = np.asarray(entry['offset_from_edge_mm'], dtype=float)
            if center is not None or offset.shape != (3,):
                raise ValueError('Provide one 3D survey measurement per capture')
            center = (EDGE_MM + offset).tolist()
        halves, meta = stationary(folder, entry['roi'], refs)
        uv = halves.mean(0)
        check = validate(uv, lenses, r, t[:,None])
        observations.append(uv)
        checks.append(dict(**entry, surveyed_center_base_mm=center, windows=meta, **check))
        if entry['split'] == 'fit':
            points.append(board(center))
            pixels.append(uv)
    summary = dict(source='r680_base_diagnostic', motion_ready=False,
                   stereo_sha256=hashlib.sha256(raw).hexdigest(), checks=checks,
                   lift_m=lift_m(spec.get('shoulder_height_mm')), fit_views=len(points))
    if not points:
        if not checks or any(c['split'] != 'repeat' for c in checks):
            raise ValueError('No surveyed fit views')
        return dict(**summary, transforms=None, frame_id='fixed1_optical')
    for c in checks:
        center = board(c['surveyed_center_base_mm']).mean(0)
        if c['split'] == 'holdout' and any(np.allclose(p.mean(0), center) for p in points):
            raise ValueError('Same position is a repeat, not an independent holdout')
    poses, rms = solve(np.vstack(points), np.concatenate(pixels, axis=1), lenses, r, t)
    cameras = [Camera(k, d, rot, shift, tuple(refs[name]['size']))
               for (k,d), (rot,shift), name in zip(lenses, poses, ROLES)]
    for c, uv in zip(checks, observations):
        recovered = [triangulate(cameras, pair) for pair in uv.transpose(1,0,2)]
        if any(p is None for p in recovered):
            raise ValueError('Base vision rejected stereo correspondence')
        delta = np.mean(recovered, axis=0)*1000 - c['surveyed_center_base_mm']
        c.update(center_residual_mm=delta.tolist(), center_error_mm=float(np.linalg.norm(delta)))
    if 'offline_detector' in spec:
        for key in ('hsv', 'denoise_orange', 'max_skew_s'):
            summary[key] = spec['offline_detector'][key]
    if 'landmarks' in spec:
        summary['landmark_check'] = landmark_check(cameras, spec['landmarks'])
    summary['independent_holdouts'] = sum(c['split'] == 'holdout' for c in checks)
    # Compatible with run_replay only. No motion setup, clock mapping or physical approval.
    summary['cameras'] = {role: dict(K=cam.K.tolist(), dist=cam.dist.tolist(),
                                    R=cam.R.tolist(), t=cam.t.tolist(), size=cam.size,
                                    serial=refs[role].get('serial'))
                          for role, cam in zip(ROLES, cameras)}
    return dict(**summary, frame_id='base_footprint',
                convention='p_optical_m = R @ p_base_footprint_m + t_m',
                transforms={k: dict(R=rot.tolist(), t_m=shift.tolist(),
                                    camera_origin_base_m=(-rot.T @ shift).tolist(), fit_rms_px=err)
                            for k, (rot, shift), err in zip(ROLES, poses, rms)})


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('survey', type=Path)
    args = parser.parse_args()
    cv2.setNumThreads(1)
    print(json.dumps(run(json.loads(args.survey.read_text())), indent=2, allow_nan=False))
