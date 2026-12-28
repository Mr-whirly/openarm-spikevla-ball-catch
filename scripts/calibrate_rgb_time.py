"""Relative optical registration of two free-running D405s. No motor or host-clock calibration."""
from __future__ import annotations

import argparse
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
from pathlib import Path

import cv2
import numpy as np
from scipy.interpolate import CubicSpline
from scipy.optimize import least_squares

from calibrate_fixed_pair import ROOT, optics
from openarm_ball_catch.stereo_time import IDENTITY, ROLES, aligned_samples, check_identity, time_axis


def light_center(image, allow_ambiguous=False):
    """Locate the bright core, reject reflections and weight nearby pixels only."""
    contours, _ = cv2.findContours(cv2.inRange(image, 248, 255), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    candidates = sorted(contours, key=cv2.contourArea, reverse=True)
    if not candidates or cv2.contourArea(candidates[0]) < 8:
        return None
    if len(candidates) > 1 and cv2.contourArea(candidates[1]) > .7*cv2.contourArea(candidates[0]) and not allow_ambiguous:
        return None
    m = cv2.moments(candidates[0])
    cx, cy = m['m10']/m['m00'], m['m01']/m['m00']
    x, y = round(cx), round(cy)
    if not (6 <= x < image.shape[1]-6 and 6 <= y < image.shape[0]-6):
        return None
    patch = image[y-6:y+7, x-6:x+7].astype(float)
    yy, xx = np.mgrid[y-6:y+7, x-6:x+7]
    weights = np.maximum(patch-180, 0) * ((xx-cx)**2 + (yy-cy)**2 < 5.8**2)
    if weights.sum() == 0:
        return None
    return [float(np.average(v, weights=weights)) for v in (xx, yy)]


def extract(folder, roi):
    rows = [json.loads(line) for line in (folder/'frames.jsonl').read_text().splitlines()]
    result = {}
    def measure(row):
        gray = cv2.imread(str(folder/row['image']), cv2.IMREAD_GRAYSCALE)
        if gray is None or gray.shape != (row['height'], row['width']):
            raise ValueError('Missing or resized native frame')
        x0,y0,x1,y1 = roi[row['role']]
        if not (0 <= x0 < x1 <= gray.shape[1] and 0 <= y0 < y1 <= gray.shape[0]):
            raise ValueError('Invalid search window')
        point = light_center(gray[y0:y1, x0:x1], allow_ambiguous=True)
        return [point[0]+x0, point[1]+y0] if point is not None else None
    with ThreadPoolExecutor(max_workers=3) as pool:
        for role in ROLES:
            frames = [r for r in rows if r['role']==role]
            if len(frames) < 80:
                raise ValueError('Need a longer sweep')
            identity = {k: frames[0][k] for k in IDENTITY}
            if any(any(row[k] != val for k,val in identity.items()) for row in frames):
                raise ValueError('Capture stream changed during sweep')
            samples = [[r['driver_timestamp_s'], center] for r,center in zip(frames,pool.map(measure, frames))]
            result[role] = dict(identity=identity, samples=samples)
    return result


def angle(uv, role, lens, R, T):
    # Both rays through a common moving light belong to one plane about the baseline.
    # Its angle is invariant to the unknown depth / speed of the phone.
    rays = cv2.undistortPoints(uv[:,None], *lens).reshape(-1,2)
    rays = np.column_stack([rays, np.ones(len(uv))])
    if role == 'fixed2':
        rays = rays @ R
    axis = -R.T @ T
    axis /= np.linalg.norm(axis)
    u = np.cross(axis, [0.,0.,1.])
    u /= np.linalg.norm(u)
    v = np.cross(u, axis)
    return np.arctan2(rays @ u, rays @ v)*1e3  # mrad


def estimate(a, x, b, y):
    """Solve x(t) = y(t - correction) + spatial_bias. Return correction in ms."""
    a, b = time_axis(a), time_axis(b)
    if max(np.diff(a).max(),np.diff(b).max()) > .05:
        raise ValueError('Optical track has a long gap')
    keep = (a>b[0]+.03) & (a<b[-1]-.03)
    a, x = a[keep], x[keep]
    if len(a)<60 or np.ptp(x)<30 or np.ptp(y)<30:
        raise ValueError('Insufficient motion across epipolar lines')
    spline = CubicSpline(b,y)
    speed = spline(a,1)
    if min(np.count_nonzero(speed>25),np.count_nonzero(speed< -25))<8:
        raise ValueError('Sweep must reverse direction to separate timing and spatial offsets')
    def residual(z):
        return x - spline(a-z[0]*.001) - z[1]
    sol = least_squares(residual, [0,0], bounds=([-25,-10],[25,10]), loss='soft_l1', f_scale=.45)
    if not sol.success or abs(sol.x[0])>=24.9 or np.percentile(abs(sol.fun),95)>2:
        raise ValueError('Inconsistent optical trajectories')
    return float(sol.x[0])


def run(session):
    raw = (ROOT/session['stereo']).read_bytes()
    model = json.loads(raw)
    refs = json.loads((ROOT/model['factory']).read_text())
    lenses = {k:optics(refs[k])[:2] for k in ROLES}
    s = model['fixed1_to_fixed2']
    R, T = np.array(s['R']), np.array(s['t_m'])
    profile = dict(source='relative_optical', absolute_exposure_verified=False, motion_ready=False,
                   convention='t2_relative_s = driver2_s + correction_s; reference = driver1_s',
                   stereo_sha256=hashlib.sha256(raw).hexdigest(),streams={})
    used, groups, records = set(), [], []
    for entry in session['captures']:
        folder = (ROOT/entry['directory']).resolve()
        if folder in used or entry['split'] not in ('fit','check'):
            raise ValueError('Duplicate capture or invalid split')
        used.add(folder)
        track = extract(folder, session['roi'])
        views = []
        for role in ROLES:
            ident = track[role]['identity']
            profile['streams'].setdefault(role,ident)
            check_identity(profile,role,ident)
            if (ident['device'] != refs[role]['device'] or ident['camera_serial'] != refs[role]['serial']
                    or [ident['width'],ident['height']] != refs[role]['size']):
                raise ValueError('Wrong camera or resolution')
            samples = track[role]['samples']
            valid = [(t,xy) for t,xy in samples if xy is not None]
            if len(valid) < .90*len(samples):
                raise ValueError(f'{role}: light missing or ambiguous')
            ts, uv = map(np.array, zip(*valid))
            views.append((ts,uv,angle(uv,role,lenses[role],R,T)))
        (a,uv,x),(b,vv,y) = views
        ms = estimate(a,x,b,y)
        records.append(dict(**entry, offset_estimate_ms=ms, first_driver_s=float(a[0]),
                            last_driver_s=float(a[-1]), detections=[len(a),len(b)]))
        groups.append(views)
    fit = [item for item in records if item['split']=='fit']
    check = [item for item in records if item['split']=='check']
    if min(len(fit),len(check))<2:
        raise ValueError('Need at least two training and two independent validation sweeps')
    if max(item['last_driver_s'] for item in fit) >= min(item['first_driver_s'] for item in check):
        raise ValueError('Validation captures must follow training')
    delta = float(np.median([entry['offset_estimate_ms'] for entry in fit]))*.001
    profile['correction_s'] = delta
    errors = []
    for item, ((a,uv,x),(b,vv,y)) in zip(records,groups):
        i,j,k,w,points = aligned_samples(a,uv,b,vv,delta)
        if len(i)<.8*len(a):
            raise ValueError('Too few bracketed observations')
        nearest = np.where(abs(b[j]+delta-a[i])<=abs(b[k]+delta-a[i]),j,k)
        raw_nearest = np.argmin(abs(a[i,None]-b[None,:]),axis=1)
        before = abs(x[i]-y[raw_nearest])
        after = abs(x[i]-angle(points,'fixed2',lenses['fixed2'],R,T))
        phase = 1000*(b[nearest]+delta-a[i])
        item.update(aligned=len(i), median_phase_ms=float(np.median(phase)),
                    nearest_p95_mrad=float(np.percentile(before,95)), aligned_p95_mrad=float(np.percentile(after,95)))
        if item['split']=='check':
            errors.append(np.column_stack([before,after]))
    errors = np.vstack(errors)
    summary = dict(holdout_samples=len(errors), nearest_p95_mrad=float(np.percentile(errors[:,0],95)),
                   aligned_p95_mrad=float(np.percentile(errors[:,1],95)),
                   max_holdout_offset_difference_ms=max(abs(r['offset_estimate_ms']-delta*1000) for r in check))
    profile.update(summary=summary, captures=records)
    if (summary['aligned_p95_mrad'] >= summary['nearest_p95_mrad'] or
            summary['max_holdout_offset_difference_ms'] >= 1.0):
        raise ValueError('Optical check is inconsistent. Do not publish a relative correction.')
    return profile


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('session',type=Path)
    parser.add_argument('--update-ui', action='store_true', help='Publish stream-bound relative timing only')
    args = parser.parse_args()
    cv2.setNumThreads(1)
    result = run(json.loads(args.session.read_text()))
    if args.update_ui:
        target = ROOT/'ui/rgb_time.json'
        brief = {key:result[key] for key in ('source','streams','correction_s','summary')}
        tmp = target.with_suffix('.tmp')
        tmp.write_text(json.dumps(brief,indent=2,allow_nan=False)+'\n')
        tmp.replace(target)
    print(json.dumps(result, indent=2, allow_nan=False))
