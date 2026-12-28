"""Multi-pose D405 extrinsics, expressed only in fixed1's optical frame."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path

import cv2
import numpy as np

from calibrate_fixed_pair import ROOT, ROLES, optics

SHAPE = (11, 8)
OBJECT = np.zeros((88, 3), np.float64)
OBJECT[:, :2] = np.mgrid[:11, :8].T.reshape(-1, 2) * .010


def detect(gray, center):
    """A hand-selected ROI limits the search only. All coordinates come from the detector."""
    x, y = center
    if not 0 <= x < gray.shape[1] or not 0 <= y < gray.shape[0]:
        raise ValueError("Board search center outside image")
    a, b = max(0, x-81), max(0, y-81)
    region = gray[b:y+81, a:x+81]
    lo, hi = np.percentile(region, [4, 95])
    contrast = np.clip((region.astype(float)-lo)*210/max(8, hi-lo), 0, 255).astype('uint8')
    for scale in (3, 2, 4):
        view = cv2.resize(contrast, None, fx=scale, fy=scale, interpolation=cv2.INTER_CUBIC)
        ok, corners = cv2.findChessboardCornersSB(view, SHAPE, flags=cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY)
        if not ok:
            continue
        grid = (corners.reshape(8, 11, 2)+.5)/scale-.5+[a,b]
        if grid[0,:,1].mean() > grid[-1,:,1].mean():
            grid = grid[::-1]
        if grid[:,0,0].mean() > grid[:,-1,0].mean():
            grid = grid[:,::-1]
        if np.linalg.det(np.array([grid[0,-1]-grid[0,0],grid[-1,0]-grid[0,0]])) <= 0:
            continue
        return np.ascontiguousarray(grid.reshape(-1,2), np.float64)
    return None


def measure(folder, roi, refs, *, samples=None):
    rows = [json.loads(s) for s in (folder/'frames.jsonl').read_text().splitlines()]
    frames, times = [], []
    if len(roi)!=2:
        raise ValueError('Expected one board center per camera')
    for name in ROLES:
        ref = refs[name]
        items = [r for r in rows if r['role'] == name]
        if len(items)<6 or len({r['stream_id'] for r in items}) != 1:
            raise ValueError(f'{name}: incomplete capture')
        for it in items:
            if (it['device'] != ref['device'] or it['camera_serial'] != ref['serial']
                    or [it['width'],it['height']] != ref['size']):
                raise ValueError(f'{name}: device or resolution changed')
        images = [cv2.imread(str(folder/r['image']),0) for r in items]
        if any(im is None or list(im.shape[::-1]) != ref['size'] for im in images):
            raise ValueError(f'{name}: missing or resized raw frame')
        frames.append(np.stack(images))
        times.append(np.array([r['driver_timestamp_s'] for r in items], dtype=float))
        if not np.isfinite(times[-1]).all() or np.any(np.diff(times[-1])<=0):
            raise ValueError('Invalid driver timestamps')
    pairs = []
    for i in sorted({2,len(frames[0])//2,len(frames[0])-3}):
        j = int(np.argmin(abs(times[1]-times[0][i])))
        delta = abs(times[1][j]-times[0][i])*1000
        if delta > 3:
            continue
        points, windows = [], []
        for ar, q, pos in zip(frames,(i,j),roi):
            uv = detect(ar[q],pos)
            window = 1
            if uv is None:
                clip = ar[max(0,q-1):q+2]
                uv = detect(clip.mean(0),pos)
                window = len(clip)
            if uv is None:
                break
            points.append(uv)
            windows.append(window)
        if len(points)==2:
            pairs.append((np.stack(points),float(delta),i,j,windows))
    if len(pairs)<2:
        raise ValueError(f'{folder.name}: need two complete stereo pairs')
    drift = max(float(np.linalg.norm(p[0]-q[0],axis=2).mean(1).max()) for p in pairs for q in pairs)
    if drift > 3:
        raise ValueError(f'{folder.name}: board moved {drift:.2f} px')
    if samples is not None:
        samples.extend(pairs)
    # Average detected pixel coordinates, never entire frames of a moving target.
    uv = np.mean([p[0] for p in pairs],axis=0)
    return uv,dict(drift_px=drift, driver_delta_ms=[p[1] for p in pairs],
                   indices=[[p[2],p[3]] for p in pairs])


def fit(samples, lenses):
    if len(samples)<4:
        raise ValueError('At least four different board poses required')
    return cv2.stereoCalibrate([OBJECT.astype('f')]*len(samples),
        *[[uv[i].astype('f') for uv in samples] for i in range(2)],
        *lenses[0], *lenses[1], (848,480), flags=cv2.CALIB_FIX_INTRINSIC,
        criteria=(cv2.TERM_CRITERIA_COUNT|cv2.TERM_CRITERIA_EPS,100,1e-10))


def validate(uv, lenses, R, T):
    rays = [cv2.undistortPoints(v[:,None],*lens).reshape(-1,2) for v,lens in zip(uv,lenses)]
    h = cv2.triangulatePoints(np.eye(3,4),np.hstack((R,T)),rays[0].T,rays[1].T)
    pts = (h[:3]/h[3]).T
    if not np.isfinite(pts).all() or min(pts[:,2].min(),(pts@R.T+T.ravel())[:,2].min())<=0:
        raise ValueError('Invalid triangulation')
    center = pts.mean(0)
    c = OBJECT-OBJECT.mean(0)
    u, _, v = np.linalg.svd(c.T@(pts-center))
    rot = u@np.diag([1.,1.,np.linalg.det(u@v)])@v
    error = np.linalg.norm(c@rot+center-pts,axis=1)*1000
    span = np.linalg.norm(pts[10::11]-pts[::11],axis=1)*1000
    height = np.linalg.norm(pts[-11:]-pts[:11],axis=1)*1000
    t = T.reshape(3)
    skew = np.array([[0,-t[2],t[1]],[t[2],0,-t[0]],[-t[1],t[0],0]])
    lines = np.c_[rays[0], np.ones(len(pts))]@(skew@R).T
    line_norm = np.linalg.norm(lines[:,:2]/np.diag(lenses[1][0])[:2],axis=1)
    gap = np.sum(lines*np.c_[rays[1],np.ones(len(pts))],axis=1)/line_norm
    return dict(epipolar_rms_px=float(np.sqrt(np.mean(gap**2))),center_fixed1_m=center.tolist(),board_shape_rms_mm=float(np.sqrt(np.mean(error**2))),
                board_shape_p95_mm=float(np.percentile(error,95)),span_100mm_mean_mm=float(span.mean()),
                span_70mm_mean_mm=float(height.mean()),
                span_70mm_max_abs_error_mm=float(np.max(abs(height-70))),
                span_100mm_max_abs_error_mm=float(np.max(abs(span-100))))


def run(session):
    spec=json.loads(session.read_text())
    refs=json.loads((ROOT/spec['factory']).read_text())
    lenses=[optics(refs[name])[:2] for name in ROLES]
    sets=spec['captures']
    if len(set(item['directory'] for item in sets))!=len(sets) or not any(s['split']=='holdout' for s in sets):
        raise ValueError('Duplicate capture or missing holdout')
    train, all_views = [], []
    if any(s["split"] not in ("fit","holdout") for s in sets):
        raise ValueError("Expected fit or holdout split")
    def extract(entry):
        return measure(ROOT/entry['directory'],entry['roi'],refs)
    with ThreadPoolExecutor(max_workers=3) as pool:
        measures = list(pool.map(extract,sets))
    for entry,(uv,meta) in zip(sets,measures):
        if entry['split']=='fit':
            train.append(uv)
        all_views.append((entry,uv,meta))
    if len(train)<5:
        raise ValueError("Need 5 training poses for leave-one-out validation")
    rms,_,_,_,_,R,T,_,_=fit(train,lenses)
    results=[dict(**entry,**meta,**validate(uv,lenses,R,T)) for entry,uv,meta in all_views]
    held=[r for r in results if r['split']=='holdout']
    loo = []
    for j in range(len(train)):
        _,_,_,_,_,r,t,_,_ = fit(train[:j]+train[j+1:],lenses)
        loo.append(dict(baseline_mm=float(np.linalg.norm(t)*1000),
                        angle_delta_deg=float(np.rad2deg(np.arccos(np.clip((np.trace(r@R.T)-1)/2,-1,1)))),
                        translation_delta_mm=float(np.linalg.norm(t-T)*1000)))
    return dict(source='stereo_diagnostic', frame_id='fixed1_optical', board='DFOPTIX Q12-150-10',
                inner_corners=SHAPE, square_mm=10, factory=spec['factory'], base_transform=None,
                exposure_sync=None, leave_one_fit_pose_out=loo, fit_count=len(train), holdout_count=len(held),
                stereo_rms_px=rms, baseline_mm=float(np.linalg.norm(T)*1000),
                fixed1_to_fixed2=dict(R=R.tolist(),t_m=T.ravel().tolist()),
                holdout_shape_rms_mm=float(np.sqrt(np.mean([r['board_shape_rms_mm']**2 for r in held]))),
                views=results)


def native_pairs(path, centers, lenses, r, t):
    """Evaluate unaveraged stereo snapshots separately from the static check."""
    records = [json.loads(l) for l in (path/'frames.jsonl').read_text().splitlines()]
    left, right = [[row for row in records if row['role']==role] for role in ROLES]
    ts = np.array([row['driver_timestamp_s'] for row in right])
    accepted, seen = [], set()
    for i, row in enumerate(left):
        j = int(np.argmin(abs(ts-row['driver_timestamp_s'])))
        dt = abs(ts[j]-row['driver_timestamp_s'])*1000
        if not dt <= 3 or j in seen:
            continue
        seen.add(j)
        points = []
        for record,(x,y) in zip((row,right[j]),centers):
            gray = cv2.imread(str(path/record['image']),0)
            x0,y0 = max(0,x-40),max(0,y-40)
            uv = detect(gray[y0:y+40,x0:x+40],(x-x0,y-y0))
            if uv is None:
                break
            points.append(uv+[x0,y0])
        if len(points)==2:
            accepted.append(dict(indices=[i,j], driver_delta_ms=float(dt),
                                 **validate(points,lenses,r,t)))
    return dict(attempted=len(seen), complete=len(accepted), pairs=accepted)


def check_captures(target, folders, centers, *, single_frames=False):
    """Keep validation independent: this path never fits or overwrites a transform."""
    import hashlib
    raw = target.read_bytes()
    saved = json.loads(raw)
    original = {(ROOT/r['directory']).resolve() for r in saved['views']}
    paths = [path.resolve() for path in folders]
    if not paths or len(set(paths)) != len(paths) or original.intersection(paths):
        raise ValueError('Use distinct new captures outside the calibration session')
    refs = json.loads((ROOT/saved['factory']).read_text())
    lenses = [optics(refs[name])[:2] for name in ROLES]
    pose = saved['fixed1_to_fixed2']
    r, t = np.array(pose['R']), np.array(pose['t_m']).reshape(3,1)

    def check(path):
        pairs = []
        entry = dict(directory=str(path.relative_to(ROOT) if path.is_relative_to(ROOT) else path))
        try:
            mean, meta = measure(path, centers, refs, samples=pairs)
            per_pair = [dict(indices=[i,j], frames_per_camera=windows, driver_delta_ms=dt,
                             **validate(uv,lenses,r,t)) for uv,dt,i,j,windows in pairs]
            check = dict(**entry, accepted=True, **meta, **validate(mean,lenses,r,t), pairs=per_pair)
            if single_frames:
                check['native'] = native_pairs(path,centers,lenses,r,t)
            return check
        except ValueError as exc:
            return dict(**entry, accepted=False, reason=str(exc))

    with ThreadPoolExecutor(max_workers=3) as pool:
        rows = list(pool.map(check,paths))
    valid = [row for row in rows if row['accepted']]
    pairs = [pair for row in valid for pair in row['pairs']]
    single = [pair for pair in pairs if pair['frames_per_camera']==[1,1]]

    def summary(group):
        if not group:
            return None
        def rms(key):
            return float(np.sqrt(np.mean([row[key]**2 for row in group])))
        spans = [row['span_100mm_mean_mm'] for row in group]
        return dict(count=len(group), board_shape_rms_mm=rms('board_shape_rms_mm'),
                    epipolar_rms_px=rms('epipolar_rms_px'),
                    mean_span_100mm_mm=float(np.mean(spans)), span_100mm_range_mm=[min(spans),max(spans)],
                    mean_span_70mm_mm=float(np.mean([row['span_70mm_mean_mm'] for row in group])),
                    axial_depth_range_m=[fn(row['center_fixed1_m'][2] for row in group) for fn in (min,max)])
    native = None
    if single_frames:
        full = [pair for row in valid for pair in row['native']['pairs']]
        native = dict(attempted=sum(row['native']['attempted'] for row in valid),
                      complete=len(full), roi_radius_px=40, metrics=summary(full))
    return dict(source='independent_static_board_check', frame_id=saved['frame_id'],
                calibration_sha256=hashlib.sha256(raw).hexdigest(), board=saved['board'],
                square_mm=saved['square_mm'], centers_px=centers, rejected=len(rows)-len(valid),
                capture_means=summary(valid), observations=summary(pairs), unaveraged_subset=summary(single),
                all_native_pairs=native,
                captures=rows)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('session',type=Path)
    parser.add_argument('--check',type=Path,nargs='+', help='Evaluate a new capture against the saved extrinsics only')
    parser.add_argument('--single-frames',action='store_true',help='Also evaluate individual raw pairs in the 80 px catch-region crop')
    parser.add_argument('--centers',type=int,nargs=4,metavar=('X1','Y1','X2','Y2'))
    args=parser.parse_args()
    cv2.setNumThreads(1)
    target=args.session.with_name('stereo_fit.json')
    if not args.check and (args.single_frames or args.centers):
        parser.error("Validation options require --check")
    if args.check:
        if not args.centers:
            parser.error('Supply --centers X1 Y1 X2 Y2 for the new pair')
        report=check_captures(target,args.check,[args.centers[:2],args.centers[2:]],single_frames=args.single_frames)
        print(json.dumps(report,indent=2,allow_nan=False))
        raise SystemExit(0 if report['capture_means'] else 2)
    result=run(args.session)
    target.write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    print(target,result['baseline_mm'],result['stereo_rms_px'],result['holdout_shape_rms_mm'])
