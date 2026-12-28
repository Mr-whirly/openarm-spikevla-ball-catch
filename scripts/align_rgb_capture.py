"""Index recorded frames on the fixed1 clock. No hardware calls or exposure-time claims."""
import argparse
import json
from pathlib import Path
import sys
import time
import urllib.request

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src'))
from openarm_ball_catch.stereo_time import ROLES, check_identity, time_axis


def build_index(rows, profile):
    streams = {role:[] for role in ROLES}
    for row in rows:
        role = row['role']
        check_identity(profile,role,row)
        streams[role].append(row)
    correction = float(profile['correction_s'])
    if not np.isfinite(correction) or abs(correction) >= .025:
        raise ValueError('Invalid relative correction')
    a,b = [time_axis([row['driver_timestamp_s'] for row in streams[role]]) for role in ROLES]
    b = b + correction
    out, used = [], set()
    nearest_ms = []
    for i, k in enumerate(np.searchsorted(b,a)):
        j = max(int(k)-1,0)
        k = min(int(k),len(b)-1)
        close = j if abs(b[j]-a[i])<=abs(b[k]-a[i]) else k
        gap = float(b[close]-a[i])
        nearest_ms.append(abs(gap)*1000)
        item = dict(fixed1=streams['fixed1'][i]['image'], reference_s=float(a[i]),
                    near_fixed2=None, delta_ms=gap*1000, bracket=None)
        if abs(gap)<=.003 and close not in used:
            item['near_fixed2'] = streams['fixed2'][close]['image']
            used.add(close)
        # Interpolate positions only when both detections exist, never blend images.
        if b[j]<=a[i]<=b[k] and 0 < b[k]-b[j] <= .015:
            item['bracket'] = dict(images=[streams['fixed2'][idx]['image'] for idx in (j,k)],
                                   second_weight=float((a[i]-b[j])/(b[k]-b[j])))
        out.append(item)
    summary = dict(frames=[len(a),len(b)], nearest_within_3ms=len(used),
                   bracketed=sum(row['bracket'] is not None for row in out),
                   nearest_p95_ms=float(np.percentile(nearest_ms,95)))
    return dict(mode='relative_only', motion_ready=False, correction_s=correction, streams=profile['streams'],
                summary=summary, observations=out)


def save_index(folder, profile):
    source = folder.resolve()
    if source.parent != (ROOT/'data/raw/calibration').resolve() or not source.name.startswith('stereo-'):
        raise ValueError('Expected workbench stereo recording')
    if json.loads((source/'capture.json').read_text())['phase'] != 'complete':
        raise ValueError('Expected a complete recording')
    record = build_index([json.loads(s) for s in (source/'frames.jsonl').read_text().splitlines()],profile)
    record['directory'] = str(source.relative_to(ROOT))
    target = ROOT/'data/processed/relative_rgb'/(source.name+'.json')
    target.parent.mkdir(parents=True,exist_ok=True)
    tmp = target.with_suffix('.tmp')
    tmp.write_text(json.dumps(record,allow_nan=False)+'\n')
    tmp.replace(target)
    print(target.name,record['summary'],flush=True)


def watch(port, profile):
    """Exit on reconnect, changed settings or server shutdown. Only local GET requests."""
    previous = None
    while True:
        with urllib.request.urlopen(f'http://127.0.0.1:{port}/api/state',timeout=4) as response:
            state = json.load(response)
        for role in ROLES:
            check_identity(profile,role,state['cameras'][role])
        status = state['calibration_capture']
        if status['phase']=='complete' and status.get('directory') != previous:
            try:
                save_index(ROOT/status['directory'],profile)
            except (ValueError, OSError) as exc:
                print('Skipped recording:',exc,flush=True)
            previous = status['directory']
        time.sleep(.5)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folders', type=Path, nargs='*')
    parser.add_argument('--watch',type=int,metavar='LOCAL_PORT')
    parser.add_argument('--profile',type=Path,default=ROOT/'ui/rgb_time.json')
    args = parser.parse_args()
    if not args.folders and not args.watch:
        parser.error('Provide recording folders or --watch LOCAL_PORT')
    profile = json.loads(args.profile.read_text())
    for folder in args.folders:
        save_index(folder,profile)
    if args.watch:
        try:
            watch(args.watch,profile)
        except (KeyboardInterrupt, OSError, ValueError) as exc:
            print('Relative RGB session ended:',exc)
