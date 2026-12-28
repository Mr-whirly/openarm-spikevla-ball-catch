"""Fit V4L2-buffer to host-monotonic exposure maps from independently timed optical triggers.

CSV header: role,stream_id,boot_id,driver_timestamp_s,exposure_monotonic_s,split
split is fit or check. Each row matches a measured exposure to one physical trigger.
Choose validity and uncertainty from a repeated drift/latency measurement of the rig.
"""
import argparse
import csv
import json
import math
from pathlib import Path
import time

import numpy as np

from experiment_cameras import BOOT_ID


def fit(rows, valid_until, max_error, reference_error):
    now = time.monotonic()
    limits = (valid_until,max_error,reference_error)
    if not all(math.isfinite(v) for v in limits) or valid_until <= now or not 0 < reference_error < max_error:
        raise ValueError("Provide a future expiry and a measured bound larger than the trigger reference error")
    if set(row["role"] for row in rows) != {"fixed1","fixed2"}:
        raise ValueError("Expected fixed1 and fixed2 triggers")
    out = {"boot_id":BOOT_ID,"valid_until_monotonic_s":valid_until}
    for role in ("fixed1","fixed2"):
        records = [row for row in rows if row["role"]==role]
        sessions = {r["stream_id"] for r in records}
        if any(r["boot_id"]!=BOOT_ID for r in records) or len(sessions)!=1 or not next(iter(sessions)):
            raise ValueError(f"{role} records must belong to one current capture stream and boot")
        if {r["split"] for r in records} != {"fit","check"}:
            raise ValueError(f"{role} requires independent fit/check records")
        samples = np.array([[float(r["driver_timestamp_s"]),float(r["exposure_monotonic_s"])] for r in records])
        if (not np.isfinite(samples).all() or np.any(samples <= 0) or
                np.any(np.diff(samples[np.argsort(samples[:,0])],axis=0) <= 0) or
                np.max(samples[:,1]) > now):
            raise ValueError(f"{role} timestamps must be distinct, increasing physical measurements")
        train = samples[[r["split"]=="fit" for r in records]]
        if len(train)<2:
            raise ValueError(f"{role} requires at least two fitting triggers")
        driver, host = train.mean(axis=0)
        dx = train[:,0]-driver
        rate = float(dx @ (train[:,1]-host) / (dx @ dx))
        residual = np.max(np.abs(host+(samples[:,0]-driver)*rate-samples[:,1]))
        if rate <= 0 or residual+reference_error > max_error:
            raise ValueError(f"{role} timestamp fit and reference uncertainty exceed bound; max residual {residual:.6g} s")
        out[role] = dict(stream_id=next(iter(sessions)), driver_anchor_s=float(driver),
                         exposure_monotonic_anchor_s=float(host), rate=rate, max_error_s=max_error)
    return out


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("matches", type=Path)
    parser.add_argument("--valid-until-monotonic-s",required=True,type=float)
    parser.add_argument("--max-error-s",required=True,type=float,help="measured per-camera bound over intended operating interval")
    parser.add_argument("--reference-error-s",required=True,type=float,help="measured uncertainty of the trigger-to-exposure reference")
    args=parser.parse_args()
    try:
        with args.matches.open(newline="") as f:
            result=fit(list(csv.DictReader(f)), args.valid_until_monotonic_s, args.max_error_s, args.reference_error_s)
        print(json.dumps(result,indent=2,allow_nan=False))
    except (OSError,TypeError,KeyError,ValueError) as exc:
        parser.exit(2,f"Clock calibration rejected: {exc}\n")
