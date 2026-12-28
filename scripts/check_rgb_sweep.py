"""Validate one phone-light sweep before counting it for stereo timing."""
from __future__ import annotations
import json
from pathlib import Path
import cv2
import numpy as np
from scipy.interpolate import CubicSpline
from scipy.optimize import least_squares
from calibrate_fixed_pair import optics
from calibrate_rgb_time import angle, light_center, time_axis

ROOT = Path(__file__).resolve().parents[1]


def check(folder: Path, roi=None) -> dict:
    rows = [json.loads(x) for x in (folder / "frames.jsonl").read_text().splitlines()]
    refs = json.loads((ROOT / "reports/d405_factory_20261222.json").read_text())
    stereo = json.loads((ROOT / "data/processed/stereo_20261222/stereo_fit.json").read_text())
    R = np.array(stereo["fixed1_to_fixed2"]["R"], dtype=float)
    T = np.array(stereo["fixed1_to_fixed2"]["t_m"], dtype=float)
    roi = roi or {"fixed1": [0, 0, 848, 480], "fixed2": [0, 0, 848, 480]}
    result = {"ok": False, "folder": str(folder.relative_to(ROOT)), "roles": {}, "errors": []}
    angles = {}
    for role in ("fixed1", "fixed2"):
        samples = [r for r in rows if r["role"] == role]
        x0, y0, x1, y1 = roi[role]
        valid = []
        for row in samples:
            image = cv2.imread(str(folder / row["image"]), cv2.IMREAD_GRAYSCALE)
            point = light_center(image[y0:y1, x0:x1], allow_ambiguous=True) if image is not None else None
            if point is not None:
                valid.append((float(row["driver_timestamp_s"]), [point[0] + x0, point[1] + y0]))
        coverage = len(valid) / max(1, len(samples))
        times = np.array([v[0] for v in valid], dtype=float)
        role_result = {"frames": len(samples), "detected": len(valid), "coverage": coverage}
        if len(valid) >= 3:
            gaps = np.diff(times)
            role_result["max_gap_s"] = float(gaps.max())
            k, dist, _ = optics(refs[role])
            uv = np.array([v[1] for v in valid], dtype=float)
            a = angle(uv, role, (k, dist), R, T)
            angles[role] = (times, a)
            role_result["angle_range_mrad"] = float(np.ptp(a))
            role_result["direction_reversals"] = int(np.count_nonzero(np.diff(a)[:-1] * np.diff(a)[1:] < 0))
        result["roles"][role] = role_result
        if coverage < .9:
            result["errors"].append(f"{role} 亮斑覆盖率 {coverage:.0%}，需要两路都看清闪光灯")
        elif len(valid) >= 3 and role_result["max_gap_s"] > .05:
            result["errors"].append(f"{role} 存在超过 50 ms 的亮斑丢失")
        elif len(valid) >= 3 and role_result["angle_range_mrad"] < 30:
            result["errors"].append(f"{role} 横向运动范围不足，请扩大左右距离")
        elif len(valid) >= 3 and role_result["direction_reversals"] < 1:
            result["errors"].append(f"{role} 没有检测到返回动作，请完成左→右→左")
    if set(angles) == {"fixed1", "fixed2"}:
        # A simple pre-check for opposite camera timing. Full fit still performs
        # the robust optimization and independent holdout validation.
        result["paired_duration_s"] = float(min(np.ptp(v[0]) for v in angles.values()))
        a, x = angles["fixed1"]; b, y = angles["fixed2"]
        a, b = time_axis(a), time_axis(b)
        keep = (a > b[0] + .03) & (a < b[-1] - .03)
        aa, xx = a[keep], x[keep]
        if len(aa) < 60:
            result["errors"].append("两路有效重叠轨迹不足 60 帧")
        else:
            spline = CubicSpline(b, y)
            speed = spline(aa, 1)
            if np.count_nonzero(speed > 25) < 8 or np.count_nonzero(speed < -25) < 8:
                result["errors"].append("扫掠没有形成足够的往返速度，请更快完成左→右→左")
            else:
                def residual(z):
                    return xx - spline(aa - z[0] * .001) - z[1]
                fit = least_squares(residual, [0, 0], bounds=([-25, -10], [25, 10]),
                                    loss="soft_l1", f_scale=.45)
                p95 = float(np.percentile(abs(fit.fun), 95))
                result["pair_fit"] = {"correction_ms": float(fit.x[0]), "residual_p95_mrad": p95}
                if not fit.success or abs(fit.x[0]) >= 24.9 or p95 > 2:
                    result["errors"].append("两路亮斑轨迹不一致，请保持手机在共同视野内同步移动")
    result["ok"] = not result["errors"]
    return result


if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument("folder", type=Path)
    args = parser.parse_args()
    print(json.dumps(check(args.folder.resolve()), ensure_ascii=False, indent=2))
