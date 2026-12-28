"""Measure a stationary chessboard from unmodified fixed-camera captures.

Output is a board-frame diagnostic. A surveyed transform and independent checks
are required before any result can be used in base_footprint.
"""
import argparse
import json
from pathlib import Path
import sys

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "src"), str(ROOT / "sources/taucatch")]
from openarm_ball_catch.base_vision import Camera, triangulate

ROLES = ("fixed1", "fixed2")


def optics(data):
    """Cross-check OpenCV's forward projection against SDK rays over the full field."""
    import pyrealsense2 as rs
    k = np.array(data["K"], dtype=float)
    if data["model"] != "distortion.inverse_brown_conrady":
        raise ValueError("需要 D405 实测分辨率的出厂参数")
    intr = rs.intrinsics()
    intr.width, intr.height = data["size"]
    intr.fx, intr.fy = k[0, 0], k[1, 1]
    intr.ppx, intr.ppy = k[0, 2], k[1, 2]
    intr.model, intr.coeffs = rs.distortion.inverse_brown_conrady, data["coeffs"]
    pixels = np.array([(x, y) for x in np.linspace(0, intr.width-1, 36)
                       for y in np.linspace(0, intr.height-1, 22)])
    rays = np.array([rs.rs2_deproject_pixel_to_point(intr, p.tolist(), 1.) for p in pixels])
    dist = np.array(data["coeffs"], dtype=float)
    reproduced = cv2.projectPoints(rays, np.zeros(3), np.zeros(3), k, dist)[0].reshape(-1, 2)
    error = float(np.linalg.norm(pixels-reproduced, axis=1).max())
    if not np.isfinite(error) or error > .1:
        raise ValueError("SDK 光线与 OpenCV 畸变模型不一致")
    return k, dist, error


def find_board(image, shape):
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    flags = cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY
    ok, corners = cv2.findChessboardCornersSB(gray, shape, flags=flags)
    if not ok:
        raise ValueError("未找到完整棋盘格，请核对内角点数量、曝光与遮挡")
    grid = corners.reshape(shape[1], shape[0], 2)
    # For a frontal upright board, order from image top-left and check the labelled overlays.
    if grid[0, :, 1].mean() > grid[-1, :, 1].mean():
        grid = grid[::-1]
    if grid[:, 0, 0].mean() > grid[:, -1, 0].mean():
        grid = grid[:, ::-1]
    return np.ascontiguousarray(grid.reshape(-1, 2), dtype=np.float64)


def estimate(points, pixels, k, dist):
    ok, rv, tv = cv2.solvePnP(points, pixels, k, dist, flags=cv2.SOLVEPNP_IPPE)
    if not ok:
        raise ValueError("无法解算棋盘格位姿")
    rv, tv = cv2.solvePnPRefineLM(points, pixels, k, dist, rv, tv)
    rotation = cv2.Rodrigues(rv)[0]
    if np.any((points @ rotation.T + tv.ravel())[:, 2] <= 0):
        raise ValueError("角点位于相机后方")
    uv = cv2.projectPoints(points, rv, tv, k, dist)[0].reshape(-1, 2)
    err = np.linalg.norm(uv-pixels, axis=1)
    if not np.isfinite(err).all():
        raise ValueError("重投影异常")
    return rotation, tv.ravel(), float(np.sqrt(np.mean(err**2)))


def solve(folder, shape, square_mm, factory):
    if min(shape) < 3 or not np.isfinite(square_mm) or square_mm <= 0:
        raise ValueError("请提供有效的内角点数与格长")
    rows = [json.loads(line) for line in (folder / "frames.jsonl").read_text().splitlines()]
    frames = {role: [r for r in rows if r["role"] == role] for role in ROLES}
    if not all(frames.values()):
        raise ValueError("两台相机都需要有原图")
    first = frames["fixed1"][len(frames["fixed1"]) // 2]
    second = min(frames["fixed2"], key=lambda r: abs(r["received_monotonic_ns"]-first["received_monotonic_ns"]))
    points = np.zeros((shape[0]*shape[1], 3))
    points[:, :2] = np.mgrid[:shape[0], :shape[1]].T.reshape(-1, 2) * square_mm / 1000
    result = dict(frame_id="stationary_chessboard", source="diagnostic", inner_corners=shape,
                  square_mm=square_mm, cameras={}, capture=str(folder))
    cameras, detections = [], []
    for role, row in zip(ROLES, (first, second)):
        ref = factory[role]
        if row["device"] != ref["device"] or [row["width"],row["height"]] != ref["size"]:
            raise ValueError(f"{role} 设备或分辨率不匹配")
        image = cv2.imread(str(folder / row["image"]))
        if image is None or list(image.shape[1::-1]) != ref["size"]:
            raise ValueError(f"{role} 无法读取标定图像")
        try:
            uv = find_board(image, shape)
        except ValueError as exc:
            raise ValueError(f"{role} {exc}") from exc
        k, dist, sdk_error = optics(ref)
        rotation, translation, rms = estimate(points, uv, k, dist)
        cfg = dict(device=row["device"], size=ref["size"], K=k.tolist(), dist=dist.tolist(),
                   R=rotation.tolist(), t=translation.tolist(), projection_rms_px=rms,
                   sdk_projection_max_px=sdk_error, image=row["image"])
        result["cameras"][role] = cfg
        cameras.append(Camera.from_dict(cfg))
        detections.append(uv)
        cv2.drawChessboardCorners(image, shape, uv.astype(np.float32).reshape(-1, 1, 2), True)
        for index, label in [(0, "O"), (shape[0]-1, "X"), (-shape[0], "Y")]:
            cv2.putText(image, label, tuple(np.rint(uv[index]).astype(int)), cv2.FONT_HERSHEY_SIMPLEX,
                        .65, (0, 240, 255), 2)
        if not cv2.imwrite(str(folder / (role + "_corners.png")), image):
            raise OSError("无法保存标定检查图")
    reconstructed = [triangulate(cameras, pair) for pair in zip(*detections)]
    if any(x is None for x in reconstructed):
        raise ValueError("角点三角化失败，请核对两个视角中的 O、X、Y 方向")
    r1, r2 = (c.R for c in cameras)
    t1, t2 = (c.t for c in cameras)
    result["fixed1_to_fixed2"] = dict(R=(r2@r1.T).tolist(), t=(t2-r2@r1.T@t1).tolist())
    result["board_fit_rms_mm"] = float(np.sqrt(np.mean(np.sum((np.array(reconstructed)-points)**2, axis=1)))*1000)
    return result


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("capture", type=Path)
    cli.add_argument("--corners", type=int, nargs=2, required=True, metavar=("COLS", "ROWS"))
    cli.add_argument("--square-mm", type=float, required=True)
    cli.add_argument("--factory", type=Path, default=ROOT/"reports/d405_factory_20261222.json")
    args = cli.parse_args()
    try:
        report = solve(args.capture, tuple(args.corners), args.square_mm, json.loads(args.factory.read_text()))
        path = args.capture / "board_fit.json"
        path.write_text(json.dumps(report, indent=2, allow_nan=False)+"\n")
        print(path, report["board_fit_rms_mm"], "mm")
    except (OSError, KeyError, ValueError, cv2.error) as exc:
        cli.exit(2, f"标定失败：{exc}\n")
