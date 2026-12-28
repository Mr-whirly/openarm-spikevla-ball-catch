"""Run the RGB Base in MuJoCo or shadow-replay previously calibrated camera pairs."""
import argparse
import json
import os
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT/"src"), str(ROOT/"sources/taucatch")]
os.environ.setdefault("MUJOCO_GL", "egl")
os.environ.setdefault("PYOPENGL_PLATFORM", "egl")


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    mode = ap.add_mutually_exclusive_group(required=True)
    mode.add_argument("--demo", action="store_true", help="Rendered stereo and gravity/contact simulation")
    mode.add_argument("--replay", type=Path, help="Timestamped stereo image pairs (JSONL)")
    ap.add_argument("--calibration", type=Path, help="Base-to-camera extrinsics, intrinsics and shadow intercept settings")
    ap.add_argument("--export", type=Path, help="With --demo, export synchronized simulated frames in a new directory")
    args = ap.parse_args()
    if args.replay and args.export:
        ap.error("--export requires --demo")
    if args.demo and args.calibration:
        ap.error("Use --calibration only with --replay")
    if args.demo:
        from openarm_ball_catch.base_sim import run_demo
        result = run_demo(args.export, ROOT/"assets/r680_v2_visual.zip")
    else:
        if not args.calibration:
            ap.error("--replay requires --calibration")
        from openarm_ball_catch.base_replay import run_replay
        result = run_replay(args.replay,args.calibration, ROOT/"assets/r680_v2_visual.zip")
    print(json.dumps(result, ensure_ascii=False, allow_nan=False))


if __name__ == "__main__":
    main()
