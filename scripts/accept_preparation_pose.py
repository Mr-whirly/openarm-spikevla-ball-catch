#!/usr/bin/env python3
"""Promote a disabled read-only pose observation to the Base preparation config.

This only writes JSON. It never opens CAN, enables a motor, or sends a motion command.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("observation", type=Path)
    parser.add_argument("--output", type=Path, default=Path("configs/catch_preparation.json"))
    parser.add_argument("--calibration-id", default="现场失能姿态观测-20261224")
    args = parser.parse_args()
    data = json.loads(args.observation.read_text())
    for side in ("left", "right"):
        pose = data.get(f"{side}_q_rad")
        if not isinstance(pose, list) or len(pose) != 7 or not all(isinstance(v, (int, float)) for v in pose):
            raise SystemExit(f"{side}_q_rad 无效")
        statuses = data.get("status", {}).get(side, [])[:8]
        if len(statuses) != 8 or any(status != "DISABLED" for status in statuses):
            raise SystemExit(f"{side} 存在非 DISABLED 电机，拒绝写入")
    out = {
        "source": "physical_disabled_pose",
        "calibration_id": args.calibration_id,
        "left_q_rad": data["left_q_rad"],
        "right_q_rad": data["right_q_rad"],
        "hold_s": 0.5,
        "notes": "由失能状态只读反馈接收，未发送运动指令。启用前仍需核对机械空间与球路。",
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(out, ensure_ascii=False, indent=2) + "\n")
    print(args.output)


if __name__ == "__main__":
    main()
