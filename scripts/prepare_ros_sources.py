#!/usr/bin/env python3
"""Link reviewed sources into ros2_ws. No download, system install, CAN or motor I/O."""
from __future__ import annotations

import argparse
import json
import subprocess
from pathlib import Path

PROJECT = Path(__file__).resolve().parents[1]


def git(repo: Path, *args: str) -> str:
    return subprocess.check_output(
        ["git", "-C", str(repo), *args], text=True, stderr=subprocess.STDOUT
    ).strip()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true", help="Inspect only; create no links")
    args = parser.parse_args()
    pins = json.loads((PROJECT / "configs/source_pins.json").read_text())
    sources = {name: PROJECT / "sources" / name for name in ("openarm_ros2", "openarm_description")}
    errors = []
    for name, source in sources.items():
        if not (source / ".git").exists():
            errors.append(f"Missing Git checkout: {source}")
            continue
        actual = git(source, "rev-parse", "HEAD")
        if actual != pins[name]["commit"]:
            errors.append(f"{name}: HEAD {actual} differs from reviewed pin {pins[name]['commit']}")
        # A sparse snapshot is intentionally not presented as a complete build input.
        sparse = subprocess.run(
            ["git", "-C", str(source), "config", "--bool", "core.sparseCheckout"],
            capture_output=True, text=True, check=False,
        )
        if sparse.stdout.strip() == "true":
            errors.append(f"{name}: sparse checkout; first complete it explicitly with git -C '{source}' sparse-checkout disable")
        link = PROJECT / "ros2_ws" / "src" / name
        if link.is_symlink():
            if link.resolve() != source.resolve():
                errors.append(f"Refusing to replace a link pointing elsewhere: {link}")
        elif link.exists():
            errors.append(f"Refusing to overwrite existing path: {link}")
        print(f"{name}: {actual}")
    if errors:
        for error in errors:
            print(f"BLOCKED: {error}")
        return 2
    if args.check:
        print("Source pins and completeness checks passed; no links created.")
        return 0
    destination = PROJECT / "ros2_ws" / "src"
    destination.mkdir(parents=True, exist_ok=True)
    for name, source in sources.items():
        link = destination / name
        if not link.is_symlink():
            link.symlink_to(source, target_is_directory=True)
        print(f"Linked: {link} -> {source}")
    print("Only source links prepared. ROS dependencies, builds and hardware operation have not run.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
