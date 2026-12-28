"""Restore pinned review sources without overwriting an existing checkout.

Default: TauCatch only, for the offline environment. --all includes official
OpenArm sources. The description checkout remains sparse until ROS preparation.
"""
import argparse
import json
from pathlib import Path
import subprocess

ROOT = Path(__file__).resolve().parents[1]


def git(*args):
    return subprocess.check_output(["git", *map(str, args)], text=True).strip()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--all", action="store_true")
    args = parser.parse_args()
    pins = json.loads((ROOT / "configs/source_pins.json").read_text())
    for name, pin in pins.items():
        if not args.all and name != "taucatch":
            continue
        destination = ROOT / "sources" / name
        if destination.exists():
            if not (destination / ".git").exists():
                raise RuntimeError(f"Existing non-Git directory: {destination}")
            actual = git("-C", destination, "rev-parse", "HEAD")
            changes = git("-C", destination, "status", "--porcelain", "--untracked-files=no")
            if actual != pin["commit"] or changes:
                raise RuntimeError(f"Existing {name} differs from clean pin; preserve and inspect it manually")
        else:
            destination.parent.mkdir(parents=True, exist_ok=True)
            git("init", destination)
            git("-C", destination, "remote", "add", "origin", pin["url"])
            git("-C", destination, "fetch", "--depth=1", "origin", pin["commit"])
            if pin.get("sparse_paths"):
                git("-C", destination, "sparse-checkout", "init", "--cone")
                git("-C", destination, "sparse-checkout", "set", *pin["sparse_paths"])
            git("-C", destination, "checkout", "--detach", pin["commit"])
        print(f"Verified {name}: {pin['commit']}")


if __name__ == "__main__":
    main()
