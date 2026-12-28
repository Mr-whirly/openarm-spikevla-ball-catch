"""Read-only host/package inventory. No CAN access and no motor activation."""
import argparse
from datetime import datetime, timezone
import importlib.metadata as metadata
import importlib.util
import json
from pathlib import Path
import platform
import shutil
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
PACKAGES = ("numpy", "scipy", "mujoco", "torch", "torchvision", "timm", "transformers",
            "einops", "safetensors", "huggingface_hub", "spikingjelly", "opencv-python",
            "PyOpenGL", "Pillow", "matplotlib", "PyYAML")


def command(args):
    try:
        result = subprocess.run(args, capture_output=True, text=True, timeout=15)
        return {"returncode": result.returncode, "stdout": result.stdout.strip(),
                "stderr": result.stderr.strip()}
    except (OSError, subprocess.TimeoutExpired) as error:
        return {"error": str(error)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=ROOT / "reports/environment.json")
    args = parser.parse_args()
    result = {"recorded_utc": datetime.now(timezone.utc).isoformat(),
              "scope": "local environment check; no hardware connection or motion",
              "python": sys.version, "executable": sys.executable,
              "platform": platform.platform(), "packages": {},
              "tools": {name: shutil.which(name) for name in ("ros2", "colcon", "rosdep", "nvidia-smi")},
              "gpu_driver": command(["nvidia-smi", "--query-gpu=name,driver_version,memory.total", "--format=csv,noheader"]),
              "sources": {}}
    for name in PACKAGES:
        try:
            result["packages"][name] = metadata.version(name)
        except metadata.PackageNotFoundError:
            result["packages"][name] = None
    for path in sorted((ROOT / "sources").iterdir()):
        if (path / ".git").exists():
            result["sources"][path.name] = command(["git", "-C", str(path), "rev-parse", "HEAD"])
    if importlib.util.find_spec("torch"):
        import torch
        cuda = {"available": torch.cuda.is_available(), "torch_cuda": torch.version.cuda}
        if cuda["available"]:
            device = torch.cuda.current_device()
            cuda.update(name=torch.cuda.get_device_name(device), capability=torch.cuda.get_device_capability(device))
            try:
                x = torch.arange(32, dtype=torch.float32, device="cuda")
                cuda["tensor_smoke_sum"] = float((x * x).sum().cpu())
            except Exception as error:
                cuda["tensor_smoke_error"] = repr(error)
        result["cuda"] = cuda
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n")
    print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
