"""Fetch released B601 model for offline checks, with revision and hash checks.

These weights are not an OpenArm policy. No simulator or hardware is launched.
"""
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import urllib.request

ROOT = Path(__file__).resolve().parents[1]
REVISION = "b2ef411feec2cb960af622f7a13b205c478bbf41"
MODEL_SHA256 = "4cc1b3156509900a5fd9eb5835b20039062fea3134e492096e32ad64e13e6c98"
CONFIG_GIT_BLOB = "0c2f286a4b959595ab445218109f27d31995511e"


def main():
    subprocess.run([sys.executable, str(ROOT / "sources/taucatch/tools/fetch_spikevla_deps.py")], check=True)
    target = ROOT / "weights/spikevla-b601-release"
    target.mkdir(parents=True, exist_ok=True)
    manifest = {"repository": "https://huggingface.co/Minko030/taucatch", "revision": REVISION,
                "scope": "upstream B601 release for offline inference, not OpenArm deployment", "files": {}}
    for name in ("config.json", "model.safetensors"):
        destination = target / name
        if not destination.exists():
            url = f"https://huggingface.co/Minko030/taucatch/resolve/{REVISION}/{name}"
            partial = destination.with_suffix(destination.suffix + ".part")
            with urllib.request.urlopen(url, timeout=120) as response, partial.open("wb") as output:
                while block := response.read(1024 * 1024):
                    output.write(block)
            data = partial.read_bytes()
        else:
            partial = None
            data = destination.read_bytes()
        sha256 = hashlib.sha256(data).hexdigest()
        git_blob = hashlib.sha1(f"blob {len(data)}\0".encode() + data).hexdigest()
        valid = sha256 == MODEL_SHA256 if name.endswith("safetensors") else git_blob == CONFIG_GIT_BLOB
        if not valid:
            raise RuntimeError(f"checksum mismatch for {name}")
        if partial:
            partial.replace(destination)
        manifest["files"][name] = {"sha256": sha256, "bytes": len(data)}
        print(f"Verified {name}: {len(data)} bytes", flush=True)
    report = ROOT / "reports/model_manifest.json"
    report.parent.mkdir(parents=True, exist_ok=True)
    report.write_text(json.dumps(manifest, indent=2) + "\n")


if __name__ == "__main__":
    main()
