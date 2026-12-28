"""Install the checksum-pinned uv executable into this workspace only."""
import hashlib
import io
from pathlib import Path
import tarfile
import urllib.request

ROOT = Path(__file__).resolve().parents[1]
URL = "https://github.com/astral-sh/uv/releases/download/0.13.8/uv-x86_64-unknown-linux-gnu.tar.gz"
SHA256 = "5acfd9177cfecf0bf87578f059728215ccc884388988f55f7a65041b57387d91"


def main():
    with urllib.request.urlopen(URL, timeout=120) as response:
        data = response.read()
    if hashlib.sha256(data).hexdigest() != SHA256:
        raise RuntimeError("uv archive checksum mismatch")
    target = ROOT / ".tools/uv"
    target.parent.mkdir(exist_ok=True)
    with tarfile.open(fileobj=io.BytesIO(data)) as archive:
        member = archive.getmember("uv-x86_64-unknown-linux-gnu/uv")
        target.write_bytes(archive.extractfile(member).read())
    target.chmod(0o755)
    print(target)


if __name__ == "__main__":
    main()
