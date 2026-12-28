#!/usr/bin/env bash
# OpenEB 5.3.0 camera runtime only. Checksums are pinned from Prophesee's signed Jammy amd64 index.
set -euo pipefail
cd "$(dirname "$0")/.."
source /etc/os-release
[[ "$ID" == ubuntu && "$VERSION_ID" == 22.04 && "$(dpkg --print-architecture)" == amd64 ]] || {
  echo "Requires Ubuntu 22.04 amd64" >&2; exit 1;
}
.venv/bin/python -c 'import sys; assert sys.version_info[:2] == (3, 10), "requires workbench Python 3.10"'
dest=.venv/opt/openeb-5.3.0
if [[ ! -d "$dest" ]]; then
  mkdir -p .venv/opt
  stage=$(mktemp -d .venv/opt/openeb-stage.XXXXXXXX)
  trap 'rm -rf -- "$stage"' EXIT
  url=https://propheseeai.jfrog.io/artifactory/api/download/openeb-debian/pool/v5.3.0/jammy
  while read -r hash package; do
    archive="$stage/$package.deb"
    curl -fsSL --retry 2 "$url/$package-5.3.0.deb" -o "$archive"
    echo "$hash  $archive" | sha256sum -c -
    dpkg-deb -x "$archive" "$stage/runtime"
  done <<'PACKAGES'
25b98f46b5b34375c3d2f68936e741e14108f1034eda4a84871f599f56d618da metavision-hal-lib
92e04b48fbf0419df4f0a0d0ce8ddd0a959c51a3ad2439983abf4f79fb3ab242 metavision-hal-prophesee-hw-layer-lib
991666438ab59be286504c0dc682debf9d49aea5f6adc7e69a713fed26275ae2 metavision-hal-prophesee-plugins
cf4d1fdcf92bf1642c140c8e528e2899711fcd4d9746078031d51ff64e610b97 metavision-hal-python3.10
9f9a3b4515831805a2cdb8df8413c0f05a0c86de3aa28cf406ae95283fa6bf06 metavision-openeb-license
0c7764625a4a590e74584d35b25d529d9e90226434eea31ce6dbfc35798cab82 metavision-sdk-base-lib
f89b91637cd601e73c5cc209b6aa95deaa6c133711f284cef0ca5fb43efd26ad metavision-sdk-base-python3.10
PACKAGES
  mv -T "$stage/runtime" "$dest"
fi
PYTHONPATH=scripts .venv/bin/python -c 'from experiment_cameras import load_event_hal; print("OpenEB HAL ready. Local devices:", load_event_hal().list_local())'
