#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
SOCKET="${XDG_RUNTIME_DIR:-/run/user/$(id -u)}/openarm-ssh"
SSH=(ssh -T -S "$SOCKET" -o BatchMode=yes -o ProxyCommand=false openarm-direct)
"${SSH[@]}" 'mkdir -p ~/.local/share/openarm-ball-catch'
tar -C "$ROOT/scripts" -cf - jetson_base_worker.py | "${SSH[@]}" 'cd ~/.local/share/openarm-ball-catch && tar xf - && python3 -m py_compile jetson_base_worker.py && sha256sum jetson_base_worker.py'
