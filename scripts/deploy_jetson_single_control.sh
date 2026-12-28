#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "$0")/.."
socket="${XDG_RUNTIME_DIR:-/run/user/$(id -u)}/openarm-ssh"
ssh=(ssh -T -S "$socket" -o BatchMode=yes -o ProxyCommand=false -o ForwardAgent=no openarm-direct)
"${ssh[@]}" "umask 077; mkdir -p ~/.local/share/openarm-ball-catch"
tar -C scripts -cf - jetson_can2_worker.py | "${ssh[@]}" 'cd ~/.local/share/openarm-ball-catch && tar xf - && python3 -m py_compile jetson_can2_worker.py && sha256sum jetson_can2_worker.py'
