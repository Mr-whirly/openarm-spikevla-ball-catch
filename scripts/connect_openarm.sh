#!/usr/bin/env bash
# Open a user-authenticated SSH master on the direct cable. No password storage.
set -euo pipefail
umask 077
nic=enp131s0
peer=fe80::fc14:aa7:1715:411d
mac=ac:3a:e2:3d:d8:7d
socket="${XDG_RUNTIME_DIR:-/run/user/$(id -u)}/openarm-ssh"
if [[ "${1:-}" == --close ]]; then
    exec ssh -S "$socket" -O exit openarm-direct
fi
if ssh -S "$socket" -O check openarm-direct 2>/dev/null; then
    echo 'OpenArm SSH 会话已连接。'
    exit 0
fi
if [[ "$(nmcli -g GENERAL.CONNECTION dev show "$nic")" != OpenArm-direct ]]; then
    nmcli -w 12 connection up OpenArm-direct ifname "$nic"
fi
ping -6 -q -c 2 -w 4 "$peer%$nic" >/dev/null
if ! ip -6 neigh show to "$peer" dev "$nic" | grep -Fq "lladdr $mac "; then
    echo '直连设备的网卡与现场记录不符，请核对网线。' >&2
    exit 1
fi
user=${1:-}
if [[ -z "$user" ]]; then read -rp '工控机 SSH 用户名：' user; fi
[[ "$user" =~ ^[a-zA-Z_][a-zA-Z0-9_.-]*$ ]] || exit 2
echo "正在连接 $peer%$nic，请核对工控机主机指纹。仅在此终端输入登录密码。"
ssh -M -S "$socket" -fNT -o ConnectTimeout=6 -o ServerAliveInterval=5 -o ServerAliveCountMax=3 \
    -o ForwardAgent=no -o ClearAllForwardings=yes -o StrictHostKeyChecking=ask \
    -o HostKeyAlias=openarm-direct -l "$user" "$peer%$nic"
ssh -S "$socket" -O check openarm-direct
echo '已连接。工作台可复用本次 SSH 会话；退出时请运行 bash scripts/connect_openarm.sh --close。'
