#!/usr/bin/env bash
# Run on the operator laptop. Only reuse the direct, previously authenticated master.
set -euo pipefail
cd -- "$(dirname -- "$0")/.."
mode=${1:-audit}
case "$mode" in audit|handoff|grip) ;; *) echo 'Use audit, handoff or grip' >&2; exit 2 ;; esac
ssh_args=(-S "${XDG_RUNTIME_DIR:-/run/user/$(id -u)}/openarm-ssh" -o BatchMode=yes -o ProxyCommand=false -o ForwardAgent=no openarm-direct)
remote='.local/share/openarm-ball-catch'
tar -cf - -C scripts jetson_right.py read_motor_status.py gripper_control.py -C ../configs jetson_v5.json |
  ssh -T "${ssh_args[@]}" "set -eu; umask 077; mkdir -p $remote; cd $remote; tar xf -"
if [[ "$mode" == audit ]]; then
  exec ssh -T "${ssh_args[@]}" "cd $remote && python3 jetson_right.py audit"
fi
# sudo only manages the existing system service. Never run project Python as root.
remote_cmd=$(cat <<'REMOTE'
set -euo pipefail
cd ~/.local/share/openarm-ball-catch
unit=luxi-openarm-monitor.service
systemctl is-active --quiet "$unit"
[[ $(systemctl show -p ActiveState --value luxi-robot.service) == inactive ]]
if sudo -n -v 2>/dev/null; then
  echo "管理员认证仍有效，不需要输入密码。"
else
  sudo -v -p 'Jetson sudo 密码（输入隐藏）: '
fi
snapshot=$(python3 jetson_right.py audit)
if [[ $1 == grip ]]; then
  token=V5; mid=8
  q=$(python3 -c 'import sys,json;import jetson_right as r
a=json.load(sys.stdin); i=int(sys.argv[1]); qs=a["q_rad"]["can2"]
target=r.plan(i,qs,a,json.load(open("jetson_v5.json")))
print("can2 ID%d: %.5f -> %.5f rad"%(i,qs[i-1],target),file=sys.stderr)
print(qs[i-1])' "$mid" <<<"$snapshot")
  echo "一次空载点动。确认支撑稳固、手已撤开、急停可及，输入 $token 回车执行，直接回车取消。"
  echo "此处只收大写英文 $token ，输入隐藏，不要输入密码。"
  if ! read -rst 60 confirm; then echo "确认超时或终端已断开，未使能。" >&2; exit 3; fi
  if [[ -z $confirm ]]; then echo "已取消，未使能。"; exit 2; fi
  if [[ $confirm != "$token" ]]; then echo "输入与 $token 不匹配，未使能。请核对大小写及输入法。" >&2; exit 4; fi
  export OPENARM_START="$q" OPENARM_CONFIRMED="$(date +%s)"
  python3 jetson_right.py audit >/dev/null
fi
restore() {
  if [[ $(systemctl show -p ActiveState --value luxi-robot.service) == inactive ]]; then
    sudo -n systemctl start "$unit" && systemctl is-active "$unit" || echo 'CHECK MONITOR SERVICE' >&2
  else
    echo 'Other controller active. Check hardware!' >&2
  fi
}
trap restore EXIT
trap 'exit 130' INT TERM HUP
sudo -n systemctl stop "$unit"
umask 077
case "$1" in
    grip) export OPENARM_ONESHOT=8 ;;
esac
python3 jetson_right.py "$1" 2> >(tee "$1.error" >&2) > "$1.latest.json"
python3 -c 'import sys,json
a=json.load(open(sys.argv[1]))
print({k:v for k,v in a.items() if k not in ("motors","trajectory_t_q_v_tau")})' "$1.latest.json"
REMOTE
)
printf -v command 'bash -c %q -- %q' "$remote_cmd" "$mode"
ssh -tt "${ssh_args[@]}" "$command"
