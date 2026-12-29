#!/usr/bin/env bash
# Operator-only fallback for the single approved service generation. No general-purpose sudo path.
set -euo pipefail
test "$#" = 0
test -t 0 && test -t 1 || { echo '仅能在现场交互终端运行。' >&2; exit 2; }
here="$(cd -- "$(dirname -- "$0")" && pwd -P)"
root="$(cd -- "$here/../../../.." && pwd -P)"
cd "$root"
master="$root/data/hardware/put_cup-20261217/cache/ssh/g1-observe"
lock="$root/data/hardware/put_cup-20261217/metatron/operator.lock"
test -f "$lock" && ! test -L "$lock" && test -S "$master" && ! test -L "$master" || exit 2
/usr/bin/python3 -IB -c 'import sys; sys.path.insert(0, sys.argv[1]); import field_read; field_read.wire()' "$here"
echo '确认双手仍空载，无人或物在手指活动范围，无其他控制器输出。服务启动可能使手指动作，右手回报会短暂停止。'
echo '只在机载 sudo 提示输入密码，不要粘贴到聊天。服务一旦换过进程，这条命令拒绝再次重启。'
exec /usr/bin/flock -n -E 20 "$lock" /usr/bin/ssh -tt -B enp130s0 -S "$master" \
  -o BatchMode=yes -o ControlMaster=no -o ProxyCommand=/bin/false -o PermitLocalCommand=no \
  -o ClearAllForwardings=yes -o ForwardAgent=no -o StrictHostKeyChecking=yes -o UpdateHostKeys=no \
  unitree@192.168.123.164 '
    set -eu
    unit=brainco_hand.service
    if test "$(systemctl show -p MainPID --value "$unit")" != 2560 ||
       test "$(systemctl show -p ActiveEnterTimestampMonotonic --value "$unit")" != 18583692 ||
       test "$(systemctl show -p ActiveState --value "$unit")" != active; then
        echo "Service already changed. No restart."
        exit 23
    fi
    sudo systemctl restart brainco_hand.service
    systemctl show -p ActiveState -p SubState -p MainPID -p Result -p NRestarts --no-pager "$unit"
  '
