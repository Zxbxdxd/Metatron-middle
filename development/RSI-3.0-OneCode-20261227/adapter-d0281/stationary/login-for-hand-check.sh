#!/usr/bin/env bash
# Interactive authentication on the operator's own terminal only.
# This file neither accepts nor records a password. No remote command is supplied.
set -euo pipefail
test "$#" = 0
test -t 0 && test -t 1 || { echo '请使用你自己的本机交互终端。' >&2; exit 2; }
here="$(cd -- "$(dirname -- "$0")" && pwd -P)"
root="$(cd -- "$here/../../../.." && pwd -P)"
cd "$root"
master="$root/data/hardware/put_cup-20261217/cache/ssh/g1-observe"
test -d "$(dirname -- "$master")"
if test -S "$master" && ! test -L "$master"; then
  echo '已有认证会话，请保留。'
  exit 0
fi
if test -e "$master" || test -L "$master"; then
  echo '控制路径已占用，未更改。' >&2
  exit 2
fi
/usr/bin/python3 -IB -c 'import sys; sys.path.insert(0, sys.argv[1]); import field_read; field_read.wire()' "$here"
echo '只建立项目已有的 G1 SSH 认证通道，空闲 15 分钟后自动关闭。密码只输入给本机 OpenSSH。'
exec /usr/bin/ssh -T -B enp130s0 -S "$master" -o ClearAllForwardings=yes -o ForwardAgent=no \
  -o StrictHostKeyChecking=yes -o UpdateHostKeys=no -o ConnectTimeout=7 -o NumberOfPasswordPrompts=1 \
  -o PermitLocalCommand=no -o ControlPersist=15m -M -N -f unitree@192.168.123.164
