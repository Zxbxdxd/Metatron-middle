#!/usr/bin/env bash
set -euo pipefail
umask 077
ulimit -c 0
rt=$(cd -- "$(dirname -- "$0")/.." && pwd -P)
root=$(cd -- "$rt/../../../.." && pwd -P)
cd "$root"
mt="$root/data/hardware/put_cup-20261217/metatron"
sdk="$root/data/unitree/sdk2"
mj="$root/data/validation/rsi-compact-20261224/sim-deps/mujoco"
out=$(mktemp -d)
trap 'rm -f -- "$out/check-idle"; rmdir "$out"' EXIT
g++ -O2 -std=c++20 -pthread -DNO_TX -DROBOT_PLAN='""' -DFK_PLAN='""' -DFIELD_MODEL="\"$mt/robot.xml\"" \
 -I"$rt" -I"$rt/../g0001_field/host" -I"$rt/../stationary/ready3" -I"$root/data/local-runtime/metatron/ProtoMotions/deployment/native/include" \
 -I"$sdk/include" -isystem "$sdk/include/ddscxx" -I"$mj/include" "$rt/tests/idle_contract.cpp" \
 "$mt/build/libprotomotions_deployment.a" "$sdk/lib/libunitree_sdk2.a" -L"$sdk/lib" -Wl,-rpath,"$sdk/lib" -lddscxx -lddsc \
 -L"$mj" -Wl,-rpath,"$mj" -l:libmujoco.so.3.3.6 -o "$out/check-idle"
"$out/check-idle" data/hardware/chair3-preflight-s0-{fw5s6e7d,o1ywnvhj,kascb5c2}/writes.bin
