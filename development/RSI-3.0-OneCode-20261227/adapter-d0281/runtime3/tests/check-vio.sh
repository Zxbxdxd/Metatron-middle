#!/usr/bin/env bash
# Test the production parser and latch, without instantiating any device.
set -euo pipefail
umask 077
ulimit -c 0
rt=$(cd -- "$(dirname -- "$0")/.." && pwd -P)
root=$(cd -- "$rt/../../../.." && pwd -P)
sdk="$root/data/unitree/sdk2"
mj="$root/data/validation/rsi-compact-20261224/sim-deps/mujoco"
out=$(mktemp -d)
trap 'rm -f -- "$out/check-vio"; rmdir "$out"' EXIT
g++ -std=c++20 -O2 -Wall -Wextra -I"$rt" -I"$rt/../g0001_field/host" -I"$rt/../stationary/ready3" \
    -I"$sdk/include" -isystem "$sdk/include/ddscxx" -I"$mj/include" \
    -DFIELD_MODEL="\"$root/data/hardware/put_cup-20261217/metatron/robot.xml\"" \
    "$rt/tests/vio_sync.cpp" "$sdk/lib/libunitree_sdk2.a" -L"$sdk/lib" -Wl,-rpath,"$sdk/lib" \
    -lddscxx -lddsc -o "$out/check-vio"
"$out/check-vio" "$@"
