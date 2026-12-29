#!/usr/bin/env bash
set -euo pipefail
umask 077
rt=$(cd -- "$(dirname -- "$0")" && pwd -P)
root=$(cd -- "$rt/../../../.." && pwd -P)
cd "$root"
sdk="$root/data/unitree/sdk2"
mj="$root/data/validation/rsi-compact-20261224/sim-deps/mujoco"
mt="$root/data/hardware/put_cup-20261217/metatron"
tmp=$(mktemp -d "$rt/.pair-XXXXXXXX")
g++ -O2 -std=c++20 -pthread -Wall -Wextra -Werror=return-type -ffp-contract=off -fno-strict-aliasing \
  -I"$rt" -I"$rt/../g0001_field/host" -I"$rt/../stationary/ready3" -I"$sdk/include" \
  -isystem "$sdk/include/ddscxx" -I"$mj/include" -DFIELD_MODEL="\"$mt/robot.xml\"" \
  -DSTORE="\"$root/data/hardware\"" -DOPERATOR_LOCK="\"$mt/operator.lock\"" \
  "$rt/shutter.cpp" "$sdk/lib/libunitree_sdk2.a" -L"$sdk/lib" -Wl,-rpath,"$sdk/lib" -lddscxx -lddsc \
  -L"$mj" -Wl,-rpath,"$mj" -l:libmujoco.so.3.3.6 -o "$tmp/shutter"
nm -D "$tmp/shutter" > "$tmp/imports"
if grep -E 'dds_(write|create_writer|create_publisher)|DataWriter|MotionSwitcher' "$tmp/imports"; then exit 3; fi
mv "$tmp/shutter" "$rt/shutter"
mv "$tmp/imports" "$rt/evidence/shutter.imports"
rmdir "$tmp"
sha256sum "$rt/shutter"
