#!/usr/bin/env bash
set -euo pipefail
umask 077
rt=$(cd -- "$(dirname -- "$0")" && pwd -P)
src="${1:-$rt}"
root=$(cd -- "$rt/../../../.." && pwd -P)
cd "$root"
n="$root/data/local-runtime/metatron/ProtoMotions/deployment/native"
mt="$root/data/hardware/put_cup-20261217/metatron"
sdk="$root/data/unitree/sdk2"
mj="$root/data/validation/rsi-compact-20261224/sim-deps/mujoco"
lib="$root/data/hardware/ws2-import/runtime"
model="$mt/robot.xml"
gpu="GPU-00000000-0000-0000-0000-000000000001"
out=$(mktemp -d "$rt/.build-XXXXXXXX")

flags=(-O3 -std=c++20 -pthread -Wall -Wextra -Werror=return-type -ffp-contract=off -fno-strict-aliasing
  -I"$src" -I"$rt" -I"$rt/../g0001_field/host" -I"$rt/../stationary/ready3" -I"$n/include" -I"$sdk/include"
  -isystem "$sdk/include/ddscxx" -I"$mj/include" -DFIELD_MODEL="\"$model\"" -DSTORE="\"$root/data/hardware\""
  -DOPERATOR_LOCK="\"$mt/operator.lock\"" -DGPU_ID="\"$gpu\"" -DGPU_LOCK="\"$mt/../vision/$gpu.lock\""
  -DFK_PLAN="\"$mt/fk.fp32.plan\"" -DROBOT_PLAN="\"$mt/robot37.fp32.plan\"")
links=("$mt/engine37.o" "$mt/build/libprotomotions_metatron_v1_engine.a" "$mt/build/libprotomotions_deployment.a"
  -L"$lib" -Wl,-rpath,"$lib" -l:libnvinfer.so.10 -l:libcudart.so.12
  "$sdk/lib/libunitree_sdk2.a" -L"$sdk/lib" -Wl,-rpath,"$sdk/lib" -lddscxx -lddsc
  -L"$mj" -Wl,-rpath,"$mj" -l:libmujoco.so.3.3.6)
g++ "${flags[@]}" -DRSI3_INIT "$src/station.cpp" "${links[@]}" -o "$out/onecode-owner"
binaries=$(ldd "$out/onecode-owner")
if grep -E 'not found|ROBO_sim_ws|live20' <<< "$binaries"; then exit 3; fi
symbols=$(nm -D "$out/onecode-owner")
if grep -E 'MotionSwitcher' <<< "$symbols"; then exit 3; fi
grep -E 'dds_write|DataWriter' <<< "$symbols" >/dev/null
mv "$out/onecode-owner" "$src/onecode-owner"
rmdir "$out"
sha256sum "$src/onecode-owner"
