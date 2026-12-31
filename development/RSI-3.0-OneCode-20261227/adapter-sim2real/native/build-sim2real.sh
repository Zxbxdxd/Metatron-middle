#!/usr/bin/env bash
set -euo pipefail
umask 077

native_dir=$(cd -- "$(dirname -- "$0")" && pwd -P)
adapter_dir=$(cd -- "$native_dir/.." && pwd -P)
repo_root=$(cd -- "$adapter_dir/../../.." && pwd -P)
root="${SIM2REAL_WS_ROOT:-$repo_root}"
cd "$root"

n="${SIM2REAL_NATIVE_DIR:-$root/data/local-runtime/metatron/ProtoMotions/deployment/native}"
mt="${SIM2REAL_METATRON_DIR:-$root/data/hardware/put_cup-20261217/metatron}"
sdk="${SIM2REAL_SDK_DIR:-$root/data/unitree/sdk2}"
mj="${SIM2REAL_MJ_DIR:-$root/data/validation/rsi-compact-20261224/sim-deps/mujoco}"
lib="${SIM2REAL_RUNTIME_LIB:-$root/data/hardware/ws2-import/runtime}"
store="${SIM2REAL_STORE:-$root/data/hardware}"
model="${SIM2REAL_MODEL_XML:-$mt/robot.xml}"

gpu="${SIM2REAL_GPU_UUID:-GPU-54a39c9d-2093-b4e2-5b9e-ba9206d29bee}"
if [[ "$gpu" == "auto" ]]; then
  gpu=$(nvidia-smi --query-gpu=uuid --format=csv,noheader | head -n 1 | tr -d '[:space:]')
  if [[ -z "$gpu" ]]; then
    echo "ERROR: SIM2REAL_GPU_UUID=auto failed to query local NVIDIA GPU UUID via nvidia-smi." >&2
    exit 2
  fi
fi

for req in \
  "$n/include" \
  "$mt/engine37.o" \
  "$mt/build/libprotomotions_metatron_v1_engine.a" \
  "$mt/build/libprotomotions_deployment.a" \
  "$sdk/lib/libunitree_sdk2.a" \
  "$mj/include" \
  "$lib/libnvinfer.so.10"; do
  if [[ ! -e "$req" ]]; then
    echo "ERROR: missing required native build dependency: $req" >&2
    echo "Set SIM2REAL_WS_ROOT (or SIM2REAL_METATRON_DIR / SIM2REAL_SDK_DIR / SIM2REAL_MJ_DIR / SIM2REAL_RUNTIME_LIB / SIM2REAL_NATIVE_DIR) per adapter-sim2real/README.zh-CN.md." >&2
    exit 2
  fi
done

out=$(mktemp -d "$native_dir/.build-XXXXXXXX")
trap 'rm -rf "$out"' EXIT

flags=(-O3 -std=c++20 -pthread -Wall -Wextra -Werror=return-type -ffp-contract=off -fno-strict-aliasing
  -I"$native_dir"
  -I"$adapter_dir/runtime3"
  -I"$adapter_dir/g0001_field/host"
  -I"$adapter_dir/stationary/ready3"
  -I"$n/include" -I"$sdk/include" -isystem "$sdk/include/ddscxx" -I"$mj/include"
  -DFIELD_MODEL="\"$model\""
  -DSTORE="\"$store\""
  -DOPERATOR_LOCK="\"$mt/operator.lock\""
  -DGPU_ID="\"$gpu\""
  -DGPU_LOCK="\"$mt/../vision/$gpu.lock\""
  -DFK_PLAN="\"$mt/fk.fp32.plan\""
  -DROBOT_PLAN="\"$mt/robot37.fp32.plan\"")

links=("$mt/engine37.o"
  "$mt/build/libprotomotions_metatron_v1_engine.a"
  "$mt/build/libprotomotions_deployment.a"
  -L"$lib" -Wl,-rpath,"$lib" -l:libnvinfer.so.10 -l:libcudart.so.12
  "$sdk/lib/libunitree_sdk2.a" -L"$sdk/lib" -Wl,-rpath,"$sdk/lib" -lddscxx -lddsc
  -L"$mj" -Wl,-rpath,"$mj" -l:libmujoco.so.3.3.6)

g++ "${flags[@]}" "$native_dir/sim2real_station.cpp" "${links[@]}" -o "$out/sim2real-owner"
binaries=$(ldd "$out/sim2real-owner")
if grep -E 'not found|ROBO_sim_ws|live20' <<< "$binaries"; then
  echo "Unexpected library dependency" >&2
  exit 3
fi
symbols=$(nm -D "$out/sim2real-owner")
if grep -E 'MotionSwitcher' <<< "$symbols"; then
  echo "Forbidden MotionSwitcher symbol" >&2
  exit 3
fi
grep -E 'dds_write|DataWriter' <<< "$symbols" >/dev/null
mv "$out/sim2real-owner" "$native_dir/sim2real-owner"
chmod 700 "$native_dir/sim2real-owner"
sha256sum "$native_dir/sim2real-owner"
