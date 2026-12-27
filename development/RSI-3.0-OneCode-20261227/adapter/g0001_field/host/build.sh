#!/usr/bin/env bash
set -euo pipefail
umask 077
here="$(cd "$(dirname "$0")" && pwd -P)"
root="$(cd "$here/../../../../.." && pwd -P)"
cd "$root"
test "$(sha256sum "$here/submission_review.hpp" | cut -d' ' -f1)" = \
    a7ae3e60debeba50a1c536079e44503df4b9b966b0674367efbb921791a73721
native="$root/data/local-runtime/metatron/ProtoMotions/deployment/native"
libs="$root/data/hardware/ws2-import/runtime"
site="$root/data/hardware/put_cup-20261217"
gpu="GPU-00000000-0000-0000-0000-000000000001"
output=$1
test ! -e "$output" && test ! -L "$output" || exit 3
mkdir -m 700 "$output"
flags=(-O3 -std=c++20 -pthread -Wall -Wextra -Werror=return-type -ffp-contract=off -fno-strict-aliasing
  -DGPU_ID="\"$gpu\"" -DGPU_LOCK="\"$site/vision/$gpu.lock\"" -DOPERATOR_LOCK="\"$site/metatron/operator.lock\"")
g++ "${flags[@]}" -I"$native/include" -DPLAN="\"$site/metatron/robot37.fp32.plan\"" \
  "$here/engine.cpp" "$native/src/metatron_v1_contract.cpp" "$site/metatron/engine37.o" \
  -L"$libs" -Wl,-rpath,"$libs" -Wl,-z,defs -l:libnvinfer.so.10 -l:libcudart.so.12 -o "$output/engine"
"$output/engine" --layout > "$output/layout.txt"
test "$(wc -l < "$output/layout.txt")" -eq 37

model="$root/data/validation/agent-hand-20261215/dev/b64/worker/runtimes/chair_alone/model.mjb"
mj="$root/data/validation/rsi-compact-20261224/sim-deps/mujoco"
sdk="$root/data/unitree/sdk2"
python3 -I -B "$here/gains.py" | cmp "$here/gains.hpp" -
flags+=(-DFIELD_MODEL="\"$model\"" -I"$sdk/include" -isystem "$sdk/include/ddscxx" \
  -I"$here/../../stationary/ready3" -I"$mj/include")
libs=("$sdk/lib/libunitree_sdk2.a" -L"$sdk/lib" -Wl,-rpath,"$sdk/lib" -lddscxx -lddsc
  -L"$mj" -Wl,-rpath,"$mj" -l:libmujoco.so.3.3.6)
flags+=(-DSTORE="\"$root/data/hardware\"")
for kind in listen owner; do
  opts=()
  if [[ "$kind" == listen ]]; then opts=(-DNO_TX); fi
  g++ "${flags[@]}" "${opts[@]}" "$here/owner.cpp" "${libs[@]}" -o "$output/$kind"
  "$output/$kind" --check
done
if nm -D "$output/listen" | grep -E 'dds_(write|create_writer|create_publisher)|DataWriter|MotionSwitcher'; then exit 3; fi

