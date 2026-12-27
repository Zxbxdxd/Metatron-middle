#!/usr/bin/env bash
set -euo pipefail
umask 077
ulimit -c 0
here=$(cd -- "$(dirname -- "$0")/.." && pwd -P)
root=$(cd -- "$here/../../../.." && pwd -P)
rt="$here/../runtime3"
native="$root/data/local-runtime/metatron/ProtoMotions/deployment/native"
mt="$root/data/hardware/put_cup-20261217/metatron"
sdk="$root/data/unitree/sdk2"
mj="$root/data/validation/rsi-compact-20261224/sim-deps/mujoco"
tmp=$(mktemp -d)
trap 'rm -f -- "$tmp/check" "$tmp/teleop.json" "$tmp/trial_ik_backend.hpp" "$tmp/trial_ik_backend.cpp" "$tmp/official-test" "$tmp/official.o"; rmdir "$tmp"' EXIT
python3 -IB "$here/prepare_ik.py" "$native" "$tmp"
# The historical static arm library was built against MuJoCo 3.3.3.
# Compile the untouched upstream implementation against this trial's 3.3.6.
stock="$tmp/official.o"
echo "5dcc5150bc5706b6a06c2c25665a251b829d5c03299b57c13e7b43ea9791e6f4  $native/tests/metatron_v1_arm_ik_test.cpp" | sha256sum --quiet -c -
g++ -std=c++20 -O3 -ffp-contract=off -I"$native/include" -I"$mj/include" -c "$native/src/metatron_v1_arm_ik.cpp" -o "$stock"
g++ -std=c++20 -O2 -I"$native/include" -I"$mj/include" "$native/tests/metatron_v1_arm_ik_test.cpp" \
    "$stock" -L"$mj" -Wl,-rpath,"$mj" -l:libmujoco.so.3.3.6 -o "$tmp/official-test"
"$tmp/official-test" "$mt/robot.xml"
g++ -std=c++20 -O3 -ffp-contract=off -fno-strict-aliasing -Wall -Wextra -DRSI3_INIT -DNO_TX -DROBOT_PLAN='""' -DFK_PLAN='""' \
  -DFIELD_MODEL="\"$mt/robot.xml\"" -DTELEOP_RECOVERY="\"$root/data/local-runtime/metatron/ik-browser/assets/recovery/prone_plan.json\"" \
  -I"$here" -I"$rt" -I"$here/../g0001_field/host" -I"$here/../stationary/ready3" -I"$native/include" \
  -I"$sdk/include" -isystem "$sdk/include/ddscxx" -I"$mj/include" -isystem "$here/third_party/json-3.10.5" \
  -I"$tmp" "$here/tests/contract.cpp" "$tmp/trial_ik_backend.cpp" "$stock" \
  -L"$mj" -Wl,-rpath,"$mj" -l:libmujoco.so.3.3.6 \
  "$mt/build/libprotomotions_metatron_v1_engine.a" "$mt/build/libprotomotions_deployment.a" \
  "$sdk/lib/libunitree_sdk2.a" -L"$sdk/lib" -Wl,-rpath,"$sdk/lib" -lddscxx -lddsc -o "$tmp/check"
symbols=$(nm -C "$tmp/check")
if grep -E '(DataWriter|dds_write|dds_create_writer|MotionSwitcher|cudaGraphLaunch)' <<< "$symbols"; then exit 3; fi
grep -F 'metatron_v1::ArmIkCorrection::apply(' <<< "$symbols" >/dev/null
grep -F 'teleop_trial::ArmIkCorrection::apply(' <<< "$symbols" >/dev/null
"$tmp/check" "$here/tests/input.json" "$tmp"
