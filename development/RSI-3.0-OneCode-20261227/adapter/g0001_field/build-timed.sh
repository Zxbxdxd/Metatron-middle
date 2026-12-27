#!/usr/bin/env bash
set -euo pipefail
here="$(cd -- "$(dirname -- "$0")" && pwd -P)"
root="$(cd -- "$here/../../../.." && pwd -P)"
test "$#" -eq 1 && test ! -e "$1" && test ! -L "$1" || exit 2
sdk="$root/data/unitree/sdk2"
g++ -std=c++20 -O2 -Wall -Wextra -pthread -I"$here/../stationary/ready3" -I"$sdk/include" -isystem "$sdk/include/ddscxx" \
  -DOPERATOR_LOCK="\"$root/data/hardware/put_cup-20261217/metatron/operator.lock\"" \
  "$here/timed.cpp" "$sdk/lib/libunitree_sdk2.a" -L"$sdk/lib" -Wl,-rpath,"$sdk/lib" -lddscxx -lddsc -o "$1"
"$1" --check
if nm -D "$1" | grep -E 'dds_(write|create_writer|create_publisher)|DataWriter|LowCmd|MotionSwitcher'; then exit 3; fi
sha256sum "$1"
