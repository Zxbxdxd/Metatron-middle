#!/usr/bin/env bash
# Build only this observer, never the live owner or either TensorRT engine.
set -euo pipefail
here="$(cd -- "$(dirname -- "$0")" && pwd -P)"
root="$(cd -- "$here/../../../.." && pwd -P)"
sdk="$root/data/unitree/sdk2"
test "$#" = 1 && test ! -e "$1" && test ! -L "$1"
g++ -O2 -std=c++20 -Wall -Wextra -pthread -I"$sdk/include" -isystem "$sdk/include/ddscxx" \
    -I"$here/../stationary/ready3" -DOPERATOR_LOCK="\"$root/data/hardware/put_cup-20261217/metatron/operator.lock\"" \
    "$here/feedback_reader.cpp" "$sdk/lib/libunitree_sdk2.a" -L"$sdk/lib" -Wl,-rpath,"$sdk/lib" -lddscxx -lddsc -o "$1"
"$1" --check
if nm -D "$1" | grep -E 'dds_write|DataWriter|dds_create_writer|dds_create_publisher|MotionSwitcher'; then exit 3; fi
sha256sum "$1"

