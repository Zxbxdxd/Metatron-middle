#!/usr/bin/env bash
# Build offline to an explicitly new directory. Does not modify deployed files or open DDS.
set -eu -o pipefail
here="$(cd -- "$(dirname -- "$0")" && pwd -P)"
root="$(cd -- "$here/../../../../.." && pwd -P)"
test "$#" = 1 && test ! -e "$1" && test ! -L "$1" || { echo '需要未使用的输出目录' >&2; exit 2; }
mkdir -m 700 -- "$1"
dest="$(cd -- "$1" && pwd -P)"
cd "$root"
sdk="$root/data/unitree/sdk2"
libs=("$sdk/lib/libunitree_sdk2.a" -L"$sdk/lib" -Wl,-rpath,"$sdk/lib" -lddscxx -lddsc)
flags=(-O2 -std=c++20 -Wall -Wextra -pthread -I"$sdk/include" -isystem "$sdk/include/ddscxx"
       -DOPERATOR_LOCK="\"$root/data/hardware/put_cup-20261217/metatron/operator.lock\"")
g++ "${flags[@]}" "$here/inspect.cpp" "${libs[@]}" -o "$dest/inspect"
"$dest/inspect" --check
g++ "${flags[@]}" -I"$here" "$here/../states.cpp" "${libs[@]}" -o "$dest/states"
"$dest/states" --check
g++ "${flags[@]}" "$here/traffic.cpp" "${libs[@]}" -o "$dest/traffic"
"$dest/traffic" --check
(cd "$dest" && sha256sum inspect states traffic)
