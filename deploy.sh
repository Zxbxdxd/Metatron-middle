#!/usr/bin/env bash
set -euo pipefail
umask 077
cd -- "$(dirname -- "$0")"
base="$PWD/.portable"
[[ ! -L "$base" && -x "$base/env/bin/python" ]] || { echo "Run ./install.sh first" >&2; exit 2; }
export TMPDIR="$base/tmp" XDG_CACHE_HOME="$base/cache" PYTHONDONTWRITEBYTECODE=1
export CUDA_VISIBLE_DEVICES="" MUJOCO_GL=disable OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
unset PYTHONHOME PYTHONPATH LD_PRELOAD LD_LIBRARY_PATH CYCLONEDDS_URI ROS_DOMAIN_ID
exec "$base/env/bin/python" -IBu portable/cli.py "$@"
