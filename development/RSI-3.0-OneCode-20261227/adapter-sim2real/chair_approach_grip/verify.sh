#!/usr/bin/env bash
# Local verification only. It never invokes a worker, network probe, recovery script or owner.
set -euo pipefail
umask 077
export PATH=/usr/sbin:/usr/bin:/sbin:/bin
unset LD_PRELOAD LD_LIBRARY_PATH PYTHONPATH CYCLONEDDS_URI
here="$(cd -- "$(dirname -- "$0")" && pwd -P)"
root="$(cd -- "$here/../../../.." && pwd -P)"
export PYTHONDONTWRITEBYTECODE=1 PYTHONNOUSERSITE=1 PYTHONOPTIMIZE=0 RSI_SCENE_TRUTH=0 MUJOCO_GL=disable
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 CUDA_VISIBLE_DEVICES=""
(cd "$here" && sha256sum --quiet --check SOURCE.sha256)
(cd "$here/.." && sha256sum --quiet --check DELIVERY.sha256)
exec "$root/data/validation/rsi-compact-20261224/env/bin/python" -I -B "$here/verify.py" "$@"
