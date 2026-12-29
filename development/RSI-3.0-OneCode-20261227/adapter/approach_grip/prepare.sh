#!/usr/bin/env bash
# This entry only compares local files and replays offline records.
set -euo pipefail
umask 077
here="$(cd -- "$(dirname -- "$0")" && pwd -P)"
root="$(cd -- "$here/../../../.." && pwd -P)"
t="$root/development/RSI-3.0-OneCode-20261227"
envdir="$root/data/validation/rsi-compact-20261224"
export PYTHONDONTWRITEBYTECODE=1 PYTHONNOUSERSITE=1 PYTHONOPTIMIZE=0 MUJOCO_GL=disable
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 CUDA_VISIBLE_DEVICES=""
export PYTHONPATH="$t/adapter:$t/adapter/inputs/tests:$t:$root/src:$root/extensions:$root/data/baselines/RSI-Baseline-1.0/dependencies/RPent:$envdir/agent-deps"
(cd "$here" && sha256sum --quiet --check SOURCE.sha256)
(cd "$here/.." && sha256sum --quiet --check DELIVERY.sha256)
exec "$envdir/env/bin/python" -B "$here/prefix.py" "$@"
