#!/usr/bin/env bash
# This entry point has no launch, robot, remote, reset, write-candidate or seal switches.
set -euo pipefail
# Resolve only our own dependencies relative to the script. Keep the caller's
# working directory for --record and --check, including paths with spaces.
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../../.." && pwd -P)"
t="$root/development/RSI-3.0-OneCode-20261227"
envdir="$root/data/validation/rsi-compact-20261224"
export PYTHONDONTWRITEBYTECODE=1 PYTHONNOUSERSITE=1 PYTHONOPTIMIZE=0
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
export CUDA_VISIBLE_DEVICES=""
export PYTHONPATH="$t/adapter:$t/adapter/inputs/tests:$t:$root/src:$root/extensions:$root/data/baselines/RSI-Baseline-1.0/dependencies/RPent:$envdir/agent-deps"
exec "$envdir/env/bin/python" -B -m checks.verify "$@"
