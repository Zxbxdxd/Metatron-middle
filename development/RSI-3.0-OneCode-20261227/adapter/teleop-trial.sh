#!/usr/bin/env bash
set -euo pipefail
umask 077
export PATH=/usr/sbin:/usr/bin:/sbin:/bin OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
unset PYTHONPATH PYTHONHOME LD_PRELOAD LD_LIBRARY_PATH CYCLONEDDS_URI ROS_DOMAIN_ID
here="$(cd -- "$(dirname -- "$0")" && pwd -P)"
root="$(cd -- "$here/../../.." && pwd -P)"
(cd "$root" && sha256sum --quiet --check "$here/teleop_trial/runtime.sha256")
exec "$root/data/validation/rsi-compact-20261224/env/bin/python" -I -B -u "$here/teleop_trial/trial.py" "$@"
