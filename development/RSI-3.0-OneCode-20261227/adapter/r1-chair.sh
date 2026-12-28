#!/usr/bin/env bash
set -euo pipefail
umask 077
export PATH=/usr/sbin:/usr/bin:/sbin:/bin OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
unset PYTHONPATH PYTHONHOME LD_PRELOAD LD_LIBRARY_PATH CYCLONEDDS_URI ROS_DOMAIN_ID
here="$(cd -- "$(dirname -- "$0")" && pwd -P)"
root="$(cd -- "$here/../../.." && pwd -P)"
original="$root/data/validation/rsi-compact-20261224/env/bin/python"
if [[ ! -x "$original" ]]; then
  if [[ ! -x "$root/.portable/env/bin/python" ]]; then
    printf '%s\n' 'Independent checkout: run ./install.sh and ./deploy.sh from the repository root first.' >&2
    exit 2
  fi
  # Standalone builds are strictly non-actuating. Never translate a live option.
  if [[ $# == 0 || "$1" == --check ]]; then
    exec "$root/run.sh" --onecode g0010 "$@"
  fi
  printf '%s\n' 'Portable R1 supports --check [--require-full] [--field] only. No field authority or device connection.' >&2
  exit 2
fi
loader="$here/r1/local_verify.py"
[[ -f "$loader" && ! -L "$loader" && ! -L "$here/r1" ]]
(
  cd -- "$here/r1"
  printf '%s  local_verify.py\n' '8d0c570c46931178fd5fd59fff786a45aeedf1c04b1e05d710721cbe3609e13a' |
     /usr/bin/sha256sum --quiet --check -
)
exec "$root/data/validation/rsi-compact-20261224/env/bin/python" -I -B -u "$loader" "$@"

