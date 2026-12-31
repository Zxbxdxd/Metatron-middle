#!/usr/bin/env bash
set -euo pipefail
umask 077
export PATH=/usr/sbin:/usr/bin:/sbin:/bin
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 RSI_SCENE_TRUTH=0 MUJOCO_GL=egl PYTHONDONTWRITEBYTECODE=1
unset PYTHONHOME LD_PRELOAD LD_LIBRARY_PATH CYCLONEDDS_URI ROS_DOMAIN_ID

here="$(cd -- "$(dirname -- "$0")" && pwd -P)"
repo_root="$(cd -- "$here/../../.." && pwd -P)"
ws_root="${SIM2REAL_WS_ROOT:-$repo_root}"

pp=""
for d in \
  "$ws_root/data/validation/rsi-compact-20261224/sim-deps" \
  "$ws_root/data/validation/rsi-compact-20261224/agent-deps" \
  "$here"; do
  if [[ -d "$d" ]]; then
    pp="${pp:+$pp:}$d"
  fi
done
export PYTHONPATH="$pp"

py=""
for cand in \
  "${SIM2REAL_PYTHON:-}" \
  "$ws_root/data/validation/rsi-compact-20261224/env/bin/python" \
  "$repo_root/.portable/env/bin/python" \
  "$repo_root/.venv/bin/python" \
  "$(command -v python3 || true)"; do
  if [[ -n "$cand" && -x "$cand" ]]; then
    py="$cand"
    break
  fi
done

if [[ -z "$py" ]]; then
  echo "ERROR: Python 3.10+ interpreter not found. Set SIM2REAL_PYTHON or run ./install.sh / tools/quickstart.sh first." >&2
  exit 2
fi

exec "$py" -B -u -m sim2real.entry "$@"
