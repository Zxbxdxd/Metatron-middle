#!/usr/bin/env bash
# Reproducible offline review only. Never runs read_once, opens DDS, uses the NIC, or launches a controller.
set -euo pipefail
here="$(cd -- "$(dirname -- "$0")" && pwd -P)"
root="$(cd -- "$here/../../../.." && pwd -P)"
cd "$root"
t="$root/development/RSI-3.0-OneCode-20261227"
envdir="$root/data/validation/rsi-compact-20261224"
export PYTHONDONTWRITEBYTECODE=1 PYTHONNOUSERSITE=1 PYTHONOPTIMIZE=0
export MUJOCO_GL=disable
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 CUDA_VISIBLE_DEVICES=""
export PYTHONPATH="$t/adapter:$t/adapter/inputs/tests:$t:$root/src:$root/extensions:$root/data/baselines/RSI-Baseline-1.0/dependencies/RPent:$envdir/agent-deps"
py="$envdir/env/bin/python"
case "$#" in
  0) ;;
  1)
    case "$1" in
      windows) exec "$py" -B "$here/diagnose.py" ;;
      checks) exec "$py" -B "$here/adapter_checks.py" ;;
      history) exec "$py" -B "$here/history.py" ;;
      measured) exec "$py" -B "$here/measured.py" ;;
      native_shadow) exec "$py" -B "$here/native_shadow.py" ;;
      grip_archive) exec "$py" -B "$here/grip_archive.py" ;;
      scope) exec "$py" -B "$here/scope_check.py" ;;
      *) echo 'Unknown offline check' >&2; exit 2 ;;
    esac ;;
  *) exit 2 ;;
esac
(cd "$here" && sha256sum --check --quiet SHA256SUMS)
(cd "$root" && sha256sum --check --quiet "$here/evidence/full-files.sha256")
/usr/bin/python3 -IB "$here/audit_pins.py"
for script in "$here"/*.sh "$here"/ready3/*.sh; do bash -n "$script"; done
"$here/chair3.sh" check >/dev/null
/usr/bin/python3 -IB "$here/ready3/test_preflight.py" >/dev/null
(cd "$here/.." && sha256sum --check --quiet DELIVERY.sha256 && /usr/bin/python3 -IB verify_saved.py >/dev/null)
for key in windows checks history measured grip_archive scope native_shadow; do
  bash "$here/review.sh" "$key" | cmp - "$here/$key.json"
  echo "$key 复算一致"
done
echo '离线复核完成。没有连接现场，没有执行站立或握椅。'
