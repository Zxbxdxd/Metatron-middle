#!/usr/bin/env bash
# g0001 foreground entry. No automatic action; fixed device, G1 interface and user-selected A4 GPU3.
set -euo pipefail
umask 077
export PATH=/usr/sbin:/usr/bin:/sbin:/bin OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
unset LD_PRELOAD LD_LIBRARY_PATH PYTHONPATH CYCLONEDDS_URI
here="$(cd -- "$(dirname -- "$0")" && pwd -P)"
root="$(cd -- "$here/../../../.." && pwd -P)"
cd "$root"
(cd "$here" && sha256sum --quiet --check SOURCE.sha256)
sha256sum --quiet --check "$here/../stationary/ready3/SOURCE.sha256"
exec /usr/bin/python3 -I -B -u "$here/console.py" "$@"
