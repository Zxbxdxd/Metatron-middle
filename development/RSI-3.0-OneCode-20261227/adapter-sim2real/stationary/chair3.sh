#!/usr/bin/env bash
# Foreground tool. No default live action and no fallback controller.
set -euo pipefail
umask 077
here="$(cd -- "$(dirname -- "$0")" && pwd -P)"
root="$(cd -- "$here/../../../.." && pwd -P)"
cd "$root"
export PATH=/usr/sbin:/usr/bin:/sbin:/bin OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
unset LD_PRELOAD LD_LIBRARY_PATH PYTHONPATH CYCLONEDDS_URI
sha256sum --check --quiet "$here/ready3/SOURCE.sha256"
exec /usr/bin/python3 -I -B -u "$here/ready3/main.py" "$@"
