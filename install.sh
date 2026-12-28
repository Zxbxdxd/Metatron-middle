#!/usr/bin/env bash
# Install only inside this clone. No sudo, services, interface changes or GPU work.
set -euo pipefail
umask 077
cd -- "$(dirname -- "$0")"
base="$PWD/.portable"
# The SSH path tests use a real, private tempfile path subject to an 88-byte
# socket limit. Do not prepend the (possibly long) checkout path to them.
test_tmp="${METATRON_TEST_TMPDIR:-${TMPDIR:-/tmp}}"
[[ -d "$test_tmp" && -w "$test_tmp" ]] || { echo 'Set METATRON_TEST_TMPDIR to a writable short temp path' >&2; exit 2; }
export PYTHONDONTWRITEBYTECODE=1 CUDA_VISIBLE_DEVICES="" MUJOCO_GL=disable
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
unset PYTHONHOME PYTHONPATH LD_PRELOAD LD_LIBRARY_PATH
py="${PYTHON:-python3}"
options=(--only-binary=:all:)
if [[ $# == 2 && "$1" == --wheelhouse ]]; then
    [[ -d "$2" ]] || { echo "Wheelhouse directory missing" >&2; exit 2; }
    options+=(--no-index --find-links "$2")
elif [[ $# != 0 ]]; then
    echo "Usage: ./install.sh [--wheelhouse DIR]" >&2
    exit 2
fi
[[ "$(uname -sm)" == "Linux x86_64" ]] || { echo 'Requires Linux x86_64' >&2; exit 2; }
"$py" -IB -c 'import sys; sys.exit(0 if sys.version_info[:2]==(3,10) else "Use PYTHON=/path/to/python3.10")'
for cmd in sha256sum g++ nm ldd; do command -v "$cmd" >/dev/null || { echo "Missing $cmd" >&2; exit 2; }; done
sha256sum --quiet --check SHA256SUMS
for sub in "$base" "$base/tmp" "$base/cache" "$base/env"; do [[ ! -L "$sub" ]] || exit 2; done
mkdir -p "$base"/{tmp,cache}
export TMPDIR="$base/tmp" XDG_CACHE_HOME="$base/cache" UV_CACHE_DIR="$base/cache/uv"
export PIP_CACHE_DIR="$base/cache/pip" PIP_DISABLE_PIP_VERSION_CHECK=1 PIP_REQUIRE_VIRTUALENV=1
envpy="$base/env/bin/python"
if [[ -f "$base/installed.json" ]]; then
    printf '%s\n' 'Rechecking the existing isolated environment'
elif "$py" -IB -c 'import ensurepip' 2>/dev/null; then
    "$py" -Im venv "$base/env"
    "$envpy" -Im pip install --no-input "${options[@]}" -r requirements-standalone.txt
    "$envpy" -Im pip check
else
    command -v uv >/dev/null || { echo 'Install Python 3.10 venv support or use uv' >&2; exit 2; }
    [[ -f "$base/env/pyvenv.cfg" ]] || uv venv --no-python-downloads --python "$("$py" -IB -c 'import sys;print(sys.executable)')" "$base/env"
    uv pip install --python "$envpy" "${options[@]}" -r requirements-standalone.txt
    uv pip check --python "$envpy"
fi
"$envpy" -IB portable/cli.py --environment
TMPDIR="$test_tmp" "$envpy" -IB tools/offline.py
TMPDIR="$test_tmp" "$envpy" -IB tools/test_onecodes.py
TMPDIR="$test_tmp" "$envpy" -IB portable/test_deploy.py
printf '%s\n' 'Installed. Next: ./deploy.sh --configure --import-assets /path/to/real-ws4 --build --check'
