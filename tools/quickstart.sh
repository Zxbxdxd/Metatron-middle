#!/usr/bin/env bash
# Public, CPU-only release check. No simulation, remote jobs or robot access.
set -euo pipefail
cd -- "$(dirname -- "$0")/.."
if [[ "$#" -gt 1 || ( "$#" -eq 1 && "$1" != "--no-install" ) ]]; then
    printf '%s\n' 'Usage: bash tools/quickstart.sh [--no-install]' >&2
    exit 2
fi
sha256sum --quiet --check SHA256SUMS
py="${PYTHON:-python3}"
"$py" -IB -c 'import sys; sys.exit(0 if sys.version_info >= (3, 10) else "Python >= 3.10 is required")'
if [[ "${1:-}" != "--no-install" ]]; then
    req=requirements-offline.txt
    if "$py" -IB -c 'import sys; sys.exit(sys.version_info[:2] != (3, 10))'; then
        req=requirements-offline-py310.txt
    fi
    if [[ -e .venv || -L .venv ]]; then
        if [[ -L .venv || ! -x .venv/bin/python || ! -f .venv/pyvenv.cfg ]]; then
            printf '%s\n' 'Existing .venv is not a local virtual environment. Choose a clean checkout.' >&2
            exit 2
        fi
        printf '%s\n' 'Reusing .venv without changing installed packages.'
    elif command -v uv >/dev/null 2>&1; then
        uv venv --no-python-downloads --python "$("$py" -IB -c 'import sys; print(sys.executable)')" .venv
        uv pip install --python .venv/bin/python --only-binary :all: -r "$req"
    else
        "$py" -m venv .venv
        .venv/bin/python -Im pip install --only-binary=:all: -r "$req"
    fi
    py=.venv/bin/python
fi
"$py" -IB tools/offline.py
"$py" -IB tools/test_onecodes.py
"$py" -IB tools/check_site.py
printf '%s\n' 'Public checks passed. Missing private assets in the site inventory are expected.'
