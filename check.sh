#!/usr/bin/env bash
# Strict local-only acceptance. No forwarding of operator or device options.
set -euo pipefail
cd -- "$(dirname -- "$0")"
[[ $# == 0 ]] || { echo 'Usage: ./check.sh' >&2; exit 2; }
exec ./run.sh --onecode g0010 --check --require-full --field
