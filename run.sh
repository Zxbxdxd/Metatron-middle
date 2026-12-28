#!/usr/bin/env bash
# Public installation: task loading and validation only.
set -euo pipefail
cd -- "$(dirname -- "$0")"
exec ./deploy.sh --load "$@"
