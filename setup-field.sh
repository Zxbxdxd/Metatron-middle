#!/usr/bin/env bash
# A fresh clone, a local model library and a private, non-public release kit.
set -euo pipefail
umask 077
usage() {
    echo 'Usage: ./setup-field.sh --library /path/to/real-ws4 --kit /path/to/deps [--wheelhouse /path/to/wheels]' >&2
    exit 2
}
lib="" kit="" wheels=()
while (( $# )); do
    (( $# >= 2 )) || usage
    [[ -d "$2" ]] || usage
    path="$(cd -- "$2" && pwd -P)"
    case "$1" in
        --library) lib="$path" ;;
        --kit) kit="$path" ;;
        --wheelhouse) wheels=(--wheelhouse "$path") ;;
        *) usage ;;
    esac
    shift 2
done
[[ -n "$lib" && -n "$kit" ]] || usage
for f in g0010.zip g0010.scope-closed.json chair.mjb r1-field.zip; do
    [[ -f "$kit/$f" && ! -L "$kit/$f" ]] || { echo "Missing regular file $kit/$f" >&2; exit 2; }
done
cd -- "$(dirname -- "$0")"
./install.sh --field "${wheels[@]}"
./deploy.sh --configure --no-gpu-probe --import-assets "$lib" --build \
    --package "$kit/g0010.zip" --scope "$kit/g0010.scope-closed.json" --scene "$kit/chair.mjb" \
    --field-kit "$kit/r1-field.zip"
exec ./check.sh
