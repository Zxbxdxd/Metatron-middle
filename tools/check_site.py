"""Read-only comparison with this release's deployment manifests. No hardware imports."""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
import re

HERE = Path(__file__).resolve().parents[1]
BASE = Path("development/RSI-3.0-OneCode-20261227/adapter")
MANIFESTS = ("runtime3/runtime.sha256", "runtime3/toolkit.sha256", "r1/runtime.sha256")


def content(root, rel):
    path = root / rel
    try:
        if path.resolve() != path or path.is_symlink():
            return "review"
        if not path.exists():
            return "missing"
        if not path.is_file():
            return "review"
        with path.open("rb") as f:
            h = hashlib.sha256()
            for block in iter(lambda: f.read(1 << 20), b""):
                h.update(block)
        return h.hexdigest()
    except (OSError, RuntimeError):
        return "review"


def compare(root):
    cache = {}
    summaries = {}
    for name in MANIFESTS:
        # Read only the known manifests shipped here, not arbitrary lists in root.
        manifest = BASE / name
        entries = {}
        for row in (HERE / manifest).read_text(encoding="utf-8").splitlines():
            expected, raw = row.split("  ", 1)
            rel = Path(raw)
            if (not re.fullmatch("[a-f0-9]{64}", expected) or rel.is_absolute() or
                    not rel.parts or ".." in rel.parts or str(rel) != raw or rel in entries):
                raise ValueError(f"Invalid entry in {name}")
            entries[rel] = expected
        if not entries:
            raise ValueError(f"Empty manifest: {name}")
        counts = Counter()
        issues = {}
        for rel, expected in entries.items():
            if rel not in cache:
                cache[rel] = content(root, rel)
            value = cache[rel]
            status = value if value in ("missing", "review") else "match" if value == expected else "different"
            counts[status] += 1
            if status != "match":
                issues[str(rel)] = status
        same = content(root, manifest) == hashlib.sha256((HERE / manifest).read_bytes()).hexdigest()
        summaries[name] = dict(total=len(entries), manifest_match=same, counts=counts, issues=issues)
    return summaries


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=HERE, help="Workspace tree to compare")
    parser.add_argument("--details", action="store_true", help="Print each missing or mismatched path")
    parser.add_argument("--json", action="store_true", help="Emit complete JSON instead of a table")
    parser.add_argument("--strict", action="store_true", help="Exit 2 for any mismatch or missing member")
    args = parser.parse_args()
    if not args.json and (args.root/".portable/installed.json").is_file():
        print("Historical site paths only. For this independent installation run ./check.sh "
              "(full field kit) or ./deploy.sh --check (base install).")
    if not args.root.is_dir():
        parser.error("Expected a workspace directory")
    checks = compare(args.root.resolve())
    ok = all(x["manifest_match"] and not x["issues"] for x in checks.values())
    if args.json:
        print(json.dumps(dict(manifests=checks, all_files_match=ok, device_status="not_queried",
                              motion_authorized=False), indent=2))
    else:
        for name, item in checks.items():
            counts = item["counts"]
            print(name, f'total={item["total"]}', f'manifest_match={item["manifest_match"]}',
                  *(f"{k}={counts[k]}" for k in ("match", "missing", "different", "review")))
            if args.details:
                for path, status in item["issues"].items():
                    print(" ", status, path)
        print("File comparison only. No devices checked or motion authorized.")
    return 2 if args.strict and not ok else 0


if __name__ == "__main__":
    raise SystemExit(main())
