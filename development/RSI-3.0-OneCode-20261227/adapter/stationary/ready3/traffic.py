"""Five second volatile DDS reader. Count valid sample metadata only, no payload access."""
import argparse
from pathlib import Path
import sys
import time
sys.path.insert(0, str(Path(__file__).resolve().parent))
import siteprobe as p

BINARY = p.HERE/"bin/traffic"
SHA = "72b4b1f02e26d4b0b6052a6059c3f8f4f03bc1be32bf774c29459099fdfa2049"


def check():
    for path, pin in [(BINARY,SHA), (p.HERE/"traffic.cpp","37174c0f47cebeebb20ddf895acf9e161aced31a591ba7df7b772e7291c3dbd7"),
                      (p.ROOT/"data/unitree/sdk2/lib/libddsc.so","4038630c231412f7b34a2ea60df192bbdebd0a57f22ac7f35c1b6d28323e695c"),
                      (p.ROOT/"data/unitree/sdk2/lib/libddscxx.so","d3e7c1b03123c2745839f2465041777ded090ad66d62f1372949209254f7ebe5")]:
        p.d.ensure(path.resolve(strict=True)==path and p.fingerprint(path)==pin, "traffic counter changed")
        if path.suffix == ".so":
            p.d.ensure(path.with_name(path.name+".0").resolve(strict=True)==path, "DDS link changed")
    p.d.ensure(not any(token in BINARY.read_bytes() for token in (b"dds_create_writer", b"dds_write", b"MotionSwitcher")),
               "unexpected writer")
    p.d.ensure(p.command([BINARY, "--check"])[0] == 0, "counter self-check failed")


def parse(lines):
    counts = {}
    for line in lines:
        side, *fields = line.split()
        p.d.ensure(side in ("body","left","right") and side not in counts and len(fields) == 7,
                   "unexpected traffic metadata")
        n, total, current, first, lost, rejected, incompatible = map(int,fields)
        p.d.ensure(n >= 0 and total >= current >= 0 and first >= -1 and min(lost,rejected,incompatible) >= 0,
                   "traffic count bounds")
        counts[side] = dict(samples=n, matches=total, matched_at_end=current, first_match_us=first,
                            lost=lost, rejected=rejected, incompatible=incompatible)
    p.d.ensure(len(counts) == 3, "missing traffic metadata")
    return counts


def read(fd):
    check()
    started = time.monotonic_ns()
    rc, out = p.command([BINARY, "--count-only", str(fd)], timeout=9, fds=(fd,))
    p.d.ensure(rc == 0 and time.monotonic_ns() - started >= 5_000_000_000, "count incomplete")
    return parse(out.splitlines())


def main():
    parser = argparse.ArgumentParser(allow_abbrev=False)
    parser.add_argument("--count-only", action="store_true")
    args = parser.parse_args()
    if not args.count_only:
        check()
        return 0
    folder = p.folder()
    print(folder, flush=True)
    rec = dict(schema="chair3-command-count/1", binary=SHA, counter_source=p.fingerprint(Path(__file__)),
               started=p.diagnose.taipei(time.time_ns()), mode_changes=0, samples_retained=0, duration_s=5,
               physical_commands=0, captures=0, hardware_ready=False, acquired=False, retries=0)
    try:
        with p.exclusive() as fd:
            route = p.field_read.wire()
            rec["counts"] = read(fd)
            p.d.ensure(p.field_read.wire()==route, "route changed")
        print(rec["counts"])
    except Exception as e:
        rec["fault"] = p.reason(e)
        raise
    finally:
        rec["ended"] = p.diagnose.taipei(time.time_ns())
        p.save(folder/"traffic.json",rec)


if __name__ == "__main__":
    raise SystemExit(main())
