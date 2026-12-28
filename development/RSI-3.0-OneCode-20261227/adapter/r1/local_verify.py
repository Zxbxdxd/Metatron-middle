"""Per-launch content verification. No persistent cache and no device imports."""
from __future__ import annotations

from concurrent.futures import ThreadPoolExecutor
import hashlib
import os
from pathlib import Path
import re
import stat
import sys
import time

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[3]
CHECKS=[]
LAUNCH_NS=time.monotonic_ns()


def identity(st):
    return (st.st_dev,st.st_ino,st.st_mode,st.st_size,st.st_mtime_ns,st.st_ctime_ns)


def regular(p):
    st=p.lstat()
    if p.resolve(strict=True)!=p or ROOT not in p.parents or not stat.S_ISREG(st.st_mode):
        raise ValueError("invalid pinned file "+str(p))
    return identity(st)


def content(item):
    size,p,pin,first=item
    h=hashlib.sha256()
    with os.fdopen(os.open(p,os.O_RDONLY|os.O_CLOEXEC|os.O_NOFOLLOW),"rb") as f:
        if identity(os.fstat(f.fileno()))!=first:raise ValueError("file replaced "+str(p))
        for block in iter(lambda:f.read(1<<20),b""):h.update(block)
        if identity(os.fstat(f.fileno()))!=first:raise ValueError("file changed while checking "+str(p))
    if h.hexdigest()!=pin:raise ValueError("pin_mismatch "+str(p.relative_to(ROOT)))
    return size


def verify_list(manifest,*,report=False):
    start=time.monotonic_ns()
    before=regular(manifest)
    raw=manifest.read_bytes()
    files={}
    for line in raw.decode().splitlines():
        pin,name=line.split("  ",1)
        rel=Path(name)
        if (not re.fullmatch("[a-f0-9]{64}",pin) or rel.is_absolute() or ".." in rel.parts
                or str(rel)!=name or not rel.parts or rel in files):
            raise ValueError("invalid runtime manifest line")
        files[rel]=pin
    if not files:raise ValueError("empty runtime manifest")
    if manifest==HERE/"runtime.sha256":
        for key in ("entry.py","local_verify.py","receipt_report.py","r1-owner"):
            if (HERE/key).relative_to(ROOT) not in files:raise ValueError("missing runtime member "+key)
        for key in HERE.glob("*.py"):
            if key.relative_to(ROOT) not in files:raise ValueError("unregistered runtime module "+key.name)
    if report:
        # No executable selection from arguments in this path.
        rel=(HERE/"receipt_report.py").relative_to(ROOT)
        files={rel:files[rel]}
    jobs=[]
    for rel,pin in files.items():
        p=ROOT/rel
        first=regular(p)
        jobs.append((first[3],p,pin,first))
    jobs.sort(reverse=True,key=lambda item:item[0])
    with ThreadPoolExecutor(max_workers=min(3,len(jobs))) as pool:
        total=sum(pool.map(content,jobs))
    for _,p,_,st in jobs:
        if identity(p.lstat())!=st:raise ValueError("runtime file changed "+str(p))
    if regular(manifest)!=before or manifest.read_bytes()!=raw:
        raise ValueError("runtime manifest changed")
    result=dict(path=str(manifest.relative_to(ROOT)),files=len(files),bytes=total,
                elapsed_ms=round((time.monotonic_ns()-start)/1.e6,3),digest=hashlib.sha256(raw).hexdigest())
    CHECKS.append(result)
    return result


def launch():
    report=sys.argv[1:2]==["--report"]
    verify_list(HERE/"runtime.sha256",report=report)
    sys.path.insert(0,str(HERE))
    if report:
        import receipt_report
        return receipt_report.main(sys.argv[2:])
    import entry
    return entry.main()


if __name__=="__main__":
    sys.modules["local_verify"]=sys.modules[__name__]
    try:raise SystemExit(launch())
    except (Exception,KeyboardInterrupt) as exc:
        # Never echo entire boundary logs, SSH context or sensor data.
        print("R1 已停止",str(exc)[:210] or type(exc).__name__,file=sys.stderr)
        raise SystemExit(3)

