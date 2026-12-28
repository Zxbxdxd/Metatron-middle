"""Validate an offline, CPython 3.10 Linux x86-64 wheelhouse before installation."""
from pathlib import Path
import hashlib
import sys


def verify(wheelhouse):
    root=Path(__file__).resolve().parents[1]
    expected={}
    for line in (root/"configs/field-wheels.sha256").read_text().splitlines():
        digest,name=line.split("  ",1)
        if Path(name).name!=name or not name.endswith(".whl") or name in expected:
            raise ValueError("invalid wheel pin")
        expected[name]=digest
    if {p.name for p in wheelhouse.iterdir() if p.name!="SHA256SUMS"}!=set(expected):
        raise ValueError("use a dedicated field wheelhouse containing all and only the pinned wheels")
    for name,pin in expected.items():
        path=wheelhouse/name
        h=hashlib.sha256()
        if path.is_symlink() or not path.is_file():
            raise ValueError("unsafe wheel: "+name)
        with path.open("rb") as f:
            for buf in iter(lambda:f.read(1<<20),b""):
                h.update(buf)
        if h.hexdigest()!=pin:
            raise ValueError("wheel mismatch: "+name)
    print("Verified",len(expected),"field wheels.")


if __name__=="__main__":
    verify(Path(sys.argv[1]).resolve(strict=True))
