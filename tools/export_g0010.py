"""Copy the fixed, authorized g0010 artifacts to a NEW private directory. No network or services."""
from pathlib import Path
import argparse
import hashlib
import os
import tempfile

PROJECT = Path("development/RSI-3.0-OneCode-20261227")
MJB = Path("data/validation/agent-hand-20261215/dev/b64/worker/runtimes/chair_alone/model.mjb")
ITEMS = {
    "g0010.zip": (PROJECT/"delivery/OneCode-chair-approach-grip-g0010.zip",
                   "b81a4d8f1f500d7307aefa74c924ea72757497936e4df8a2896c52895e9ac3d6"),
    "g0010.scope-closed.json": (PROJECT/"runs/r3-g0010-13316/scope-closed.json",
                   "a244a4427ee6797f670986233b60ada074141a72ed5ad8e50cb98e28d1144dbc"),
    "chair.mjb": (MJB,"f0c5b5ed571b4d532a60a613258347642b6ec75e389da7c3f846c1213059d385"),
}


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source",type=Path,required=True)
    parser.add_argument("--out",type=Path,required=True)
    args=parser.parse_args()
    os.umask(0o077)
    src=args.source.resolve(strict=True)
    out=args.out.absolute()
    if out.exists() or out.is_symlink() or out.resolve().is_relative_to(Path(__file__).resolve().parents[1]):
        parser.error("Choose a new private output directory outside this public checkout")
    with tempfile.TemporaryDirectory(dir=out.parent) as work:
        kit=Path(work)/"kit"
        kit.mkdir()
        sums=[]
        for dest,(name,digest) in ITEMS.items():
            original=(src/name).resolve(strict=True)
            if not original.is_file() or not original.is_relative_to(src):
                parser.error("Unexpected source for "+dest)
            h=hashlib.sha256()
            with original.open("rb") as source,(kit/dest).open("xb") as output:
                for block in iter(lambda:source.read(1<<20),b""):
                    h.update(block)
                    output.write(block)
            if h.hexdigest()!=digest:
                parser.error("Wrong digest for "+dest)
            sums.append(digest+"  "+dest+"\n")
        (kit/"SHA256SUMS").write_text("".join(sums))
        kit.rename(out)
    print("Verified three private g0010 inputs. Keep outside public version control:",out)


if __name__=="__main__":
    main()
