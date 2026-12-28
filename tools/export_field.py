"""Export only the pinned, private support files for the CPU-only R1 check."""
from pathlib import Path
import argparse
import os
import sys
import tempfile
from zipfile import ZipFile, ZipInfo, ZIP_DEFLATED

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"portable"))
from paths import ROOT, require, sha, verify_public
from field import KIT, pins, regular, unpack


def export(source,destination):
    source=source.expanduser().resolve(strict=True)
    destination=destination.expanduser().absolute()
    require(destination.parent.resolve(strict=True)==destination.parent and ROOT not in destination.parents
            and not destination.exists() and not destination.is_symlink(),"choose a new ZIP outside this clone")
    expected=pins(KIT)
    with tempfile.TemporaryDirectory(dir=destination.parent) as tmp:
        path=Path(tmp)/"field.zip"
        with ZipFile(path,"x") as z:
            for name,digest in expected.items():
                f=source/name
                regular(f,digest)
                info=ZipInfo(str(name))
                info.external_attr=0o100600<<16
                z.writestr(info,f.read_bytes(),compress_type=ZIP_DEFLATED)
        unpack(path,Path(tmp)/"verify",expected)
        os.link(path,destination)
        print(sha(destination),"",destination)
        print("Private files:",len(expected),"Keep this archive outside Git.")


if __name__=="__main__":
    os.umask(0o077)
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--source",type=Path,required=True)
    p.add_argument("--out",type=Path,required=True)
    args=p.parse_args()
    verify_public()
    export(args.source,args.out)
