"""Check archived code, on-site receipts and scripts by content. No execution of archived code."""
import hashlib
import json
from pathlib import Path
import tarfile

STATION=Path(__file__).resolve().parent
ROOT=STATION.parents[3]
EVIDENCE=STATION/"evidence"
READY=STATION/"ready3"


def digest(data):
    return hashlib.sha256(data).hexdigest()


def require(ok, message):
    if not ok:
        raise ValueError(message)


def lines(data):
    output={}
    for line in data.decode().splitlines():
        pin,key=line.split("  ",1)
        require(key not in output and len(pin)==64,"manifest")
        output[key]=pin
    return output


def main():
    expected=lines((EVIDENCE/"full-files.sha256").read_bytes())
    require(len(expected)==5, "file index")
    for name,pin in expected.items():
        f=ROOT/name
        require(f.resolve()==f and ROOT in f.parents and digest(f.read_bytes())==pin, name)
    probe=json.loads((ROOT/"data/hardware/chair3-preflight-dllz9xnz/receipt.json").read_bytes())
    later=json.loads((ROOT/"data/hardware/chair3-preflight-a7sfb74h/traffic.json").read_bytes())
    require(probe["exit"]==3 and probe["ended"]<later["started"] and not probe["dependencies_ok"] and
            not probe["control_acquired"] and not later["acquired"], "separate windows")
    require(later["counter_source"]==digest((READY/"traffic.py").read_bytes()) and
            later["binary"]==digest((READY/"bin/traffic").read_bytes()) and
            later["duration_s"]==5 and not later["samples_retained"] and not later["retries"]
            and not later["mode_changes"] and not later["captures"] and not later["physical_commands"],
            "count-only identity")
    require(not any(later["counts"][side]["samples"] for side in ("body","left","right")),
            "historical traffic changed")
    for name in ("hand-link-01.json","hand-link-02.json"):
        rec=json.loads((STATION/name).read_bytes())
        require(rec["remote_script_sha256"]==digest((STATION/"hand_status.py").read_bytes())
                and rec["ssh_probe_exit"]==0, "hand status reader")
    files={}
    with tarfile.open(EVIDENCE/"first-probe.tar.gz","r:gz") as archive:
        for member in archive:
            if member.isdir():
                continue
            name=Path(member.name)
            require(member.isfile() and name.parent==Path("first-probe") and name.name not in files
                    and member.size<=2**20, "unexpected historical member")
            files[name.name]=archive.extractfile(member).read()
    inventory=lines(files.pop("files.sha256"))
    require(set(files)==set(inventory) and all(digest(v)==inventory[k] for k,v in files.items()),
            "archive integrity")
    for key,name in (("sources","SOURCE.sha256"),("targets","targets.sha256")):
        manifest=probe["verification"][key]
        items=lines(files[name])
        require(digest(files[name])==manifest["digest"] and len(items)==manifest["files"],"version drift")
        for path,pin in items.items():
            p=ROOT/path
            require(ROOT in p.parents and p.resolve()==p, "manifest path")
            if p.name in files:
                require(p.parent in (STATION,READY,READY/"bin"),"unexpected mapping")
                body=files[p.name]
            else:
                body=p.read_bytes()
            require(digest(body)==pin, "historical source changed "+path)
    print("现场原件通过校验。首次预检和后续 5 秒计数分别记录，未合并放行。")


if __name__=="__main__":
    main()
