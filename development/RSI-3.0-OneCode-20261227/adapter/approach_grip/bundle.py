"""Read-only comparison. Never import, extract or run code from an incoming package."""
import hashlib
import json
from pathlib import Path, PurePosixPath
import stat
import zipfile

HERE = Path(__file__).resolve().parent
PROJECT = HERE.parents[1]
REFERENCE = PROJECT / "examples/chair_push-c0006"
ARCHIVE = PROJECT / "runs/r3-c0006-13316"
CLOSED = "f03c112cafa070ebe1a344e288f81918b75ef75396fe9dced13024a6042eecb2"
PROGRAM = "3faeb4f2102b5526e245ec37fbd15fff66f450c8f046717df2ac52841662cc5a"
TOOL = "d34d1986a9eacf6f7a5a0767e5cf3e65e744e46cbdab6f8d22804a1d4178f6c5"
SOURCES = ("onecode.json", "chair_push.py", "tools.json")


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def sha(data):
    return hashlib.sha256(data).hexdigest()


def canonical(value):
    return sha(json.dumps(value, ensure_ascii=False, separators=(",",":"), sort_keys=True,
                          allow_nan=False).encode("utf-8"))


def decode(b):
    def strict(pairs):
        obj = dict(pairs)
        require(len(obj)==len(pairs),"duplicate JSON field")
        return obj
    return json.loads(b, object_pairs_hook=strict)


def read_regular(path):
    require(path.is_file() and not path.is_symlink() and path.stat().st_size<=8*1024*1024,
            "expected a regular OneCode file")
    return path.read_bytes()


def bundle(source):
    """Select only the requested task files. Ignore instructions, assets and audit data."""
    if source.is_dir():
        require(not source.is_symlink(), "ambiguous source directory")
        return {name:read_regular(source/name) for name in SOURCES if (source/name).exists()}
    if source.suffix.lower()==".zip":
        require(source.is_file() and not source.is_symlink(),"archive path")
        data={}
        with zipfile.ZipFile(source) as z:
            roots=set()
            for entry in z.infolist():
                item=PurePosixPath(entry.filename)
                if entry.is_dir() or item.name not in SOURCES:
                    continue
                require(not item.is_absolute() and ".." not in item.parts and "\\" not in entry.filename
                        and not stat.S_ISLNK(entry.external_attr>>16)
                        and entry.file_size<=8*1024*1024 and item.name not in data,"ambiguous ZIP task files")
                roots.add(item.parent)
                data[item.name]=z.read(entry)
            require(len(roots)==1,"inconsistent ZIP task directory")
        return data
    require(source.suffix.lower() in (".py",".json"),"expected a directory, ZIP, onecode.json or Python cell")
    return {"chair_push.py" if source.suffix.lower()==".py" else "onecode.json":read_regular(source)}


def reference():
    index=read_regular(REFERENCE/"SHA256SUMS")
    require(sha(index)=="a191f69c95894c3c6a14fe82d47f3747e534a0aee7b43f833795730a096fafdd","reference index")
    for row in index.decode().splitlines():
        pin, name=row.split("  ",1)
        require(sha(read_regular(REFERENCE/name))==pin,"reference drift "+name)
    packet=bundle(REFERENCE)
    doc=decode(packet["onecode.json"])
    require(canonical(doc)==PROGRAM and doc["origin"]["simulation_only"] is True and
            doc["stages"][1]["cells"][0]["code"].encode()==packet["chair_push.py"] and
            canonical(decode(packet["tools.json"]))==doc["dependencies"]["tool_contract"]==TOOL,"reference program")
    return packet,doc


def compare(incoming):
    ref, base=reference()
    require("chair_push.py" in incoming or "onecode.json" in incoming,"missing chair task")
    changes=[]
    summary={"received_fields":sorted(incoming),"reference_program":PROGRAM,"differences":changes,
             "input_executed":False,"motion_authorized":False}
    if "onecode.json" in incoming:
        doc=decode(incoming["onecode.json"])
        require(type(doc) is dict,"v2 document expected")
        summary["received_program"]=canonical(doc)
        for name in sorted(set(doc)|set(base)):
            if name not in doc or name not in base or canonical(doc[name])!=canonical(base[name]):
                changes.append("onecode."+name)
        summary["changed_dependencies"]=[name for name in sorted(set(base["dependencies"])|set(doc.get("dependencies",{})))
            if base["dependencies"].get(name)!=doc.get("dependencies",{}).get(name)]
    if "tools.json" in incoming and canonical(decode(incoming["tools.json"]))!=TOOL:
        changes.append("tools.json")
    if "chair_push.py" in incoming and ref["chair_push.py"]!=incoming["chair_push.py"]:
        changes.append("chair_push.py")
    summary["match_supplied_fields"]=not changes
    summary["full_program_compared"]="onecode.json" in incoming
    return summary
