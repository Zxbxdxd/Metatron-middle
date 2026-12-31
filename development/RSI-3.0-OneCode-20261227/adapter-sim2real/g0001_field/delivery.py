"""Field inputs come from the immutable g0001 delivery. Never import the simulator's lab runner."""
from hashlib import sha256
from pathlib import Path
from zipfile import ZipFile
import sys
import json
from diagnostic import PROJECT, TASK, ensure, site

ZIP = PROJECT/"examples/OneCode-chair-approach-grip-g0001.zip"
SEALED = PROJECT/"examples/chair_approach_grip-g0001"
INDEX = Path(__file__).resolve().parent.parent/"chair_approach_grip/evidence/binding.json"
PACKAGE = "a54e68d8d5781a4463986c90e1a9b59b81e5d4bd82980b32f48f2134f3cbbb09"
TOOLKIT=Path(__file__).resolve().parent/"host"/"toolkit.sha256"


def isolated():
    # Only the frozen JSON and checked runtime participate in the field task.
    # The lab, simulation builders and offline reviewers are not field dependencies.
    ensure(PROJECT not in {Path(p).resolve() for p in sys.path} and
           not any(name.partition(".")[0] in ("onecode","lab","grip","programs")
                   for name in sys.modules),"simulator_in_field_process")
    ensure(site.verify_list(TOOLKIT)==dict(files=23,
        digest="14e2435794974cd6274fcdc1cabb4c7004edad0373edaf9bd3104242267696ae"),
        "field_toolkit_drift")


def verify():
    isolated()
    ensure(site.fingerprint(INDEX)=="b9d455dae11ba6592f3c5ed19b5c942297a8a418a0f003b857fd4a36a2a73dc2",
           "g0001_identity")
    ref=json.loads(INDEX.read_bytes())
    ensure(ZIP.resolve()==ZIP and site.fingerprint(ZIP)==ref["package_sha256"]==PACKAGE,"g0001_delivery")
    differences=[]
    with ZipFile(ZIP) as package:
        prefix=SEALED.name+"/"
        ensure(len(package.namelist())==37 and len(set(package.namelist()))==37,"unexpected_members")
        manifest=package.read(prefix+"SHA256SUMS")
        ensure(sha256(manifest).hexdigest()==ref["manifest_sha256"] and
               manifest==(SEALED/"SHA256SUMS").read_bytes(),"manifest")
        for line in manifest.decode().splitlines():
            pin,name=line.split("  ")
            content=package.read(prefix+name)
            file=SEALED/name
            ensure(file.resolve()==file and file.read_bytes()==content and sha256(content).hexdigest()==pin,
                   "sealed_content_"+name)
        for name in package.namelist():
            if not name.startswith(prefix+"workspace/"):
                continue
            rel=name[len(prefix+"workspace/"):]
            src=PROJECT/rel
            if src.resolve()!=src or not src.is_file() or src.read_bytes()!=package.read(name):
                differences.append(rel)
        version=json.loads(package.read(prefix+"version.json"))
        for a,b in (("program_version","program"),("task","task"),("model","model"),("graph","graph"),
                    ("tool_contract","tool_contract"),("source_release","source_release"),("control","control")):
            ensure(version[a]==ref[b],"version_"+a)
        ensure(version["robot_output"] is version["hardware_ready"] is version["calibration_qualified"] is False,
               "simulation_seal_cannot_authorize")
        ensure((PROJECT/"programs"/(TASK+".py")).read_bytes()==package.read(prefix+TASK+".py"),"cell_changed")
    # In particular, work on another task's simulator must not change or
    # replace g0001. Keep the original package, report all external differences.
    ensure(set(differences)<={"lab/trial.py","lab/audit.py","onecode.py"},
           "changed_task_source "+str(differences))
    return ref,differences
