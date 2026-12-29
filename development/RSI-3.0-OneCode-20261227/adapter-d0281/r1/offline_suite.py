"""Local-only regression launcher. Never opens live arguments, sessions or service commands."""
from pathlib import Path
import json
import os
import subprocess
import sys
import tempfile
import time

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[3]
TEST=HERE/"tests"
REQUEST=ROOT/"data/hardware/chair3-preflight-s0-07c6in6t"
PRIOR=ROOT/"data/hardware/chair3-preflight-s0-11dcwzhu"


def run(package,info):
    if not __debug__:raise RuntimeError("offline assertions disabled")
    out=Path(tempfile.mkdtemp(prefix="r1-offline-",dir=ROOT/"data/validation"))
    print("本机离线回归",out,flush=True)
    record=dict(schema="rsi3-offline-check/1",selected_package=str(package),
                sha256=info["package_sha256"],scope="controller boundary, snapshots and event-time tests",
                hardware_connected=False,external_connections=0,physical_commands=0,new_captures=0,
                physical_acceptance=None,checks={})
    base=dict(PATH="/usr/sbin:/usr/bin:/sbin:/bin",CUDA_VISIBLE_DEVICES="",OMP_NUM_THREADS="1",
              OPENBLAS_NUM_THREADS="1",MKL_NUM_THREADS="1",PYTHONDONTWRITEBYTECODE="1",LC_ALL="C.UTF-8")
    start=time.monotonic()
    def execute(name,args,timeout=100):
        target=out/(name+".log")
        before=time.monotonic()
        with target.open("xb") as log:
            res=subprocess.run(args,stdin=subprocess.DEVNULL,stdout=log,stderr=log,env=base,
                               cwd=ROOT,timeout=timeout)
        record["checks"][name]=dict(returncode=res.returncode,seconds=round(time.monotonic()-before,3))
        if res.returncode:
            raise RuntimeError(name+" 失败，查看 "+str(target))
        print("通过",name,flush=True)
    def script(name,filename,*args):
        execute(name,[sys.executable,"-IBu",TEST/filename,*args])
    try:
        with tempfile.TemporaryDirectory(prefix="r1-cpu-tools-") as tmp:
            bins=Path(tmp)
            script("build","build_local.py","--out",bins,"check_submission","native_limits","event_clock","entry_logic")
            execute("operator-console",[bins/"entry_logic",bins])
            script("startup-open","startup_open.py",bins/"startup_open_fixture.json")
            execute("native-limits",[bins/"native_limits",bins])
            writer=json.loads((bins/"writer-time.json").read_bytes())
            if (writer["calls"],len(writer["slow"]),writer["last"]["within_window"])!=(145,96,False):
                raise ValueError("native timer ring")
            incidents=[ROOT/("data/hardware/chair3-preflight-s0-"+name) for name in
                       ("bkcb2vxc","jpet20r7","52ybgdp5","tw6683oc","m6959qx1")]
            execute("submission",[bins/"check_submission",REQUEST,PRIOR,*incidents])
            script("timing","event_replay.py",bins/"event_clock")
            script("recent-receipt","incident.py")
            script("hands-and-handoff","dec28_recheck.py")
            script("stance-incident","stance_incident.py")
            script("raise-path","raise_path.py")
            script("motion-receipts","receipts.py",bins/"support-packet.bin")
            script("result-screen","result_screen.py")
            script("finger-pairs","hand_progress.py")
            script("takeover","takeover.py")
            script("support","spread_start.py")
            script("mesh-distance","mesh_distance.py")
            script("mesh-start","mesh_start.py")
            script("entry","view_departure.py","kli4qvxx")
            script("first-frame","view_departure.py","11dcwzhu")
            script("terminal","terminal_contract.py")
            script("boot-recovery","reboot_path.py")
            script("preparation","production_boundary.py")
            execute("handover",[sys.executable,"-IBu",HERE.parent/"runtime3/tests/test_custody.py"])
            if info.get("fixed_stance"):
                script("fixed-contract","fixed_contract.py",package)
                script("fixed-stance","fixed_stance.py",package)
            else:
                script("selected-program","port_contract.py",package)
                if info.get("package_sha256")=="b81a4d8f1f500d7307aefa74c924ea72757497936e4df8a2896c52895e9ac3d6":
                    script("view-start","view_start.py",package)
                    script("full-grip","full_grip.py",package)
        record["passed"]=True
    except (Exception,KeyboardInterrupt) as exc:
        record["passed"]=False
        record["error"]=str(exc)[:300]
        print("离线检查中止",record["error"],flush=True)
    finally:
        record["seconds"]=round(time.monotonic()-start,3)
        (out/"receipt.json").write_text(json.dumps(record,indent=2,ensure_ascii=False,allow_nan=False)+"\n")
        print("离线回执",out/"receipt.json",flush=True)
    return 0 if record["passed"] else 3

