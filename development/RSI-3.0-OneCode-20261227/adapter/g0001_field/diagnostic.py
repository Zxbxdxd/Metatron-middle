"""G1 read-only metadata probes. No motion publisher, capture, release, repair or controller."""
import hashlib
import json
import os
from pathlib import Path
import re
import shlex
import sys
import time

HERE = Path(__file__).resolve().parent
STATION = HERE.parent/"stationary"
PROJECT = HERE.parents[1]
ROOT = HERE.parents[3]
sys.path.insert(0,str(STATION/"ready3"))
import siteprobe as site
from decision import ensure
TASK = "chair_approach_grip"
PINS = {"bin/signals":"67189f26b9cb1153f6eaf998657dbb11988871265b88814e5916888cee31539c",
        "bin/mode":"8cff8821c8917df47a545807af3f478854a8cfa17be4152379e80b5bb1e7714b",
        "camera_info.py":"abd5c51cf62bf2809d228088b2eb887d4990526f5c62eb950fd7d0a3544cd287"}


def checked():
    for name,digest in PINS.items():
        path = HERE/name
        ensure(path.resolve()==path and site.fingerprint(path)==digest,"changed "+name)
        if name.startswith("bin/"):
            ensure(site.command([path,"--check"])[0]==0,"self-check "+name)
    for path,digest in (("SOURCE.sha256","a0defd0ca80ef1c7d1447ddc42eca862684f623593d1dea1a28ea0ce82366676"),
                        ("bin/targets.sha256","4094a77c0d397cb5cda1a668090f7109cee59afb37af6f70459683a86536aa4b")):
        manifest = STATION/"ready3"/path
        ensure(site.fingerprint(manifest)==digest,"old assets manifest")
        site.verify_list(manifest)


def query_mode(fd):
    rc,text=site.command([HERE/"bin/mode","--name-only",str(fd)],fds=(fd,),timeout=8)
    match=re.fullmatch(r"mode=([a-zA-Z0-9_.-]*) form=([a-zA-Z0-9_.-]*)",text)
    ensure(rc==0 and match is not None,"mode_query")
    return dict(name=match[1],form=match[2],idle=not match[1])


def types(fd):
    rc,output=site.command([HERE/"bin/signals","--publication-types",str(fd)],fds=(fd,),timeout=10)
    ensure(rc==0,"signal_metadata")
    facts={}
    for line in output.splitlines():
        name,kind,active=line.split()
        ensure(active in ("0","1"),"discovery metadata")
        row=facts.setdefault(name,dict(kind=kind,seen=0,present=0))
        ensure(row["kind"]==kind,"endpoint type changed")
        row["seen"]+=1
        row["present"]+=int(active)
    ensure(facts.get("rt/lowstate",{}).get("present",0)>0,"no body metadata")
    return facts


def camera():
    site.ssh_check()
    setup = ("set -e; source /opt/ros/humble/setup.bash >/dev/null; "
             "export ROS_DOMAIN_ID=3 RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_LOCALHOST_ONLY=0 "
             "OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1; "
             "unset CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE; "
             "exec timeout -k 2s 12s /usr/bin/python3 -Bu -")
    source=(HERE/"camera_info.py").read_bytes()
    ensure(hashlib.sha256(source).hexdigest()==PINS["camera_info.py"],"camera module changed")
    rc,output=site.command([*site.MUX,site.PEER,"bash -c "+shlex.quote(setup)],payload=source,timeout=17)
    results=[json.loads(t[3:]) for t in output.splitlines() if t.startswith("G3 ")]
    ensure(rc==0 and len(results)==1 and results[0]["images"]==0 and
           results[0]["image_subscriptions"]==0,"camera_info_unavailable")
    return results[0]


def collect(fd):
    from concurrent.futures import ThreadPoolExecutor
    import a4_gpu3
    report=dict(errors={})
    with ThreadPoolExecutor(max_workers=4) as pool:
        jobs={"mode":pool.submit(query_mode,fd),"dds":pool.submit(types,fd),
              "camera":pool.submit(camera),"gpu3":pool.submit(a4_gpu3.read)}
        for key,job in jobs.items():
            try:
                report[key]=job.result()
            except Exception as e:
                report["errors"][key]=site.reason(e)
    return report


def main():
    ensure(sys.argv[1:]==["--metadata-only"],"metadata only")
    os.umask(0o077)
    checked()
    out = site.folder()
    print(out,flush=True)
    record=dict(schema="chair3-g0001-metadata/1",task=TASK,started=site.diagnose.taipei(time.time_ns()),
                physical_commands=0,mode_changes=0,service_restarts=0,captures=0,control_acquired=False,
                hardware_ready=False,source=PINS)
    try:
        with site.exclusive() as fd:
            record["wire"]=site.field_read.wire()
            record.update(collect(fd))
            ensure(site.field_read.wire()==record["wire"],"wire_changed")
    except Exception as error:
        record["fault"]=site.reason(error)
    finally:
        record["ended"]=site.diagnose.taipei(time.time_ns())
        site.save(out/"metadata.json",record)
    for key in ("mode","dds","gpu3","errors","fault"):
        if key in record: print(key,record[key])
    if "camera" in record: print("camera",record["camera"]["publishers"])
    return 2 if record.get("fault") or record.get("errors") else 0


if __name__=="__main__":
    raise SystemExit(main())
