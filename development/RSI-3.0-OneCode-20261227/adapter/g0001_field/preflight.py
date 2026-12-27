"""Independent g0001 field diagnostics. Never imports a motor controller or plays a tool archive."""
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import json
import sys
import threading
import time
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0,str(HERE))
import diagnostic as meta
from diagnostic import site, ensure, ROOT, TASK
import decision as d
import traffic
import a4_gpu3

GATE = HERE.parent / "chair_approach_grip"
ACTIVITY = HERE / "bin/activity"
BIN_SHA = "7730eec8f7335998e6dfadcf9a2fe51d529a8ef1217e0d2070f995146d282ad7"
PROGRAM = "2ac81dc2c60e52a75cb4a937a8d2f7bc60a9fea65bd99773152e7bf9f6932325"
CHANNELS = ("body","arm","left","right")
ARM = "rt/arm_sdk"


def verify():
    # Independent identity. Share sealed readers, never the chair_push task selector.
    meta.checked()
    for path,pin in ((ACTIVITY, BIN_SHA),
        (HERE/"activity.cpp","6d30ff5a4d2528cdb639efd8b9e708c11f2349613f25689538d4ff166026caf4"),
        (GATE/"verify.sh","97a2f3f243bd82fa42d102b8de930607a4d10f8c682eeda637030cee71816505"),
        (GATE/"SOURCE.sha256","978b7ed55225380577697701637a93f816f0d7fe022e2e5f42142b5c850bd99d"),
        (GATE/"evidence/binding.json","b9d455dae11ba6592f3c5ed19b5c942297a8a418a0f003b857fd4a36a2a73dc2"),
        (ROOT/"extensions/rsi_vision/insight9.py","53850d32bdf3029e94111694725a80cb5aa6b91bde968702110c44f5464590d7")):
        ensure(path.resolve(strict=True)==path and site.fingerprint(path)==pin,"field_asset_changed "+path.name)
    traffic.check()
    for binary in (site.INSPECT,site.RECEIVER,ACTIVITY):
        ensure(site.command([binary,"--check"])[0]==0,"native_reader_self_check")
    for binary in (ACTIVITY,site.RECEIVER):
        ensure(not any(k in binary.read_bytes() for k in
              (b"dds_create_writer",b"dds_write",b"MotionSwitcher",b"DataWriter")),"unexpected writer")
    from delivery import verify as verify_delivery
    candidate,drift=verify_delivery()
    ensure(candidate==json.loads((GATE/"evidence/binding.json").read_bytes()) and
           candidate["task"]==TASK and candidate["program"]==PROGRAM and
           candidate["control"]["simulation_only"] is True and
           candidate["calibration_qualified"] is False,"candidate_identity")
    cfg=json.loads((site.METATRON/"robot37.json").read_bytes())
    ensure(len(set(cfg["joint_names"]))==29 and candidate["graph"]==cfg["graph_sha256"] and
           site.MODEL.resolve(strict=True)==site.MODEL_FILE and
           site.fingerprint(site.MODEL_FILE)==candidate["model"],"model_graph_mismatch")
    for file, key in (("robot37.fp32.plan","plan_sha256"), ("fk.fp32.plan","fk_sha256"),
                      ("generic/unified_pipeline.onnx","graph_sha256")):
        ensure(site.fingerprint(site.METATRON/file)==cfg[key],"model_registry")
    return {**{k:candidate[k] for k in ("task","program","tool_contract","source_release","model","graph",
            "package_sha256","camera_profile","control","tools","calibration_qualified")},
            "readers":{**meta.PINS,"bin/activity":BIN_SHA},"registered_physical_owner":None,
            "unloaded_simulation_source_differences":drift}


def parse_counts(text):
    rows={}
    for line in text.splitlines():
        key,*fields=line.split()
        ensure(key in CHANNELS and key not in rows and len(fields)==8,"activity_layout")
        n,total,last,first,lost,rejected,qos,active=map(int,fields)
        ensure(0<=active<=min(n,total) and (n==0)==(active==0) and total>=last>=0
               and first>=-1 and min(lost,rejected,qos)>=0,"activity_totals")
        rows[key]=dict(samples=n,matches=total,matched_at_end=last,first_match_us=first,
                       lost=lost,rejected=rejected,incompatible=qos,active_writers=active)
    ensure(set(rows)==set(CHANNELS),"activity_channels")
    return rows


def read_activity(fd):
    ensure(site.fingerprint(ACTIVITY)==BIN_SHA,"reader changed")
    start=time.monotonic_ns()
    rc,output=site.command([ACTIVITY,"--count-only",str(fd)],fds=(fd,),timeout=9)
    end=time.monotonic_ns()
    ensure(rc==0 and end-start>=5_000_000_000,"activity_incomplete")
    return parse_counts(output),dict(start_ns=start,end_ns=end,duration_s=5,
                                     command_payloads_saved=0,topics=list(CHANNELS))


def arm_issues(types,activity):
    if not types or not activity or "arm" not in activity:
        return ["command_activity_unverified_arm"]
    row=activity["arm"]
    fact=types.get(ARM,dict(present=0,seen=0))
    issues=[]
    if fact["seen"]>1:
        issues.append("multiple_command_writers_arm")
    if row["samples"]:
        issues.append("external_command_arm")
    if (fact["seen"] and fact.get("kind")!="unitree_hg::msg::dds_::LowCmd_") or (
          fact["present"]!=fact["seen"] or fact["seen"]!=row["matches"] or
          fact["present"]!=row["matched_at_end"] or row["lost"] or row["rejected"] or row["incompatible"]
          or (row["matches"] and not 0<=row["first_match_us"]<=4_000_000)
          or (not row["matches"] and row["first_match_us"]!=-1)):
        issues.append("command_coverage_incomplete_arm")
    return issues


def optics(camera):
    """Check native rectified metadata. No images, extrinsic qualification or implicit frames."""
    ensure(camera["domain"]==3 and camera["images"]==camera["image_subscriptions"]==0 and
           camera["single_origin"] is True and camera["inconsistent"]==[],"camera_sources")
    return dict(**intrinsics(camera["publishers"],camera["calibration_info"]),
                field_extrinsics_qualified=None,exposure_count=0,registration=None)


def intrinsics(pubs,calibration_info):
    sys.path.insert(0,str(ROOT/"extensions"))
    from rsi_vision import insight9
    from camera_info import NAMES
    profile=insight9.camera_config()
    ensure(all(pubs.get(n)==1 for n in (NAMES[0],NAMES[1],NAMES[4])) and
           all(pubs.get(n) in (1,2) for n in NAMES[2:4]),"camera_providers")
    result={}
    for role,name,frame in zip(("rgb","depth"),NAMES[2:4],("camera_camera_rgb","camera_camera_left")):
        row=calibration_info[name]
        expected=insight9.lens(role,upright=False)
        ensure(row["frame"]==frame and [row["width"],row["height"]]==[expected["width"],expected["height"]],
               "camera_geometry_"+role)
        proj=np.asarray(row["p"],float).reshape(3,4)
        delta=float(np.max(np.abs(proj[:,:3]-expected["K"])))
        ensure(np.isfinite(proj).all() and delta<=1e-6 and not proj[:,3].any() and
               np.array_equal(np.asarray(row["r"]).reshape(3,3),np.eye(3)),"camera_matrix_"+role)
        result[role]=dict(size=[row["width"],row["height"]],frame=frame,max_abs_K_error=delta)
    return dict(**result,profile=profile["profile_sha256"],factory_qualified=profile["calibration_qualified"])


def collect(fd,out,wire,*,timed=False,rig=False,diagnose_vio_source=True):
    """Use the pinned collectors with one simultaneous four-topic activity window."""
    ensure(not rig or not timed,"rig_scope")
    snap=dict(started=site.diagnose.taipei(time.time_ns()),wire=wire,errors={})
    if rig:
        snap["scope"]="rig_body_only"
    def get(name,fn):
        try:
            return fn()
        except Exception as error:
            snap["errors"][name]=site.reason(error)
            return None
    def read_mode():
        named=meta.query_mode(fd)
        return named,"idle" if named["idle"] else "occupied"
    snap["mode_detail"],snap["mode"]=get("mode",read_mode) or (None,"unknown")
    # End discovery before any of our command readers can be mistaken for an actuator.
    with ThreadPoolExecutor(max_workers=5) as pool:
        jobs={"endpoints":pool.submit(site.topics,fd),
              "onboard":pool.submit(site.onboard),"dds":pool.submit(meta.types,fd)}
        if not rig:
            jobs.update(gpu=pool.submit(a4_gpu3.read),camera=pool.submit(meta.camera))
        for key,job in jobs.items():
            snap[key]=get(key,job.result)
    if snap.get("camera") is not None:
        snap["optics"]=get("camera_geometry",lambda:optics(snap["camera"]))
    ready=threading.Event()
    def count():
        ready.wait(timeout=2.0)
        return read_activity(fd)
    with ThreadPoolExecutor(max_workers=3) as pool:
        v=pool.submit(site.vio,out,ready)
        from timing import states as timed_states
        r=pool.submit(timed_states if timed else site.states,fd,out,ready)
        w=pool.submit(count)
        body=get("receiver",r.result)
        pose=get("vio",v.result)
        snap["activity"],snap["counter_window"]=get("command_counter",w.result) or (None,None)
    for issue in arm_issues(snap.get("dds"),snap.get("activity")):
        snap["errors"][issue]=issue
    lanes,snap["capture"]=body or ({},None)
    snap["vio"],readings=pose or ({},[])
    if pose and snap["vio"].get("issues")==["nonadvancing_mapped_time"]:
        from vio_alignment import startup_status
        status,details=startup_status(out/"pose.txt",snap["vio"],readings)
        if details:
            snap["vio_alignment"]=details
            snap["vio"]=status
    snap["streams"]={site.diagnose.SIDE[k]:site.diagnose.analyze(k,rows) for k,rows in lanes.items()}
    if rig:
        # Neither the body controller nor BrainCo needs the remote vision GPU.
        # Inspect CameraInfo only when investigating an absent VIO source.
        missing=diagnose_vio_source and d.vio_absent(snap["vio"],snap.get("onboard") or {})
        snap["vision_scope"]="vio_source" if missing else "not_requested"
        if missing:
            snap["camera"]=get("camera",meta.camera)
            if snap["camera"] is not None:
                snap["optics"]=get("camera_geometry",lambda:optics(snap["camera"]))
    snap["coverage"]=d.coverage(lanes,bool(body and snap["capture"]["complete"]),snap["counter_window"])
    snap["pairing"]=d.pairing(lanes,readings) if body else None
    if (snap["onboard"] or {}).get("stable"):
        new=get("service_post",site.onboard)
        snap["onboard"]["stable"]=bool(new and new.get("stable") and
            all(new.get(k)==snap["onboard"].get(k) for k in ("service","usb","hand_adapter","bound","workers")))
    final=get("mode_post",read_mode)
    if not final or final!=(snap["mode_detail"],snap["mode"]):
        snap["errors"]["mode_post"]="changed_or_unknown"
    if get("wire",site.field_read.wire)!=wire:
        snap["errors"]["wire"]="changed"
    snap["ended"]=site.diagnose.taipei(time.time_ns())
    snap["files"]={name:site.fingerprint(out/name) for name in ("states.txt","receiver.log","pose.txt")
                   if (out/name).is_file()}
    snap["decision"]=a4_gpu3.decision(snap)
    return snap

