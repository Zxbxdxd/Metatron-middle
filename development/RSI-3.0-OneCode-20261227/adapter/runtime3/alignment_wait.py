"""A preview pause releases the camera, GPU and operator. Never transfer a plan or image."""
from pathlib import Path
import hashlib
import json
import os
import re
import numpy as np

def require(ok,why):
    if not ok:raise ValueError(why)

def last_arm(out):
    # Historical run with a failed device clock mapping has no shutter FK.
    # Its preflight reference is only used to detect a subsequent posture change.
    path=out/"states.txt"
    raw=path.read_bytes()
    check=json.loads((out/"before.json").read_bytes())
    require(hashlib.sha256(raw).hexdigest()==check["files"]["states.txt"],"changed_feedback_reference")
    row=next(v for v in reversed(raw.splitlines()) if v.startswith(b"B ")).split()
    require(len(row)==133 and row[3]==b"0" and row[8]==row[9],"invalid_arm_feedback")
    return [float(v) for v in row[17::4][15:29]]

def pause(out,program,frame,missing,arm=None):
    data=dict(schema="rsi3-awaiting-hand-view/1",stage="waiting_for_hands",program=program,
              prior_rgb_sha256=frame,missing=sorted(missing),dispatch="none",plan=None,
              source="paired_arm_position" if arm is not None else "preflight_reference_only",
              arm_rad=list(map(float,arm)) if arm is not None else last_arm(out))
    with (out/"alignment-pending.json").open("x") as f:
        json.dump(data,f,ensure_ascii=False,allow_nan=False,indent=2)
    return data

def pending(root,run,program):
    require(isinstance(run,str) and re.fullmatch("chair3-preflight-[a-z0-9_-]+",run),"invalid_resume_id")
    out=root/run
    path=out/"alignment-pending.json"
    require(path.resolve()==path and path.is_file() and not os.path.lexists(out/"alignment-consumed.json"),
            "alignment_session_unavailable")
    row=json.loads(path.read_bytes())
    require(row["schema"]=="rsi3-awaiting-hand-view/1" and row["stage"]=="waiting_for_hands" and
            row["program"]==program and row["dispatch"]=="none" and row["plan"] is None and
            len(row["arm_rad"])==14 and np.isfinite(row["arm_rad"]).all() and
            set(row["missing"])<= {"left","right"} and row["missing"],"invalid_resume_record")
    return row

def consume(root,run,program,arm,bundle,new_run):
    row=pending(root,run,program)
    from hand_view import readiness
    status=readiness(bundle,row,arm)
    require(status["ready"],"no_new_joint_camera_view")
    with (root/run/"alignment-consumed.json").open("x") as f:
        json.dump(dict(next_run=new_run,predicted_view=status,prior_image_reused=False),f)
    return status

