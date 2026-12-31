"""Current snapshot binding functions from motion_binding, no scene services."""
import numpy as np
import json, hashlib
SIDES = ("left","right")
def plain(v):
    if isinstance(v,np.ndarray):return v.tolist()
    if isinstance(v,np.generic):return v.item()
    if isinstance(v,(set,tuple)):return list(v)
    raise TypeError(type(v).__name__)

def digest(v):
    return hashlib.sha256(json.dumps(v,default=plain,sort_keys=True,allow_nan=False,separators=(",",":")).encode()).hexdigest()

def state_id(p):
    return digest([p.motion_session,p.motion_branch,p.motion_revision,p.actions,getattr(p,"frame",None)])

def objects(p):
    view=getattr(p,"latest",None) or {}
    if view.get("stale") is not False or not p.frame or p.frame!=view.get("frame_id"):return {}
    if p.motion_task=="chair_approach_grip":
        seat=p.last_registration
        if seat is None and getattr(p,"frame_lock",None) and p.frame_lock.get("source_frame")==p.frame:
            seat=p.frame_lock["seat"]
        return {} if seat is None else {"chair_upper":np.asarray(seat).copy()}
    return {k:np.asarray(v["world_T_object"],float) for k,v in p.registrations.items()
        if v.get("pose_source")=="current" and v.get("frame_id")==p.frame and v.get("observation_id")==p.frame}

def candidate(p,cid,side):
    entry=p.motion_candidates.get(cid)
    if entry:
        if entry["side"]!=side or entry["frame"]!=p.frame or entry["object_id"] not in objects(p):
            raise ValueError("expired_candidate")
        return entry
    if cid not in p.motion_registered:raise ValueError("candidate_not_current")
    c=p.grasps.get(cid)
    if not c or c.get("side")!=side:raise ValueError("candidate_not_current")
    key=c["binding"]["identity"]["object_id"]
    if key not in objects(p):raise ValueError("not_currently_registered")
    poses={};fingers={}
    for phase in ("pregrasp","grasp","squeeze"):
        x,g=p.controller.waypoint(side,dict(candidate=cid,stage=phase))
        poses[phase]=np.array(x).copy()
        fingers[phase]=p.host.hands[side].profile.vector(g)
    return dict(side=side,object_id=key,frame=p.frame,poses=poses,digits=fingers,
                identity=digest([p.frame,cid,side,key,c["binding"]]))
