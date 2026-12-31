"""On-site door vision registration for microwave_open_only.

Uses the existing single-exposure RGB-D session and deployed SAM3/WAPR plus
visual_fit door CAD registration. No motion, no task score and no fabricating
of contacts or grip success.
"""
from __future__ import annotations
from pathlib import Path
import json
import numpy as np
from single_frame import SingleFrame as Source, Measured, calibrated, Image, site, dump
from frame_alignment import raised_camera

HERE=Path(__file__).resolve().parent
ASSETS=HERE/"door_assets"
DOOR_REGION={
    "vertical_handle": {
        "name":"vertical_handle", "part":"handle", "region":"vertical",
        "bounds_object_m":[[-.0075,-.0105,-.073],[.0075,.0105,.073]],
        "axis_object":[0.,0.,1.], "approach_object":[1.,0.,0.],
        "opening_m":.009, "radius_m":.0075, "grip_point_object_m":[0.,0.,.031],
    }
}

def _finite_pose(value):
    try:
        T=np.asarray(value,float)
        return (T.shape==(4,4) and np.isfinite(T).all()
                and np.linalg.norm(T[3]-[0,0,0,1])<1e-8
                and np.linalg.norm(T[:3,:3].T@T[:3,:3]-np.eye(3))<1e-5
                and np.linalg.det(T[:3,:3])>.99)
    except (TypeError,ValueError):
        return False

def _project(cal,point):
    T=np.asarray(cal["world_T_camera"],float)
    c=np.linalg.inv(T)@np.r_[np.asarray(point,float),1.]
    if c[2]<=.01:return None
    uv=np.asarray(cal["K"],float)@c[:3]/c[2]
    return [float(uv[0]),float(uv[1])]

def _overlay(image,cal,points,path):
    from PIL import ImageDraw
    im=Image.fromarray(image); draw=ImageDraw.Draw(im)
    colors=[(255,0,0),(0,255,0),(0,128,255)]
    for (label,point),color in zip(points,colors):
        uv=_project(cal,point)
        if uv is None:continue
        u,v=uv; r=9
        draw.ellipse((u-r,v-r,u+r,v+r),outline=color,width=3)
        draw.line((u-14,v,u+14,v),fill=color,width=2)
        draw.line((u,v-14,u,v+14),fill=color,width=2)
        draw.text((u+12,v+10),label,fill=color)
    im.save(path)

def register_door(robot,path,cal,stamp):
    """Return D0373-style vision plus local diagnostic. Registration is honest:
    only a door fit whose handle depth evidence passed is marked current."""
    ops=robot.ops
    fit=ops.visual_fit
    old_root=fit.W
    fit.W=ASSETS
    try:
        measurement,details=fit.detect(Path(path),robot.records()["palms"])
    finally:
        fit.W=old_root
    frame_id=site.fingerprint(Path(path)/"rgb.png")
    frame_time_s=stamp/1e9
    align=cal.get("single_exposure_alignment") or {}
    calibration="current" if align.get("calibrated") is True else "unknown"
    registered={}
    targets={}
    door_detail=details.get("door") or {}
    door_pose=measurement.get("door")
    if door_pose is not None and not door_detail.get("error") and _finite_pose(door_pose):
        T=np.asarray(door_pose,float)
        samples=int(door_detail.get("n") or 0)
        handle_range=door_detail.get("handle_range")
        supported=bool(samples>0 and isinstance(handle_range,list) and len(handle_range)==2)
        item=dict(object_id="door",instance_id="door",cad="door",
            observation_id=frame_id,frame_id=frame_id,
            frame_time_s=frame_time_s,depth_time_s=frame_time_s,
            pose_source="current",source="sam3_wapr_rgbd",calibration=calibration,
            world_T_object=T.tolist(),samples=samples,
            fit_score=float(door_detail.get("inliers") or 0),
            regions={k:dict(v) for k,v in DOOR_REGION.items()},
            panel_only=False,measurement_age_s=0.0)
        registered["door"]=item
        targets["door"]=dict(found=True,count=1,
            instances={"door":dict(object_id="door",cad="door",
                fit_score=item["fit_score"],samples=samples,
                component=dict(supported=supported,panel_supported=supported,
                    region="vertical_handle",grip_points=samples,
                    front_depth=door_detail.get("front_depth"),
                    handle_range=handle_range,inliers=door_detail.get("inliers")))})
    else:
        targets["door"]=dict(found=False,count=0,
            reason=door_detail.get("error") or "door_fit_unavailable")
    desk_pose=measurement.get("desk")
    if desk_pose is not None and _finite_pose(desk_pose) and not (details.get("desk") or {}).get("error"):
        d=details.get("desk") or {}
        registered["desk"]=dict(object_id="desk",instance_id="desk",cad="desk",
            observation_id=frame_id,frame_id=frame_id,frame_time_s=frame_time_s,
            depth_time_s=frame_time_s,pose_source="current",source="sam3_wapr_rgbd",
            calibration=calibration,world_T_object=np.asarray(desk_pose,float).tolist(),
            samples=int(d.get("n") or 0),fit_score=0.0)
        targets["desk"]=dict(found=True,count=1,instances={"desk":dict(object_id="desk",cad="desk")})
    missing=[k for k in ("door",) if k not in registered]
    if registered:
        registered_items=dict(registered)
    else:
        registered_items={}
    vision=dict(status="captured",stale=False,frame_id=frame_id,
        observation_id=frame_id,frame_time_s=frame_time_s,
        source="sam3_wapr_rgbd",calibration=calibration,
        calibration_qualified=False,field_extrinsics_qualified=None,
        navigation_only=False,invalidated={},targets=targets,
        registered=registered_items,
        registration_frames={k:frame_id for k in registered},
        _registration_status=dict(
            door_registered="door" in registered,
            missing=missing, details={k:{kk:(vv if not isinstance(vv,np.ndarray) else vv.tolist())
                 for kk,vv in (v or {}).items() if kk!="raw"}
                 for k,v in details.items()},
            prompts={"door":"microwave oven door","desk":"desk"}))
    diagnostic=dict(frame_id=frame_id,frame_time_s=frame_time_s,
        calibration=calibration,single_exposure_alignment=align,
        door_registered="door" in registered,
        door_pose=registered.get("door",{}).get("world_T_object"),
        door_details=vision["_registration_status"]["details"].get("door"),
        targets=targets,registered=list(registered))
    return dict(vision=vision,diagnostic=diagnostic,measurement=measurement,details=details)

def sensor_document(vision,exposure_seq,hashes,calibration):
    """Evidence document consumed by ready_service.attach_environment."""
    return dict(vision=vision, registered_frame=vision["frame_id"],
                exposure_seq=int(exposure_seq), hashes=hashes,
                offset=dict(source=calibration, bias=None))

def annotate(image,cal,vision,path):
    pts=[]
    door=(vision.get("registered") or {}).get("door")
    if door and _finite_pose(door.get("world_T_object")):
        T=np.asarray(door["world_T_object"],float)
        pts.append(("door",T[:3,3]))
        pts.append(("handle",(T@np.r_[0.,0.,.031,1.])[:3]))
        pts.append(("axis",(T@np.r_[0.,0.,.10,1.])[:3]))
    _overlay(image,cal,pts,path)

class DoorFrame(Source):
    """Single explicit exposure; uses the same camera pairing as the field entry."""

    @staticmethod
    def quiet_capture(timing):
        interval=timing["window"]
        return (interval["peak_joint_change_rad"]<.09 and interval["peak_base_change_m"]<.015
                and interval["peak_base_rotation_rad"]<.02)
    def process(self,bundle,pair,model):
        snap,stamp,meta,rgb_data,depth_data=pair
        robot=Measured(bundle,snap)
        rgb,depth,cal=calibrated(meta,rgb_data,depth_data,robot,stamp)
        if self.log.get("session_frame", 0) >= 2 and not (cal.get("single_exposure_alignment") or {}).get("calibrated"):
            try:
                cal=raised_camera(robot,depth,cal)
            except (ValueError,np.linalg.LinAlgError) as err:
                self.log["raised_alignment_issue"]=str(err)
        path=self.folder
        Image.fromarray(rgb).save(path/"rgb.png",compress_level=2)
        np.savez_compressed(path/"depth.npz",z=depth)
        site.save(path/"camera.json",cal)
        model.request(path,["door","desk"])
        result=register_door(robot,path,cal,stamp)
        vision=result["vision"]
        timing=self.log.get("synchronization")
        if isinstance(timing,dict):
            timing["quiet_interval"]=self.quiet_capture(timing)
        align=cal.get("single_exposure_alignment") or {}
        vision["single_exposure_alignment"]=align
        hashes={f:site.fingerprint(path/f) for f in
            ("rgb.png","depth.npz","camera.json","masks.npz","wapr.json","sam3.json")}
        result["diagnostic"]["hashes"]=hashes
        # Compatible with ready_service.attach_environment for the live entry:
        # same exposure, same image hash and honest unknown hand-camera bias.
        sensor=sensor_document(vision,snap["seq"],hashes,vision["calibration"])
        site.save(path/"sensor.json",sensor)
        annotate(rgb,cal,vision,path/"registration.png")
        site.save(path/"door-registration.json",result["diagnostic"])
        self.log["door_registration"]=result["diagnostic"]
        self.log["detection"]={k:dict(points=d.get("n"),error=d.get("error"))
                               for k,d in result["details"].items()}
        return robot,vision
