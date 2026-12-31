"""Explicit, single Insight9 measurement. No interpolation or task action."""
import io
import os
import json
from pathlib import Path
import shlex
import struct
import subprocess as sp
import numpy as np
from PIL import Image
from scipy.spatial.transform import Rotation
from policy import site,HERE,ensure,clock,SIDES
from planning import Measured,dump,tf
import preflight as p

RGB="camera_camera_rgb"
DEPTH="camera_camera_depth"
LEFT="camera_camera_left"
COMMAND=("set -e; source /opt/ros/humble/setup.bash >/dev/null; "
        "export ROS_DOMAIN_ID=3 RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_LOCALHOST_ONLY=0 "
        "OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1; "
        "unset CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE; "
        "exec timeout -k 2s 13s /usr/bin/python3 -Bu -")


def parse(blob):
    ensure(len(blob)>16,"camera_empty")
    kind,n,a,b=struct.unpack_from(">4sIII",blob)
    ensure(kind==b"G3V1" and 0<n<=65536 and 0<a<=12000000 and b==696320 and
           16+n+a+b==len(blob),"camera_payload")
    meta=json.loads(blob[16:16+n])
    stamps=[meta[k] for k in ("rgb_ns","depth_ns","wall_ns","mono_ns")]
    ensure(all(type(k) is int and k>0 for k in stamps) and meta["domain"]==3 and
           meta["count"]==dict(rgb=1,depth=1) and abs(stamps[0]-stamps[1])<=5000000 and
           0<meta["opened_ns"]<=min(stamps[:2])<=max(stamps[:2])<=stamps[2] and
           stamps[2]-min(stamps[:2])<250000000,"camera_exposure_alignment")
    return meta,blob[16+n:16+n+a],blob[-b:]


def calibrated(meta,rgb16,z16,robot,stamp):
    from rsi_vision import insight9
    from rsi_sim2real.alignment import register,wrist_surfaces
    import mujoco as mj
    ensure(meta["domain"]==3,"wrong_RGBD_domain")
    names=meta["publishers"]
    ids={s[:24] for rows in names.values() for s in rows}
    ensure(len(ids)==1 and int(next(iter(ids)),16)>0,"multiple_RGBD_origins")
    # Reuse the CameraInfo checks, without representing this as metadata-only I/O.
    p.intrinsics({k:len(v) for k,v in names.items()},meta["info"])
    binding=insight9.camera_config()
    def transform(frame):
        parent,t,q=meta["tf"][frame]
        ensure(parent==LEFT and np.shape(t)==(3,) and np.shape(q)==(4,) and
            abs(np.linalg.norm(q)-1)<1e-4,"unrecognized_depth_mount")
        T=np.eye(4)
        T[:3,:3]=Rotation.from_quat(q).as_matrix()
        T[:3,3]=t
        return tf(T)
    a,b=insight9.lens(upright=False),insight9.lens("depth",upright=False)
    left_depth=transform(DEPTH)
    ensure(np.allclose(left_depth,np.eye(4),rtol=0,atol=1e-6) and
        np.allclose(np.linalg.inv(transform(RGB))@left_depth,
                    np.linalg.inv(a["body_T_camera"])@b["body_T_camera"],atol=1e-6,rtol=0),
        "changed_camera_extrinsics")
    with Image.open(io.BytesIO(rgb16)) as im:
        ensure(im.format=="JPEG" and im.size==(1088,1920),"jpeg_resolution")
        rgb=np.asarray(im.convert('RGB'))[::-1,::-1].copy()
    raw=np.frombuffer(z16,"<u2").reshape(640,544)[::-1,::-1]
    meters=np.where(raw==65535,0.,raw*.001)
    depth,_=insight9.Registration(binding).align(meters)
    ensure(int(np.count_nonzero(depth))>0 and np.isfinite(depth).all(),"no_valid_depth")
    w=robot.walker
    def lens(role):
        cfg=insight9.lens(role)
        return dict(width=cfg["width"],height=cfg["height"],K=np.asarray(cfg["K"]).tolist(),
                    world_T_camera=insight9.mounted(cfg,robot.d.xpos[w.torso],robot.d.xmat[w.torso]).tolist())
    cal=dict(**lens("rgb"),depth_source=lens("depth"),camera_id=binding["id"],near_m=binding["near_m"],
        profile=binding["profile"],source="Insight9",orientation="upright",time_s=stamp/1e9,
        axes="OpenCV: right, down, forward",depth_registration="left_to_rgb_zbuffer",
        depth_unit="metre",depth_kind="optical_z",missing_depth=0.,pixel_origin="top_left_pixel_center",
        profile_sha256=insight9.PIN,calibration_qualified=False,field_extrinsics_qualified=None,
        rgb_ns=meta["rgb_ns"],depth_ns=meta["depth_ns"],feedback_ns=robot.ns,
        sync=dict(mode="direct",delta_ns=meta["rgb_ns"]-meta["depth_ns"],
            registered_pixels=int(np.count_nonzero(depth)),feedback_delta_ns=stamp-robot.ns))
    shells=[]
    for g,surface in wrist_surfaces(robot.m):
        b=int(robot.m.geom_bodyid[g])
        R=np.empty(9)
        mj.mju_quat2Mat(R,robot.m.geom_quat[g])
        v=surface@R.reshape(3,3).T+robot.m.geom_pos[g]
        shells.append(v@robot.d.xmat[b].reshape(3,3).T+robot.d.xpos[b])
    ensure(shells,"Revo2_housings_missing")
    result=register(cal,depth,shells,mount=None)
    return rgb,depth,result


class Capture:
    def __init__(self,folder):
        self.folder=folder
        self.attempted=False

    def once(self,bundle,peer):
        from real import decode,FRAME,VIEW
        ensure(not self.attempted,"single_exposure_already_used")
        ready=decode(peer.recv(FRAME+1),exposure=True)
        ensure(ready["flags"]==VIEW,"inactive_shutter")
        self.attempted=True
        source=(HERE/"one_frame.py").read_bytes()
        self.folder.mkdir(mode=0o700)
        site.save(self.folder/"intent.json",dict(sensor_seq=ready["seq"],at_ns=clock(),limit=1))
        with (self.folder/"onboard.log").open("xb") as e:
            result=sp.run([*site.MUX,site.PEER,"bash -c "+shlex.quote(COMMAND)],
                    input=source,env=site.ENV,stdout=sp.PIPE,stderr=e,timeout=17)
        ensure(result.returncode==0,"Insight9_callback_failed_no_retry")
        meta,rgb,depth=parse(result.stdout)
        peer.sendall(struct.pack("<4q",*(meta[k] for k in ("rgb_ns","depth_ns","wall_ns","mono_ns"))))
        site.save(self.folder/"frame.json",meta)
        snap=decode(peer.recv(FRAME+1),exposure=True)
        stamp,=struct.unpack("<q",peer.recv(9))
        ensure(ready["seq"]<snap["seq"] and snap["flags"]==VIEW and
               0<=stamp-snap["mapped"]<2500000,"unpaired_exposure")
        return snap,stamp,meta,rgb,depth

    def process(self,bundle,pair,model):
        snap,stamp,meta,rgb_data,depth_data=pair
        robot=Measured(bundle,snap)
        rgb,depth,cal=calibrated(meta,rgb_data,depth_data,robot,stamp)
        path=self.folder
        Image.fromarray(rgb).save(path/"rgb.png",compress_level=2)
        np.savez_compressed(path/"depth.npz",z=depth)
        site.save(path/"camera.json",cal)
        align=cal["single_exposure_alignment"]
        ensure(align["calibrated"] and not align["static_mount"],"insufficient_same_frame_shell_geometry")
        model.request(path,["chair","desk"])
        result=robot.register(path)
        result["vision"]["frame_time_s"]=stamp/1e9
        result["vision"]["single_exposure_alignment"]=align
        result["hashes"]={file:site.fingerprint(path/file) for file in
                          ("rgb.png","depth.npz","camera.json","masks.npz","wapr.json","sam3.json")}
        ensure(result["hashes"]["rgb.png"]==result["registered_frame"],"frame_changed_after_inference")
        (path/"sensor.json").write_bytes(dump(result))
        return robot,result["vision"]

