"""One explicit exposure. Pair camera time before waiting for the JPEG, depth and SSH exit."""
from __future__ import annotations

import json
import os
from pathlib import Path
import select
import shlex
import socket
import struct
import subprocess

from PIL import Image
from capture import Capture, COMMAND, calibrated
from camera_once import COLOR_K, DEPTH_K
from chair_evidence import inspect_rim,refine_observation
from policy import clock, ensure, site, np
from planning import Measured, dump
from real import decode, FRAME, VIEW
BASE=Path(__file__).resolve().parent
READER=BASE/"shutter"


def camera_times(meta):
    """Estimate device to monotonic offset only from stream metadata.

    A camera timestamp remains a device timestamp. This pairing is for
    stationary geometric inspection, never a motion authority.
    """
    mono=meta["mono_ns"]
    diagnostics={}
    mapped=[]
    for key,role in ((COLOR_K,"rgb"),(DEPTH_K,"depth")):
        stamp=meta[role+"_ns"]
        received=meta[role+"_receive_ns"]
        table=meta["info_times"][key]
        ensure(meta["open_mono_ns"]<=received<=mono and len(table)>=5,"missing_camera_clock")
        candidates=[(int(recorded),int(rx)) for recorded,rx in table
                    if 0<recorded and 0<rx<=mono and abs(recorded-stamp)<1_000_000_000]
        if len(candidates)>=3:
            offsets=[rx-s for s,rx in candidates]
            # Earliest arrival gives an upper bound, not exact shutter time.
            estimate=stamp+min(offsets)
            limit=min(estimate,received)
            ensure(0<=mono-limit<250_000_000 and estimate-received<25_000_000,
                   "unstable_device_clock_"+role)
            kind="camera_info_min_delay"
        else:
            ensure(0<=meta["wall_ns"]-stamp<250_000_000,"unmapped_device_clock_"+role)
            limit=stamp-(meta["wall_ns"]-mono)
            kind="wall_clock"
        diagnostics[role]=dict(reference=kind,received_ns=received,mono_estimate_ns=limit,
                               metadata_count=len(candidates))
        mapped.append(limit)
    return mapped,diagnostics


def pair_once(fd,out,shutter,bundle):
    """Run only the shutter binary. This path cannot select a controller."""
    ensure(site.fingerprint(site.POSE)=="cf36f11d2422c875c8ac00c0d9af1eca45071b047b24724df5abd3e1befda00f",
           "changed_vio_reader")
    cmd=site.vio_command()
    ensure(cmd[-1].count("timeout -k 2s 10s ")==1,"wrong_vio_command")
    cmd[-1]=cmd[-1].replace("timeout -k 2s 10s ","timeout -k 2s 42s ")
    parent,child=socket.socketpair(socket.AF_UNIX,socket.SOCK_SEQPACKET)
    with parent,child,site.POSE.open("rb") as script,(out/"vio.log").open("xb") as err:
        proc=subprocess.Popen(cmd,stdin=script,stdout=subprocess.PIPE,stderr=err,env=site.ENV)
        try:
            fds=(child.fileno(),fd,proc.stdout.fileno())
            process=subprocess.Popen([READER,"--pair-once",*map(str,fds),out],pass_fds=fds,
                                     stdin=subprocess.DEVNULL,env=site.ENV)
            child.close()
            try:
                parent.settimeout(18)
                pair=shutter.once(bundle,parent)
            finally:
                parent.close()
                try:
                    process.wait(timeout=6)
                except subprocess.TimeoutExpired:
                    process.terminate()
                    process.wait(timeout=4)
            ensure(process.returncode==0,"failed_exposure_pair")
            return pair
        finally:
            if proc.poll() is None:proc.terminate()
            try:proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
            proc.stdout.close()


def read_exact(pipe, size, deadline):
    chunks = bytearray()
    while len(chunks) < size:
        timeout = (deadline-clock()) / 1.e9
        ensure(timeout>0 and select.select([pipe],[],[],timeout)[0], "camera_transfer_timeout")
        chunk = os.read(pipe.fileno(),min(size-len(chunks),1<<17))
        ensure(chunk, "camera_stream_closed")
        chunks.extend(chunk)
    return bytes(chunks)


class SingleFrame(Capture):
    """Keep the camera protocol and the sealed NO_TX exposure association intact."""
    def __init__(self, folder, log):
        super().__init__(folder)
        self.log = log

    def once(self, bundle, peer):
        ensure(not self.attempted, "exposure_already_requested")
        ready = decode(peer.recv(FRAME+1), exposure=True)
        ensure(ready["flags"]==VIEW, "invalid_shutter_session")
        if self.log.get("resume"):
            from alignment_wait import consume
            root=self.folder.parent.parent
            self.log["view_before_capture"]=consume(root,self.log["resume"],self.log["package"]["program_version"],
                                         ready["q"][15:],bundle,self.folder.parent.name)
        self.folder.mkdir(mode=0o700)
        start = clock()
        deadline = start+17_000_000_000
        site.save(self.folder/"intent.json", dict(sensor_seq=ready["seq"],at_ns=start,limit=1))
        self.attempted = True
        self.log.update(capture_attempts=1, exposures=None)
        argv = [*site.MUX, site.PEER, "bash -c "+shlex.quote(COMMAND)]
        with (BASE/"camera_once.py").open("rb") as source, (self.folder/"onboard.log").open("xb") as err:
            with subprocess.Popen(argv,stdin=source,stdout=subprocess.PIPE,stderr=err,
                                  env=site.ENV,bufsize=0) as proc:
                try:
                    header = read_exact(proc.stdout,16,deadline)
                    tag,n,a,b = struct.unpack(">4sIII",header)
                    ensure(tag==b"G3V1" and 0<n<=65536 and 0<a<=12000000 and b==696320,
                           "camera_packet_size")
                    data = read_exact(proc.stdout,n,deadline)
                    meta = json.loads(data)
                    values = [meta[k] for k in ("rgb_ns","depth_ns","wall_ns","mono_ns")]
                    ensure(meta["domain"]==3 and meta["count"]==dict(rgb=1,depth=1) and
                           all(type(v) is int and 0<v<2**63 for v in values), "camera_source")
                    self.log["exposures"] = 1
                    paired=True
                    try:
                        estimates,details=camera_times(meta)
                        self.log["clock_estimate"]=details
                        peer.sendall(struct.pack("<6q",*values,*estimates))
                    except (OSError,ValueError,KeyError) as exc:
                        self.log["clock_issue"]=site.reason(exc)
                        paired=False
                    site.save(self.folder/"frame.json",meta)
                    payload = read_exact(proc.stdout,a+b,deadline)
                    # Retain this one original even if association is rejected.
                    (self.folder/"original.g3v1").write_bytes(header+data+payload)
                    ensure(paired,"exposure_reader_disconnected")
                    info,rgb,depth=meta,payload[:a],payload[a:]
                    snap = decode(peer.recv(FRAME+1), exposure=True)
                    stamp, = struct.unpack("<q",peer.recv(9))
                    ensure(ready["seq"]<snap["seq"] and snap["flags"]==VIEW and
                           0 <= stamp-snap["mapped"] < 2_500_000, "unpaired_exposure")
                    ensure(proc.wait(timeout=max(.01,(deadline-clock())/1.e9))==0 and
                           not proc.stdout.read(1), "camera_nonzero_or_extra_data")
                finally:
                    if proc.poll() is None:
                        proc.terminate()
                        try:
                            proc.wait(timeout=2)
                        except subprocess.TimeoutExpired:
                            proc.kill()
                            proc.wait()
        window=json.loads((self.folder.parent/"exposure-window.json").read_bytes())
        ensure(window["rgb_mapped_ns"]==stamp,"RGB_clock_changed")
        self.log["synchronization"] = dict(feedback_seq=snap["seq"], mapped_rgb_ns=stamp,
            source_synchronous=abs(info["rgb_ns"]-info["depth_ns"])<=5_000_000,
            static_scene_assumption=True,window=window,
            body_age_ms=(stamp-snap["mapped"])/1e6, left_age_ms=(stamp-snap["left_ns"])/1e6,
            right_age_ms=(stamp-snap["right_ns"])/1e6, vio_age_ms=(stamp-snap["pose_ns"])/1e6,
            rgb_depth_ms=(info["rgb_ns"]-info["depth_ns"])/1e6)
        return snap,stamp,info,rgb,depth

    def process(self,bundle,pair,model):
        snap,stamp,meta,rgb_data,depth_data=pair
        robot=Measured(bundle,snap)
        rgb,depth,cal=calibrated(meta,rgb_data,depth_data,robot,stamp)
        timing=self.log["synchronization"]
        cal["sync"].update(mode="static_inspection",measurement=timing,
                           clocks=self.log["clock_estimate"],exact_exposure_time=False)
        path=self.folder
        Image.fromarray(rgb).save(path/"rgb.png",compress_level=2)
        np.savez_compressed(path/"depth.npz",z=depth)
        site.save(path/"camera.json",cal)
        # An isolated chair measurement is useful for inspection even if a hand
        # is outside the image. It must not become an aligned observation.
        model.request(path,["chair","desk"])
        with np.load(path/"masks.npz",allow_pickle=False) as labels:
            hypotheses=json.loads((path/"wapr.json").read_bytes())["output"]
            rim=inspect_rim(labels,depth,cal["K"],hypotheses,robot.ops.region["grip_point_object_m"])
            self.log["rim"]=rim
        result=robot.register(path)
        refine_observation(robot,result,rim,depth,cal,hypotheses,path)
        site.save(path/"visible-rim.json",rim)
        view=result["vision"]
        align=cal["single_exposure_alignment"]
        view.update(frame_time_s=stamp/1e9,single_exposure_alignment=align)
        interval=timing["window"]
        static=(interval["peak_joint_change_rad"]<.09 and interval["peak_base_change_m"]<.015 and
                interval["peak_base_rotation_rad"]<.02)
        timing["quiet_interval"]=static
        if not static or not align["calibrated"] or align["static_mount"]:
            view.update(registered=False,calibration="unknown",guidance=None,
                        reason="camera_or_body_moved" if not static else
                              view.get("reason") or "insufficient_same_frame_shell_geometry")
            view.pop("registered_pose",None)
            view.pop("grasp_center_robot_m",None)
        result["hashes"]={file:site.fingerprint(path/file) for file in
                          ("rgb.png","depth.npz","camera.json","masks.npz","wapr.json","sam3.json")}
        ensure(result["hashes"]["rgb.png"]==result["registered_frame"],"frame_changed_after_inference")
        (path/"sensor.json").write_bytes(dump(result))
        self.log["detection"]={k:dict(points=d.get("n"),error=d.get("error"))
                               for k,d in result["details"].items()}
        if "chair" in result["measurement"] and view["registered"]:
            pose=np.asarray(view["registered_pose"],float)
            center=(pose@np.r_[robot.ops.region["grip_point_object_m"],1.])[:3]
            cam=(np.linalg.inv(np.asarray(cal["world_T_camera"]))@np.r_[center,1.])[:3]
            if cam[2]>0 and np.isfinite(cam).all():
                u,v,_=np.asarray(cal["K"])@cam/cam[2]
                self.log["chair_point"]=dict(frame_id=view["frame_id"],source="sam3_wapr_chair_upper",
                    pixel_uv=[round(float(u),1),round(float(v),1)],camera_xyz_m=cam.tolist(),
                    robot_flz_m=view.get("grasp_center_robot_m") if view["registered"] else None,
                    in_view=bool(0<=u<cal["width"] and 0<=v<cal["height"]),dispatchable=False)
                print("椅背上缘中心（正立 RGB 像素）",self.log["chair_point"]["pixel_uv"],
                      "机体坐标（米）",self.log["chair_point"]["robot_flz_m"],flush=True)
        return robot,view

