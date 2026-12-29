"""Isolated S0 TensorRT + MuJoCo diagnostics. Never imports the field launcher or runs an owner."""
from __future__ import annotations

import argparse
import copy
import contextlib
import fcntl
import hashlib
import json
import os
from pathlib import Path
import socket
import struct
import subprocess as sp
import sys
import time
import numpy as np

TEST=Path(__file__).resolve().parent
sys.path[:0]=[str(TEST.parent),str(TEST)]
from common import (ROOT,HERE,HEAD,FRAME,SPREAD,RAISE,STATIC,COMPACT,WALK,GRIP,PROJECT,site,ensure,signature,
                    stream_recv,stream_send,inside,acceptable)
import field_mount,field_view,standing_spread,ready_service,binding
import hand_view
from reference import path_bytes,startup_binding
from planning import rad_to_revo
from build_local import GPU,MT
import mujoco as mj

REC=ROOT/"data/hardware/chair3-preflight-s0-07c6in6t"
LOCK=MT.parent/"vision"/(GPU+".lock")
SOURCE="robot37.fp32.plan"
FK="fk.fp32.plan"
ACK=struct.Struct("<qq")


def payload(state):
    t=time.monotonic_ns()
    x=np.concatenate([state[k] for k in ("q","dq","tau","imu","root","velocity","fingers","rates","current")])
    frame=struct.pack("<12q",state["seq"],1,1,t,t,t,t,t,t,t,t,8)+x.astype("<f8").tobytes()
    ensure(len(frame)==FRAME and np.isfinite(x).all(),"test sensor layout")
    return frame


def pipe_read(f,n):
    result=bytearray()
    while len(result)<n:
        block=f.read(n-len(result))
        if not block:raise RuntimeError("model_test_peer_closed")
        result.extend(block)
    return bytes(result)


def check_exe(exe):
    ensure(exe.name=="model_only" and exe.resolve()==exe and exe.is_file(),"test executable only")
    ld=sp.check_output(["/usr/bin/ldd",exe],text=True)
    syms=sp.check_output(["/usr/bin/nm","-D",exe],text=True)
    ensure(not any(tag in ld for tag in ("libdds","unitree_sdk","not found")) and
           not any(tag in syms for tag in ("dds_","create_writer","socket@","connect@","sendto@")),
           "test transport dependency")
    ensure(all(str(ROOT/k) in ld for k in ("data/hardware/ws2-import/runtime/libnvinfer.so.10",
             "data/validation/rsi-compact-20261224/sim-deps/mujoco/libmujoco.so.3.3.6")),"unexpected libraries")


class MeasuredTimeline:
    """One timestamp pair per accepted policy step, without any recorded outputs.

    Place each recorded read and return on a 2.5 ms *physics* grid. Use the
    accumulated time for rounding. Network/sensor latency and the time between
    accepted measurements may both vary, including drops. There is no 8-tick
    controller requirement. The model never loads any recorded motor target.
    """
    dt=2_500_000
    def __init__(self,folder):
        from field_host import POLICY
        pin=json.loads((folder/"return-audit.json").read_bytes())["files"]["policy.bin"]
        ensure(signature(folder/"policy.bin")==pin,"timing file mismatch")
        info=json.loads((folder/"native.json").read_bytes())
        pairs=[(r[1],r[5]) for r in POLICY.iter_unpack((folder/"policy.bin").read_bytes()) if r[6]==2]
        self.count=len(pairs)
        ensure(self.count==info["accepted"]>200,"too few acceptance times")
        t=np.asarray(pairs,dtype=np.int64)
        self.offset=t[:,0]-t[0,0]
        self.delay=t[:,1]-t[:,0]
        self.length=int(self.offset[-1])+20_000_000
        self.deltas=np.diff(np.r_[self.offset,self.length])
        ensure(np.all((self.delay>0)&(self.delay<20_000_000)&(self.delay<self.deltas)),
               "timing model expects increasing non-overlapping intervals")
        self.info=dict(input=folder.name,policy_digest=pin,accepted_pairs=len(pairs),
            quantization_ms=2.5,cycle_time_s=self.length/1e9,wrap_uses_last_interval_ms=20,
            measured_period_ms=np.percentile(self.deltas[:-1],[0,50,99,100])/1e6,
            measured_delay_ms=np.percentile(self.delay,[0,50,99,100])/1e6,
            uses_recorded_commands=False)

    def stamp(self,k):
        n,j=divmod(k,self.count)
        return n*self.length+int(self.offset[j])

    def grid(self,t):
        return (t+self.dt//2)//self.dt

    def advances(self,k):
        t=self.stamp(k)
        origin=self.grid(t)
        steps=self.grid(self.stamp(k+1))-origin
        delay=self.grid(t+int(self.delay[k%self.count]))-origin
        ensure(0<=delay<=steps and 0<steps<=24,"invalid timing step")
        return delay,steps


@contextlib.contextmanager
def client(exe,out):
    check_exe(exe)
    ensure(not os.path.lexists(REC.parent/"g0001-owner-unreconciled"),"field session active")
    ensure(LOCK.is_file() and not LOCK.is_symlink(),"lock unavailable")
    with LOCK.open("rb") as guard:
        fcntl.flock(guard,fcntl.LOCK_EX|fcntl.LOCK_NB)
        gpu=sp.check_output(["/usr/bin/nvidia-smi","-i",GPU,
            "--query-gpu=uuid,name,memory.free,utilization.gpu","--format=csv,noheader,nounits"],text=True)
        uid,name,free,busy=map(str.strip,gpu.strip().split(","))
        ensure(uid==GPU and name=="NVIDIA GeForce RTX 5070 Ti Laptop GPU" and int(free)>3000 and int(busy)<30,
               "GPU unavailable")
        left,right=socket.socketpair(socket.AF_UNIX,socket.SOCK_SEQPACKET)
        a,b=socket.socketpair()
        with left,right,a,b,(out/"reference.log").open("xb") as rlog,(out/"model.log").open("xb") as log:
            a.settimeout(45)
            worker=sp.Popen([sys.executable,"-IBu",HERE/"reference.py",str(right.fileno()),str(b.fileno())],
                 pass_fds=(right.fileno(),b.fileno()),stdin=sp.DEVNULL,stdout=rlog,stderr=rlog,
                 env=dict(site.ENV,CUDA_VISIBLE_DEVICES="",PYTHONNOUSERSITE="1"))
            model=None
            right.close();b.close()
            try:
                ensure(stream_recv(a)==startup_binding(field_mount.installed()),"reference binding")
                model=sp.Popen([exe,"--local-mujoco",str(left.fileno())],pass_fds=(left.fileno(),),
                     env=dict(site.ENV,CUDA_VISIBLE_DEVICES=GPU,CUDA_CACHE_DISABLE="1"),
                     stdin=sp.PIPE,stdout=sp.PIPE,stderr=log)
                left.close()
                ensure(pipe_read(model.stdout,8)==b"MODEL-37","engine greeting")
                yield model,a
            finally:
                if model is not None:
                    try:model.stdin.close()
                    except BrokenPipeError:pass
                    try:model.wait(timeout=8)
                    except sp.TimeoutExpired:model.terminate();model.wait(timeout=4)
                    model.stdout.close()
                a.close();left.close()
                try:worker.wait(timeout=8)
                except sp.TimeoutExpired:worker.terminate();worker.wait(timeout=4)
            ensure(worker.returncode==model.returncode==0,"inference worker failed")


class Plant:
    def __init__(self,bundle,s,delay):
        self.bundle=bundle
        self.origin=ready_service.new_robot(bundle,s)
        self.m,self.d=self.origin.m,self.origin.d
        self.arm=bundle[2]
        self.ticks=0
        self.physics=0
        self.delay=delay
        self.samples=[]
        self.commit=0
        self.timings=[]
        self.last=None
        self.clip=0
        self.anchor=None
        ensure(self.m.opt.timestep==.0025 and len(self.arm.a)==29,"simulation layout")
        self.initial=s
        self.d.time=0.
        for side,h in self.origin.hands.items():
            self.d.ctrl[h.aids]=h.state["command"]
        # Root z is VIO-referenced. Translate the *simulation* scene once so
        # the lowest sole is at the floor; do not constrain the feet or freeze any joint.
        mj.mj_forward(self.m,self.d)
        self.ground=self.m.geom("ground").id
        self.soles=set(self.origin.walker.feet)
        self.unexpected_contact=set()
        self.robot_mask=self.m.body_rootid[self.m.geom_bodyid]==self.origin.walker.base
        contacts=[c.dist for c in self.d.contact if self.ground in (c.geom1,c.geom2)
                  and (self.m.geom_bodyid[c.geom1] in self.soles or self.m.geom_bodyid[c.geom2] in self.soles)]
        self.shift=-min(contacts) if contacts else 0.
        if abs(self.shift)>=.025:
            raise ValueError(f"initial floor alignment {self.shift*1000:.3f} mm outside 25 mm test scope")
        self.d.qpos[2]+=self.shift
        mj.mj_forward(self.m,self.d)
        self.last_z=self.d.qpos[2]
        self.initial_stance=self.measure()
        self.feet=self.d.xpos[self.origin.walker.feet].copy()
        self.min_z=1e6
        self.max_tilt=self.max_drift=0.
        self.sensor_clip=0.
        self.state_limit=False

    def measure(self):
        v=self.d.qvel
        m=self.m
        q=self.d.qpos
        fingers=[]
        for side in ("left","right"):
            hand=self.origin.hands[side]
            profile=hand.profile
            enc=q[hand.qadr[hand.active_rows]]
            bounded=np.clip(enc,profile.lower,profile.upper)
            self.sensor_clip=max(getattr(self,"sensor_clip",0.),float(np.max(abs(bounded-enc))))
            fingers.extend(rad_to_revo(profile,bounded))
        x=dict(seq=self.ticks+1,mapped=1_000_000_000+self.physics*2_500_000,
            q=q[self.arm.q].copy(),dq=v[self.arm.v].copy(),tau=self.d.qfrc_actuator[self.arm.v].copy(),
            root=q[:3].copy(),imu=np.r_[q[3:7],v[3:6]],velocity=v[:3].copy(),fingers=np.array(fingers),
            rates=np.zeros(12),current=np.zeros(12))
        if self.anchor is not None:x["anchor"]=self.anchor.copy()
        return x

    def advance(self,cmd):
        ar=self.arm
        dd=self.d
        if isinstance(self.delay,MeasuredTimeline):delay,steps=self.delay.advances(self.ticks)
        else:
            delay=self.delay[self.ticks%len(self.delay)] if isinstance(self.delay,list) else self.delay
            steps=8
        for k in range(steps):
            q,kp,kd=self.last if self.last is not None and k<delay else cmd
            effort=(kp*(q-dd.qpos[ar.q])-kd*dd.qvel[ar.v])
            dd.ctrl[ar.a]=np.clip(effort/ar.gear,*ar.band.T)
            mj.mj_step(self.m,dd)
            self.physics+=1
            pairs=dd.contact.geom
            for a,b in pairs[self.robot_mask[pairs[:,0]]!=self.robot_mask[pairs[:,1]]]:
                if a!=self.ground and b!=self.ground:
                    self.unexpected_contact.add((int(a),int(b)))
            ensure(not self.unexpected_contact,"unexpected_environment_contact")
            self.min_z=min(self.min_z,float(dd.qpos[2]))
            for link in (self.origin.walker.base,self.origin.walker.torso):
                tilt=float(np.rad2deg(np.arccos(np.clip(dd.xmat[link,8],-1,1))))
                self.max_tilt=max(self.max_tilt,tilt)
            self.max_drift=max(self.max_drift,float(np.max(np.linalg.norm(
                 dd.xpos[self.origin.walker.feet,:2]-self.feet[:,:2],axis=1))))
            ensure(np.isfinite(dd.qpos).all() and abs(dd.time-self.physics*.0025)<1e-6,
                   "physics state invalid")
            ensure(self.max_tilt<20,"simulation_tilt_limit")
        self.last=cmd
        self.ticks+=1

    def step(self,model,kind=STATIC,token=0,index=0,length=0,*,digits=None,phase=None):
        state=self.measure()
        model.stdin.write(HEAD.pack(state["seq"],kind,token,index,37,length)+payload(state))
        model.stdin.flush()
        h=HEAD.unpack(pipe_read(model.stdout,HEAD.size))
        ensure(h[0]==state["seq"] and h[2]==self.commit and h[4:]==(kind,index),"engine progress")
        data=np.frombuffer(pipe_read(model.stdout,(87+80)*8),dtype="<f8")
        ensure(np.isfinite(data).all(),"invalid test response")
        self.timings.append(h[1])
        self.clip=h[3]
        self.anchor=data[87:].reshape(5,4,4)
        if kind==GRIP:
            import empty_grip
            which,=struct.unpack("<q",pipe_read(model.stdout,8))
            values=np.frombuffer(pipe_read(model.stdout,96),dtype="<f8")
            ensure(which==phase and np.array_equal(values,digits),"simulation_digit_identity")
            from reference import PROMPT_BYTES
            self.last_grasp_prompt=pipe_read(model.stdout,PROMPT_BYTES)
            empty_grip.actuators(self,values)
        else:ensure(digits is None and phase is None,"unexpected_digits")
        self.advance(data[:87].reshape(3,29))
        model.stdin.write(ACK.pack(state["seq"],1))
        model.stdin.flush()
        self.commit+=1
        row=self.measure()
        self.samples.append((self.commit,kind,index,self.max_tilt,self.max_drift,*np.rad2deg(row["q"][[16,23]])))
        return row

    def trajectory(self,model,control,kind,ref,correct=-1):
        nonce=200+kind
        data=path_bytes(kind,nonce,[(ref,None)],correct)
        stream_send(control,data)
        answer=stream_recv(control)
        count=ref.n+(34 if kind==WALK else 1)
        ensure(struct.unpack("<3q",answer[:24])==(kind,nonce,count) and
               answer[24:]==hashlib.sha256(data).digest(),"reference size")
        rows=[self.step(model,kind,nonce,index,count) for index in range(count)]
        if kind==WALK:return rows
        # Keep only non-command observations of reference displacement.
        self.last_adjustment=np.array([s["anchor"][:,:3,3]-ref.markers[i] for i,s in enumerate(rows)])
        ensure(not np.any(self.last_adjustment[:,:3]),"ankle or torso reference changed")
        return rows

    def dwell(self,model,rows):
        # This fixture advances a simulated static plant. No new movement
        # reference and no exposure are introduced. The physical adapter
        # obtains additional observations from its already-running stance.
        if not isinstance(self.delay,MeasuredTimeline):return []
        origin=rows[-1]["mapped"]
        clock=[origin]
        def read():
            value=self.step(model)
            clock[0]=value["mapped"]
            return value
        return ready_service.settle_readbacks(rows,read,now=lambda:clock[0],
                                             wait=lambda seconds:None)


def evaluate(bundle,model,control,out,report,plant,options):
    report["phase"]="static"
    for _ in range(150):plant.step(model)
    settle=standing_spread.Settle()
    drift=standing_spread.JointSettle()
    k=ready_service.new_robot(bundle,plant.measure()).prepare().k
    for _ in range(500):
        s=plant.step(model)
        robot=ready_service.new_robot(bundle,s)
        obs=standing_spread.support_sample(robot,k)
        steady=drift.observe(s,obs["quiet"])
        if settle.observe(obs) and steady:break
    else:raise ValueError("standing_not_settled")
    report["settle_ticks"]=plant.ticks
    report["static_diagnostic"]=dict(peak_tilt_deg=plant.max_tilt,
        peak_xy_vs_initial_mm=1000*plant.max_drift,anchor_source="first simulated observation")
    report["phase"]="spread_preview"
    robot.prepare()
    robot.track_palms=options.feedback=="hand-xyz"
    saved=inside({k:s[k] for k in ("seq","mapped","root","imu","q","dq","velocity","fingers","rates","anchor")})
    (out/"model-start-O.json").write_text(json.dumps(saved,allow_nan=False,indent=2)+"\n")
    report["geometry_code_sha256"]=signature(HERE/"view_clearance.py")
    report["initial_model_sample_sha256"]=signature(out/"model-start-O.json")
    job=standing_spread.plan(robot,s,assessment_log=lambda x:report.update(preview=inside(x)))
    report["predicted_outward_mm"]=job.public["predicted_outward_mm"]
    report["phase"]="spread"
    ss=plant.step(model)
    ensure(ready_service.same_pose(s,ss),"state changed before spread")
    standing_spread.verify_start(ready_service.new_robot(bundle,ss),ss,job)
    import terminal_feedback
    adjust=terminal_feedback.HAND_XYZ if options.feedback=="hand-xyz" else -1
    received=plant.trajectory(model,control,SPREAD,job.raw["reference"],adjust)
    if options.save_sensors:
        save_sensor_only(out,"O",[s,ss,*received])
    report["spread_change_mm"]=float(np.linalg.norm(plant.last_adjustment,axis=-1).max()*1000)
    extra=plant.dwell(model,received)
    stats,_=ready_service.metrics(bundle,received,job,extra=extra)
    end=ready_service.new_robot(bundle,extra[-1] if extra else received[-1])
    report["spread_palm_xyz_error_mm"]={side:(1000*(end.sense()["hands"][side]["fk"][:3,3]-job.goal[side][:3,3])).tolist()
                                        for side in ("left","right")}
    report["spread"]=inside(standing_spread.verify_end(end,job,stats))
    report["projected_after_spread"]=hand_view.project(bundle,received[-1]["q"][15:])
    print("simulation spread",report["spread"],flush=True)
    if not report["spread"]["passed"]:raise ValueError("spread_metrics")
    # Geometry diagnostics only. There is no equivalent verified camera
    # observation in this simulated posture. Never substitute a prior frame.
    report["phase"]="arm_geometry"
    end.prepare()
    end.track_palms=options.feedback=="hand-xyz"
    five,mounts,_=end.walker.measured()
    pose=end.sense()
    field_view.check_empty(pose,five[0])
    _,program,_=binding.load(PROJECT/"delivery/OneCode-chair-approach-grip-g0010.zip")
    profiles=binding.normalize(program.document["stages"][1]["cells"][0]["code"])[1]
    from view_clearance import plan_view
    snap=dict(pose,finger_origin=copy.deepcopy(end.f))
    report["arm_plans"]=[]
    report["stance_before_A"]=dict(anchor_error_mm=(1000*(received[-1]["anchor"][:,:3,3]-five[:,:3,3])).tolist())
    for index,profile in enumerate(profiles,1):
        if options.profile and index!=options.profile: continue
        parts,verdict=plan_view(end,field_view.local_view_rows(five[0],profile),snap,end.body())
        report["arm_plans"].append(inside(verdict))
        if acceptable(verdict):
            ref=field_view.join_view(received[-1]["anchor"],mounts,parts)
            report["arm_profile"]=index
            break
    else:raise ValueError("no_geometric_raise")
    report["phase"]="simulated_free_space_raise"
    first=plant.step(model)
    job=type("Goal",(),dict(origin_body=ready_service.new_robot(bundle,first).body(),goal=parts[-1][3]))()
    correct={"original":-1,"settle":ref.n-field_view.SETTLE-field_view.DWELL+1,
             "hand-xyz":terminal_feedback.HAND_XYZ}[options.feedback]
    raised=plant.trajectory(model,control,RAISE,ref,correct)
    if options.save_sensors:
        save_sensor_only(out,"A",[received[-1],first,*raised])
    extra=plant.dwell(model,raised)
    stats,trace=ready_service.metrics(bundle,raised,job,extra=extra)
    delta=plant.last_adjustment[:,3:]
    report["change_mm"]=dict(peak=float(np.linalg.norm(delta,axis=-1).max()*1000),
        step=float(np.linalg.norm(np.diff(delta,axis=0),axis=-1).max()*1000),
        last=(1000*delta[-1]).tolist())
    (out/"raise-readbacks.json").write_text(json.dumps(inside(trace),separators=(",",":")))
    report["last_arms"]=inside(trace[-1])
    final=extra[-1] if extra else raised[-1]
    report["projected_after_raise"]=hand_view.project(bundle,final["q"][15:])
    achieved=ready_service.new_robot(bundle,final).sense()
    report["palm_xyz_error_mm"]={side:(1000*(achieved["hands"][side]["fk"][:3,3]-job.goal[side][:3,3])).tolist()
                                 for side in ("left","right")}
    report["raise"]=inside(stats)
    print("simulation raise",report["raise"],flush=True)
    if not report["raise"]["passed"]:raise ValueError("raise_metrics")
    if options.compact:
        report["phase"]="free_space_compact"
        # Build the registered compact target with no invented camera data.
        # This only checks body geometry and the two R1 transitions.
        from scipy.spatial.transform import Rotation
        from reference import five_at
        for _ in range(10):current=plant.step(model)
        robot=ready_service.new_robot(bundle,current)
        robot.prepare()
        _,mounts,_=robot.walker.measured()
        row=dict(label="view_departure",seconds=3.)
        for i,side in enumerate(("left","right"),3):
            goal=received[-1]["anchor"][i]@np.linalg.inv(mounts[side])
            row[side]=dict(use_measured=True,xyz=goal[:3,3].tolist(),xyzw=Rotation.from_matrix(goal[:3,:3]).as_quat().tolist())
        parts=robot.controller.plan([row],dict(robot.sense(),finger_origin=copy.deepcopy(robot.f)),robot.body(),None)
        compact=robot.ops.inspect([part[-1] for part in parts])
        report["compact_preflight"]=inside(compact)
        ensure(acceptable(compact),"compact_geometry")
        path=field_view.join_view(current["anchor"],mounts,parts)
        ensure(np.array_equal(five_at(path,0),current["anchor"]),"compact_start_changed")
        tail=plant.trajectory(model,control,COMPACT,path)
        if options.save_sensors:
            save_sensor_only(out,"P",[current,*tail])
        end=ready_service.new_robot(bundle,tail[-1])
        shift=float(np.linalg.norm((end.records()["base"]-robot.records()["base"])[:2,3]))
        report["compact_result"]=dict(ready=end.ready,delta_m=shift,ticks=len(tail))
        ensure(end.ready and shift<=.03,"compact_end_unsettled")
    if options.walk:
        # No image or synthetic registration is supplied to the field
        # adapter. Evaluate the FK11 reference in free space only, using
        # the displacement vector of the closed OneCode tool invocation.
        from rsi_sim2real.metatron_walk import heading,rz
        import transit
        current=tail[-1] if options.compact else final
        robot=ready_service.new_robot(bundle,current)
        ensure(robot.ready,"walk_start_not_quiet")
        report["phase"]="empty_walk_reference"
        folder=PROJECT/"runs/r3-g0010-13316/job/receipt"
        calls=json.loads((folder/"tools.json").read_bytes())
        args,=[v["args"] for v in calls if v["skill"]=="change_stance"]
        target=np.array(args["xy_m"])
        yaw=float(args["yaw_rad"])
        b=robot.records()["base"]
        world=rz(heading(b))[:2,:2]@target
        reference=robot.walker.preview().plan(world,yaw,(),edge=None)
        g=robot.sense()["hands"]
        ensure(all(np.max(abs(h["encoder_rad"]))<=.15 for h in g.values()),"walk_hands_occupied")
        report["walk_input"]=dict(xy_m=target.tolist(),yaw_rad=yaw,source=signature(folder/"tools.json"),
            entry="compact" if options.compact else "raised",program_entry=args["entry"],scene_verified=False,
            approach_palms=args["approach_palms"],n=reference.n)
        gait,detail=transit.project(reference,g,args["approach_palms"],.02)
        report["transit"]=detail
        ensure(detail["before"]==detail["after"] and detail["initial_same"],"gait_path_changed")
        report["phase"]="empty_walk"
        walked=plant.trajectory(model,control,WALK,gait)
        if options.save_sensors:
            save_sensor_only(out,"W",[current,*walked])
        end=ready_service.new_robot(bundle,walked[-1])
        e=end.records()["base"]
        delta=rz(-heading(b))[:2,:2]@(e[:2,3]-b[:2,3])
        report["walk_result"]=dict(ready=end.ready,actual_xy_m=delta.tolist(),ticks=len(walked),
            actual_turn_rad=float(heading(e)-heading(b)),max_motor_speed_rad_s=float(np.max(abs(walked[-1]["dq"]))),
            projected=ready_service.projection_hint(bundle,walked[-1])["common_points"])
        if options.observation_tail and not end.ready:
            # Diagnostic only. The failed landing stays failed. Do not
            # dispatch a second gait, capture, grip, or re-anchor again.
            evidence=report["post_failure_only"]=[]
            for _ in range(40):
                row=plant.step(model)
                age=(row["mapped"]-walked[-1]["mapped"])/1.e6
                drift=1000*np.linalg.norm(row["root"]-walked[-1]["root"])
                difference=float(np.max(abs(row["q"]-walked[-1]["q"])))
                ensure(np.array_equal(row["anchor"],walked[-1]["anchor"]),"unannounced_stance_change")
                evidence.append(dict(ms=age,quiet=ready_service.pose_ok(row),
                   speed=float(np.max(abs(row["dq"]))),root_mm=float(drift),q_delta_rad=difference))
        ensure(end.ready and delta[0]>=.02,"no_measured_walk_or_unsettled")
    if options.empty_grip:
        import empty_grip
        report["phase"]="isolated_grip_geometry"
        report["empty_grip"]={}
        empty_grip.evaluate(plant,model,control,report["empty_grip"])
    report["phase"]="completed_model_diagnostic"


def save_sensor_only(out,label,rows):
    keys=("seq","mapped","q","dq","root","velocity","imu","fingers","rates","anchor")
    np.savez_compressed(out/("simulated-"+label+".npz"),**{k:np.array([r[k] for r in rows]) for k in keys})


def seed_from_first_sensor(bundle,frame):
    # Restore the *measured* q from policy input, never a previous action.
    # Recover the world transform from the committed torso pose, and verify
    # it also reproduces both ankles and wrist markers. Velocities unknown.
    from field_host import POLICY
    from scipy.spatial.transform import Rotation
    audit=json.loads((REC/"return-audit.json").read_bytes())
    ensure(signature(REC/"policy.bin")==audit["files"]["policy.bin"],"policy bytes changed")
    row=next(x for x in POLICY.iter_unpack((REC/"policy.bin").read_bytes()) if x[6]==2)
    s=dict(frame,q=np.array(row[7:36]),dq=np.zeros(29),root=np.zeros(3),
           imu=np.array([1.,0.,0.,0.,0.,0.,0.]),velocity=np.zeros(3))
    observed=ready_service.new_robot(bundle,s).walker.measured()[0]
    transform=s["anchor"][0]@np.linalg.inv(observed[0])
    s["root"]=transform[:3,3].copy()
    s["imu"][:4]=np.roll(Rotation.from_matrix(transform[:3,:3]).as_quat(),1)
    ensure(np.allclose(ready_service.new_robot(bundle,s).walker.measured()[0],s["anchor"],rtol=0,atol=1e-8),"wrong initial frame")
    return s

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("--out",required=True,type=Path)
    parser.add_argument("--model",type=Path,default=TEST/"model_only")
    parser.add_argument("--delay",type=int,choices=range(8),default=4)
    parser.add_argument("--recorded-timing",action="store_true",
                        help="drive the virtual plant with recorded acceptance times, never recorded outputs")
    parser.add_argument("--timing-case",choices=("07c6in6t","kli4qvxx","11dcwzhu","wzb5d6xd",
                                                "ao5s78k3","43mv2yd_","4fwclldl"),
                        help="vary both the sample-to-sample clock and latency, repeated in a virtual plant")
    parser.add_argument("--seed",choices=("at-S","pre-O","kli4qvxx","wzb5d6xd","c4aiqyof","11dcwzhu",
                                         "bovo1qwo","4fwclldl"),default="pre-O")
    parser.add_argument("--compact",action="store_true",help="test only the fixed stance P return in empty space")
    parser.add_argument("--initial-width-test",type=int,choices=(0,1,2,3,4),default=0,
                        help="hypothetical initial shoulder roll offset only, local simulation")
    parser.add_argument("--rest-test",action="store_true",help="evaluate fixed R1 standing only for 13 virtual seconds")
    parser.add_argument("--walk",action="store_true",help="test FK11 in empty virtual space, no chair")
    parser.add_argument("--observation-tail",action="store_true",help="record simulated hold after a failed gait without accepting it")
    parser.add_argument("--empty-grip",action="store_true",help="separate aligned geometry fixture, no chair contact")
    parser.add_argument("--save-sensors",action="store_true",help="keep synthetic non-command samples for local interface tests")
    parser.add_argument("--profile",type=int,choices=(0,1,2,3),default=0,help="geometry comparison only")
    parser.add_argument("--feedback",choices=("original","settle","hand-xyz"),default="original",help="offline comparison")
    args=parser.parse_args()
    if args.timing_case and (args.recorded_timing or args.save_sensors):
        parser.error("use one timing source, without fixed-period bridge fixtures")
    if args.empty_grip and args.compact and not args.walk:parser.error("no grasp immediately after P")
    out=args.out.resolve()
    out.mkdir(mode=0o700,parents=False,exist_ok=False)
    bundle=binding.verify_local()
    info=json.loads((MT/"robot37.json").read_text())
    report=dict(test="simulation_only",phase="initialized",device_network=False,physical_writes=0,
                camera_access=False,task_success=None,physical_acceptance=None,
                arm_scope="kinematic and free-space model only, no scene or chair acceptance",
                delay_ms=args.delay*2.5,history="fresh controller from stored pre-O posture",input=REC.name)
    ensure(signature(MT/SOURCE)==info["plan_sha256"] and signature(MT/FK)==info["fk_sha256"],"engine identity")
    report.update(model=info["plan_sha256"],fk=info["fk_sha256"],site_mount=field_mount.installed()["id"])
    frame=json.loads((REC/"spread-input.json").read_bytes())
    frame={k:np.array(v) if isinstance(v,list) else v for k,v in frame.items()}
    report.update(seed=args.seed,forced_profile=args.profile,arm_feedback=args.feedback)
    if args.seed=="at-S":
        frame=seed_from_first_sensor(bundle,frame)
        report["history"]="recorded first accepted sensor pose, zero initial velocities, pre-O unloaded fingers"
    elif args.seed in ("4fwclldl","bovo1qwo"):
        from local_diagnosis import read_sample
        folder=REC.parent/("chair3-preflight-s0-"+args.seed)
        name="takeover-sample.json"
        pin=signature(folder/name)
        ensure(pin==json.loads((folder/"return-audit.json").read_bytes())["files"][name],"unbound starting pose")
        frame=read_sample(folder,name)
        report.update(input=folder.name,input_sha256=pin,history="archived S measurement, fresh virtual policy history")
        if args.initial_width_test:
            frame["q"]=frame["q"].copy()
            frame["q"][[16,23]]+=np.deg2rad([args.initial_width_test,-args.initial_width_test])
            report["counterfactual_only"]=True
            report["initial_width_offset_deg"]=args.initial_width_test
    elif args.seed!="pre-O":
        import chain
        folder=REC.parent/("chair3-preflight-s0-"+args.seed)
        history=[json.loads(line) for line in (folder/"field.jsonl").read_bytes().splitlines()]
        observed=next(row["reply"]["observation"] for row in history
                      if row.get("tool")=="observe" and row["event"]=="result")
        sample=chain.sample(bundle,observed,1)
        # Old observations stored command and encoder separately. Use the
        # actual sensor field and recompute the hand FK in the bound model.
        robot=ready_service.new_robot(bundle,sample)
        sample["fingers"]=np.concatenate([rad_to_revo(robot.hands[k].profile,observed["robot"]["hands"][k]["encoder_rad"])
                                          for k in ("left","right")])
        frame=sample
        report.update(input=folder.name,input_sha256=signature(folder/"field.jsonl"),
            history="independent archived V posture only, no frame or actions, fresh model, no angular/base velocity")
    delay=args.delay
    if args.timing_case:
        delay=MeasuredTimeline(REC.parent/("chair3-preflight-s0-"+args.timing_case))
        report.update(delay_ms=None,feedback_timeline=inside(delay.info),
                      timing="simulated irregular period and response latency")
    if args.recorded_timing:
        from field_host import POLICY
        ensure(signature(REC/"policy.bin")==json.loads((REC/"return-audit.json").read_bytes())["files"]["policy.bin"],
               "policy timing file changed")
        times=[r[5]-r[1] for r in POLICY.iter_unpack((REC/"policy.bin").read_bytes()) if r[6]==2]
        ensure(len(times)==346 and all(0<t<20_000_000 for t in times),"invalid timing input")
        delay=[min(7,round(t/2_500_000)) for t in times]
        report.update(delay_ms=None,timing="accepted sensor-to-return durations repeated; 2.5ms grid, max 7 slots",
                      timing_samples=len(times),timing_histogram=np.bincount(delay,minlength=8).tolist())
    report["tracking_source"]=signature(HERE/"terminal_feedback.py")
    report["controller_test_sha256"]=signature(args.model.resolve())
    try:
        plant=Plant(bundle,frame,delay)
    except ValueError as err:
        report.update(error=str(err),phase="invalid_initial_model_pose",simulated_commits=0)
        (out/"model-result.json").write_text(json.dumps(report,indent=2)+"\n")
        raise
    report.update(simulated_floor_shift_m=plant.shift)
    try:
        with client(args.model.resolve(),out) as (model,control):
            if args.rest_test:
                from posture import model_gaps
                report["phase"]="static_diagnostic_only"
                report["clearance_history"]=[]
                for j in range(650):
                    sample=plant.step(model)
                    if j>=149 and j%10==9:
                        obs=ready_service.new_robot(bundle,sample)
                        report["clearance_history"].append(dict(tick=j+1,quiet=bool(obs.ready),
                            gaps=model_gaps(obs),widths_mm=1000*standing_spread.widths(obs)))
            else:evaluate(bundle,model,control,out,report,plant,args)
    except BaseException as exc:
        report["error"]=str(exc)[:240]
        print("model diagnostic stopped",report["phase"],report["error"],flush=True)
        raise
    finally:
        report.update(simulated_commits=plant.commit,peak_tilt_deg=plant.max_tilt,
                      physics_steps=plant.physics,physics_seconds=plant.physics*.0025,
                      unexpected_contacts=sorted(plant.unexpected_contact),
                      max_ankle_xy_shift_mm=plant.max_drift*1000,minimum_root_height=plant.min_z,
                      peak_digit_readout_clip_rad=plant.sensor_clip,refiner_count=plant.clip)
        if plant.timings:
            report["cpu_and_gpu_step_ms_p50_p95_p99_max"]=(np.percentile(plant.timings,[50,95,99,100])*1e-6).tolist()
        (out/"model-result.json").write_text(json.dumps(inside(report),indent=2)+"\n")
        np.savetxt(out/"kinematic.csv",np.array(plant.samples),fmt="%.8g",delimiter=",",
                   header="tick,kind,index,peak_tilt_deg,peak_ankle_xy_m,left_roll_deg,right_roll_deg",comments="")
        print("simulation only",plant.commit,plant.max_tilt,report.get("cpu_and_gpu_step_ms_p50_p95_p99_max"))
if __name__=="__main__":main()

