"""r08 reference generation, no actuator interface. Only 18 task channels leave here.
The native owner keeps the other 19 inputs, policy, safety and command history.
"""
from pathlib import Path
import sys,os,math,copy,struct,select,gc,socket,hashlib
sys.path.insert(0,str(Path(__file__).resolve().parent))
import field_mount
import terminal_feedback as terminal
from torso_target import level_torso
from common import (bindings, ROOT, HEAD, RSP, FRAME, VIEW, checked_sample,
                    tensors, ensure, read_one, write, stream_recv, stream_send,
                    STATIC, RAISE, WALK, GRIP, FREEZE, COMPACT, SPREAD, SPREAD_TICKS, np, site, NS, PREFIX)

PROMPT_BYTES=10979
START_PROFILE="R1-level-measured/1"
PLAN=struct.Struct("<8q")
SLOTS=(16,7,13,24,32)
MAX_TICKS=4000

def five_at(ref,i):
    f=np.broadcast_to(np.eye(4),(5,4,4)).copy()
    f[:,:3,3]=ref.markers[i]
    f[:,:3,:3]=ref.rotations[i]
    return f

def path_bytes(kind,nonce,parts,correction=-1):
    """One operator-confirmed reference only. No joint commands."""
    ensure(kind in (RAISE,WALK,GRIP,COMPACT,SPREAD),"unknown_reference")
    ensure(0<nonce<2**63 and len(parts)==(5 if kind==GRIP else 1),"reference_count")
    lengths=[ref.n for ref,_ in parts]
    ensure(all(0<n<=MAX_TICKS for n in lengths),"reference_length")
    body=[PLAN.pack(kind,nonce,correction,*lengths,*([0]*(5-len(parts))))]
    for ref,digits in parts:
        ensure((kind==WALK)==bool(ref.transfers),"reference_family")
        body.append(struct.pack("<2q",ref.land,ref.transfers))
        for a,shape in ((ref.markers,(ref.n+1,5,3)),(ref.rotations,(ref.n+1,5,3,3)),(ref.yaw,(ref.n+1,))):
            ensure(np.shape(a)==shape and np.isfinite(a).all(),"reference_array")
            body.append(np.ascontiguousarray(a,dtype="<f8").tobytes())
        if kind==GRIP:
            ensure(np.shape(digits)==(ref.n,12),"digits_count")
            body.append(np.ascontiguousarray(digits,dtype="<f8").tobytes())
    return b"".join(body)

class Path:
    def __init__(self,raw):
        from rsi_sim2real.metatron_walk import Reference
        self.kind,self.token,self.correct,*lengths=PLAN.unpack_from(raw)
        nphase=5 if self.kind==GRIP else 1
        ensure(self.kind in (RAISE,WALK,GRIP,COMPACT,SPREAD) and self.token>0 and
               all(0<n<=MAX_TICKS for n in lengths[:nphase]) and not any(lengths[nphase:]),"reference_metadata")
        self.parts=[]
        off=PLAN.size
        def array(*shape):
            nonlocal off
            a=np.frombuffer(raw,dtype="<f8",count=math.prod(shape),offset=off).reshape(shape)
            off+=a.nbytes
            ensure(np.isfinite(a).all(),"reference_values")
            return a
        prior=None
        for i,n in enumerate(lengths[:nphase]):
            land,swings=struct.unpack_from("<2q",raw,off);off+=16
            ensure((swings>0)==(self.kind==WALK) and swings>=0,"unexpected_foot_motion")
            xyz,rot,yaw=array(n+1,5,3),array(n+1,5,3,3),array(n+1)
            ensure(np.max(abs(rot.swapaxes(-2,-1)@rot-np.eye(3)))<1e-5 and
                   np.min(np.linalg.det(rot))>.9999,"invalid_reference_rotation")
            r=Reference(xyz,rot,yaw,land,(),swings)
            if prior is not None:
                ensure(np.max(abs(five_at(r,0)-prior))<1e-7,"phase_discontinuity")
            prior=five_at(r,n)
            if self.kind!=WALK:
                ensure(np.all(xyz[:,1:3]==xyz[0,1:3]) and np.all(rot[:,1:3]==rot[0,1:3]),"unexpected_step")
            if self.kind in (RAISE,COMPACT,SPREAD):
                xyz_feedback=(self.kind in (RAISE,SPREAD) and self.correct==terminal.HAND_XYZ)
                ensure(n>PREFIX and (self.correct==-1 or PREFIX<self.correct<=n or xyz_feedback)
                       and np.all(xyz[:PREFIX+1]==xyz[0]) and np.all(rot[:PREFIX+1]==rot[0])
                       and np.all(xyz[:,:3]==xyz[0,:3]) and np.all(rot[:,:3]==rot[0,:3]),"view_prefix_or_support")
                if xyz_feedback:
                    span=terminal.TRACK+terminal.DWELL+1
                    ensure(n>PREFIX+span and np.all(xyz[-span:]==xyz[-1]) and
                           np.all(rot[-span:]==rot[-1]) and np.all(yaw==yaw[0]),"missing_endpoint_hold")
            if self.kind==SPREAD:
                ensure(n+1==SPREAD_TICKS and self.correct in (-1,terminal.HAND_XYZ) and np.all(yaw==yaw[0]) and
                       np.all(xyz[-181:]==xyz[-1]) and np.all(rot[-181:]==rot[-1]) and
                       np.max(np.linalg.norm(np.diff(xyz,axis=0),axis=-1))<=.009,
                       "spread_shape")
            digits=array(n,12) if self.kind==GRIP else None
            self.parts.append((r,digits))
        ensure(off==len(raw),"unexpected_reference_tail")
        self.count=sum(lengths)+(1 if self.kind in (RAISE,COMPACT,SPREAD) else 34 if self.kind==WALK else 0)
        if self.kind==GRIP:
            d=np.vstack([v for r,v in self.parts])
            ensure(np.all((d>=0)&(d<=1)) and np.max(abs(np.diff(d,axis=0)))<=.051 and
                   np.all(self.parts[-1][1]==self.parts[-2][1][-1]),"grip_progression")
        self.sha=hashlib.sha256(raw).digest()

    def at(self,index):
        ensure(0<=index<self.count,"reference_cursor")
        if self.kind==WALK:
            r=self.parts[0][0]
            return (r,index,None,0) if index<r.n else (None,index-r.n,None,0)
        if self.kind in (RAISE,COMPACT,SPREAD):
            return self.parts[0][0],index,None,0
        for k,(r,d) in enumerate(self.parts,1):
            if index<r.n:return r,index+1,d[index],k
            index-=r.n
        raise ValueError("reference_length")

class Prompt:
    """Use the original FK11 packer for a commanded gait only."""
    def __init__(self):
        from rsi_sim2real import metatron_runtime as runtime, metatron_walk as walk
        import torch
        torch.set_num_threads(1)
        self.torch=torch
        proto=ROOT/"data/hardware/put_cup-20261217/packages/RSI-G1-PaperCup-Flow-v2-20261216-Full/reference/dependencies/ProtoMotions"
        source=ROOT/runtime.EXT/"rsi_metatron/five_point.py"
        ensure(site.fingerprint(source)==walk.ENCODER,"FK11_encoder")
        sys.path.insert(0,str(proto))
        self.encoder=runtime._module(source,"_r1_pinned_fk11").FivePointControl
        self.inputs=tensors()
        self.rows=tuple(a for k,a in self.inputs.items() if k.startswith("masked_mimic_"))
        ensure(len(self.rows)==18 and sum(a.nbytes for a in self.rows)==PROMPT_BYTES,"reference_layout")
        self.encode=walk.encode

    def _write(self,packed):
        for k,x in packed.names().items():
            name=k.replace(".","_")
            if name in self.inputs:self.inputs[name][...]=x.numpy().reshape(self.inputs[name].shape)

    def packet(self,window):
        self.encode(self,window)
        return b"".join(memoryview(a).cast("B") for a in self.rows)

    def warm_walk(self,path,floor):
        # Empty FK11 plans are immutable except for the measured landing
        # update to the five XYZ positions. Materialize masks, rotations and
        # clocks using the registered encoder while the body is still holding.
        ref=path.parts[0][0]
        path.prefilled=[]
        for i in range(ref.n):
            win=ref.window(i,floor)
            self.encode(self,win)
            for key in ("masked_mimic_local_ref_pos","masked_mimic_ref_pos"):
                ensure(np.array_equal(self.inputs[key][0][:,SLOTS,:],win["points"].astype("f")),
                       "unexpected_fk11_xyz_transform")
            path.prefilled.append(tuple(a.copy() for a in self.rows))

    def walk_packet(self,path,i,frame):
        for dst,src in zip(self.rows,path.prefilled[i],strict=True):
            np.copyto(dst,src)
        for name in ("masked_mimic_local_ref_pos","masked_mimic_ref_pos"):
            self.inputs[name][0][:,SLOTS,:]=frame["points"]
        return b"".join(memoryview(a).cast("B") for a in self.rows)

class Lane:
    """One private process per session. Do not mutate the committed reference on a late proposal."""
    def __init__(self,bundle):
        from rsi_sim2real.tracking import Tracking,Landing
        from rsi_sim2real.minimal import static
        self.make_tracking=Tracking
        self.make_landing=Landing
        self.static=static
        self.prompt=Prompt()
        self.w=bindings().ConfinedApproach(bundle[1],bundle[2],runtime=(None,bundle[3]))
        self.quat=bundle[-1]
        self.live=self.pending=self.path=None
        self.last_ack=self.latest=0
        self.tokens=set()

    def sense(self,s):
        w=self.w;d=w.data
        d.qpos[:3]=s["root"];d.qpos[3:7]=self.quat(s["imu"][:4]);d.qpos[w.q]=s["q"]
        d.qvel[:3]=s["velocity"];d.qvel[3:6]=s["imu"][4:];d.qvel[w.v]=s["dq"]
        w.sense(d.qpos,d.qvel,s["mapped"]/1e9)

    def anchor(self, *, initial=False):
        w=self.w
        five,w.mounts,_=w.measured()
        if initial:
            five=self.initial_goal(five)
        return NS(last=five,ref=self.static(five),index=0,tracking=self.make_tracking(w,five),
                  landing=self.make_landing(w.model),floor=w.floor_z(),token=0,step=-1)

    def initial_goal(self,five):
        # Legacy offline callers retain their original measured baseline.
        return five

    def sync(self,accepted):
        if self.pending is not None:
            seq,draft=self.pending
            ensure(accepted in (self.last_ack,seq),"reference_ack")
            if accepted==seq:
                self.live=draft;self.last_ack=seq
            self.pending=None
        ensure(accepted==self.last_ack,"reference_commit_gap")

    def load(self,raw):
        p=Path(raw)
        ensure(p.token not in self.tokens,"used_reference")
        if p.kind==WALK:
            ensure(self.live is not None,"stance_requires_anchor")
            self.prompt.warm_walk(p,self.live.floor)
        self.tokens.add(p.token)
        self.path=p
        return p

    def propose(self,s,ack,kind,token,step):
        self.sync(ack)
        ensure(s["seq"]>self.latest,"old_reference_sample")
        self.latest=s["seq"]
        self.sense(s)
        w=self.w
        if self.live is None:
            ensure(kind==STATIC,"initial_reference")
            x=self.anchor(initial=True)
        else:
            x=copy.copy(self.live)
            # Landing and measured-palm feedback are stateful. Only accepted
            # iterations persist. Avoid a copy of an unbounded log or of the model.
            x.tracking=copy.deepcopy(x.tracking)
            x.landing=copy.deepcopy(x.landing)
        digits=None;phase=0
        if kind in (RAISE,WALK,GRIP,COMPACT,SPREAD):
            path=self.path
            ensure(path and path.kind==kind and path.token==token and
                   step==(x.step+1 if x.token==token else 0),"unbound_step")
            ref,i,digits,phase=path.at(step)
            if ref is None:
                if i==0:
                    x=self.anchor()
                ref,i=x.ref,x.index
            ref=copy.copy(ref)
            if kind in (RAISE,COMPACT,SPREAD):
                ref.correct=(3,4) if 0<=path.correct<=i else ()
                if step==0:
                    ensure(np.max(abs(five_at(ref,0)-x.last))<1e-8,"view_rebase")
            elif kind==GRIP:
                ref.correct=(3,4)
            x.ref,x.index,x.last,x.token,x.step=ref,i,five_at(ref,i),token,step
        elif kind==FREEZE:
            # Truncate all unused lookahead, including an interrupted gait.
            last=x.last
            x.ref=self.static(last);x.index=0
            x.ref.correct=()
        else:
            ensure(kind==STATIC,"unknown_reference_mode")
        r,i=x.ref,x.index
        frame=r.window(i,x.floor)
        x.landing.update(r,i,frame,w)
        x.tracking.landing_offset=x.landing.delta.mean(0)
        x.tracking.correct(w,r,i,frame)
        x.tracking.history.clear()
        tracked=kind in (RAISE,SPREAD) and self.path.correct==terminal.HAND_XYZ
        if tracked:
            terminal.endpoint(x,w,r,i,frame,spread=kind==SPREAD)
            if i==r.n:
                x.ref=self.static(x.last)
                x.index=0
                x.terminal_estimator=None
                x.endpoint_offset=None
        task=(self.prompt.walk_packet(self.path,i,frame) if r.transfers else self.prompt.packet(frame))
        self.pending=(s["seq"],x)
        if digits is None:digits=np.zeros(12)
        flags=4 if tracked else int(bool(r.transfers))+2*int(bool(getattr(r,"correct",())))
        return (RSP.pack(s["seq"],kind,token,step,phase,flags)+
                x.last.astype("<f8",copy=False).tobytes()+digits.astype("<f8",copy=False).tobytes()+task)

class FieldLane(Lane):
    """Only the initial target changes. Never re-level a gait landing or a task."""
    def initial_goal(self,five):
        return level_torso(five)

def startup_binding(mount):
    return field_mount.handshake(mount)+b"/"+START_PROFILE.encode("ascii")

def serve(ch,ctrl):
    bundle=field_mount.field_platform()
    actor=FieldLane(bundle)
    # Exercise only tensor formatting before arming. No policy, history, DDS or device.
    from rsi_sim2real.metatron_walk import Reference
    neutral=Reference(np.zeros((2,5,3)),np.tile(np.eye(3),(2,5,1,1)),np.zeros(2),1,(),1)
    actor.prompt.packet(neutral.window(0,0.))
    actor.prompt.packet(actor.static(np.tile(np.eye(4),(5,1,1))).window(0,0.))
    gc.collect();gc.disable()
    stream_send(ctrl,startup_binding(field_mount.installed()))
    while True:
        readable=select.select([ch,ctrl],[],[])[0]
        if ch in readable:
            msg=ch.recv(HEAD.size+FRAME+1)
            if not msg:break
            seq,ack,kind,token,step,version=HEAD.unpack_from(msg)
            s=checked_sample(msg[HEAD.size:])
            ensure(seq==s["seq"] and version==1,"reference_protocol")
            write(ch,actor.propose(s,ack,kind,token,step))
        if ctrl in readable:
            if not ctrl.recv(1,socket.MSG_PEEK):break
            p=actor.load(stream_recv(ctrl))
            stream_send(ctrl,struct.pack("<3q",p.kind,p.token,p.count)+p.sha)

if __name__=="__main__":
    ensure(len(sys.argv)==3,"private_reference_only")
    with socket.socket(fileno=int(sys.argv[1])) as channel,socket.socket(fileno=int(sys.argv[2])) as ctrl:
        ensure(channel.type==socket.SOCK_SEQPACKET and ctrl.type==socket.SOCK_STREAM,"reference_fds")
        serve(channel,ctrl)

