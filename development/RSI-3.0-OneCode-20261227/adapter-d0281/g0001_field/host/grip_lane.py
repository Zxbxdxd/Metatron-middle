"""In-process, one-use conversion of an admitted g0001 plan into native inputs.

There is no loader for external plans.  Only the new planner's five markers and
normalised Revo2 channels are accepted.  No body angle, gain or torque is read.
The cursor has no authority to judge load, physical contact or task success.
"""
from __future__ import annotations
from dataclasses import dataclass
from copy import deepcopy
import struct
from field_wire import ACK,proposal
from policy import PHASES,SIDES,ensure,np,clock
from planning import tf,digest,acceptable
from preflight import PROGRAM


def readonly(a):
    x=np.ascontiguousarray(a,dtype="<f8")
    ensure(np.isfinite(x).all(),"plan_nonfinite")
    return np.frombuffer(x.tobytes(),dtype="<f8").reshape(x.shape)


@dataclass(frozen=True)
class Step:
    phase:int
    index:int
    ref:object
    digits:object
    nonce:int
    expires:int

    def encode(self,s,samples):
        return proposal(s,samples,self.phase,self.index,self.ref.n,self.nonce,self.expires,self.digits)


def validate_binding(request,path,public,lease):
    ensure(type(request) is dict and set(request)=={"program","session","epoch","lease","frame",
            "registration","origin","path","assessment","expires_ns","tool","arguments"} and
           request["program"]==PROGRAM and request["epoch"]==0 and request["lease"]==lease and
           request["tool"]=="move_bimanual" and request["session"] and
           request["path"]==digest(path) and request["frame"]==path["observation_id"]==public["observation_id"]
           and request["assessment"]==digest(public["assessment"]) and
           public["preview"] is True and acceptable(public["assessment"]),"grip_binding")
    key=digest({k:v for k,v in request.items() if k not in {"arguments","tool"}})
    ensure(request["arguments"]==dict(plan_id=key) and type(request["expires_ns"]) is int,
           "grip_authority")
    return key


def compile_plan(plan):
    from rsi_sim2real.metatron_walk import Reference
    ensure(set(plan)=={"observation_id","preview_seq","request_sha256","paths","segments"}
         and type(plan["preview_seq"]) is int and plan["preview_seq"]>0 and
         len(plan["segments"])==len(plan["paths"])==5,"grip_schema")
    phases=[]
    last=None
    for name,seg,item in zip(PHASES[1:],plan["segments"],plan["paths"],strict=True):
        ensure(set(item)=={"markers","rotations","digits","goal","correct","yaw","label"} and
            item["label"]==seg["label"]==name and item["correct"]==[3,4],"grip_phase")
        count=seg["sample_count"]
        ensure(type(count) is int and count>0,"grip_duration")
        xyz,rot,yaw,digits=(readonly(item[k]) for k in ("markers","rotations","yaw","digits"))
        ensure(xyz.shape==(count+1,5,3) and rot.shape==(count+1,5,3,3) and
               yaw.shape==(count+1,) and digits.shape==(count,12) and
               (digits>=0).all() and (digits<=1).all(),"grip_shape")
        ensure(np.allclose(rot.transpose(0,1,3,2)@rot,np.eye(3),rtol=0,atol=1e-6) and
               (np.linalg.det(rot)>0).all() and
               np.allclose(np.cos(yaw-np.arctan2(rot[:,0,1,0],rot[:,0,0,0])),1,atol=1e-10,rtol=0),
               "grip_rotation")
        ensure((xyz[:,1:3]==xyz[0,1:3]).all() and (rot[:,1:3]==rot[0,1:3]).all(),"grip_would_walk")
        if last is not None:
            ensure(np.allclose(xyz[0],last[0],atol=1e-8,rtol=0) and
                   np.allclose(rot[0],last[1],atol=1e-8,rtol=0),"grip_discontinuous")
            ensure(np.max(abs(last[2]-digits[0]))<=.051,"grip_digit_step")
        if count>1:
            ensure(np.max(abs(np.diff(digits,axis=0)))<=.051,"grip_digit_step")
        if name=="secure":
            ensure((digits==last[2]).all(),"release_during_secure")
        ensure(set(item["goal"])==set(SIDES),"grip_palm_goal")
        goals={k:readonly(tf(item["goal"][k])) for k in SIDES}
        ref=Reference(xyz,rot,yaw,count,(),0)
        ref.correct=(3,4)
        phases.append((ref,digits,goals))
        last=xyz[-1],rot[-1],digits[-1]
    return tuple(phases)


class Cursor:
    """One irreversible sequence. Body and hand returns are separate channels.
    The whole-cycle, bilateral ACK advances the path. A hold calls the native
    command with no new path and never reissues the final geometric target.
    """
    def __init__(self,request,path,public,lease):
        self.key=validate_binding(request,path,public,lease)
        self.ticket=digest(request)
        self.nonce=int(self.ticket[:15],16)
        ensure(self.nonce>0,"zero_nonce")
        self.expiry=request["expires_ns"]
        self.paths=compile_plan(path)
        self.notes=deepcopy(path["segments"])
        self.assessment=deepcopy(public["assessment"])
        self.last_seq=path["preview_seq"]
        self.last_digits=None
        self.state="prepared"
        self.pending=None
        self.counts=[0]*5
        self.phase=self.index=1

    def activate(self,confirmed,*,supported,settled,unchanged):
        if self.state!="prepared":
            raise ValueError("grip_reuse")
        self.state="blocked"
        ensure(confirmed==self.ticket and clock()<self.expiry and supported is True and
               settled is True and unchanged is True,"grip_not_authorized")
        self.state="active"

    def peek(self):
        ensure(self.state=="active" and self.pending is None,"grip_not_running")
        ref,digits,_=self.paths[self.phase-1]
        return Step(self.phase,self.index,ref,digits[self.index-1],self.nonce,self.expiry)

    def issue(self,s):
        step=self.peek()
        self.state="blocked"
        ensure(s["seq"]>self.last_seq and (sum(self.counts)>0 or clock()<self.expiry),"grip_expired_or_replay")
        if self.last_digits is None:
            ensure(np.max(abs(step.digits-s["fingers"]))<=.08,"grip_origin_changed")
        self.last_seq=s["seq"]
        self.pending=step
        self.state="pending"
        return step

    def returned(self,seq,body_count,hand_mask,fault):
        ensure(self.pending is not None and self.state in ("pending","stopping"),"orphan_grip_receipt")
        stop=self.state=="stopping"
        self.state="unknown"
        step=self.pending
        self.pending=None
        ensure(seq==self.last_seq and body_count==8 and hand_mask==3 and fault==0,
               "grip_partial_or_unknown")
        self.counts[self.phase-1]+=1
        self.last_digits=step.digits
        if stop:
            self.state="stopped"
        elif self.index<step.ref.n:
            self.index+=1
            self.state="active"
        elif self.phase<5:
            self.index=1
            self.phase+=1
            self.state="active"
        else:
            self.state="holding"

    def stop(self):
        if self.state in ("prepared","active"):
            self.state="stopped"
        elif self.state=="pending":
            self.state="stopping"

    def result(self,robot):
        ensure(self.state=="holding" and self.counts==[r.n for r,_,_ in self.paths] and
               robot.seq>self.last_seq and robot.command_source=="last_confirmed","grip_readback_incomplete")
        state=robot.sense()
        from planning import rad_to_revo
        cmd=np.concatenate([rad_to_revo(robot.hands[k].profile,state["hands"][k]["command_rad"]) for k in SIDES])
        ensure(np.array_equal(cmd.astype("<f4"),self.last_digits.astype("<f4")),"grip_readback_changed")
        tracking=robot.ops.palm_tracking(self.paths[-1][2],state["hands"])
        ensure(tracking["available"] is True,"grip_tracking_unavailable")
        return dict(preview=False,assessment=deepcopy(self.assessment),
                    segments=deepcopy(self.notes),tracking=tracking)


    def following(self):
        """Look ahead only. No change to the cursor, ledger or permission."""
        if self.state!="pending":
            return None
        i=self.phase
        k=self.index+1
        if k>self.pending.ref.n:
            i+=1
            k=1
        if i>5:
            return None
        return i,self.paths[i-1][0],k


class NativeLane:
    """Share one native owner from first hold through secure and the next hold.
    The writer must independently enforce the scope, order, timestamps and 
    continuously measured interlocks. A full hand mask means two DDS returns.
    """
    def __init__(self,owner):
        self.owner=owner
        self.cursor=None
        self.queued=None
        self.inflight=None
        self.stopped=False
        self.invalid=False

    def attach(self,cursor):
        ensure(self.cursor is None and self.queued is None and self.inflight is None and not self.stopped and not self.invalid and
               self.owner.cursor>0 and self.owner.pending is None and self.owner.forecast is None and
               cursor.state=="active","owner_not_available")
        self.cursor=cursor

    def queue(self,cursor):
        """Owner thread only. Use the first eligible hold prefix. Never
        replace a prediction already handed to the native graph."""
        ensure(not self.invalid and not self.stopped and self.queued is None and
               self.cursor is None and cursor.state=="active" and self.owner.cursor>0,
               "cannot_queue_grip")
        self.queued=cursor

    def stop(self):
        self.stopped=True
        if self.cursor is not None:
            self.cursor.stop()
        if self.queued is not None:
            self.queued.stop()
            self.queued=None

    def propose(self,s):
        ensure(self.inflight is None and not self.invalid,"no_replay")
        self.invalid=True
        if self.stopped and self.owner.forecast is not None and self.owner.forecast[1]!=0:
            # An unused prediction cannot change the submitted history.
            self.owner.cancel_prediction()
        c=self.cursor
        step=c.issue(s) if c is not None and c.state=="active" else None
        if step is not None:
            ensure(not self.stopped,"stop_latched")
            sequence=self.owner.propose(s,step.phase,step.ref,step.index)
            raw=step.encode(s,sequence)
        else:
            ensure(c is None or c.state in ("holding","stopped"),"unknown_grip_state")
            raw=proposal(s,self.owner.propose(s))
        self.inflight=(s["seq"],step)
        self.invalid=False
        return raw

    def precompute(self,s):
        ensure(self.inflight is not None and not self.invalid,"orphan_prefetch")
        self.invalid=True
        nxt=self.cursor.following() if self.cursor is not None else None
        if self.queued is not None:
            ensure(self.cursor is None and not self.stopped and self.inflight[1] is None and
                   clock()<self.queued.expiry,"grip_queue_expired")
            item=self.queued.peek()
            nxt=(item.phase,item.ref,item.index)
        if nxt is None:
            self.owner.precompute(s)
        else:
            self.owner.precompute(s,*nxt)
        self.invalid=False

    def receive(self,data):
        ensure(not self.invalid and self.inflight and len(data)==ACK,"unexpected_motor_return")
        self.invalid=True
        seq,n,hands,fault=struct.unpack_from("<4q",data)
        expected,step=self.inflight
        ensure(expected==seq and 0<=n<=8 and fault in (0,1) and
            0<=hands<=3 and (step is not None or hands==0),"invalid_motor_return")
        prefix=not fault and n<8
        if prefix:
            ensure(4<=n<8 and (step is None or hands==3),"invalid_prefix")
        wire=np.frombuffer(data,"<f4",offset=32,count=n*87)
        self.owner.accept(seq,n,wire,prefix=prefix)
        if not prefix:
            self.inflight=None
            if step is not None:
                self.cursor.returned(seq,n,hands,fault)
            if fault:
                return False
            ensure(n==8,"missing_substeps")
            if self.queued is not None and self.owner.forecast is not None and self.owner.forecast[1]==1:
                ensure(step is None and self.cursor is None and not self.stopped and
                       clock()<self.queued.expiry,"grip_queue_expired")
                self.cursor,self.queued=self.queued,None
        self.invalid=False
        return True

