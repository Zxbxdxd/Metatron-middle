"""g0001 installed-site interface for the *aligned* branch.

This is an in-process adapter. A site must supply a separately registered
physical owner, paired load and independent grip monitor. There is deliberately
no --force, POSIX command file, plugin-by-name or fallback sensor. The existing
rig and one-frame survey do not install this service.
"""
from __future__ import annotations
from copy import deepcopy
from dataclasses import dataclass
import math
from policy import ensure,clock,SIDES,np
from planning import Measured,digest,tf
from grip_lane import Cursor
from taskport import packet,supported,registered


@dataclass(frozen=True)
class Load:
    substep:int
    body_seq:int
    body_ns:int
    left_ns:int
    right_ns:int
    left_n:float
    right_n:float


def bilateral(rows,seq,stamp):
    """Only values already synchronised to the host monotonic epoch are eligible."""
    if not isinstance(rows,tuple) or len(rows)!=8:
        return False
    previous=None
    for row in rows:
        if type(row) is not Load:
            return False
        fields=(row.substep,row.body_seq,row.body_ns,row.left_ns,row.right_ns)
        if not all(type(v) is int for v in fields) or min(fields[1:])<=0 or row.substep<0:
            return False
        if not all(type(v) in (float,int) and math.isfinite(v) and v>0 for v in (row.left_n,row.right_n)):
            return False
        if any(not 0<=row.body_ns-t<2_500_000 for t in (row.left_ns,row.right_ns)):
            return False
        if previous is not None and (row.substep!=previous.substep+1 or row.body_seq<=previous.body_seq or
            row.left_ns<=previous.left_ns or row.right_ns<=previous.right_ns or
            not 0<row.body_ns-previous.body_ns<5_000_000):
            return False
        previous=row
    return previous.body_seq==seq and previous.body_ns==stamp


@dataclass(frozen=True)
class Feedback:
    lease:str
    sensor:dict
    commands:object
    load:tuple
    five:object
    phase:str


class Aligned:
    """Registered installation and frozen OneCode share a single owner lease.

    The native process keeps standing while the shutter, A4, IK and operator
    prompt run. The grip request is a one-time cursor on its existing lane.
    The deployment currently has no registered aligned source.
    """
    def __init__(self,bundle,out,site):
        self.bundle,self.out,self.site=bundle,out,site
        self.lease=site.lease
        self.motion=site.motion is True
        self.commissioned=site.commissioned is True
        ensure(self.lease and (not self.motion or self.commissioned),"aligned_site_unbound")
        self.exposed=False
        self.plan=self.view=self.public=None
        self.sent=False
        self.entry_ready=False
        self.grant=None
        self.origin=None

    def valid(self):
        return self.site.lease==self.lease and self.site.owns_channels() is True

    def read(self,row,phase="free"):
        ensure(self.valid() and type(row) is Feedback and row.lease==self.lease and row.phase==phase,
               "lost_measured_owner")
        s=row.sensor
        ensure(bilateral(row.load,s["seq"],s["mapped"]),"unpaired_foot_load")
        ensure(row.commands is not None and np.shape(row.commands)==(12,),"revo_command_receipt_missing")
        measured=Measured(self.bundle,s,commands=row.commands)
        ensure(np.shape(row.five)==(5,4,4),"native_origin_missing")
        for frame in row.five:
            tf(frame)
        return measured

    def capture(self):
        ensure(not self.exposed and self.valid(),"shutter_already_used_or_owner_lost")
        self.exposed=True
        row,view=self.site.expose_once()
        robot=self.read(row)
        self.view=deepcopy(view)
        ensure(self.view.get("field_extrinsics_qualified") is True and registered(self.view) and
              self.site.frame_current(self.view,row) is True,"unqualified_exposure")
        state=packet(robot,self.view,support=True)
        self.entry_ready=supported(state["robot"])
        self.origin=row
        return state

    def preview(self,view):
        ensure(self.entry_ready and self.public is None and digest(view)==digest(self.view),
               "unapproved_preview")
        first=self.site.latest()
        current=self.read(first)
        ensure(first.sensor["seq"]>=self.origin.sensor["seq"] and
               self.site.frame_current(self.view,first) is True and
               supported(packet(current,self.view,support=True)["robot"]),"preview_entry_changed")
        public,plan=current.preview(self.view,self.out/"paired-preview",native_start=first.five)
        final=self.site.latest()
        robot=self.read(final)
        ensure(final.sensor["seq"]>=first.sensor["seq"] and self.site.frame_current(self.view,final) is True
               and self.site.unchanged_since(first,final) is True,"preview_motion_or_stale_frame")
        self.plan,self.public,self.origin=plan,public,final
        return deepcopy(public),plan,packet(robot,self.view,support=True)

    def confirm(self,request):
        ensure(self.motion and self.commissioned and self.valid() and not self.sent and self.grant is None and
               self.plan is not None and request["lease"]==self.lease and request["path"]==digest(self.plan)
               and request["registration"]==digest(self.view),"unbound_grip_request")
        self.grant=self.site.confirm_grip_once(deepcopy(request))
        return self.grant

    def current(self,request,previous):
        ensure(self.grant==digest(request) and digest(previous)==request["origin"] and
               request["expires_ns"]>clock() and not self.sent,"stale_grip_authority")
        row=self.site.latest()
        robot=self.read(row)
        return bool(row.sensor["seq"]>=self.origin.sensor["seq"] and self.site.frame_current(self.view,row) is True
            and self.site.unchanged_since(self.origin,row) is True and
            supported(packet(robot,self.view,support=True)["robot"]))

    def execute(self,request,path):
        ensure(self.valid() and not self.sent and self.motion and self.commissioned and
               self.grant==digest(request) and path is self.plan,"grip_replay_or_change")
        self.sent=True
        cursor=Cursor(request,path,self.public,self.lease)
        row=self.site.latest()
        robot=self.read(row)
        cursor.activate(self.grant,supported=bilateral(row.load,robot.seq,robot.ns),
            settled=supported(packet(robot,self.view,support=True)["robot"]),
            unchanged=self.site.frame_current(self.view,row) is True and
                      self.site.unchanged_since(self.origin,row) is True)
        # The owner thread alone calls NativeLane.queue. No automatic release,
        # restart, recovery or terminal shutter, including on an exception.
        final,judge=self.site.submit_once_and_wait_held(cursor,deepcopy(request))
        robot=self.read(final,"grip")
        ensure(self.site.holding(cursor.key) is True and cursor.state=="holding","native_hold_unknown")
        after=packet(robot,dict(self.view,stale=True),support=True,phase="grip",
                     verified=judge.get("accepted") is True and judge.get("independent") is True
                     and judge.get("session")==request["session"] and judge.get("plan_id")==cursor.key)
        return cursor.result(robot),after,judge

