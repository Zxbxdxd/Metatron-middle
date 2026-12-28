"""Bridge for the 8 × 2.5 ms simulation hosts. No integration or scene access.

Only the process that owns physics calls propose(), effort() and append().
A planner uses snapshots and creates geometric references only.
"""
from __future__ import annotations

import numpy as np

from .metatron_walk import SIDES, Reference
from .minimal import vector29


class BodyLayout:
    """Read-only robot channel mapping. No controller, gains or torque method."""
    def __init__(self, m, d):
        self.m, self.d = m, d
        self.a = np.arange(29)
        joints = m.actuator_trnid[self.a,0]
        self.q = m.jnt_qposadr[joints]
        self.v = m.jnt_dofadr[joints]
        root = m.body("robot_1/pelvis").id
        self.base = int(m.jnt_dofadr[m.body_jntadr[root]]) + np.arange(6)
        self.coordinates = np.r_[self.base,self.v]
        self.gear = m.actuator_gear[self.a,0].copy()
        self.band = m.actuator_ctrlrange[self.a].copy()
        floor = m.geom("ground") if any(m.geom(i).name == "ground" for i in range(m.ngeom)) else None
        self.ground = floor.id if floor is not None else None


def gain_receipt(w):
    """Bound policy metadata, checked against every actual inference by Native."""
    from .minimal import control_manifest
    cfg = w.cfg["control"]
    return dict(kp=cfg["stiffness"],kd=cfg["damping"],gear=w.e.gear,
                step=w.model.opt.timestep,controller=control_manifest())


class BodyTick:
    """One Metatron output with actuator acknowledgements in submission order."""

    def __init__(self, walker, phase, ref=None, index=None, *, shift=None, paired=None, record=None):
        self.source = e = walker.e
        self.a, self.v, self.q = e.a, e.v, e.q
        if (np.shape(e.gear) != (29,) or np.any(e.gear == 0)
                or np.shape(e.band) != (29, 2) or not np.isfinite(e.band).all()
                or np.any(e.band[:,0] >= e.band[:,1]) or len(set(self.a)) != 29):
            raise ValueError("invalid body actuator mapping")
        self.phase = phase
        self.owner = walker.native
        packet = self.owner.command(walker,phase,ref,index,shift,paired)
        self.ref, self.kp, self.kd = packet
        self.sequence = self.owner.samples(packet)
        self.i = 0
        self.issued = None
        self.checked = False
        self.record = record

    def update(self, values):
        if self.checked or not np.array_equal(values[self.q], self.ref):
            raise RuntimeError("conflicting body target")
        self.checked = True

    def effort(self):
        if not self.checked or self.issued is not None or self.i >= len(self.sequence):
            raise RuntimeError("invalid actuator cadence")
        target, kp, kd = self.sequence[self.i]
        e = self.source
        torque = kp * (target - e.d.qpos[self.q]) - kd * e.d.qvel[self.v]
        self.issued = vector29(np.clip(torque / e.gear, *e.band.T))
        return self.issued.copy()

    def append(self, control):
        """Called with the actual actuator array after both body and fingers wrote."""
        applied = control[self.a]
        if self.issued is None or not np.array_equal(self.issued,applied):
            raise RuntimeError("another controller altered body actuation")
        self.owner.submitted(self.i, self.sequence[self.i])
        self.owner.audit(self.phase, applied * self.source.gear)
        self.i += 1
        self.issued = None
        if self.record is not None:
            self.record.append(control.copy())

    def finish(self):
        if self.issued is not None or self.i != 8 or self.owner.pending is not None:
            raise RuntimeError("incomplete Metatron submission")

    def record_stop(self, reason):
        """Latch a post-integration stop before the normal 50 Hz recorder.

        Even submission eight can trigger protection. Its actuator packet
        has already been committed but the task has no complete sample.
        Keep the terminal encoder evidence separate from scored frames.
        """
        if self.issued is not None or not (1 <= self.i <= 8):
            raise RuntimeError("stop without an applied motor step")
        d = self.source.d
        self.owner.stats["terminal_motor_step"] = dict(
            phase=self.phase, reason=str(reason), index=self.i, time_s=float(d.time),
            committed=self.owner.pending is None, q_rad=d.qpos[self.q].copy(),
            dq_rad_s=d.qvel[self.v].copy(),
        )


def bind(w, measured, device, log):
    """Bind one graph instance to one plant after the randomized initial state."""
    w.sense(measured, w.e.d.qvel, w.e.d.time, device=device)
    return w.bind_native(log)


def propose(p, phase, previous, *, ref=None, index=None, paired=None, record=None):
    w, h = p.walker, p.host
    if h.arm is not w.e or not np.array_equal(previous, p.q):
        raise RuntimeError("OneCode accepts Cartesian references only")
    if w.native is None:
        bind(w, p.body(), p.device, {})
        h.native_only = True
    else:
        w.sense(p.body(), h.d.qvel, h.d.time, device=p.device)
    return BodyTick(w, phase, ref, index, paired=paired, record=record)


def reanchor(p, held=()):
    """After a gait, update the geometric origin only. Preserve submitted actions."""
    w,h = p.walker,p.host
    w.sense(p.body(), h.d.qvel, h.d.time, device=p.device)
    w.native.anchor(w.measured()[0],held=held)


def palm_path(five, mounts, poses, *, active=SIDES, displacement=None):
    """Use the caller's Cartesian curves, including any specified rotation pivot.

    No IK joint solution, inverse dynamics, actuator gains or object state enters.
    """
    count = len(poses)
    if count < 2 or set(active) - set(SIDES):
        raise ValueError("invalid Cartesian path")
    f = np.repeat(np.asarray(five, float)[None], count, axis=0)
    for j, side in enumerate(SIDES):
        if side in active:
            f[:,3+j] = np.stack([pose[side] for pose in poses]) @ mounts[side]
    if displacement is not None:
        delta = np.asarray(displacement,float)
        if delta.shape != (count,3):
            raise ValueError("expected one torso displacement per pose")
        f[:,0,:3,3] += delta
    yaw = np.unwrap(np.arctan2(f[:,0,1,0],f[:,0,0,0]))
    path = Reference(f[:,:,:3,3],f[:,:,:3,:3],yaw,count-1,(),0)
    path.correct=tuple(3+j for j,s in enumerate(SIDES) if s in active)
    return path


def projected_path(w, rows, *, active=SIDES, include_torso=False, origin=None):
    """Extract geometry from a preview if a legacy planner has no Cartesian API."""
    import mujoco as mj
    from .tracking import measured
    d = mj.MjData(w.model)
    origin = w.native.last.copy() if origin is None else np.asarray(origin)
    f = np.repeat(origin[None],len(rows),0)
    if len(f)<2:
        raise ValueError("empty geometric preview")
    for i, row in enumerate(rows):
        d.qpos[w.channels] = row[w.channels]
        mj.mj_kinematics(w.model,d)
        if include_torso:
            f[i,0]=measured(d,[w.torso])[0]
        for j,side in enumerate(SIDES):
            if side in active:
                f[i,j+3]=measured(d,[w.wrists[j]])[0] @ w.marker
    yaw=np.unwrap(np.arctan2(f[:,0,1,0],f[:,0,0,0]))
    ref=Reference(f[:,:,:3,3],f[:,:,:3,:3],yaw,len(f)-1,(),0)
    ref.correct=tuple(3+j for j,s in enumerate(SIDES) if s in active)
    return ref

