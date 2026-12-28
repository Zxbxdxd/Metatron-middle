"""One neural policy, one submitted action history, one actuator PD. No object state."""
import numpy as np
from scipy.spatial.transform import Rotation as R
from .metatron_walk import Reference, DT, heading, smooth, GRAPH
from .io import save
from .tracking import Tracking, expand, Landing
from types import SimpleNamespace as NS
from pathlib import Path

def static(five):
    f = np.repeat(np.asarray(five)[None],2,axis=0)
    return Reference(f[:,:,:3,3], f[:,:,:3,:3], np.full(2,heading(five[0])),1,(),0)

def five_path(five, commands, ticks, arch=0., yaw=None):
    # Only the approved movement is exposed to all five future time slots.
    if ticks<1:raise ValueError("positive duration required")
    a=smooth(np.arange(ticks+1)/ticks)
    f=np.repeat(five[None],ticks+1,axis=0)
    for j,goal in commands.items():
        start=five[j]
        vec=R.from_matrix(goal[:3,:3]@start[:3,:3].T).as_rotvec()
        f[:,j,:3,:3]=R.from_rotvec(a[:,None]*vec).as_matrix()@start[:3,:3]
        f[:,j,:3,3]+=a[:,None]*(goal[:3,3]-start[:3,3])
        f[:,j,2,3]+=arch*np.sin(np.pi*a)**2
    y0=heading(five[0])
    y1=y0 if yaw is None else y0+np.arctan2(np.sin(yaw-y0),np.cos(yaw-y0))
    if yaw is not None:
        f[:,0,:3,:3]=R.from_rotvec(a[:,None]*np.array([0.,0.,y1-y0])).as_matrix()@five[0,:3,:3]
    ref=Reference(f[:,:,:3,3], f[:,:,:3,:3], y0+a*np.arctan2(np.sin(y1-y0),np.cos(y1-y0)),ticks,(),0)
    ref.correct=tuple(k for k in commands if k in (3,4)) if yaw is None else ()
    return ref

def state_copy(b):
    import mujoco as mj
    return NS(model=b.model,data=mj.MjData(b.model),q=b.q,v=b.v)

def copy_feedback(w,obs):
    import mujoco as mj
    d=w.data
    d.time=obs['cycle']*DT
    d.qpos[:3]=obs['root']
    d.qpos[3:7]=np.roll(obs['root_xyzw'],1)
    d.qpos[w.q]=obs['q_measured']
    d.qvel[w.v]=obs['dq']
    d.qvel[3:6]=obs['root_gyro']
    mj.mj_kinematics(w.model,d)
    return w


CONTRACT = "single-metatron-onecode/2"


def control_manifest():
    """The simulation owner used by newly sealed OneCode releases."""
    return dict(schema=CONTRACT, owner="Metatron", graph=GRAPH, body_dofs=29,
                fingers="Revo2", ik="preview_only", feedback="five_point_only",
                pd="graph_native", history="submitted", auxiliary_torque=False,
                arm_servo=False, actor_hz=50, planted="R1-direct-pose",
                gait="FK11", history_samples=8, simulation_only=True)


def vector29(x):
    v = np.array(x, dtype=float, copy=True)
    if v.shape != (29,) or not np.isfinite(v).all():
        raise ValueError("expected 29 finite body channels")
    return v


class Native:
    """One owner from first stand through gait, reach, release and slow calls.

    command prepares one immutable proposal. A host reports each actual motor
    submission to submitted(). The actor can never run ahead of the actuator.
    """
    def __init__(self, w, cfg, log, five, floor, cup=False, *, require_cuda=True):
        self.cup, self.w, self.policy = cup, w, w.policy
        self.floor = float(floor)
        self.dt, self.delay = (.002, 3) if cup else (.0025, 2)
        self.substeps = round(DT / self.dt)
        if not cup and abs(w.model.opt.timestep - self.dt) > 1e-10:
            raise ValueError("unexpected simulation substep")
        providers = self.policy.graph.get_providers()
        if require_cuda and (not providers or providers[0] != "CUDAExecutionProvider"):
            raise RuntimeError("bound Metatron GPU not active")
        if cfg["graph_sha256"] != GRAPH:
            raise ValueError("controller graph mismatch")
        ids = np.asarray(w.ids if cup else w.model.actuator_trnid[w.e.a, 0], int)
        if (ids.shape != (29,) or len(set(ids)) != 29 or
                [w.model.joint(i).name.rsplit("/", 1)[-1] for i in ids] != cfg["joint_names"]
                or not np.array_equal(w.model.jnt_qposadr[ids], w.q)
                or not np.array_equal(w.model.jnt_dofadr[ids], w.v)):
            raise ValueError("incorrect Metatron sensor/actuator mapping")
        self.limits = w.model.jnt_range[ids].T.copy()
        c = cfg["control"]
        self.scale = vector29(c["action_scale"])
        self.bias = vector29(c["pd_action_offset"])
        self.gains = np.stack([vector29(c[k]) for k in ("stiffness", "damping")])
        if np.any(self.scale == 0) or np.any(self.gains[0] <= 0) or np.any(self.gains[1] < 0):
            raise ValueError("invalid native PD calibration")
        self.gains.flags.writeable = False
        self.drive = np.vstack((vector29(w.data.qpos[w.q]), self.gains))
        self.policy.defer_history = True
        if self.policy.yesterday or getattr(self.policy, 'uncommitted_sample', None) is not None:
            raise RuntimeError("cannot attach a used policy to a new episode")
        self._history()
        self.stats = log["minimal"] = dict(**control_manifest(), ort=providers,
            plant_step_ms=self.dt * 1000, actuation_ms=self.delay * self.dt * 1000,
            inferences=0, committed=0, substeps=0, limited=0, phase_counts={},
            leg_max_nm={}, correction="measured_palm_5pt/2", gates=[])
        self.pre = None
        self.fault = None
        self.pending = self.sequence = None
        self.packet_log, self.raw_log, self.ramps, self.history = [], [], [], []
        self.tracking = Tracking(w, five)
        self.landing = Landing(w.model)
        self.ref = None
        self.anchor(five)

    def _history(self):
        action = ((self.drive[0] - self.bias) / self.scale).astype(np.float32)
        self.policy.previous = action.copy()
        self.previous = action

    def anchor(self, five, *, held=()):
        """Rebase measured support without clearing policy observations or actions."""
        if self.pending is not None:
            raise RuntimeError("incomplete actuation before reanchor")
        # A completed two-hand push still carries the same load. Retain
        # part of its slow correction across the change of support, without
        # replaying instantaneous paired offsets or the previous goal.
        carry = (self.ref is not None and self.ref.mode == "push" and set(held) == {"left", "right"}
                 and self.tracking.active == {3, 4})
        load_bias = .55 * self.tracking.bias.copy() if carry else None
        self.last = np.array(five, float, copy=True)
        self.ref, self.idx, self.shift = static(self.last), 0, None
        self.ref.correct = tuple(s+3 for s, side in enumerate(("left","right")) if side in held)
        self.tracking.span.reset(self.w, self.last)
        # The new ideal is a measurement. Integrating the old anchor's error
        # here would count the same displacement twice at a stance change.
        self.tracking.reset()
        if load_bias is not None:
            self.tracking.bias[:] = load_bias
        self.landing.reset()
        self.paired = None

    def command(self, w, phase, ref=None, idx=None, shift=None, paired=None):
        if "terminal_motor_step" in self.stats:
            raise RuntimeError("Metatron stopped by host protection")
        if self.fault:
            raise RuntimeError(self.fault)
        if self.pending is not None:
            raise RuntimeError("previous action has not reached the motors")
        if not np.array_equal(self.policy.previous, self.previous):
            raise RuntimeError("unexpected Metatron history reset")
        if ref is not None:
            if not isinstance(ref, Reference) or idx is None or not 0 <= idx <= ref.n:
                raise ValueError("invalid reference sample")
            self.ref, self.idx = ref, int(idx)
            self.shift = None if shift is None else np.array(shift, float, copy=True).reshape(2)
            self.paired = None if paired is None else np.array(paired, float, copy=True)
        elif idx is not None or shift is not None or paired is not None:
            raise ValueError("hold cannot introduce a new target")
        elif self.idx < self.ref.n or self.ref.transfers:
            # A timing pause, a shortened segment or a grip interlock can
            # interrupt a long curve. The last submitted geometry is the
            # entire hold. Its unused spline tail must not enter lookahead.
            active = (tuple(3+j for j, s in enumerate(("left","right")) if s in self.ref.held)
                      if self.ref.transfers else tuple(getattr(self.ref, "correct", ())))
            interrupted = self.ref
            self.ref = static(self.last)
            if hasattr(interrupted, "contact_local"):
                self.ref.contact_local = interrupted.contact_local.copy()
            self.ref.correct = active
            self.idx, self.shift, self.paired = self.ref.n, None, None
        r, i = self.ref, self.idx
        self.last[:, :3, 3] = r.markers[i]
        self.last[:, :3, :3] = r.rotations[i]
        if self.shift is not None:
            self.last[:, :2, 3] += self.shift
        frame = r.window(i, self.floor, self.shift)
        self.landing.update(r, i, frame, w, self.shift)
        self.tracking.landing_offset = self.landing.delta.mean(0)
        self.tracking.correct(w, r, i, frame, shift=self.shift, paired=self.paired)
        self.fault = "unconfirmed native proposal"
        try:
            target, kp, kd = self.policy.forward(w, dict(walking=frame) if self.cup else frame)
        finally:
            # Also protect against old graph adapters which eagerly write predicted actions.
            self.policy.previous = self.previous.copy()
        raw = vector29(target)
        gains = np.stack([vector29(kp), vector29(kd)])
        if not np.array_equal(gains.astype('f'), self.gains.astype('f')):
            raise RuntimeError("non-native Metatron gains")
        q = np.clip(raw, *self.limits)
        self.pending = np.vstack([q, gains])
        self.pending.flags.writeable = False
        self.stats["limited"] += int(np.any(q != raw))
        self.stats["inferences"] += 1
        counts = self.stats["phase_counts"]
        counts[phase] = counts.get(phase, 0) + 1
        self.raw_log.append(raw)
        self.history.append(self.previous.copy())
        self.packet_log.append(np.r_[w.data.time, self.pending.ravel(), w.data.qpos[w.q],
                                      w.data.qvel[w.v], self.last[:,:3,3].ravel()])
        self.fault = None
        return self.pending

    def samples(self, packet):
        if self.sequence is not None or self.pending is None or not np.array_equal(packet, self.pending):
            raise RuntimeError("stale, duplicate or altered Metatron packet")
        self.sequence, span = expand(self.drive, self.pending, self.dt, self.delay)
        self.sequence.flags.writeable = False
        self.ramps.append(span)
        self.cursor = 0
        return self.sequence

    def submitted(self, i, applied):
        if (self.sequence is None or i != self.cursor
                or not np.array_equal(applied, self.sequence[i])):
            raise RuntimeError("actuation acknowledgement out of sequence")
        self.drive = applied.copy()
        self._history()
        self.cursor += 1
        self.stats["substeps"] += 1
        if self.cursor == self.substeps:
            if not np.array_equal(self.drive, self.pending):
                raise RuntimeError("policy endpoint missed")
            sample = self.policy.uncommitted_sample
            if sample is None or not np.array_equal(sample["raw_actions"], self.history[-1]):
                raise RuntimeError("missing or conflicting sensor sample")
            self.policy.yesterday.appendleft(sample)
            self.policy.uncommitted_sample = None
            self.stats["committed"] += 1
            self.pending = self.sequence = None

    def audit(self, phase, torque):
        tau = np.asarray(torque)[:15]
        if self.pre is not None:
            peaks = self.stats["leg_max_nm"]
            peaks[phase] = max(peaks.get(phase, 0.), float(np.max(abs(tau - self.pre))))
        self.pre = tau.copy()

    def archive(self, folder):
        folder = Path(folder)
        np.savez_compressed(folder/'native-control.npz',packets=np.asarray(self.packet_log),
            span=np.asarray(self.ramps),raw=np.asarray(self.raw_log),
            previous_actions=np.asarray(self.history),last_submitted=self.drive,
            feedback=np.asarray(self.tracking.history))
        save(folder/'minimal.json', dict(self.stats, incomplete=self.pending is not None or bool(self.fault),
                                         fault=self.fault))

