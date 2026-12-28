"""Optional operator-confirmed R1 standing adjustment before any OneCode observation."""
from copy import deepcopy
from scipy.spatial.transform import Rotation
from common import NS, SPREAD, SPREAD_TICKS, ensure, np, acceptable, digest, proof_target
import field_view

# Joint-space angles are only used to construct Cartesian targets in FK scratch data.
ROLL = (("left", 5), ("right", -5))


def support_sample(robot, k):
    """Static, measured-pose screen before planning. No force estimate."""
    from rsi_sim2real import paired_reach
    feet = k.poses(robot.body())[:2]
    groups = paired_reach.soles(k, feet)
    cloud, _, gap = paired_reach.support(k, feet)
    com = k.scratch.subtree_com[k.root].copy()
    reserve = paired_reach.support_margin(cloud, com, (0.,0.))["com_margin_m"]
    ensure(np.isfinite([reserve,gap]).all(),"invalid_support_geometry")
    return dict(seq=robot.seq, mapped_ns=robot.ns, quiet=bool(robot.ready),
                sole_points=[len(g) for g in groups], static_margin_mm=float(1000*reserve),
                sole_gap_mm=float(1000*gap))


class Settle:
    """Pre-O only. A fresh contiguous interval, with no motion offer or replay."""
    def __init__(self):
        self.records=[]
        self.since=None

    def observe(self, row):
        stamp=row["mapped_ns"]
        if self.records:
            prior=self.records[-1]
            ensure(row["seq"]>prior["seq"] and stamp>prior["mapped_ns"],"spread_stale_feedback")
            if stamp-prior["mapped_ns"]>150_000_000:
                self.since=None
        self.records.append(row)
        if not row["quiet"] or row["static_margin_mm"]<6. or row["sole_gap_mm"]>12.:
            self.since=None
            return False
        if self.since is None:
            self.since=stamp
        return stamp-self.since>=500_000_000


class JointSettle:
    """Reject slow drift even when the instantaneous velocity is small.
    Retain the usual 0.5 s support gate in addition to this live check.
    Only compare measured inputs. Never replace the accepted anchor."""
    duration_ns=2_000_000_000
    def __init__(self):
        self.samples=[]
        self.span_ns=0
        self.excursion=0.

    def observe(self,s,quiet):
        t=s["mapped"]
        if not quiet or (self.samples and t-self.samples[-1][0]>150_000_000):
            self.samples=[]
        if not quiet:
            self.span_ns=0
            self.excursion=0.
            return False
        q=np.asarray(s["q"],float)
        ensure(q.shape==(29,) and np.isfinite(q).all(),"invalid_initial_joints")
        ensure(not self.samples or self.samples[-1][0]<t,"nonadvancing_initial_pose")
        self.samples.append((t,q.copy()))
        while len(self.samples)>1 and self.samples[1][0]<=t-self.duration_ns:
            self.samples.pop(0)
        self.span_ns=t-self.samples[0][0]
        self.excursion=float(np.max(np.ptp(np.stack([row for _,row in self.samples]),axis=0)))
        return self.span_ns>=self.duration_ns and self.excursion<=.015


def spread_targets(p):
    import mujoco as mj
    m = p.m
    scratch = mj.MjData(m)
    scratch.qpos[:] = p.body()
    for side, degrees in ROLL:
        joint = m.joint("robot_1/"+side+"_shoulder_roll_joint").id
        ensure(m.jnt_type[joint] == mj.mjtJoint.mjJNT_HINGE and m.jnt_limited[joint],
               "shoulder_layout")
        adr = int(m.jnt_qposadr[joint])
        target = scratch.qpos[adr] + np.deg2rad(degrees)
        low, high = m.jnt_range[joint]
        ensure(low < target < high, "spread_joint_limit_"+side)
        scratch.qpos[adr] = target
    mj.mj_kinematics(m,scratch)
    return {side:p.ops.scene.body(scratch,p.palms[side]) for side,_ in ROLL}


def widths(p):
    chest = p.walker.measured()[0][0]
    h = p.sense()["hands"]
    return np.array([np.sign(deg)*((h[k]["fk"][:3,3]-chest[:3,3]) @ chest[:3,1])
                     for k,deg in ROLL])


def plan(p, sample, *, assessment_log=None):
    from view_clearance import plan_view
    ensure(p.ready and p.frame is None and p.seq == sample["seq"] and
           p.cfg["field_hand_mount"]["id"]=="revo2-site-20261225", "spread_context")
    five,mounts,_ = p.walker.measured()
    chest = five[0]
    current = p.sense()
    field_view.check_observed_hand(p,current,chest)
    target = spread_targets(p)
    goal_sample = deepcopy(current)
    row = dict(label="standing_spread",seconds=1.6)
    deltas = []
    for side,degrees in ROLL:
        goal = target[side]
        goal_sample["hands"][side]["fk"] = goal
        delta = goal[:3,3]-current["hands"][side]["fk"][:3,3]
        outward = float(np.sign(degrees)*(delta @ chest[:3,1]))
        ensure(outward>0 and np.linalg.norm(delta)<.055, "not_outward_"+side)
        deltas.append(1000*outward)
        row[side]=dict(use_measured=True,xyz=goal[:3,3].tolist(),
                       xyzw=Rotation.from_matrix(goal[:3,:3]).as_quat().tolist())
    field_view.check_observed_hand(p,goal_sample,chest)
    body=p.body()
    parts,assessment=plan_view(p,[row],dict(current,finger_origin=deepcopy(p.f)),body)
    field_view.check_static_digits(p,parts)
    if assessment_log is not None:
        assessment_log(assessment)
    ensure(acceptable(assessment),"外展预演未通过 "+str(assessment["issues"])+" "+
           str(assessment.get("natural_departure",{}).get("failure","")))
    anchor=sample["anchor"].copy()
    ref=field_view.join_view(anchor,mounts,parts)
    ensure(ref.n+1==SPREAD_TICKS and not ref.transfers and not ref.held,"spread_length")
    for i,(side,degrees) in enumerate(ROLL,3):
        ensure(np.allclose(parts[0][3][side],target[side],atol=1e-7,rtol=0),"spread_goal")
        ensure(np.sign(degrees)*((ref.markers[-1,i]-ref.markers[0,i]) @ chest[:3,1])>0,
               "spread_anchor_direction_"+side)
    raw = dict(reference=ref,anchor=anchor,seq=sample["seq"],sha256=field_view.view_fingerprint(ref),
               pos=field_view.view_snapshot(p.controller.k,body)[0])
    report = dict(version="R1-standing-spread/1",requested_deg=[5,-5],preview_seq=p.seq,
                  predicted_outward_mm=deltas,body_fingerprint=digest(proof_target(sample).hex()),
                  reference_sha256=raw["sha256"],ticks=SPREAD_TICKS,assessment=assessment,
                  automatic=False,exposures=0,field_obstacle_check="operator",physical_acceptance=None)
    return NS(kind=SPREAD,raw=raw,parts=[(ref,None)],origin_body=body,goal=target,correct=-1,
              start=sample,public=report)


class SpreadOriginMoved(ValueError):
    pass

def verify_start(p, sample, job):
    p.prepare()
    pos,_,chest=field_view.view_snapshot(p.controller.k,p.body())
    field_view.check_observed_hand(p,p.sense(),chest)
    ensure(p.ready and sample["seq"]>job.raw["seq"] and
           job.public["body_fingerprint"]==digest(proof_target(job.start).hex()) and
           np.array_equal(sample["anchor"],job.raw["anchor"]) and
           field_view.view_fingerprint(job.raw["reference"])==job.raw["sha256"],"spread_plan_stale")
    change=np.max(np.linalg.norm(pos-job.raw["pos"],axis=-1))
    ensure(np.isfinite(change),"spread_geometry_invalid")
    if change>.005:raise SpreadOriginMoved("spread_start_moved")
    job.origin_body=p.body()
    job.widths=widths(p)
    job.start_q=sample["q"].copy()


def verify_end(p, job, summary):
    roll=[]
    for side,degrees in ROLL:
        ji=p.m.joint("robot_1/"+side+"_shoulder_roll_joint").id
        idx,=np.flatnonzero(p.walker.q==p.m.jnt_qposadr[ji])
        roll.append(float(np.rad2deg(p.sense()["q_rad"][idx]-job.start_q[idx])))
    travel=(widths(p)-job.widths)*1000
    summary["values"].update(measured_roll_delta_deg=roll,measured_outward_mm=travel.tolist())
    try:
        field_view.check_observed_hand(p,p.sense(),p.walker.measured()[0][0])
        natural=True
    except ValueError:
        natural=False
    summary["checks"]["measured_fingers" if getattr(p,"passive_fingers",False) else "natural_inward"]=natural
    summary["checks"].update(stationary=bool(p.ready),
                              both_outward=bool(np.all(travel>0) and roll[0]>0 and roll[1]<0))
    summary["passed"]=all(summary["checks"].values())
    return summary

