"""R1 field only. Separate a natural hanging hand from its same-side hip.

Keep the original IK, samples and collision geometry. Track each existing
pair while it opens, then apply ordinary clearance to it permanently.
"""
import numpy as np
import mujoco as mj
from collision_shell import cover_bound

from rsi_cola.motion import Coordinator
from rsi_sim2real import paired_reach

CLEAR = .0005  # metres, same threshold as paired_reach.inspect


def resting_pair(model, pair, initial_gap=None):
    a, b = (model.body(int(model.geom_bodyid[i])).name for i in pair)
    for side in ("left", "right"):
        if b in (f"robot_1/{side}_hip_pitch_link", f"robot_1/{side}_hip_roll_link"):
            # Unloaded spread only. A fingertip already separated from the
            # ipsilateral hip may move strictly away through the close band.
            # Signed overlaps are assessed separately on an outward O sweep.
            if initial_gap is not None and 0. < initial_gap < CLEAR and a in (
                    f"robot_1/revo2_{side}/{side}_{digit}_touch_link"
                    for digit in ("index","middle","ring","little","pinky")):
                return True
            return a in (f"robot_1/{side}_wrist_pitch_link", f"robot_1/{side}_wrist_yaw_link",
                         f"robot_1/revo2_{side}/{side}_hand_base_link",
                         f"robot_1/revo2_{side}/{side}_thumb_metacarpal_link",
                         f"robot_1/revo2_{side}/{side}_thumb_proximal_link",
                         f"robot_1/revo2_{side}/{side}_thumb_distal_link",
                         f"robot_1/revo2_{side}/{side}_thumb_touch_link")
    return False


def separated(model, data, pair, axes):
    """A zero distance alone proves nothing. Require a separating plane
    for *all* vertices of the two current meshes, including both margins.
    A prior direction is a candidate axis only, never a prior distance.
    """
    a, b = pair
    if any(model.geom_type[i] != mj.mjtGeom.mjGEOM_MESH for i in pair):
        return 0.
    def vertices(i):
        mid = model.geom_dataid[i]
        if mid < 0 or model.mesh_vertnum[mid] <= 0:
            raise ValueError("missing collision mesh")
        start = model.mesh_vertadr[mid]
        return model.mesh_vert[start:start+model.mesh_vertnum[mid]]
    va, vb = vertices(a), vertices(b)
    rot = data.geom_xmat.reshape(-1,3,3)
    delta = data.geom_xpos[b] - data.geom_xpos[a]
    def bounds(axis):
        norm = np.linalg.norm(axis)
        if not np.isfinite(norm) or norm < 1e-12:
            return 0., None
        n = axis / norm
        ia = np.argmax(va @ (rot[a].T @ n))
        ib = np.argmin(vb @ (rot[b].T @ n))
        closest = delta + rot[b] @ vb[ib] - rot[a] @ va[ia]
        gap = closest @ n - model.geom_margin[a] - model.geom_margin[b]
        return float(gap), closest

    lower_bound = 0.
    for axis in axes:
        gap, _ = bounds(axis)
        if np.isfinite(gap):
            lower_bound = max(lower_bound, gap)
        if np.isfinite(gap) and gap >= CLEAR + 1e-9:
            return gap

    # The line between mesh origins may miss a valid separating direction.
    # Refine a candidate using closest points on support segments. Only a
    # lower bound over *all* current vertices can certify separation. Neither
    # convergence, an estimated norm nor running out of iterations suffices.
    axis = delta
    for _ in range(32):
        gap, support = bounds(axis)
        if support is None or not np.isfinite(gap):
            break
        lower_bound = max(lower_bound, gap)
        if gap >= CLEAR + 1e-9:
            return gap
        edge = support - axis
        denominator = edge @ edge
        if denominator <= 1e-24:
            break
        fraction = np.clip(-(axis @ edge) / denominator, 0., 1.)
        if fraction <= 0.:
            break
        axis = axis + fraction * edge
    # Below 0.5 mm this is still a close pair. The caller may use a
    # positive bound only to follow an existing, already-opening pair.
    return max(0., lower_bound - 1e-9)


def opening_digit(model, pair, samples):
    """An unloaded finger can leave the same hip only during the O sweep.
    A negative start must strictly improve at every sampled pose. A zero
    distance is inconclusive. The ordinary path check still rejects re-entry.
    """
    a,b=(model.body(int(model.geom_bodyid[i])).name for i in pair)
    side=next((s for s in ("left","right") if b in
               (f"robot_1/{s}_hip_pitch_link",f"robot_1/{s}_hip_roll_link",
                f"robot_1/{s}_hip_yaw_link")),None)
    if not side or not samples or a not in (
            f"robot_1/revo2_{side}/{side}_{digit}_{part}_link"
            for digit in ("index","middle","ring","little","pinky")
            for part in ("proximal","intermediate","distal","touch")):
        return False
    previous=samples[0].get(pair)
    if previous is None or not np.isfinite(previous) or not -.005<previous<0.:
        return False
    for row in samples[1:]:
        value=row.get(pair,.005)
        if not np.isfinite(value) or value==0. or value<=previous:return False
        if value>=CLEAR:return True
        previous=value
    return False


class ViewPlanner(Coordinator):
    """Record every full FK sample that the unmodified coordinator checks."""

    def eligible(self, pair):
        gap = self.certified_start.get(pair)
        return resting_pair(self.k.m, pair, gap) or (
            self.spread_only and opening_digit(self.k.m,pair,self.samples))

    def _path(self, rows, *args, **kwargs):
        # The upstream solver may try an alternate joint solution. Never
        # combine a prefix from one solution with the tail of another.
        self.samples = []
        self.axes = {}
        self.proved_separate = 0
        self.partial_bounds = 0
        self.zero_checks = []
        self.shell_checks = []
        self.sliced_pairs = set()
        self.spread_only = len(rows) == 1 and rows[0].get("label") == "standing_spread"
        self.certified_start = {}
        self.close_upper = {}
        return super()._path(rows, *args, **kwargs)

    def _clearance(self, q, hand, fnext, u, worktop):
        raw = super()._clearance(q, hand, fnext, u, worktop)
        gaps = {}
        if not np.isfinite(raw).all():
            raise ValueError("nonfinite clearance")
        if raw[0] < .005:
            # Includes measured finger positions and their coupling.
            d, m = self.k.scratch, self.k.m
            pose = d.qpos.copy()
            for hull in self.hulls:
                gaps.update(hull.gaps(pose))
            if not gaps or abs(min(gaps.values()) - raw[0]) > 1e-9:
                raise ValueError("clearance sample mismatch")
            for pair, value in gaps.items():
                if not np.isfinite(value):
                    raise ValueError("invalid signed distance")
                ends = np.zeros(6)
                measured = mj.mj_geomDistance(m, d, *pair, .006, ends)
                if measured != value:
                    raise ValueError("clearance witness mismatch")
                if value<0. or (value<CLEAR and pair in self.sliced_pairs):
                    # A nonconvex hip can leave empty space inside the
                    # default convex envelope. Keep uncertain pairs intact.
                    bound=cover_bound(m,d,pair)
                    if bound is not None:
                        gaps[pair]=bound
                        self.sliced_pairs.add(pair)
                        self.shell_checks.append(dict(sample=len(self.samples),geoms=pair,
                               original_mm=1000*value,lower_mm=1000*bound))
                        continue
                if value == 0.:
                    proof = separated(m,d,pair,self.axes.get(pair, ()))
                    # A GJK call may return exactly zero even between two
                    # disjoint convex meshes. A small *lower bound* by itself
                    # cannot prove that the next pose is opening. Resolve
                    # both bounds at the current pose, before applying the
                    # existing per-pair departure rule.
                    interval=None
                    if (self.spread_only and proof<CLEAR and
                        (not self.samples or self.samples[0].get(pair,.005)<CLEAR)):
                        from mesh_interval import mesh_bounds
                        interval=mesh_bounds(m,d,pair)
                        if interval is not None:proof=max(proof,interval[0])
                    if proof<CLEAR and interval is None:
                        bound=cover_bound(m,d,pair)
                        if bound is not None:
                            proof=bound
                            self.sliced_pairs.add(pair)
                            self.shell_checks.append(dict(sample=len(self.samples),geoms=pair,
                                                          original_mm=0.,lower_mm=1000*bound))
                    self.zero_checks.append(dict(
                        sample=len(self.samples),
                        links=[m.body(int(m.geom_bodyid[i])).name for i in pair],
                        lower_bound_mm=float(1000*proof),cleared=bool(proof>=CLEAR)))
                    if interval is not None:
                        lo,hi=interval
                        if hi+1.e-9<proof:raise ValueError("inconsistent_mesh_interval")
                        self.zero_checks[-1].update(upper_bound_mm=float(1000*hi))
                        if (not self.samples and lo>1.e-9 and hi<CLEAR and
                               resting_pair(m,pair,lo)):
                            self.certified_start[pair]=lo
                            self.close_upper[pair]=hi
                            gaps[pair]=lo
                            self.partial_bounds+=1
                            continue
                    if proof >= CLEAR:
                        gaps[pair] = proof
                        self.proved_separate += 1
                    elif (0. < proof < CLEAR and self.samples and
                          self.samples[0].get(pair,.005)<CLEAR and
                          self.samples[-1].get(pair,.005)<proof and self.eligible(pair) and
                          (pair not in self.close_upper or
                           (interval is not None and interval[0]>=self.close_upper[pair]))):
                        gaps[pair] = proof
                        self.partial_bounds += 1
                        if pair in self.close_upper:self.close_upper[pair]=interval[1]
                else:
                    self.axes[pair] = ((ends[3:]-ends[:3])/value,)
                    if pair in self.close_upper and value<CLEAR:
                        from mesh_interval import mesh_bounds
                        interval=mesh_bounds(m,d,pair)
                        # Never use a mesh correction to forgive a measured
                        # penetration, a decreasing gap or another body pair.
                        if interval is None or interval[0]<self.close_upper[pair] or value<=0.:
                            gaps[pair]=0.
                        else:
                            self.close_upper[pair]=interval[1]
                            gaps[pair]=min(value,interval[0])
                    if (self.spread_only and not self.samples and 0.<value<CLEAR and
                            not resting_pair(m,pair) and resting_pair(m,pair,value)):
                        bound=separated(m,d,pair,self.axes[pair])
                        if bound>1.e-9:
                            self.certified_start[pair]=min(value,bound)
        self.samples.append(gaps)
        return raw


def opening(samples, first_count, eligible, *, all_zeros_separated=False):
    """Only initially close pairs may separate. Once clear, no re-entry."""
    if not samples or not 1 < first_count <= len(samples):
        raise ValueError("missing view samples")
    active = {pair:v for pair,v in samples[0].items() if v < CLEAR}
    # A zero returned by the distance query can have a positive full-mesh
    # certificate. An empty starting set then needs no departure exception.
    # Still visit every subsequent sample and reject any new close pair.
    if (not active and not all_zeros_separated) or any(
            not eligible(pair) or v == 0. for pair,v in active.items()):
        return None, "unverified_start_pair"
    minima = []
    opened = {}
    for step, row in enumerate(samples):
        minimum = .005
        if any(not np.isfinite(v) for v in row.values()):
            raise ValueError("nonfinite pair distance")
        for pair in tuple(active):
            if pair not in row or row[pair] >= CLEAR:
                opened[pair] = step
                del active[pair]
        for pair, value in row.items():
            if value < CLEAR:
                if pair not in active:
                    return None, "new_or_returning_pair"
                if value == 0. or value < active[pair] - 1e-9:
                    return None, "unverified_or_closing_pair"
                active[pair] = max(value, active[pair])
            else:
                minimum = min(minimum,value)
        minima.append(minimum)
        if step == first_count - 1 and active:
            return None, "still_close_at_first_waypoint"
    return (opened, minima), None


def _assess(p,planner,parts):
    stats = [part[-1] for part in parts]
    original = paired_reach.inspect(stats)
    if "body_clearance" not in original["issues"]:
        return parts, original
    if len(planner.samples) != sum(len(part[0]) for part in parts):
        raise ValueError("incomplete view sweep")
    # For a clear start, only reconsider a genuine zero, never an overlap
    # or an unverified gap. All other constraints are assessed again below.
    verified = ((original["robot_gap_under_5mm"] == 0. or planner.shell_checks) and
                len(planner.zero_checks) == planner.proved_separate and
                bool(planner.proved_separate or planner.shell_checks))
    result, issue = opening(planner.samples, len(parts[0][0]), planner.eligible,
                            all_zeros_separated=verified)
    audit = dict(raw_min_mm=original["robot_gap_under_5mm"], samples=len(planner.samples),
                 separated_mesh_samples=planner.proved_separate,
                 zero_checks=planner.zero_checks,
                 start_pairs=[dict(links=[p.m.body(int(p.m.geom_bodyid[i])).name for i in pair],
                                   gap_mm=1000*v,eligible=bool(planner.eligible(pair)),
                                   verified_lower_bound_mm=(1000*planner.certified_start[pair]
                                                            if pair in planner.certified_start else None))
                              for pair,v in planner.samples[0].items() if v<CLEAR],
                 opening_mesh_samples=planner.partial_bounds, failure=issue,
                 separating_digits=[list(map(int,k)) for k,v in planner.samples[0].items()
                     if v<0 and planner.spread_only and opening_digit(p.m,k,planner.samples)])
    if planner.shell_checks:audit["hip_mesh_proofs"]=planner.shell_checks
    if issue:
        return parts, dict(original, natural_departure=audit)
    opened, minima = result
    audit["mode"] = "separating_at_start" if opened else "verified_clear_sweep"
    audit["pairs"] = [
        dict(links=[p.m.body(int(p.m.geom_bodyid[i])).name for i in pair],
             start_mm=round(1000*planner.samples[0][pair],3), clear_at=step)
        for pair,step in sorted(opened.items())]
    # Retain the raw segment measurements alongside the movement minima.
    # Both use exactly the coordinator's sample ranges, including endpoints.
    audit["raw_segments_mm"] = [row["robot_gap_under_5mm"] for row in stats]
    motion = []
    offset = 0
    for part, row in zip(parts,stats):
        stop = offset + len(part[0])
        minimum = min(minima[offset:stop])
        gap_mm = None if minimum >= .005 else round(1000*minimum,3)
        motion.append(dict(row,robot_gap_under_5mm=gap_mm))
        offset = stop
    return parts, dict(paired_reach.inspect(motion), natural_departure=audit)


def terminal_clearance(planner,radius):
    """Bound the free wrist/hand envelopes at the final planned configuration.
    Account for both sides if another movable hand is the closest neighbour.
    The original full path and all support criteria are checked independently.
    """
    model,d=planner.k.m,planner.k.scratch
    def link(i):
        return model.body(int(model.geom_bodyid[i])).name
    def hand(i):
        name=link(i)
        return name.startswith("robot_1/revo2_") or "_wrist_" in name
    least=None
    for hull in planner.hulls:
        for a,b in hull.close_pairs(d,2*radius):
            if not hand(a):continue
            required=radius*(2 if hand(b) else 1)+CLEAR
            gap=mj.mj_geomDistance(model,d,int(a),int(b),required+.001,None)
            if not np.isfinite(gap):raise ValueError("nonfinite_terminal_clearance")
            if gap==0.:
                gap=separated(model,d,(int(a),int(b)),())
            if gap<required:
                return dict(available=False,links=[link(a),link(b)],
                            lower_mm=1000*gap,required_mm=1000*required)
            if gap<required+.001 and (least is None or gap<least):
                least=gap
    return dict(available=True,radius_mm=1000*radius,nearest_bound_mm=None if least is None else 1000*least)


def plan_view(p,rows,snap,body):
    planner=ViewPlanner(p)
    parts=planner.plan(rows,snap,body,None)
    parts,assessment=_assess(p,planner,parts)
    if getattr(p,"track_palms",False) and assessment["feasible"]:
        import terminal_feedback as terminal
        radius=terminal.SPREAD_LIMIT_M if planner.spread_only else terminal.LIMIT_M
        bound=terminal_clearance(planner,radius)
        assessment["terminal_envelope"]=bound
        if not bound["available"]:
            assessment["feasible"]=False
            assessment["issues"]=list(assessment["issues"])+["terminal_body_clearance"]
    return parts,assessment

