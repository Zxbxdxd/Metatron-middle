"""Review a marginal, unloaded A preview against the owner's pinned G1 soles.

Only the support polygon changes. Keep the measured pose, the planner's
Revo2 masses, every knot and its timing, and the original path judge.
Neither footprint is a contact or load measurement.
"""
from functools import lru_cache
from types import SimpleNamespace

import mujoco as mj
import numpy as np
from scipy.spatial import ConvexHull

from common import site, ensure
from rsi_sim2real import paired_reach

MODEL_SHA = "232fb164352fe1557735e09169b32bbdf7221732231ea0546acabfe2d6f29a84"


@lru_cache(maxsize=1)
def native_feet():
    path = site.METATRON / "robot.xml"
    ensure(site.fingerprint(path) == MODEL_SHA, "unbound_support_model")
    model = mj.MjModel.from_xml_path(str(path))
    ids = []
    for side in ("left", "right"):
        ankle = model.body(side + "_ankle_roll_link").id
        named = [model.geom(f"{side}_foot{i}_collision").id for i in range(1, 8)]
        active = np.flatnonzero((model.geom_bodyid == ankle) & (model.geom_contype != 0))
        ensure(set(active) == set(named) and
               np.all(model.geom_type[active] == mj.mjtGeom.mjGEOM_CAPSULE), "unknown_support_geometry")
        ids.append(ankle)
    return SimpleNamespace(m=model, feet=ids)


def verify_sole(model, foot, points):
    # The two models must also agree on the visual shoe. Check the capsule
    # contact centres against the underside, never the enclosing mesh box.
    geoms = np.flatnonzero((model.geom_bodyid == foot) & (model.geom_type == mj.mjtGeom.mjGEOM_MESH))
    ensure(len(geoms) == 1, "unverified_sole_mesh")
    i = geoms[0]
    mesh = model.geom_dataid[i]
    ensure(mesh >= 0, "missing_sole_mesh")
    start = model.mesh_vertadr[mesh]
    v = model.mesh_vert[start:start+model.mesh_vertnum[mesh]].astype(float)
    rot = np.empty(9)
    mj.mju_quat2Mat(rot, model.geom_quat[i])
    v = v @ rot.reshape(3, 3).T + model.geom_pos[i]
    bottom = v[v[:, 2] <= v[:, 2].min() + .0005]
    # Right capsules 2 and 6 are inset by 2 mm. Compare the lowest
    # plane only, leaving each actual radius in the tilted-foot test.
    ensure(len(bottom) >= 3 and np.all(np.isfinite(v)) and np.isfinite(points).all() and
           abs(points[:, 2].min() - bottom[:, 2].min()) <= .0005, "sole_plane_mismatch")
    border = ConvexHull(bottom[:, :2]).equations
    ensure(np.all(points[:, :2] @ border[:, :2].T + border[:, 2] <= 0), "sole_outline_mismatch")


def footprint(k, feet):
    rig = native_feet()
    ensure(len(k.feet) == len(feet) == 2, "missing_foot")
    # Compare both ankle frames at the measured posture in the caller.
    neutral = [(np.zeros(3), np.eye(3)) for _ in feet]
    points = paired_reach.soles(rig, neutral)
    for i, (ankle, native) in enumerate(zip(k.feet, rig.feet, strict=True)):
        ensure(k.m.body(ankle).name == "robot_1/" + rig.m.body(native).name and
               points[i].shape == (14, 3), "unpaired_support_link")
        verify_sole(k.m, ankle, points[i])
        verify_sole(rig.m, native, points[i])
    groups = paired_reach.soles(rig, feet)
    # Only accept points close to the common ground plane of both feet.
    floor = min(g[:, 2].min() for g in groups)
    groups = [g[g[:, 2] < floor+.006] for g in groups]
    ensure(all(len(g) >= 2 and np.isfinite(g).all() for g in groups), "insufficient_sole_points")
    gap = abs(float(groups[0][:, 2].min()-groups[1][:, 2].min()))
    return np.vstack(groups), gap, [len(g) for g in groups]


def measured(k, body):
    feet = k.poses(body)[:2]
    rig = native_feet()
    d = mj.MjData(rig.m)
    d.qpos[:7] = body[k.rq:k.rq+7]
    d.qpos[7:] = body[k.q]
    mj.mj_kinematics(rig.m, d)
    for (pos, rot), i in zip(feet, rig.feet, strict=True):
        ensure(np.allclose(pos, d.xpos[i], atol=1e-8, rtol=0) and
               np.allclose(rot, d.xmat[i].reshape(3, 3), atol=1e-8, rtol=0), "different_ankle_fk")
    cloud, gap, sizes = footprint(k, feet)
    com = k.scratch.subtree_com[k.root].copy()
    margin = paired_reach.support_margin(cloud, com, [0., 0.])["com_margin_m"]
    return cloud, dict(model_sha256=MODEL_SHA, sole_points=sizes, sole_gap_mm=1000*gap,
                       static_margin_mm=1000*margin)


def review(planner, body, parts, stats):
    original = paired_reach.inspect(stats)
    if ("support_margin" not in original["issues"] or planner.spread_only or
            not planner.field_lift or min(original["com_margin_mm"], original["capture_margin_mm"]) <= 0):
        return stats, None
    # Scratch is restored before terminal collision checks. Use only
    # samples of the returned IK solution, never those of an alternate.
    ensure(planner.support_path is parts and len(planner.mass) == sum(len(p[0]) for p in parts),
           "incomplete_support_path")
    k = planner.k
    old = k.scratch
    try:
        k.scratch = mj.MjData(k.m)
        try:
            cloud, review = measured(k, body)
        except ValueError as exc:
            if str(exc) != "insufficient_sole_points":raise
            return stats, dict(used=False, reason=str(exc), model_sha256=MODEL_SHA)
        base = paired_reach.support(k, k.poses(body)[:2])[0]
    finally:
        k.scratch = old
    updated = []
    offset = 0
    for part, stat in zip(parts, stats, strict=True):
        stop = offset + len(part[0])
        mass = planner.mass[offset:stop]
        times = np.arange(len(mass)) * .02
        prior = paired_reach.path_support(base, mass, times)
        ensure(all(prior[key] == stat[key] for key in prior), "support_path_mismatch")
        updated.append(dict(stat, **paired_reach.path_support(cloud, mass, times),
                            sole_gap_mm=max(review["sole_gap_mm"], stat["sole_gap_mm"])))
        offset = stop
    result = paired_reach.inspect(updated)
    used = (review["static_margin_mm"] >= 6. and review["sole_gap_mm"] <= 12. and
            "support_margin" not in result["issues"])
    review.update(knots=offset, original_com_mm=original["com_margin_mm"],
                  original_capture_mm=original["capture_margin_mm"],
                  com_mm=result["com_margin_mm"], capture_mm=result["capture_margin_mm"], used=used)
    return (updated if used else stats), review
