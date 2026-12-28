"""Measured, task-independent support and reach primitives for two-handed plans.

The solver reads a scratch kinematic model, measured joint state and supplied
target frames. No environment queries, generated controls or automatic moves.
"""

from __future__ import annotations

import math

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from .coordinated_ik import fixed
from .recovery import support_margin
from .tilt import SIM_LIMIT_DEG


def soles(ik, feet):
    """Load-bearing underside points of both shoes expressed in the planning frame."""
    m = ik.m
    groups = []
    for b, (pos, rot) in zip(ik.feet, feet):
        pts = []
        for j in np.flatnonzero((m.geom_bodyid == b) & (m.geom_contype != 0)):
            shape = m.geom_type[j]
            size = m.geom_size[j]
            origin = pos + rot @ m.geom_pos[j]
            R = rot @ Rotation.from_quat(np.roll(m.geom_quat[j], -1)).as_matrix()
            if shape == mj.mjtGeom.mjGEOM_CAPSULE:
                points = [
                    origin + sign * size[1] * R[:, 2] - [0, 0, size[0]]
                    for sign in (-1.0, 1.0)
                ]
            elif shape == mj.mjtGeom.mjGEOM_SPHERE:
                points = [origin - [0, 0, size[0]]]
            elif shape == mj.mjtGeom.mjGEOM_BOX:
                points = [
                    origin + R @ (np.array([x, y, z]) * size)
                    for x in (-1.0, 1.0)
                    for y in (-1.0, 1.0)
                    for z in (-1.0, 1.0)
                ]
            else:
                continue
            pts.extend(points)
        if not pts:
            raise ValueError("unknown sole geometry")
        group = np.array(pts)
        groups.append(group[group[:, 2] < group[:, 2].min() + 0.006])
    return groups


def support(ik, feet):
    groups = soles(ik, feet)
    cloud = np.vstack(groups)
    gap = abs(float(np.diff([np.min(g[:, 2]) for g in groups])[0]))
    means = np.array([g.mean(0)[:2] for g in groups])
    middle = means.mean(0)
    measured = ik.scratch.subtree_com[ik.root].copy()
    # The interior of a loaded support polygon is a region, not a point.
    # Reserve support only when near a boundary. Travel is phased by the
    # planner, never inserted as a discontinuous initial target.
    change = middle - measured[:2]
    reserve = support_margin(cloud, measured, (0.0, 0.0))["com_margin_m"]
    shift = float(np.clip(0.024 - reserve, 0.0, 0.022))
    target = measured[:2] + change * min(0.5, shift / max(1e-8, np.linalg.norm(change)))
    return cloud, target, gap


def working_center(cloud, neutral, height, shoulders, goals, lengths):
    """Allocate *available* double-support room for a forward or lateral reach.

    Both shoulders and both targets are in the sensed stance. A short motion
    leaves the target alone. The support hull limits the common shift even
    when the requested wrist pair is far beyond the two arms' workspace.
    """
    vectors = np.asarray(goals) - shoulders
    spans = np.linalg.norm(vectors, axis=1)
    horizontal = np.linalg.norm(vectors[:, :2], axis=1)
    excess = np.maximum(
        0.0, np.minimum(spans - 0.86 * lengths, horizontal - 0.42 * lengths)
    )
    demand = np.mean(
        vectors[:, :2] * (excess / np.maximum(horizontal, 1e-8))[:, None], axis=0
    )
    mag = float(np.linalg.norm(demand))
    if mag < 1e-7:
        return neutral.copy()

    def margin(point):
        return support_margin(cloud, np.r_[point, height], (0.0, 0.0))["com_margin_m"]

    # Keep a reserve for momentum. No invented contacts or base motion.
    low, high = 0.0, min(1.0, 0.14 * min(lengths) / mag)
    if margin(neutral) < 0.030:
        return neutral.copy()
    for _ in range(12):
        mid = (low + high) / 2.0
        if margin(neutral + mid * demand) >= 0.030:
            low = mid
        else:
            high = mid
    return neutral + low * demand


# Posture preferences for a planted reach. These are diagnostic bands, not
# extra safety stops or modifications to the hard joint range.
YAW_COMFORT = np.deg2rad([22.0, 38.0])


def _heading(axis):
    return math.atan2(axis[1], axis[0])


def yaw_state(ik, feet):
    d = ik.scratch
    foot = _heading(np.mean([r[:, 0] for _, r in feet], axis=0))
    base, torso = [_heading(d.xmat[b].reshape(3, 3)[:, 0]) for b in (ik.root, ik.torso)]
    return np.array(
        [math.remainder(base - foot, math.tau), math.remainder(torso - base, math.tau)]
    )


def resist_counter_twist(ik, h, grad):
    """Penalise accumulated twist in the foot frame, independent of wrist orientation.

    A penalty relative to the previous IK knot alone permits the pelvis to
    turn arbitrarily far in small increments while the waist turns opposite.
    """
    d = ik.scratch
    heading = []
    rows = []
    for b in (ik.root, ik.torso):
        axis = d.xmat[b].reshape(3, 3)[:, 0]
        heading.append(_heading(axis))
        den = max(0.10, axis[0] ** 2 + axis[1] ** 2)
        jac = np.array([-axis[0] * axis[2] / den, -axis[1] * axis[2] / den, 1.0])
        mj.mj_jacBody(ik.m, d, None, ik.jr, b)
        rows.append(jac @ ik.jr[:, ik.V])
    for angle, row, band in zip(
        (heading[0], math.remainder(heading[1] - heading[0], math.tau)),
        (rows[0], rows[1] - rows[0]),
        YAW_COMFORT,
    ):
        outside = max(0.0, abs(angle) - band)
        gain = 0.78 * min(1.0, max(0.0, (abs(angle) - band + 0.08) / 0.08)) ** 2
        weight = 0.018**2
        h += (weight + gain) * np.outer(row, row)
        grad -= row * (weight + gain) * math.copysign(outside, angle)


def solve(
    ik,
    seed,
    feet,
    wrists,
    base,
    center,
    *,
    terminal=False,
    iterations=None,
    clearance=None,
):
    """One warm-started bilateral solve. Both feet remain holonomic references."""
    n = iterations if iterations is not None else (32 if terminal else 13)
    # Evaluate axis-dependent bounds and weights in the support frame.
    # Otherwise just rotating the map changes the trunk and foot solution.
    mid = np.asarray([a for a, _ in feet]).mean(0)
    forward = np.mean([r[:2, 0] for _, r in feet], axis=0)
    if np.linalg.norm(forward) < 1e-6:
        raise ValueError("incoherent foot headings")
    rotation = Rotation.from_euler("z", math.atan2(forward[1], forward[0]))
    w = rotation.as_matrix()

    def local(poses):
        return [(w.T @ (x - mid), w.T @ r) for x, r in poses]

    root = ik.rq
    pose = seed.copy()
    pose[root : root + 3] = w.T @ (seed[root : root + 3] - mid)
    q = slice(root + 3, root + 7)
    pose[q] = np.roll(
        (rotation.inv() * Rotation.from_quat(np.roll(seed[q], -1))).as_quat(), 1
    )

    def posture(k, h, g):
        resist_counter_twist(k, h, g)
        if clearance is not None:
            clearance.penalize(k, h, g)

    solution, info = fixed(
        ik,
        pose,
        local(feet),
        local(wrists),
        w.T @ (np.asarray(base) - mid),
        pose,
        n,
        com_target=w[:2, :2].T @ (center - mid[:2]),
        bias=1.3,
        base_gain=0.165,
        posture_cost=posture,
        measured_posture=True,
        posture_bounds=None if clearance is None else clearance.bounds,
    )
    solution[root : root + 3] = mid + w @ solution[root : root + 3]
    solution[q] = np.roll(
        (rotation * Rotation.from_quat(np.roll(solution[q], -1))).as_quat(), 1
    )
    ik.poses(solution)
    info.update(
        pelvis_m=solution[root : root + 3].copy(),
        com_delta_m=w[:2, :2] @ info["com_delta_m"],
    )
    return solution, info


def path_support(cloud, com, times):
    com = np.asarray(com, float)
    t = np.asarray(times, float)
    if len(com) < 2 or len(t) != len(com) or np.min(np.diff(t)) <= 0:
        raise ValueError("nonempty increasing control knots required")
    speed = np.gradient(com[:, :2], t, axis=0)
    projected = [support_margin(cloud, c, v) for c, v in zip(com, speed)]
    return dict(
        com_margin_mm=round(1000.0 * min(x["com_margin_m"] for x in projected), 3),
        capture_margin_mm=round(
            1000.0 * min(x["capture_margin_m"] for x in projected), 3
        ),
    )


def inspect(segments):
    """A ranking and specific constraints, never a physical success claim."""
    if not segments:
        return dict(feasible=False, issues=["empty_path"], score=1e9)
    peak = max(max(s["max_tilt_deg"]) for s in segments)
    position = max(max(s["max_position_error_mm"]) for s in segments)
    angle = max(max(s["max_rotation_error_deg"]) for s in segments)
    foot = max(s["ankle_mm"] for s in segments)
    com = min(s["com_margin_mm"] for s in segments)
    capture = min(s["capture_margin_mm"] for s in segments)
    margin = SIM_LIMIT_DEG - peak
    heading = np.max([s["max_abs_yaw_deg"] for s in segments], axis=0)
    twist_excess = np.maximum(heading - np.rad2deg(YAW_COMFORT), 0.0)
    gap = min(
        (
            s["robot_gap_under_5mm"]
            for s in segments
            if s["robot_gap_under_5mm"] is not None
        ),
        default=None,
    )
    deck = min(
        (
            s["table_link_z_mm"]
            for s in segments
            if s.get("table_link_z_mm") is not None
        ),
        default=None,
    )
    issues = []
    if margin < 1.0:
        issues.append("tilt_headroom")
    if max(twist_excess) > 3.0:
        issues.append("stance_twist")
    if position > 5.0:
        issues.append("wrist_position")
    if angle > 4.0:
        issues.append("wrist_rotation")
    if foot > 2.5:
        issues.append("planted_ankles")
    if max(s.get("sole_gap_mm", 0.0) for s in segments) > 12.0:
        issues.append("uneven_support")
    if min(com, capture) < 6.0:
        issues.append("support_margin")
    if gap is not None and gap < 0.5:
        issues.append("body_clearance")
    if deck is not None and deck < 0.0:
        issues.append("observed_surface")
    score = (
        position
        + 0.65 * angle
        + 2.0 * foot
        + 0.145 * peak
        + 4.0 * max(0.0, 2.0 - margin)
        + 0.8 * max(0, 12.0 - min(com, capture))
    )
    if gap is not None:
        score += 3.0 * max(0.0, 2.0 - gap)
    score += 0.015 * float(sum(heading)) + 0.3 * float(sum(twist_excess))
    if deck is not None:
        score += max(0.0, 4.0 - deck)
    return dict(
        feasible=not issues,
        issues=issues,
        score=round(score, 4),
        max_tilt_deg=round(peak, 3),
        tilt_margin_deg=round(margin, 3),
        pelvis_to_feet_yaw_deg=float(heading[0]),
        torso_to_pelvis_yaw_deg=float(heading[1]),
        wrist_mm=round(position, 3),
        wrist_deg=round(angle, 3),
        ankle_mm=round(foot, 3),
        com_margin_mm=round(com, 3),
        capture_margin_mm=round(capture, 3),
        robot_gap_under_5mm=gap,
        table_link_z_mm=deck,
    )


def projected_stance(ik, q0, xy_local, turn):
    """Rigid scratch transform of the robot, about the measured pelvis.
    Workpiece and registered points are never translated by this function.
    """
    pose = q0.copy()
    i = ik.rq
    rot = Rotation.from_quat(np.roll(pose[i + 3 : i + 7], -1))
    axis = rot.as_matrix()[:, 0]
    yaw = math.atan2(axis[1], axis[0])
    disp = np.asarray(xy_local, float)
    if disp.shape != (2,) or not np.isfinite(disp).all() or not math.isfinite(turn):
        raise ValueError("finite planar stance required")
    pose[i : i + 2] += Rotation.from_euler("z", yaw).as_matrix()[:2, :2] @ disp
    pose[i + 3 : i + 7] = np.roll((Rotation.from_euler("z", turn) * rot).as_quat(), 1)
    return pose


def stations(base, shoulders, wrists, reach, table, *, max_step_m, limit):
    """Offer heading and translation changes in body coordinates.

    Derive the working interval from measured reach and the current pair.
    A registered finite worktop can bound the approach. Alternatives do not
    consume navigation noise or claim that the swept locomotion path is free.
    """
    root = np.asarray(base, float)
    centre = np.asarray(wrists, float).mean(axis=0)
    sh = np.asarray(shoulders, float)
    if root.shape != (4, 4) or sh.shape != (2, 3) or not np.isfinite(centre).all():
        raise ValueError("measured base, shoulders and wrist pair required")
    yaw = math.atan2(root[1, 0], root[0, 0])
    basis = Rotation.from_euler("z", yaw).as_matrix()[:2, :2]
    origin = root[:2, 3]
    line = centre[:2] - origin
    direction = math.atan2(line[1], line[0])
    if table:
        f = np.array(table["forward"], float)[:2]
        f /= max(1e-8, np.linalg.norm(f))
        heading = math.atan2(f[1], f[0])
        side = np.r_[-f[1], f[0]]
        edge = np.asarray(table["front"], float)[:2]
        width = table["width_m"]
    else:
        heading = direction
    axis = np.array([np.cos(heading), np.sin(heading)])
    across = np.r_[-axis[1], axis[0]]
    radius = float(np.min(reach))
    elbow_room = 0.64 * radius
    desired = (
        centre[:2]
        - axis * elbow_room
        - (sh[:, :2].mean(0) - origin) @ basis @ np.stack([axis, across])
    )
    output = [dict(xy_m=[0.0, 0.0], yaw_rad=0.0, current=True)]
    if limit <= 1:
        return output
    for along, lateral in (
        (0.0, 0.0),
        (0.20, 0.0),
        (-0.20, 0.0),
        (0.0, -0.32),
        (0.0, 0.32),
        (0.18, -0.3),
        (0.18, 0.3),
    ):
        goal = desired + radius * (along * axis + lateral * across)
        if table and abs((goal - edge) @ side) <= width * 0.5 + 0.5 * radius:
            # Provide hand/hip clearance even when reaching across the surface.
            gap = (edge - goal) @ f
            # Compare near and far clearances, instead of projecting every
            # proposal onto the same line parallel to the rim.
            clearance = max(0.34, 0.47 - 0.60 * along) * radius
            goal -= f * max(0.0, clearance - gap)
        diff = goal - origin
        diff *= min(1.0, max_step_m / max(1.0e-9, np.linalg.norm(diff)))
        body = basis.T @ diff
        new = centre[:2] - origin - diff
        to_goal = math.atan2(new[1], new[0])
        facing = heading + 0.58 * math.remainder(to_goal - heading, math.tau)
        turn = float(np.clip(math.remainder(facing - yaw, math.tau), -0.60, 0.60))
        if any(
            np.linalg.norm(body - r["xy_m"]) < 0.042 and abs(turn - r["yaw_rad"]) < 0.10
            for r in output
        ):
            continue
        output.append(dict(xy_m=body.tolist(), yaw_rad=turn, current=False))
        if len(output) >= limit:
            break
    return output


def arm_lengths(ik, joints):
    """Kinematic upper reach from the measured shoulder chain to each wrist."""
    ik.poses(joints)
    m = ik.m
    out = []
    for wrist in ik.wrists:
        point = wrist
        lengths = []
        while point and not m.body(point).name.endswith("shoulder_pitch_link"):
            lengths.append(np.linalg.norm(m.body_pos[point]))
            point = int(m.body_parentid[point])
        if not point or not lengths:
            raise ValueError("arm chain cannot be resolved")
        out.append(float(sum(lengths)))
    return np.asarray(out)


def screen(ik, q, wrists, delta, *, shoulders=None, lengths=None, clearance=None):
    """Low-cost *terminal* reach estimate. Does not certify the route."""
    feet = ik.poses(q)[:2]
    cloud, target, footgap = support(ik, feet)
    if shoulders is not None:
        target = working_center(
            cloud,
            target,
            ik.scratch.subtree_com[ik.root, 2],
            shoulders,
            [p for p, _ in wrists],
            lengths,
        )
    solution, detail = solve(
        ik,
        q,
        feet,
        wrists,
        q[ik.rq : ik.rq + 3] + delta,
        target,
        iterations=21,
        clearance=clearance,
    )
    state = ik.scratch
    angles = np.degrees(
        np.arccos(np.clip(state.xmat[[ik.root, ik.torso], 8], -1.0, 1.0))
    )
    stat = support_margin(cloud, state.subtree_com[ik.root], [0.0, 0.0])
    position = float(max(detail["wrist_error_m"]) * 1000.0)
    rotation = float(np.degrees(max(detail["wrist_error_rad"])))
    margin = float(stat["com_margin_m"] * 1000.0)
    tilt = float(max(angles))
    ankle = float(max(detail["ankle_error_m"]) * 1000.0)
    cost = (
        position
        + 0.7 * rotation
        + 0.3 * tilt
        + ankle
        + max(0.0, 12.0 - margin)
        + 5.0 * max(0.0, tilt - SIM_LIMIT_DEG + 2.0)
    )
    return solution, dict(
        score=float(cost),
        wrist_mm=position,
        angle_deg=rotation,
        ankle_mm=ankle,
        peak_deg=tilt,
        support_mm=margin,
        sole_gap_m=footgap,
    )


def measured_stance(ik, q, rates, motor_torque):
    """Estimate bilateral load at rest using only joint commands and proprioception.

    Non-static and singular readings remain explicitly uncertain. This is
    additional information for the Agent, not a contact/acceptance oracle.
    """
    m, d = ik.m, ik.scratch
    velocities = np.asarray(rates, dtype=float)
    efforts = np.asarray(motor_torque, dtype=float)
    if (
        velocities.shape != (29,)
        or efforts.shape != (29,)
        or not np.isfinite([velocities, efforts]).all()
    ):
        raise ValueError("expected finite measured G1 joint packets")
    feet = ik.poses(q)[:2]
    _, _, gap = support(ik, feet)
    out = dict(
        method="quasi_static_leg_jacobian",
        sole_gap_mm=round(gap * 1000.0, 2),
        bilateral=None,
        estimated_vertical_N=None,
    )
    if np.max(np.abs(velocities[:15])) > 0.25:
        return dict(out, reason="moving")
    d.qvel.fill(0.0)
    mj.mj_comVel(m, d)
    gravity = np.zeros(m.nv)
    mj.mj_rne(m, d, 0, gravity)
    normal = []
    for j, b in enumerate(ik.feet):
        leg = slice(6 * j, 6 * (j + 1))
        cols = ik.V[6:][leg]
        mj.mj_jacBody(m, d, ik.jp, ik.jr, b)
        jac = np.vstack([ik.jp, ik.jr])[:, cols]
        wrench, _, rank, _ = np.linalg.lstsq(
            jac.T, gravity[cols] - efforts[leg], rcond=1.0e-4
        )
        if rank < 6 or not np.isfinite(wrench).all():
            return dict(out, reason="singular")
        normal.append(float(wrench[2]))
    weight = m.body_subtreemass[ik.root] * abs(m.opt.gravity[2])
    if not 0.45 * weight < sum(normal) < 1.6 * weight:
        return dict(out, reason="uncertain_load")
    return dict(
        out,
        bilateral=bool(gap < 0.012 and min(normal) > 0.035 * weight),
        estimated_vertical_N=np.round(normal, 1).tolist(),
    )
