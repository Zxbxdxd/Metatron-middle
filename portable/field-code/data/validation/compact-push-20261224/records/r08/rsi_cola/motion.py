"""Metric, sensor-bound bimanual poses and paths for an AgentHand worker.

All strategies and waypoints are supplied by a program. No object coordinates
are read from the simulation; candidate transforms must be registered B74 IDs.
"""

from __future__ import annotations

import math
from copy import deepcopy

import numpy as np
from cola_cap.stance_pair import StancePair
from cola_cap.task import SIDES
from rsi_agent_hand.common import frame
from rsi_sim2real.paired_profile import parameterize
from scipy.spatial.transform import Rotation as R

from rsi_sim2real import paired_reach
from rsi_sim2real.arm_clearance import BodyClearance, RobotSeparation
from rsi_sim2real.clearance import hull_samples
from rsi_sim2real.tilt import SIM_LIMIT_DEG


def vector(v, n):
    v = np.asarray(v, dtype=float)
    if v.shape != (n,) or not np.isfinite(v).all():
        raise ValueError("finite vector length " + str(n))
    return v


def tf(p, M):
    a = np.eye(4)
    a[:3, 3] = p
    a[:3, :3] = M
    return a


def pose_entry(x):
    return dict(xyz=x[:3, 3].tolist(), xyzw=R.from_matrix(x[:3, :3]).as_quat().tolist())


def interaction_point(spec, pose, candidate, previous):
    """A point fixed in the commanded palm, from a verified CAD grasp or pivot.

    Only used for Cartesian feedback. A long lever (e.g. a pivot at the base
    of a bottle) is a motion parameter, not a fingertip location.
    """
    if "contact_local_m" in spec:
        return palm_offset(spec["contact_local_m"])
    offset = np.array(previous, float, copy=True)
    if spec.get("use_measured") or "xyz" in spec or "xyzw" in spec:
        offset.fill(0.)
    if candidate is not None:
        offset.fill(0.)
        if spec.get("stage", "grasp") == "pregrasp":
            return offset
        points = [vector(c["point_object_m"], 3) for c in candidate["contacts"]
                  if "point_object_m" in c]
        if points:
            palm = frame(candidate["grasp"][-1])
            local = palm[:3, :3].T @ (np.mean(points, axis=0) - palm[:3, 3])
            if np.linalg.norm(local) <= .18:
                offset = local
    if "pivot_m" in spec:
        delta = vector(spec.get("delta_m", [0] * 3), 3)
        if spec.get("express") == "palm":
            # pose.R = base.R @ exp(rot_local)
            delta = pose[:3, :3] @ R.from_rotvec(-vector(spec.get("rotvec", [0] * 3), 3)).apply(delta)
        local = pose[:3, :3].T @ (vector(spec["pivot_m"], 3) + delta - pose[:3, 3])
        if np.linalg.norm(local) <= .18:
            offset = local
    return offset


def palm_offset(value):
    """A reference point on the palm or digits, independent of a motion pivot."""
    local = vector(value, 3)
    if np.linalg.norm(local) > .20:
        raise ValueError("contact_local_m exceeds the palm and finger envelope")
    return local.copy()


def segment_readback(before, after, goal, local):
    """Endpoint differences from measured robot FK, never an object estimate."""
    start = np.asarray(before["fk"], float)
    end = np.asarray(after["fk"], float)
    marker = np.r_[local, 1.]
    rotation = R.from_matrix(end[:3, :3] @ start[:3, :3].T).as_rotvec()
    error = R.from_matrix(goal[:3, :3] @ end[:3, :3].T).as_rotvec()
    result = dict(
        measured_rotvec_rad=rotation.round(5).tolist(),
        remaining_rotvec_rad=error.round(5).tolist(),
        local_m=local.round(5).tolist(),
        measured_delta_mm=(1000 * ((end - start) @ marker)[:3]).round(2).tolist(),
        remaining_mm=(1000 * ((goal - end) @ marker)[:3]).round(2).tolist(),
    )
    if "command_rad" in after and "encoder_rad" in after:
        result["finger_error_rad"] = (np.asarray(after["command_rad"], float) -
                                      np.asarray(after["encoder_rad"], float)).round(4).tolist()
    return result


def arm_clearance_preview(names, body, lo, hi):
    """Minimum angular room on the previewed arm chain, never a joint target."""
    result = {}
    for side in SIDES:
        ids = [i for i, name in enumerate(names)
               if name.startswith(side + "_") and any(
                   k in name for k in ("wrist", "elbow", "shoulder"))]
        if not ids:
            continue
        margin = np.minimum(body[:, ids] - lo[ids], hi[ids] - body[:, ids])
        tick, column = np.unravel_index(margin.argmin(), margin.shape)
        item = dict(min_rad=round(float(margin[tick, column]), 4),
                    joint=names[ids[column]], tick=int(tick))
        item["end_wrist_room_rad"] = {
            names[i].split("wrist_")[-1].removesuffix("_joint"):
            [round(float(body[-1, i] - lo[i]), 4), round(float(hi[i] - body[-1, i]), 4)]
            for i in ids if "wrist_" in names[i]}
        result[side] = item
    return result


def summary(p, answer):
    out = []
    for c in answer.get("candidates", []):
        assert (
            c["provider"] == "agent_hand" and c["binding"]["source"] == "sam3_wapr_rgbd"
        )
        p.solver.verify(c, c["binding"])
        p.grasps[c["id"]] = c
        side = c["side"]
        t = np.array(c["binding"]["world_T_object"]) @ frame(c["grasp"][-1])
        q = lambda key: [c[key][-1]["joints_rad"][k] for k in p.joint_names[side]]
        out.append(
            dict(
                id=c["id"],
                side=side,
                pose=pose_entry(t),
                grasp_rad=q("grasp"),
                squeeze_rad=q("squeeze"),
                pre_count=len(c["pregrasp"]),
                rank=c["preview"]["rank_score"],
                span=c["preview"]["estimated_shoulder_span_m"],
                contacts=[z["digit"] for z in c["contacts"] if "digit" in z],
            )
        )
    return dict(
        found=bool(out),
        candidates=out,
        solver_status=answer.get("status"),
        issue=answer.get("reason"),
        solve_ms=answer.get("solve_ms"),
        starts=answer.get("starts"),
        rejections=[x.get("reason") for x in answer.get("failures", [])[:8]],
    )


class Coordinator:
    def __init__(self, p, *, command_seed=None):
        self.command_seed = command_seed or getattr(p, "preview_seed", None)
        self.p = p
        self.indices = p.host.arm.q.copy()
        self.k = StancePair(p.host.m)
        self.mount = {}
        state = p.sense()
        self.goal = {s: np.array(state["hands"][s]["fk"]) for s in SIDES}
        for s in SIDES:
            self.mount[s] = (
                np.linalg.inv(np.array(state["hands"][s]["wrist_fk"])) @ self.goal[s]
            )
        self.solved = p.body()
        self.selected = {}
        self.proposals = {}
        self.clearance = []
        for s in SIDES:
            ids = [
                i
                for i in range(self.k.m.nbody)
                if self.k.m.body(i).name.startswith("robot_1/revo2_" + s + "/")
            ]
            self.clearance.append(np.array(ids, int))
        self.hulls = [
            BodyClearance(self.k, side, [], shoulders=True) for side in range(2)
        ]
        vertices = []
        link_ids = []
        for ids in self.clearance:
            for body in ids:
                samples = hull_samples(self.k.m, body)
                if len(samples):
                    vertices.append(samples)
                    link_ids.extend([int(body)] * len(samples))
        self.edge_ids = np.array(link_ids, dtype=int)
        self.edge_vertices = np.vstack(vertices) if vertices else np.empty((0, 3))

    def _clearance(self, q, hand, fnext, u, worktop):
        """Project coupled finger positions in robot CAD only, never the scene."""
        y = q.copy()
        for s in SIDES:
            ctrl = self.p.host.hands[s]
            opening = ctrl.profile.vector(hand[s])
            goal = ctrl.profile.vector(fnext[s])
            y[ctrl.qadr] = ctrl.profile.expand(opening + u * (goal - opening))
        gaps = [gap for hull in self.hulls for gap in hull.gaps(y).values()]
        d = self.k.scratch
        a, b = [d.xpos[ids] for ids in self.clearance]
        spacing = float(np.linalg.norm(a[:, None, :] - b[None, :, :], axis=2).min())
        edge_gap = 10.0
        if worktop:
            front = np.array(worktop["front"])
            axis = np.array(worktop["forward"])[:2]
            points = np.vstack([a, b])
            if len(self.edge_ids):
                ids = self.edge_ids
                points = d.xpos[ids] + np.einsum(
                    "nij,nj->ni", d.xmat[ids].reshape(-1, 3, 3), self.edge_vertices
                )
            points = points - front
            depth = points[:, :2] @ axis
            lateral = points[:, :2] @ np.array([-axis[1], axis[0]])
            over = (
                (depth >= 0.0)
                & (depth <= worktop["depth_m"])
                & (abs(lateral) <= 0.5 * worktop["width_m"])
            )
            if over.any():
                edge_gap = float(min(points[over, 2]))
        return np.array([min(gaps, default=10.0), spacing, edge_gap])

    def waypoint(self, side, selector):
        c = self.p.grasps.get(selector.get("candidate"))
        if not c or c["side"] != side:
            raise ValueError("unknown B74 candidate or wrong hand")
        b = c["binding"]
        obj = b["identity"]["object_id"]
        reg = self.p.registrations.get(obj)
        if (
            not reg
            or reg["observation_id"] != b["observation_id"]
            or reg["world_T_object"] != b["world_T_object"]
        ):
            raise ValueError("candidate requires the currently registered exposure")
        self.p.solver.verify(c, b)
        phase = selector.get("stage", "grasp")
        if phase not in ("pregrasp", "grasp", "squeeze"):
            raise ValueError("expected pregrasp, grasp or squeeze")
        point = c[phase][int(selector.get("index", -1))]
        transform = np.array(c["binding"]["world_T_object"]) @ frame(point)
        return transform, point["joints_rad"].copy()

    def path(self, side, spec, start, f0, *, reference=None):
        if not isinstance(spec, dict) or set(spec) - {
            "candidate",
            "stage",
            "index",
            "xyz",
            "xyzw",
            "delta_m",
            "rotvec",
            "pivot_m",
            "joints_rad",
            "use_measured",
            "palm_offset_m",
            "contact_local_m",
            "express",
        }:
            raise ValueError("unknown hand path fields")
        if "contact_local_m" in spec:
            palm_offset(spec["contact_local_m"])
        f1 = f0.copy()
        base = (start if reference is None else reference).copy()
        if "candidate" in spec:
            base, f1 = self.waypoint(side, spec)
        if "xyz" in spec:
            base[:3, 3] = vector(spec["xyz"], 3)
        if "xyzw" in spec:
            base[:3, :3] = R.from_quat(vector(spec["xyzw"], 4)).as_matrix()
        if "joints_rad" in spec:
            packet = spec["joints_rad"]
            f1 = (
                dict(zip(self.p.joint_names[side], vector(packet, 6)))
                if not isinstance(packet, dict)
                else {**f1, **{k: float(v) for k, v in packet.items()}}
            )
        self.p.host.hands[side].profile.vector(f1)
        rot = vector(spec.get("rotvec", [0] * 3), 3)
        delta = vector(spec.get("delta_m", [0] * 3), 3)
        if spec.get("express", "world") == "palm":
            rot = base[:3, :3] @ rot
            delta = base[:3, :3] @ delta
        elif spec.get("express", "world") != "world":
            raise ValueError("expected world or palm")
        pivot = vector(spec.get("pivot_m", base[:3, 3]), 3)
        extra = base[:3, :3] @ vector(spec.get("palm_offset_m", [0] * 3), 3)
        if np.linalg.norm(rot) > math.tau or np.linalg.norm(delta) > 0.8:
            raise ValueError("split motion before submitting")
        dr = R.from_matrix(base[:3, :3] @ start[:3, :3].T).as_rotvec()

        def at(u):
            A = R.from_rotvec(rot * u).as_matrix()
            pos = start[:3, 3] + u * (base[:3, 3] - start[:3, 3] + extra)
            so = R.from_rotvec(dr * u).as_matrix() @ start[:3, :3]
            return tf(pivot + A @ (pos - pivot) + u * delta, A @ so)

        return at, f1

    def plan(self, rows, state, q0, worktop, *, seed=None, origins=None):
        """Choose an equivalent joint solution only, never change the task.

        A branch that already clears the body does not need another solve.
        A different station, grasp, hand assignment or path is never inferred.
        """
        main = self._path(rows, state, q0, worktop, origins=origins, guarded=False)
        stats = paired_reach.inspect([item[-1] for item in main])
        gap = stats["robot_gap_under_5mm"]
        if (
            gap is not None
            and gap < 0
            and stats["max_tilt_deg"] < SIM_LIMIT_DEG
            and stats["capture_margin_mm"] > 0
            and main[0][-1]["start_gap_under_5mm"] is None
        ):
            try:
                other = self._path(
                    rows, state, q0, worktop, origins=origins, guarded=True
                )
            except (RuntimeError, ValueError) as error:
                if str(error) not in (
                    "discontinuous IK",
                    "joint reference out of range",
                    "coupled_reach_solver_failed",
                    "incompatible posture bounds",
                ):
                    raise
            else:
                if paired_reach.inspect([item[-1] for item in other])["feasible"]:
                    for item in other:
                        item[-1]["posture_solution"] = "guarded"
                    return other
        return main

    def _motor_origin(self, q):
        if self.command_seed is None:
            return q
        return self.command_seed(
            q, self.indices, self.k.m.jnt_range[self.p.host.joints]
        )

    def _path(self, rows, state, q0, worktop, *, origins, guarded):
        if not isinstance(rows, list) or not 1 <= len(rows) <= 48:
            raise ValueError("1..48 waypoints per call")
        k = self.k
        feet = k.poses(q0)[:2]
        belt = q0[k.rq : k.rq + 3].copy()
        cloud, co, sole_gap = paired_reach.support(k, feet)
        # Always seed with measured FK. A projected plan passes its own q0.
        # The preceding request remains the nominal anchor for relative goals.
        measured_com = k.scratch.subtree_com[k.root, :2].copy()
        height = float(k.scratch.subtree_com[k.root, 2])
        shoulders = np.stack(
            [
                k.scratch.body("robot_1/" + s + "_shoulder_pitch_link").xpos.copy()
                for s in SIDES
            ]
        )
        lengths = paired_reach.arm_lengths(k, q0)
        start_center = measured_com.copy()
        prev = q0.copy()
        limits = RobotSeparation(self.hulls, prev, guarded=guarded)
        k.poses(q0)
        initial = {
            s: tf(*pair) @ self.mount[s] for s, pair in zip(SIDES, k.poses(q0)[2:])
        }
        indices = self.indices
        lo, hi = k.m.jnt_range[self.p.host.joints].T
        # All measured FK (including initial self-clearance) has been evaluated.
        # Use a legal initial control vertex only, with the output checks below
        # still active on every command sample.
        prev = self._motor_origin(q0).copy() if self.command_seed is not None else prev
        seed_error = float(np.max(np.abs(prev[indices] - q0[indices])))
        ref = {
            s: a.copy() for s, a in (self.goal if origins is None else origins).items()
        }
        prior_delta = np.zeros(3)
        hand = deepcopy(state["finger_origin"]) if "finger_origin" in state else {
            s: dict(zip(self.p.joint_names[s], state["hands"][s]["command_rad"])) for s in SIDES
        }
        parts = []
        for n, row in enumerate(rows):
            if not isinstance(row, dict) or set(row) - {
                "seconds",
                "label",
                "settle_s",
                "left",
                "right",
                "pelvis_delta_m",
            }:
                raise ValueError(
                    "expected seconds, optional label, left, right and pelvis_delta_m"
                )
            seconds = float(row["seconds"])
            if not 0.04 <= seconds <= 15:
                raise ValueError("seconds outside .04..15")
            count = max(2, round(seconds / 0.02))
            arms = {}
            fnext = {}
            named = {}
            for side in SIDES:
                spec = row.get(side, {})
                if spec.get("use_measured"):
                    if n:
                        raise ValueError("use_measured only on first segment")
                    ref[side] = np.asarray(state["hands"][side]["fk"], float)
                start = initial[side] if not n else ref[side]
                arms[side], fnext[side] = self.path(
                    side, spec, start, hand[side], reference=ref[side]
                )
                if spec.get("candidate"):
                    named[side] = spec["candidate"]
                profile = self.p.host.hands[side].profile
                count = max(
                    count,
                    int(
                        np.ceil(
                            1.88
                            * np.max(
                                abs(
                                    profile.vector(fnext[side])
                                    - profile.vector(hand[side])
                                )
                                / profile.speed
                            )
                            / 0.02
                        )
                    ),
                )
            delta = vector(row.get("pelvis_delta_m", prior_delta), 3)
            if max(abs(delta)) > 0.17:
                raise ValueError("pelvis offset too large")
            outgoal = {s: arms[s](1.0) for s in SIDES}
            # Identity is a feasible solution of the equality task. Do not
            # optimize a free null-space objective during a zero-distance call.
            moving = np.linalg.norm(delta - prior_delta) > 1e-10 or any(
                np.max(np.abs(outgoal[s] - arms[s](0.0))) > 1e-9 for s in SIDES
            )
            desired_center = (
                paired_reach.working_center(
                    cloud,
                    co,
                    height,
                    shoulders,
                    [(outgoal[s] @ np.linalg.inv(self.mount[s]))[:3, 3] for s in SIDES],
                    lengths,
                )
                if moving
                else start_center
            )
            knots = np.linspace(0.0, 1.0, max(6, min(60, math.ceil(count / 4))) + 1)
            collect = [prev.copy()]
            if not moving:
                collect.extend([prev.copy() for _ in knots[1:]])
            else:
                for j, u in enumerate(knots[1:], 1):
                    wrist = []
                    for side in SIDES:
                        w = arms[side](u) @ np.linalg.inv(self.mount[side])
                        wrist.append((w[:3, 3], w[:3, :3]))
                        motor = self.p.host.hands[side]
                        a, b = map(motor.profile.vector, (hand[side], fnext[side]))
                        prev[motor.qadr] = motor.profile.expand(a + u * (b - a))
                    limits.progress = 1.0 if n else min(1.0, u * 2.0)
                    com = start_center + (desired_center - start_center) * u
                    sol, _ = paired_reach.solve(
                        k,
                        prev,
                        feet,
                        wrist,
                        belt + prior_delta + (delta - prior_delta) * u,
                        com,
                        terminal=j == len(knots) - 1,
                        clearance=limits,
                    )
                    if not np.isfinite(sol).all():
                        raise ValueError("nonfinite IK")
                    prev = sol
                    collect.append(sol.copy())
            samples = np.array(collect)
            body, bases, parameters, rates = parameterize(
                k, knots, samples, count, indices
            )
            settle = float(row.get("settle_s", 0.))
            if not 0. <= settle <= .6:
                raise ValueError("settle_s outside 0..0.6")
            dwell = round(settle / .02)
            if dwell:
                # Explicit pre-contact dwell, shared by preview and execution.
                # No extra ticks are inserted into an undeclared segment.
                parameters = np.pad(parameters, (0, dwell), mode="edge")
                body = np.pad(body, ((0, dwell), (0, 0)), mode="edge")
                bases = np.pad(bases, ((0, dwell), (0, 0)), mode="edge")
                rates.update(sample_count=len(parameters)-1, settle_s=dwell * .02)
            if np.any(body < lo - 1.0e-7) or np.any(body > hi + 1.0e-7):
                raise ValueError("joint reference out of range")
            ticks = len(parameters) - 1
            # The IK rows determine feasibility and timing only.
            # Check the actual stream including Hermite/spline extrema between
            # IK knots. Use the identical time law for the finger envelopes.
            mass = []
            twist = []
            clear = np.full(3, 10.0)
            tilt = np.zeros(2)
            maxerr = np.zeros((2, 2))
            ankle = 0.0
            terminal = np.zeros((2, 2))
            inv_mount = {s: np.linalg.inv(self.mount[s]) for s in SIDES}
            joint = samples[0].copy()
            for i, (u, rowq, root) in enumerate(zip(parameters, body, bases)):
                joint[indices] = rowq
                joint[k.rq : k.rq + 7] = root
                gap = self._clearance(joint, hand, fnext, u, worktop)
                if not i:
                    initial_gap = gap.copy()
                clear = np.minimum(clear, gap)
                d = k.scratch
                mass.append(d.subtree_com[k.root].copy())
                twist.append(paired_reach.yaw_state(k, feet))
                tilt = np.maximum(
                    tilt,
                    np.degrees(
                        np.arccos(np.clip(d.xmat[[k.root, k.torso], 8], -1.0, 1.0))
                    ),
                )
                for j, (side, wrist) in enumerate(zip(SIDES, k.wrists)):
                    goal = arms[side](u) @ inv_mount[side]
                    terminal[0, j] = np.linalg.norm(goal[:3, 3] - d.xpos[wrist])
                    terminal[1, j] = R.from_matrix(
                        goal[:3, :3] @ d.xmat[wrist].reshape(3, 3).T
                    ).magnitude()
                    ankle = max(ankle, np.linalg.norm(feet[j][0] - d.xpos[k.feet[j]]))
                maxerr = np.maximum(maxerr, terminal)
            body_gap, separation, edge_gap = clear
            note = dict(
                label=str(row.get("label", "segment"))[:50],
                **rates,
                max_abs_yaw_deg=np.round(
                    np.rad2deg(np.max(np.abs(twist), axis=0)), 3
                ).tolist(),
                sole_gap_mm=round(sole_gap * 1000, 2),
                support_shift_mm=round(
                    float(1000 * np.linalg.norm(desired_center - start_center)), 3
                )
                if moving
                else 0.0,
                **paired_reach.path_support(cloud, mass, np.arange(ticks + 1) * 0.02),
                duration=ticks * 0.02,
                requested_s=seconds,
                max_position_error_mm=(maxerr[0] * 1000).round(3).tolist(),
                max_rotation_error_deg=np.degrees(maxerr[1]).round(3).tolist(),
                end_position_error_mm=(terminal[0] * 1000).round(3).tolist(),
                end_rotation_error_deg=np.degrees(terminal[1]).round(3).tolist(),
                ankle_mm=round(float(ankle) * 1000, 3),
                max_tilt_deg=tilt.round(3).tolist(),
                tilt_margin_deg=round(SIM_LIMIT_DEG - float(max(tilt)), 3),
                robot_gap_under_5mm=None
                if body_gap >= 10.0
                else round(float(body_gap) * 1000, 3),
                start_gap_under_5mm=None
                if initial_gap[0] >= 10.0
                else round(float(initial_gap[0]) * 1000, 3),
                hand_link_spacing_mm=None
                if separation >= 10
                else round(float(separation) * 1000, 2),
                table_link_z_mm=None
                if edge_gap >= 10
                else round(float(edge_gap) * 1000, 2),
            )
            if not n and seed_error:
                note["soft_stop_seed_rad"] = seed_error
            if getattr(getattr(self.p, "walker", None), "track_contacts", False):
                names = [k.m.joint(int(i)).name.rsplit("/", 1)[-1] for i in self.p.host.joints]
                note["arm_clearance"] = arm_clearance_preview(names, body, lo, hi)
            # Keep the original Cartesian curves (including pivots and
            # expressed rotations). Never issue the solved joint trajectory.
            palms = [{s: arms[s](u) for s in SIDES} for u in parameters]
            displacement = parameters[:, None] * (delta - prior_delta)
            parts.append((parameters, hand, fnext, outgoal, named, palms,
                          displacement, note))
            hand = fnext
            ref = outgoal
            prior_delta = delta.copy()
            start_center = desired_center.copy()
        return parts

    def apply(self, rows, preview):
        p = self.p
        t0 = p.host.d.time
        snap = dict(p.sense(), finger_origin=deepcopy(p.f))
        q = p.body()
        table = p.view["findings"].get("worktop") if p.view else None

        # Freeze the planner's origin before the physical owner starts holding.
        from rsi_sim2real.native_plant import palm_path
        owner = p.walker.native
        start = owner.last.copy()
        mounts = p.walker.mounts
        active = {SIDES[i-3] for i in getattr(owner.ref, "correct", ())}
        contact = np.array(getattr(owner.ref, "contact_local", np.zeros((2, 3))), copy=True)

        def prepare():
            parts = self.plan(rows, snap, q, table)
            paths = []
            origin = start
            for row, part in zip(rows, parts):
                params, _, _, _, _, palms, displacement, _ = part
                active.update(s for s in SIDES if row.get(s))
                if preview:
                    continue
                # An undeclared occupied hand keeps its previous goal. An
                # idle hand stays free until the program gives it a goal.
                path = palm_path(origin, mounts, palms, active=active, displacement=displacement)
                if getattr(p.walker, "track_contacts", False):
                    for j, side in enumerate(SIDES):
                        spec = row.get(side, {})
                        contact[j] = interaction_point(spec, palms[-1][side],
                                                       p.grasps.get(spec.get("candidate")), contact[j])
                    path.contact_local = contact.copy()
                origin = origin.copy()
                origin[:, :3, 3] = path.markers[-1]
                origin[:, :3, :3] = path.rotations[-1]
                paths.append(path)
            return parts, paths

        parts, paths = p.during("preview" if preview else "plan", prepare)
        notes = [x[-1] for x in parts]
        if not preview:
            for part, path in zip(parts, paths):
                params, source, target, pose, selected, _, _, meta = part
                label = meta["label"]
                if hasattr(path, "contact_local"):
                    before = p.sense()["hands"]
                for tick, u in enumerate(params[1:], 1):
                    fingers = {
                        s: {k: float(source[s][k] + u * (target[s][k] - source[s][k]))
                            for k in source[s]} for s in SIDES
                    }
                    p.tick(label, p.q, fingers, reference=path, index=tick)
                self.goal = deepcopy(pose)
                self.solved = p.body()
                if hasattr(path, "contact_local"):
                    actual = p.sense()["hands"]
                    meta["interaction_error_mm"] = {}
                    meta["hand_readback"] = {}
                    for j, side in enumerate(SIDES):
                        if j + 3 not in path.correct:
                            continue
                        local = path.contact_local[j]
                        readback = segment_readback(before[side], actual[side], pose[side], local)
                        meta["hand_readback"][side] = readback
                        if np.linalg.norm(local) > 0.:
                            meta["interaction_error_mm"][side] = readback["remaining_mm"]
                self.selected.update(selected)
                for side, cid in selected.items():
                    p.executed.add((side, p.grasps[cid]["binding"]["identity"]["object_id"]))
                p.events.append(dict(type="motion", time=float(p.host.d.time),
                    candidates=selected, phase=label, hand_goals=pose, reference=meta))
        return dict(
            preview=preview,
            segments=notes,
            assessment=paired_reach.inspect(notes),
            goals={s: pose_entry(pose) for s, pose in parts[-1][3].items()},
            elapsed_sim_s=p.host.d.time - t0,
        )
