"""Shortlist dual-hand options from the same observation. Preview only.

The caller chooses which candidates to compare, the grasp stages, whether
to consider another stance, and if/how to execute any returned trajectory.
Only the measured stance can supply executable waypoints.
"""

from __future__ import annotations

from itertools import product

import numpy as np

from .metatron_walk import SIDES
from .arm_clearance import RobotSeparation
from .paired_reach import arm_lengths, inspect, projected_stance, screen, stations
from .tilt import SIM_LIMIT_DEG


def _pose(data, b):
    out = np.eye(4)
    out[:3, :3] = data.xmat[b].reshape(3, 3)
    out[:3, 3] = data.xpos[b]
    return out


def _setup(driver, pose):
    k = driver.k
    k.poses(pose)
    d = k.scratch
    shoulder = np.stack(
        [d.body("robot_1/" + s + "_shoulder_pitch_link").xpos.copy() for s in SIDES]
    )
    tips = {s: _pose(d, w) @ driver.mount[s] for s, w in zip(SIDES, k.wrists)}
    return _pose(d, k.root), shoulder, tips


def _clear_route(origins, targets, table, lengths):
    """Offer an explicit measured edge detour where a direct sweep cuts a rim."""
    if not table:
        return []
    front = np.asarray(table["front"], float)
    f = np.asarray(table["forward"], float)[:2]
    f = f / max(np.linalg.norm(f), 1e-9)
    side = np.r_[-f[1], f[0]]
    prefix = []
    via = {}
    for j, s in enumerate(SIDES):
        start = origins[s][:3, 3]
        stop = targets[s][:3, 3]
        a, b = start - front, stop - front
        # Only a measured finite worktop can motivate a detour. The endpoint
        # is still evaluated unchanged by the caller and by the full solver.
        if b[:2] @ f < -0.15 * lengths[j] or a[2] > 0.37 * lengths[j]:
            continue
        if abs(b[:2] @ side) > 0.5 * table["width_m"] + 0.09:
            continue
        margin = lengths[j] * 0.26
        pull = start.copy()
        pull[:2] -= f * max(0.0, a[:2] @ f + margin)
        raised = pull.copy()
        raised[2] = max(start[2], front[2] + 0.37 * lengths[j])
        via[s] = (start, pull, raised)
    for k in range(2):
        changes = {
            s: dict(xyz=v[k + 1].tolist())
            for s, v in via.items()
            if np.linalg.norm(v[k + 1] - v[k]) > 0.012
        }
        if not changes:
            continue
        span = max(np.linalg.norm(v[k + 1] - v[k]) for v in via.values())
        prefix.append(dict(seconds=round(max(0.42, span / 0.19), 2), **changes))
    return prefix


def _rows(pair, phases, duration, delta, prefix):
    rows = [dict(row) for row in prefix]
    for stage, seconds in zip(phases, duration):
        row = dict(seconds=seconds)
        for side in SIDES:
            row[side] = dict(candidate=pair[side], stage=stage)
        rows.append(row)
    if np.any(delta):
        # The pelvis displacement is a single request relative to measured entry.
        rows[len(prefix)]["pelvis_delta_m"] = delta.tolist()
    return rows


def _validated_candidates(driver, args):
    p = driver.p
    oid = args["observation_id"]
    if not p.view or oid != p.view["id"] or p.command_count != p.stamp:
        raise ValueError("current_explicit_registration_required")
    ready = {}
    for s in SIDES:
        ids = args[s]
        if (
            not isinstance(ids, list)
            or not 1 <= len(ids) <= 20
            or len(set(ids)) != len(ids)
        ):
            raise ValueError("one to twenty unique candidates on each side required")
        current = []
        for cid in ids:
            c = p.grasps.get(cid)
            if c is None or c["binding"]["observation_id"] != oid or c["side"] != s:
                raise ValueError("candidate_hand_or_frame_mismatch")
            # Only the deployment may validate the active archive and choose
            # the transform associated with this opaque id.
            g, _ = driver.waypoint(s, {"candidate": cid, "stage": "grasp"})
            goal = g @ np.linalg.inv(driver.mount[s])
            current.append((cid, goal, g))
        ready[s] = current
    return ready


def _pairs(choices, shoulders, lengths):
    pool = []
    for i, j in product(range(len(choices["left"])), range(len(choices["right"]))):
        pair = (choices["left"][i], choices["right"][j])
        wrists = [(g[:3, 3], g[:3, :3]) for _, g, _ in pair]
        xyz = np.asarray([x[0] for x in wrists])
        delta = (xyz - shoulders) / lengths[:, None]
        spans = np.linalg.norm(delta, axis=1)
        # Prefer room for both arms and preserve diversity across both lists.
        # No object priority or world-side assumption is used.
        weight = float(
            max(spans) + 0.4 * sum(np.maximum(0.0, spans - 1.0)) + 0.024 * (i + j)
        )
        pool.append(
            (
                weight,
                (i, j),
                {s: c[0] for s, c in zip(SIDES, pair)},
                wrists,
                {s: c[2] for s, c in zip(SIDES, pair)},
            )
        )
    usage = [{}, {}]
    while pool:
        index = min(
            range(len(pool)),
            key=lambda n: (
                pool[n][0]
                + 0.13 * sum(usage[k].get(i, 0) for k, i in enumerate(pool[n][1]))
            ),
        )
        item = pool.pop(index)
        for k, i in enumerate(item[1]):
            usage[k][i] = usage[k].get(i, 0) + 1
        yield item


def _search(driver, q0, state, args, choices, table, *, current_seed, current_goals):
    k = driver.k
    stages = args.get("stages", ["pregrasp", "grasp", "squeeze"])
    durations = args.get(
        "seconds",
        [{"pregrasp": 1.8, "grasp": 0.96, "squeeze": 0.45}[s] for s in stages],
    )
    if (
        not 1 <= len(stages) <= 6
        or len(durations) != len(stages)
        or not all(0.04 <= v <= 15 for v in durations)
    ):
        raise ValueError("one positive duration per requested stage")
    max_pairs = args.get("max_pairs", 12)
    max_bases = args.get("max_stances", 4)
    cap = args.get("max_previews", 5)
    if not (1 <= max_pairs <= 40 and 1 <= max_bases <= 7 and 1 <= cap <= 12):
        raise ValueError("outside planning budget")
    lengths = arm_lengths(k, q0)
    base, shoulders, _ = _setup(driver, q0)
    xy = np.asarray(
        [np.median([item[1][:3, 3] for item in choices[s]], axis=0) for s in SIDES]
    )
    stances = stations(
        base,
        shoulders,
        xy,
        lengths,
        table,
        limit=max_bases,
        max_step_m=args.get("max_step_m", 0.45),
    )
    options = []
    counters = dict(
        terminal_checks=0,
        previews=0,
        total_pairs=len(choices["left"]) * len(choices["right"]),
    )
    limit = min(cap, max(1, args.get("max_results", 3)))
    for proposal in stances:
        q = projected_stance(k, q0, proposal["xy_m"], proposal["yaw_rad"])
        _, pivots, here_tips = _setup(driver, q)
        clearance = RobotSeparation(driver.hulls, q)
        clearance.progress = 1.0
        variants = []
        for n, (_, order, pair, wrists, grips) in enumerate(
            _pairs(choices, pivots, lengths)
        ):
            if n >= max_pairs:
                break
            # Bound the optional vertical adjustment by measured reach. No
            # precision wrist target, orientation, or hand choice is changed.
            low = min(
                0.0,
                min(
                    w[0][2] - pivots[j, 2] + 0.58 * lengths[j]
                    for j, w in enumerate(wrists)
                ),
            )
            extra = np.array([0.0, 0.0, max(-0.16, 0.72 * low)])
            changes = [np.zeros(3)]
            if args.get("consider_lowering", True) and abs(extra[2]) > 0.018:
                changes.append(extra)
            for delta in changes:
                pose, terms = screen(
                    k,
                    q,
                    wrists,
                    delta,
                    shoulders=pivots,
                    lengths=lengths,
                    clearance=clearance,
                )
                counters["terminal_checks"] += 1
                # Use both actual hand models, including coupled fingers.
                commanded = {
                    side: driver.p.grasps[cid]["grasp"][-1]["joints_rad"]
                    for side, cid in pair.items()
                }
                gap, spacing, edge = driver._clearance(
                    pose, driver.p.f, commanded, 1.0, table
                )
                penalty = (
                    2.0 * max(0.002 - gap, 0.0) * 1000.0 + max(0.0, -edge) * 1000.0
                )
                variants.append(
                    (float(terms["score"] + penalty), order, pair, delta, grips, terms)
                )
        variants.sort(key=lambda v: v[0])
        best = variants[0]
        options.append(
            dict(
                proposal=proposal,
                terminal=best[-1],
                choices=variants,
                q=q,
                origins=here_tips,
            )
        )
    current = options[0]
    previews = []
    other = []

    def evaluate(opt, item):
        current_pose = opt["proposal"]["current"]
        _, rank, pair, delta, grips, terms = item
        origins = current_goals if current_pose else opt["origins"]
        prefix = (
            _clear_route(origins, grips, table, lengths)
            if args.get("consider_clearance", True)
            else []
        )
        rows = _rows(pair, stages, durations, delta, prefix)
        counters["previews"] += 1
        try:
            path = driver.plan(
                rows,
                state,
                opt["q"],
                table,
                seed=current_seed if current_pose else opt["q"],
                origins=origins,
            )
            notes = [p[-1] for p in path]
            test = inspect(notes)
            info = dict(test, seconds=round(sum(note["duration"] for note in notes), 3))
        except (ValueError, RuntimeError) as exc:
            if str(exc) not in (
                "coupled_reach_solver_failed",
                "nonfinite IK",
                "discontinuous IK",
                "joint reference out of range",
            ):
                raise
            info = dict(feasible=False, score=1e9, issues=[str(exc)])
        info.update(candidate_indices=list(rank), stance=opt["proposal"])
        # Do not reuse hypothetical grasp IDs as actions after locomotion.
        if current_pose:
            info["waypoints"] = rows
        return info

    # Compare several pairs at the measured station, followed by the best
    # virtual stations. Never issue movement or change selection during search.
    reserved = min(2, len(options) - 1, cap // 2)
    seen = set()
    distinct = []
    alternate = []
    for item in current["choices"]:
        _, rank, *_ = item
        (alternate if rank in seen else distinct).append(item)
        seen.add(rank)
    for item in (distinct + alternate)[: cap - reserved]:
        previews.append(evaluate(current, item))
    for opt in sorted(options[1:], key=lambda x: x["choices"][0][0])[:reserved]:
        other.append(evaluate(opt, opt["choices"][0]))
    counters.update(
        stance_limit=max_bases,
        stances_screened=len(stances),
        stances_with_path=1 + len(other),
        current_previews=len(previews),
        comparisons=(
            "current_only_requested"
            if max_bases == 1
            else "current_only_no_distinct_pose"
            if len(stances) == 1
            else "terminal_only_for_alternatives"
            if not other
            else "includes_projected_stances"
        ),
    )
    previews.sort(key=lambda x: (not x["feasible"], x["score"]))
    other.sort(key=lambda x: (not x["feasible"], x["score"]))
    return dict(
        observation_id=args["observation_id"],
        scope="kinematic_only",
        execution=False,
        current=previews[:limit],
        alternative_stances=other,
        current_feasible=any(s["feasible"] for s in previews),
        after_step="measure_new_frame_and_regenerate",
        coverage=counters,
        support_basis="measured_sole_geometry",
        foot_support=state.get("foot_support"),
        limits=dict(tilt_deg=SIM_LIMIT_DEG, pelvis_offset_m=0.17),
    )


def compare(driver, args):
    """Capture proprioception once before any computation clock starts."""
    p = driver.p
    state = p.sense()
    q0 = p.body()
    table = (p.view or {}).get("findings", {}).get("worktop")
    current_seed = q0.copy()
    _, _, current_goals = _setup(driver, q0)

    def solve():
        prepared = _validated_candidates(driver, args)
        return _search(
            driver,
            q0,
            state,
            args,
            prepared,
            table,
            current_seed=current_seed,
            current_goals=current_goals,
        )

    return p.during("plan_bimanual", solve)
