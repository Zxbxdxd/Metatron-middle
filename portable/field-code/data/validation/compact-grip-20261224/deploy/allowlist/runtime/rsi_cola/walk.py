"""Explicit odometry-relative stance changes for the candidate Toolkit."""

from __future__ import annotations

import math

import numpy as np

from rsi_sim2real.metatron_walk import heading, sides
from rsi_sim2real.navigation import Navigation
from rsi_sim2real.profile import yaw_matrix

from .motion import vector


def shift(p, driver, args):
    # The Agent declares each occupied hand, independently of hand roles,
    # visual registration, contact classification and the evaluator.
    occupied = sides(args["held"])
    local = vector(args["xy_m"], 2)
    turn = float(args["yaw_rad"])
    if (
        not math.isfinite(turn)
        or abs(turn) > 1.6
        or np.linalg.norm(local) > 0.85
        or np.linalg.norm(local) + abs(turn) < 1.0e-5
    ):
        raise ValueError("one finite, nonzero stance change of at most .85 m and 1.6 rad")
    h = p.host
    w = p.walker
    if not hasattr(p, "navigation"):
        p.navigation = Navigation(p.ep, [])
    initial = p.sense()
    base = np.asarray(initial["base_T"])
    theta = heading(base)
    xy = base[:2, 3] + yaw_matrix(theta) @ local
    noise = p.navigation.submit(xy, theta + turn)
    target, facing = noise.at(xy, theta + turn)
    edge = p.view["findings"].get("worktop") if p.view else None
    w.sense(p.body(), h.d.qvel, h.d.time, device=p.device)
    ref = p.during(
        "stance_plan",
        lambda: w.plan(target - base[:2, 3], math.remainder(facing - theta, math.tau), occupied, edge=edge),
    )
    for i in range(ref.n):
        w.sense(p.body(), h.d.qvel, h.d.time, device=p.device)
        if not i:
            w.begin(ref)
        motor = w.next(i)
        # Only the body motor source is selected here. All eight substeps
        # still use Host.command, including passive mechanics and protection.
        if h.arm is not w.e:
            raise RuntimeError("simultaneous body controller")
        try:
            h.arm = motor
            p.tick("change_stance", motor.ref, p.f)
        finally:
            h.arm = w.e
    w.active = None
    measured = p.sense()
    p.q = np.asarray(measured["q_rad"], float)
    driver.solved = p.body()
    # The support controller reads a full q reference, but Host.command
    # only replaces 29 actuated joints. Re-anchor the floating reference at
    # the observed landing, otherwise the next hold requests a return to
    # the original spawn. This never modifies simulator state.
    w.sense(driver.solved, h.d.qvel, h.d.time, device=p.device)
    h.ref[w.rq : w.rq + 7] = w.data.qpos[w.rq : w.rq + 7]
    driver.solved[w.rq : w.rq + 7] = h.ref[w.rq : w.rq + 7]
    driver.goal = {s: np.array(row["fk"]) for s, row in measured["hands"].items()}
    p.grasps.clear()
    pose = np.asarray(measured["base_T"])
    result = dict(
        actual_xy_m=yaw_matrix(-theta) @ (pose[:2, 3] - base[:2, 3]),
        actual_yaw_rad=math.remainder(heading(pose) - theta, math.tau),
        held=list(occupied),
        vision_stale=True,
    )
    p.events.append(
        dict(
            type="stance",
            time_s=h.d.time,
            measured=result,
            audit=ref.audit(),
            navigation=p.navigation.log[-1],
        )
    )
    return result
