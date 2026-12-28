"""Transition from a free gait to planted manipulation without using scene poses.

A configured ready posture defines a Cartesian preview for the unoccupied palms.
This is an empty-hand option, never applied to occupied limbs or loaded steps.
The whole body remains with Metatron throughout.
"""

from __future__ import annotations
import numpy as np
from .native_plant import projected_path
from .paired_profile import progress, derivatives, MAX_RATE, MAX_ACCEL, MAX_JERK
from .metatron_runtime import Walker
from scipy.spatial.transform import Rotation
from .metatron_walk import DT, SIDES, axes, rz, smooth


class ApproachWalker(Walker):
    # In the torso heading frame. The calibrated empty pose keeps the elbow
    # off the torso and the inbound wrist clear of the ipsilateral hip.
    rest = (.145, .36, -.170)
    arc_fraction = 1.

    def plan(self, xy, turn, held, *, edge=None):
        gait = super().plan(xy, turn, held, edge=edge)
        if held or edge is not None:
            return gait
        initial, mounts, _ = self.measured()
        world = rz(gait.yaw)
        chest = gait.markers[:, 0]
        blend = smooth(np.arange(gait.n + 1) * DT / .82)[:, None]
        split = gait.markers[:, 2] - gait.markers[:, 1]
        steps = np.einsum("nji,nj->ni", world, split)[:, 0]
        counter = np.clip(.4 * (steps - steps[0]), -.065, .065)
        for j, side in enumerate(SIDES):
            slot, sign = 3 + j, 1. - 2. * j
            origin = world[0].T @ (initial[slot, :3, 3] - chest[0])
            rest = np.array(self.rest) * [1., sign, 1.]
            pos = origin + blend * (rest - origin)
            pos[:, 0] += sign * counter
            gait.markers[:, slot] = chest + np.einsum("nij,nj->ni", world, pos)
            inward = axes([.18, -sign, -.29], np.array([.36, 0., -1.]))
            start = world[0].T @ initial[slot, :3, :3]
            arc = Rotation.from_matrix(inward @ mounts[side][:3, :3] @ start.T).as_rotvec()
            gait.rotations[:, slot] = world @ Rotation.from_rotvec(self.arc_fraction * blend * arc).as_matrix() @ start
        return gait


def finish_free(p, controller, home, *, occupied):
    """Use the robot rest pose to preview palm geometry in double support."""
    if occupied:
        raise ValueError("loaded_arrival_requires_maintained_wrist_goals")
    h = p.host
    arm_indices = np.concatenate(p.walker.arm_indices)
    q = p.body()
    indices = p.walker.e.q.copy()
    qd = q[indices].copy()
    measured = qd.copy()
    qd[arm_indices] = home[arm_indices]
    delta = qd - measured

    origin = p.walker.native.last.copy()
    def prepare():
        count = max(32, int(np.ceil(np.max(1.88 * np.abs(delta) / MAX_RATE) / 0.02)))
        for _ in range(18):
            u = progress(np.linspace(0.0, 1.0, count + 1))
            path = measured + u[:, None] * delta
            if np.all(
                derivatives(path) <= np.stack([MAX_RATE, MAX_ACCEL, MAX_JERK]) + 1.0e-6
            ):
                break
            count = int(1.12 * count) + 1
        else:
            raise ValueError("posture_time_parameterization")
        preview = np.repeat(q[None,:],len(path),axis=0)
        preview[:,indices] = path
        return projected_path(p.walker, preview, origin=origin)

    path = p.during("arrival_plan", prepare)
    start = p.d.time
    for i in range(1, path.n + 1):
        p.tick("stance_ready",p.q,p.f,reference=path,index=i)
    p.events.append(
        dict(
            type="unloaded_arrival",
            start_s=start,
            end_s=p.d.time,
            max_change_rad=float(np.max(abs(delta))),
            control_ticks=path.n,
        )
    )
    controller.solved = p.body()
    controller.goal = {s: np.array(v["fk"]) for s, v in p.sense()["hands"].items()}
    return path.n * 0.02
