"""Execute a planted trajectory through the existing, single support controller.

Only the simulation host calls this adapter. No torque gains, auxiliary forces,
scene objects, grasp outcomes or task-specific poses enter this module.
"""

from contextlib import contextmanager
import numpy as np
import mujoco as mj
from .paired_profile import DT
from .stance_feedback import loaded_soles


class PlantedDrive:
    """Moving equilibrium and nominal dynamics; uses the host's unmodified PD."""

    def __init__(self, eff, ik, rows, feet, com):
        self.e = eff
        self.a, self.q, self.v = eff.a, eff.q, eff.v
        self.profile = eff.kp.copy(), eff.kd.copy()
        self.root = ik.root
        self.ik = ik
        self.eff = eff
        self.m = eff.m
        self.d = eff.d
        self.num = int(round(DT / self.m.opt.timestep))
        if self.num != 8 or abs(self.m.opt.timestep * self.num - DT) > 1.0e-10:
            raise ValueError("unexpected motor period")
        self.rows = rows
        self.feet, self.com = feet, com
        self.index = 0
        self.sub = 0
        self.active = False
        speeds = np.zeros((len(rows) + 1, self.m.nv))
        for j in range(1, len(rows)):
            mj.mj_differentiatePos(self.m, speeds[j], DT, rows[j - 1], rows[j])
        self.velocity = speeds[1:-1]
        self.acceleration = (speeds[2:] - speeds[:-2]) / (2 * DT)
        self.com_vel = np.gradient(com, DT, axis=0)

    def update(self, target):
        if self.sub or self.index + 1 >= len(self.rows):
            raise RuntimeError("incomplete control sample")
        i = self.index
        if not np.allclose(
            target[self.q], self.rows[i + 1, self.q], atol=1.0e-9, rtol=0.0
        ):
            raise RuntimeError("reference and motion disagree")
        self.old = self.rows[i, self.q]
        self.end = target[self.q].copy()
        soles = loaded_soles(self)
        if soles is None:
            # Never synthesize support on a foot that is off the floor.
            self.e.update(self.rows[i])
        else:
            mj.mj_subtreeVel(self.m, self.d)
            state = dict(
                rows=self.rows,
                feet=self.feet,
                path=self.com,
                root=self.root,
                vel=self.velocity,
                acc=self.acceleration,
                com_vel=self.com_vel,
                soles=soles,
            )
            self.e.update_step(state, i)
        if self.e.damping is None:
            raise RuntimeError("sampled damping required")
        self.e.feed += self.e.damping @ self.velocity[i, self.v]
        self.active = True

    def effort(self):
        if not self.active:
            raise RuntimeError("unbound motor substep")
        self.sub += 1
        self.e.ref = self.old + (self.end - self.old) * (self.sub / self.num)
        result = self.e.effort()
        if self.sub == self.num:
            self.sub = 0
            self.index += 1
            self.active = False
        return result


def reference(ik, initial, parts, indices):
    """One shared joint and root path, computed on the scratch skeleton."""
    count = 1 + sum(len(p[0]) for p in parts)
    rows = np.repeat(initial[None, :], count, axis=0)
    offset = 1
    for curve, _, _, _, _, _, root, _ in parts:
        region = slice(offset, offset + len(curve))
        rows[region, indices] = curve
        rows[region, ik.rq : ik.rq + 7] = root
        offset += len(curve)
    feet = np.stack([pos for pos, _ in ik.poses(initial)[:2]])
    com = []
    for q in rows:
        ik.poses(q)
        com.append(ik.scratch.subtree_com[ik.root, :2].copy())
    return rows, np.broadcast_to(feet, (len(rows), 2, 3)), np.array(com)


@contextmanager
def driving(host, ik, track):
    owner = host.arm
    drive = PlantedDrive(owner, ik, *track)
    host.arm = drive
    try:
        yield drive
        if drive.index != len(drive.rows) - 1 or drive.sub:
            raise RuntimeError("incomplete issued trajectory")
        if not all(
            np.array_equal(x, y) for x, y in zip(drive.profile, (owner.kp, owner.kd))
        ):
            raise RuntimeError("support gains changed")
    finally:
        host.arm = owner
