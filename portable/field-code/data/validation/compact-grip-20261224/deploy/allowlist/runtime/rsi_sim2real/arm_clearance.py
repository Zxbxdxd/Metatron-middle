"""Check robot-only CAD distances on temporary joint references.

The surrounding world is not a collision oracle. Only the body's collision
meshes are transformed here; observed workspace geometry is handled separately.
"""

from __future__ import annotations
import numpy as np
from scipy.spatial.transform import Rotation


def _arm(m, body, shoulders=False):
    name = m.body(body).name
    for index, side in enumerate(("left", "right")):
        local = name.split("/")[-1]
        if local.startswith(side + "_") and (
            "elbow" in local
            or "wrist" in local
            or "revo2_" in name
            or (shoulders and "shoulder" in local)
        ):
            return index
    return -1


class BodyClearance:
    """Compare changes at the same pose sample, including an existing contact."""

    def __init__(self, ik, side, rows, *, shoulders=False):
        self.ik = ik
        m = ik.m
        # Only collision geometry in the robot subtree. Do not call the full
        # scene collision pass on a planning state.
        robot = (m.body_rootid[m.geom_bodyid] == ik.root) & (m.geom_contype != 0)
        self.geom = g = np.flatnonzero(robot)
        bodies = self.body = m.geom_bodyid[g]
        self.rotation = Rotation.from_quat(
            np.roll(m.geom_quat[g], -1, axis=1)
        ).as_matrix()
        flags = np.array([_arm(m, k, shoulders) for k in bodies])
        active = np.flatnonzero(flags == side)
        other = np.array(
            [
                j
                for j, b in enumerate(bodies)
                if flags[j] != side and (shoulders or "shoulder" not in m.body(b).name)
            ],
            int,
        )
        aa, bb = (a.ravel() for a in np.meshgrid(active, other, indexing="ij"))
        x = bodies[aa]
        y = bodies[bb]
        keys = (np.minimum(x, y).astype(np.int64) << 16) + np.maximum(x, y)
        allowed = ~np.isin(keys, m.exclude_signature)
        if shoulders:
            # A shoulder pitch link and its direct parent share the joint.
            # The other shoulder shells can collide with the trunk normally.
            allowed &= (m.body_parentid[x] != y) & (m.body_parentid[y] != x)
            allowed &= (
                (m.geom_contype[g[aa]] & m.geom_conaffinity[g[bb]])
                | (m.geom_contype[g[bb]] & m.geom_conaffinity[g[aa]])
            ) != 0
        self.a, self.b = aa[allowed], bb[allowed]
        self.bands = m.geom_rbound[g[self.a]] + m.geom_rbound[g[self.b]] + 0.006
        self.reference = [self.gaps(row) for row in rows]

    def close_pairs(self, d, extra=0.0):
        """Broad phase on the scratch pose. Excludes all non-robot bodies."""
        k = self.ik
        m = k.m
        pos = d.xpos[self.body]
        rot = d.xmat[self.body].reshape(-1, 3, 3)
        xyz = pos + np.einsum("nij,nj->ni", rot, m.geom_pos[self.geom])
        d.geom_xpos[self.geom] = xyz
        d.geom_xmat[self.geom] = (rot @ self.rotation).reshape(-1, 9)
        diff = xyz[self.a] - xyz[self.b]
        close = np.flatnonzero(
            np.einsum("ij,ij->i", diff, diff) < (self.bands + extra) ** 2
        )
        return zip(self.geom[self.a[close]], self.geom[self.b[close]])

    def gaps(self, q):
        import mujoco as mj

        k = self.ik
        m, d = k.m, k.scratch
        k.poses(q)
        out = {}
        for a, b in self.close_pairs(d):
            a, b = int(a), int(b)
            gap = mj.mj_geomDistance(m, d, a, b, 0.006, None)
            if gap < 0.005:
                out[(a, b)] = float(gap)
        return out

    def permits(self, rows):
        if len(rows) != len(self.reference):
            raise ValueError("sampling changed")
        for q, prior in zip(rows, self.reference):
            for pair, gap in self.gaps(q).items():
                if gap < min(0.004, prior.get(pair, 0.004)) - 0.00001:
                    return False
        return True

    def separation_gradient(self, q, indices):
        """Local distance gradient at an existing tight body contact.

        This is pure CAD geometry. Check the complete new path afterwards,
        since the nearest features can change as the elbow unfolds.
        """
        near = self.reference[0]
        if not near:
            return None
        key = min(near, key=near.get)
        eps = 0.002
        grad = []
        for joint in indices:
            plus = q.copy()
            minus = q.copy()
            plus[joint] += eps
            minus[joint] -= eps
            grad.append(
                (self.gaps(plus).get(key, 0.006) - self.gaps(minus).get(key, 0.006))
                / (2.0 * eps)
            )
        self.ik.poses(q)
        return np.array(grad)


class RobotSeparation:
    """Signed surface constraints with two moving witnesses, in the IK frame.

    A close starting pair is allowed to open gradually. Its initial proximity
    is never used as permission to move further into the opposing link.
    """

    def __init__(self, hulls, q0, margin=0.006, *, guarded=False):
        self.hulls = hulls
        self.margin = float(margin)
        self.progress = 0.0
        self.posture = q0[hulls[0].ik.q].copy()
        # Weak accumulated posture cost, separate from inter-knot smoothing.
        # It keeps redundant waist rotation from drifting through a shoulder
        # singularity over a long two-arm path. No hand target is replaced.
        self.posture_weights = (
            np.repeat([0.002, 0.010, 0.006, 0.004], [12, 1, 2, 14]) ** 2
        )
        self.bounds = None
        if guarded:
            # Second solution of the same equality problem. Avoid inverting
            # the knees or crossing an adducted shoulder into the torso.
            # Do not snap a measured joint back to the preferred side.
            ik = hulls[0].ik
            lo, hi = ik.lo.copy(), ik.hi.copy()
            for j, q in enumerate(ik.q):
                name = ik.m.joint(int(np.flatnonzero(ik.m.jnt_qposadr == q)[0])).name
                if name.endswith("knee_joint"):
                    lo[j] = max(lo[j], min(self.posture[j], 0.03))
                elif name.endswith("left_shoulder_roll_joint"):
                    lo[j] = max(lo[j], min(self.posture[j], 0.012))
                elif name.endswith("right_shoulder_roll_joint"):
                    hi[j] = min(hi[j], max(self.posture[j], -0.012))
            self.bounds = (lo, hi)
            self.posture_weights += (
                np.repeat([0.005, 0.035, 0.020, 0.010], [12, 1, 2, 14]) ** 2
            )
        self.initial = {}
        for h in hulls:
            for pair, gap in h.gaps(q0).items():
                self.initial[tuple(sorted(pair))] = gap

    def penalize(self, ik, hessian, gradient):
        import mujoco as mj

        m, d = ik.m, ik.scratch
        slots = np.arange(6, len(ik.V))
        hessian[slots, slots] += self.posture_weights
        gradient[slots] += self.posture_weights * (self.posture - d.qpos[ik.q])
        # One row per nearby pair of links, not per duplicate convex piece.
        ranked = {}
        seen = set()
        for hull in self.hulls:
            for a, b in hull.close_pairs(d, 0.004):
                a, b = sorted((int(a), int(b)))
                if (a, b) in seen:
                    continue
                seen.add((a, b))
                entry = min(self.margin, self.initial.get((a, b), self.margin))
                # Existing overlap (possible with erroneous extrinsics) needs
                # an outward derivative even at the beginning of a small move.
                ramp = (
                    1.0 - (1.0 - self.progress) ** 2 if entry < 0.0 else self.progress
                )
                margin = entry + ramp * (self.margin - entry)
                ends = np.empty(6)
                gap = mj.mj_geomDistance(m, d, a, b, self.margin + 0.002, ends)
                if gap >= margin or abs(gap) < 1.0e-10:
                    continue
                ia, ib = int(m.geom_bodyid[a]), int(m.geom_bodyid[b])
                target = margin - gap
                key = tuple(sorted((ia, ib)))
                if key not in ranked or target > ranked[key][0]:
                    ranked[key] = (target, ia, ib, ends, (ends[3:] - ends[:3]) / gap)
        for target, ia, ib, ends, normal in ranked.values():
            mj.mj_jac(m, d, ik.jp, None, ends[:3], ia)
            mj.mj_jac(m, d, ik.jr, None, ends[3:], ib)
            row = normal @ (ik.jr[:, ik.V] - ik.jp[:, ik.V])
            weight = 5.5**2
            hessian += weight * np.outer(row, row)
            gradient += weight * row * min(0.02, target)
