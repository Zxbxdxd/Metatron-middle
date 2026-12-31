"""Original G1 sole geometry from paired_reach."""
import numpy as np
import mujoco as mj
from scipy.spatial.transform import Rotation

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
