"""Scratch kinematics and geometry only. No active controller."""
import numpy as np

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
