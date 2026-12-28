"""Pairwise measured relations, without assuming assembly or object identities."""

from itertools import combinations

import numpy as np


def palm_tracking(goals, hands):
    """Command versus encoder FK at one readback, in the same odometry frame.

    Relative error is measured in the left hand frame so a common rigid
    odometry displacement does not look like hand separation. This result
    does not identify a contact, authorise a correction or stop a motion.
    """
    def rigid(value):
        t = np.asarray(value, float)
        if (t.shape != (4, 4) or not np.isfinite(t).all()
                or not np.allclose(t[3], [0., 0., 0., 1.], atol=1.e-6)
                or not np.allclose(t[:3, :3].T @ t[:3, :3], np.eye(3), atol=1.e-4)
                or np.linalg.det(t[:3, :3]) < .999):
            raise ValueError("invalid palm frame")
        return t

    def delta(goal, actual):
        dr = goal[:3, :3].T @ actual[:3, :3]
        angle = np.arccos(np.clip((np.trace(dr) - 1.) * .5, -1., 1.))
        distance = np.linalg.norm(goal[:3, 3] - actual[:3, 3])
        return dict(mm=round(1000. * float(distance), 3), deg=round(float(np.degrees(angle)), 3))

    try:
        left, right = (rigid(goals[s]) for s in ("left", "right"))
        a, b = (rigid(hands[s]["fk"]) for s in ("left", "right"))
    except (KeyError, ValueError, TypeError):
        return dict(available=False, reason="incomplete_palm_feedback")
    return dict(
        available=True,
        source="command_vs_encoder_fk",
        left=delta(left, a),
        right=delta(right, b),
        right_in_left=delta(np.linalg.solve(left, right), np.linalg.solve(a, b)),
    )


def summarize(registrations, geometry):
    """Report geometric compatibility in one frame. Never change the estimates.

    Centreline data are descriptive even when an object has no axial mate.
    The caller chooses whether the pair should have any relationship at all.
    """
    out = []
    for a, b in combinations(sorted(registrations), 2):
        one, two = registrations[a], registrations[b]
        if (
            not one.get("observation_id")
            or one["observation_id"] != two.get("observation_id")
            or one.get("source") != "sam3_wapr_rgbd"
            or two.get("source") != one["source"]
        ):
            raise ValueError("one measured frame required for spatial relations")
        T, U = [np.asarray(x["world_T_object"], float) for x in (one, two)]
        A, B = [np.asarray(geometry[key]["bounds"], float) for key in (a, b)]
        if (
            T.shape != (4, 4)
            or U.shape != (4, 4)
            or A.shape != (2, 3)
            or B.shape != (2, 3)
            or not all(np.isfinite(v).all() for v in (T, U, A, B))
        ):
            raise ValueError("finite registered geometry required")
        v = T[:3, :3].T @ (U[:3, 3] - T[:3, 3])
        rot = T[:3, :3].T @ U[:3, :3]
        cenA, cenB = A.mean(0), B.mean(0)
        halvesA, halvesB = 0.5 * (A[1] - A[0]), 0.5 * (B[1] - B[0])
        centre = rot @ cenB + v - cenA
        # World gaps projected on the six face normals are lower bounds.
        gapA = abs(centre) - halvesA - abs(rot) @ halvesB
        gapB = abs(rot.T @ centre) - halvesB - abs(rot.T) @ halvesA
        out.append(
            dict(
                first=a,
                second=b,
                second_origin_in_first_m=v.tolist(),
                second_axis_offset_m=float(np.linalg.norm(centre[:2])),
                first_axis_offset_m=float(np.linalg.norm((rot.T @ centre)[:2])),
                unsigned_z_angle_deg=float(np.rad2deg(np.arccos(np.clip(abs(rot[2, 2]), 0, 1)))),
                envelope_gap_lower_bound_m=max(0.0, float(gapA.max()), float(gapB.max())),
            )
        )
    return out
