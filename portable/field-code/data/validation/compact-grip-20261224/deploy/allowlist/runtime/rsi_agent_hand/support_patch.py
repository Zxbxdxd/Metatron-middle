"""Independently test every visible ray within a fitted footprint.

The class mask supplies the fit and the registration, never a clearance mask.
A missing class label alone is not missing sensor depth. Unassigned pixels
remain unassigned and are counted. Unobserved, obstructed or discontinuous
depth anywhere on the projected disk vetoes the estimate.
"""

import numpy as np

from .common import require

UNKNOWN = "observation_insufficient"


def dense_patch(k, t, visible, xy, radius, height, slope, depth, robot):
    # A projected circumscribing square bounds the projected circle if its
    # corners are in front. Include one pixel on the border for roundoff.
    r = radius + 0.001
    quad = xy + np.array([[-r, -r], [-r, r], [r, r], [r, -r]])
    corners = np.column_stack((quad, height + (quad - xy) @ slope))
    proj = ((corners - t[:3, 3]) @ t[:3, :3]) @ k.T
    require(np.all(proj[:, 2] > 0.025), "footprint_outside_frame", UNKNOWN)
    points = proj[:, :2] / proj[:, 2:]
    lo = np.floor(points.min(axis=0)).astype(int) - 1
    hi = np.ceil(points.max(axis=0)).astype(int) + 1
    w, h = depth.shape[::-1]
    require(
        (lo >= 0).all()
        and (hi < [w, h]).all()
        and int(hi[0] - lo[0] + 1) * int(hi[1] - lo[1] + 1) <= 262144,
        "footprint_outside_frame",
        UNKNOWN,
    )
    ys, xs = np.mgrid[lo[1] : hi[1] + 1, lo[0] : hi[0] + 1]
    x, y = xs.ravel(), ys.ravel()
    rays = (
        np.column_stack(
            ((x - k[0, 2]) / k[0, 0], (y - k[1, 2]) / k[1, 1], np.ones(x.size))
        )
        @ t[:3, :3].T
    )
    normal = np.array([-slope[0], -slope[1], 1.0])
    denom = rays @ normal
    require(np.max(denom) < -0.12, "grazing_angle", UNKNOWN)
    distance = ((np.array([*xy, height]) - t[:3, 3]) @ normal) / denom
    rel = distance[:, None] * rays[:, :2] + (t[:2, 3] - xy)
    inside = np.einsum("ij,ij->i", rel, rel) <= r * r
    y, x = y[inside], x[inside]
    observed = depth[y, x]
    assigned = visible[y, x]
    require(
        len(x) >= 96 and int(assigned.sum()) * 2 >= len(x),
        "too_little_assigned_depth",
        UNKNOWN,
    )
    require(
        not robot[y, x].any()
        and np.isfinite(observed).all()
        and np.all(observed > 0.025),
        "occluded_or_unmeasured_patch",
        UNKNOWN,
    )
    dz = (observed - distance[inside]) * denom[inside]
    require(
        np.isfinite(dz).all() and np.max(np.abs(dz)) <= 0.0025,
        "depth_step_at_footprint",
        UNKNOWN,
    )
    return {
        "verified_coverage_probes": len(x),
        "assigned_depth_rays": int(assigned.sum()),
        "unassigned_depth_rays": int((~assigned).sum()),
        "peak_depth_residual_m": float(np.max(np.abs(dz))),
        "identity_complete": bool(assigned.all()),
        "estimate_scope": "geometric_height_only",
        "depth_evidence": "registered_mask_fit_and_all_projected_depth_rays",
    }
