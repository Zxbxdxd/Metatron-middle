"""Palm-down wrap hypotheses for a registered long upper edge.

The descriptor is geometric. No candidate is read from prior executions.
Unannotated, occluded, or disconnected geometry still uses the normal checks.
"""

import numpy as np
from scipy.spatial.transform import Rotation

from .common import require, unit, vector


def shifted_patch(region, side):
    """Shift proposal seeds only. Do not edit certified bounds or the supplied CAD."""
    from copy import deepcopy

    require(side in ("left", "right"), "unknown_side")
    r = deepcopy(region)
    lo, hi = np.asarray(r["bounds_object_m"], float)
    point = vector(r["grip_point_object_m"]).copy()
    up = unit(vector(r["up_object"]))
    along = unit(np.cross(up, vector(r["push_direction_object"])))
    require(np.linalg.norm(along) > 0.99, "ambiguous_edge", "no_solution")
    # Intersect the line through the registered point with the declared patch.
    mask = np.abs(along) > 1.0e-8
    cuts = np.stack(((lo - point)[mask], (hi - point)[mask])) / along[mask]
    start = float(np.max(cuts.min(0)))
    end = float(np.min(cuts.max(0)))
    require(
        start <= 0 <= end and (lo <= point).all() and (point <= hi).all(),
        "grip_point_outside_region",
        "source_mismatch",
    )
    require(
        end - start >= 0.23,
        "insufficient_bilateral_edge_width",
        "no_solution",
        adjustable=["contact_intent.reserve_for"],
    )
    point += (end - 0.061 if side == "left" else start + 0.061) * along
    r["grip_point_object_m"] = point.tolist()
    half = np.abs(along) * 0.012
    r["proposal_spread_m"] = 0.00984
    r["sampling_bounds_object_m"] = [
        np.where(mask, np.maximum(lo, point - half), lo).tolist(),
        np.where(mask, np.minimum(hi, point + half), hi).tolist(),
    ]
    return r


def patch_for(surface, region):
    patch = surface.regions.get(region, {})
    if (
        patch.get("approach") == "from_above"
        and patch.get("region") == "top_edge"
        and "up_object" in patch
        and "push_direction_object" in patch
        and "grip_point_object_m" in patch
    ):
        return patch


def split_region(surface, lines, vertices):
    """Divide the convex envelope along connected CAD parts.

    Use two conservative hulls, one on components reaching the declared band
    and another on the remainder. Never cut a triangle crossing the band.
    """
    if surface.kind != "convex_envelope" or len(vertices) > 50000:
        return
    bands = [p for r in surface.regions if (p := patch_for(surface, r))]
    if len(bands) != 1:
        return
    patch = bands[0]
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components

    high = unit(vector(patch["up_object"]))
    bounds = np.asarray(patch["bounds_object_m"], float)
    minimum = np.sum(np.min(high * bounds, axis=0))
    v = np.array(vertices)
    try:
        faces = []
        for line in lines:
            tokens = line.split()
            if tokens[:1] != [b"f"]:
                continue
            if len(tokens) != 4:
                return
            faces.append([int(k.split(b"/")[0]) for k in tokens[1:]])
            if len(faces) > 250000:
                return
    except (ValueError, OverflowError):
        return
    if (
        not faces
        or min(min(t) for t in faces) < 1
        or max(max(t) for t in faces) > len(v)
    ):
        return
    f = np.asarray(faces, int) - 1
    if len(np.unique(f)) != len(v):
        return
    graph = coo_matrix(
        (np.ones(f.size, dtype=bool), (f.ravel(), np.roll(f, 1, axis=1).ravel())),
        shape=(len(v), len(v)),
    )
    n, indices = connected_components(graph, directed=False)
    if n < 2:
        return
    active = np.unique(indices[v @ high >= minimum - 0.01])
    band = np.isin(indices, active)
    if min(int(band.sum()), int((~band).sum())) < 5:
        return
    groups = [v[band], v[~band]]
    if any(
        np.linalg.matrix_rank(x - x.mean(0)) < 3 or np.min(np.ptp(x, axis=0)) < 0.0001
        for x in groups
    ):
        return
    parts = [type(surface)(x) for x in groups]
    if any(g.kind not in ("convex_envelope", "box") for g in parts):
        return
    surface.components = parts
    surface.kind = "registered_parts"


def starts(hand, scene, request, patch, anchors, specified, hint, root, length):
    from .proposals import Proposal

    if "reserve_for" in request["contact_intent"]:
        patch = shifted_patch(patch, hand.side)
    u = unit(vector(patch["up_object"]))
    front = vector(patch["push_direction_object"])
    f = unit(front - u * (front @ u))
    require(
        np.linalg.norm(f) > 0.99 and u @ scene.up > 0.85,
        "uncertain_upper_edge",
        "no_solution",
        adjustable=["object_region", "grip_reference"],
    )
    lateral = unit(np.cross(u, f))
    basis = np.column_stack((-u, lateral, f))
    point = vector(patch["grip_point_object_m"])
    region = request["object_region"]
    require(
        scene.surface.contains(region, point),
        "grip_point_outside_region",
        "source_mismatch",
    )
    verts = scene.surface.vertices
    # Measure the thickness transverse to the long edge at its upper lip.
    high = verts[((verts - point) @ u) >= -0.008]
    require(
        len(high) >= 4,
        "top_edge_incomplete",
        "no_solution",
        adjustable=["object_region"],
    )
    lo, hi = np.min(high @ f), np.max(high @ f)
    r = (hi - lo) * 0.5
    require(
        0.003 < r < length * 1.1,
        "opening_span",
        "no_solution",
        adjustable=["object_region", "grasp_type"],
    )
    center = point + (0.5 * (lo + hi) - point @ f) * f
    b = np.asarray(patch.get("sampling_bounds_object_m", patch["bounds_object_m"]))
    spread = min(0.72 * length, 0.82 * np.sum(np.abs(lateral) * (b[1] - b[0])) * 0.5)
    if "proposal_spread_m" in patch:
        spread = min(spread, patch["proposal_spread_m"])
    p = hand.profile
    sign = 1.0 if hand.side == "right" else -1.0
    rng = np.random.default_rng(request["seed"])
    for j in range(request["budget"]["starts"]):
        i = j % 10
        yaw = sign * (0.0, 0.13, -0.14, 0.24, -0.25, 0.08, -0.07, -0.29, 0.35, 0.0)[i]
        tilt = (0.0, 0.10, -0.10, -0.14, 0.19, -0.18, 0.03, 0.18, -0.09, 0.29)[i]
        if j >= 10:
            yaw, tilt = rng.uniform([-0.38, -0.23], [0.38, 0.3])
        R = Rotation.from_rotvec(yaw * u + tilt * lateral).as_matrix() @ basis
        if (
            j == 1
            and "grip_reference" in request
            and hint is not None
            and -hint[:, 0] @ u > 0.8
        ):
            R = hint.copy()
        centerline = (
            center
            - sign
            * spread
            * (1.0, 0.55, 0.85, 0.15, 0.95, 0.4, 0.0, 0.75, 0.7, 0.35)[i]
            * lateral
        )
        focus = np.array(
            [
                r + length * (0.23, 0.31, 0.38, 0.19, 0.27)[i % 5],
                0.06 * length * sign,
                root[2] * (1.03, 0.95, 1.12, 1.0, 0.91)[i % 5],
            ]
        )
        q = p.lower.copy()
        q[0] = p.upper[0] * (0.77, 0.65, 0.86, 0.71, 0.81)[i % 5]
        q[1] = np.clip(0.58 - 8 * r, 0.12, 0.58)
        q[2:] = np.clip(0.65 - 9 * r + 0.11 * ((i % 3) - 1), 0.15, 0.91)
        if specified is not None:
            q = specified.copy()
        yield Proposal(
            "power_wrap",
            centerline,
            R,
            focus,
            np.clip(q, p.lower, p.upper),
            anchors,
            hint,
            j,
            u,
            0.05,
        )
