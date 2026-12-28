"""Optional center-of-vessel estimate from a registered, nearly level dish.

Pure metric geometry. Use the curvature of the interior, not a label-mask
centroid. Caller must first verify frame, depth convention and instance identity.
Does not modify the perceived object or grant release / navigation clearance.
"""

import numpy as np

from .common import Rejection, require

UNKNOWN = "observation_insufficient"


def contour(shape):
    """Validate an upper radial graph once at every CAD slope change."""
    m = shape.meridian
    require(m is not None and m.fit_error_m <= 0.0015, "round_dish_required", UNKNOWN)
    radius = float(m.radius)
    require(0.04 <= radius <= 0.35, "outer_scale", UNKNOWN)
    nodes = np.unique(np.r_[0.0, m.profile[:, 0], 0.93 * radius])
    nodes = nodes[(nodes >= 0.0) & (nodes <= 0.93 * radius)]
    require(
        3 <= len(nodes) <= 150 and np.diff(nodes).min() > 1.0e-7, "rim_profile", UNKNOWN
    )
    h = []
    for x in nodes:
        hit = m.at_radius(x)
        require(hit is not None, "multiple_radial_surfaces", UNKNOWN)
        h.append(float(hit[0][-1]))
    h = np.asarray(h)
    slopes = np.diff(h) / np.diff(nodes)
    require(
        h[-1] - h[0] > 0.045 * radius and np.all(abs(slopes) < 2.0),
        "insufficient_rim_relief",
        UNKNOWN,
    )
    return radius, nodes, h, slopes


def fit(points, start, profile):
    """Robust small-tilt joint estimate of center, level and surface inclination."""
    radius, nodes, h, slopes = profile
    require(
        points.ndim == 2
        and points.shape[1] == 3
        and len(points) >= 400
        and np.isfinite(start).all()
        and np.isfinite(points).all(),
        "rim_samples",
        UNKNOWN,
    )
    y = np.r_[start, np.zeros(2)]
    # Center height from median depth. Start with a loose loss, then downweight
    # rays near depth discontinuities. Scale the inclination columns by radius.
    for j in range(8):
        rel = points[:, :2] - y[:2]
        r = np.sqrt((rel**2).sum(axis=1))
        keep = r <= nodes[-1]
        require(keep.sum() >= 320, "rim_inliers", UNKNOWN)
        p = rel[keep]
        r = r[keep]
        z = np.interp(r, nodes, h)
        derivative = slopes[np.minimum(len(slopes) - 1, np.searchsorted(nodes[1:], r))]
        unit = p / np.maximum(r, 1.0e-9)[:, None]
        horizontal = derivative[:, None] * unit
        # First-order change of the projected depth for a tilted radial surface.
        tilt = (p + z[:, None] * horizontal) / radius
        residual = points[keep, 2] - z - y[2] - tilt @ y[3:]
        if j == 0:
            adj = np.median(residual)
            y[2] += adj
            residual -= adj
        loss = (0.004, 0.0025, 0.0015, 0.001, 0.00075, 0.00075, 0.00075, 0.00075)[j]
        weights = 1.0 / (1.0 + (residual / loss) ** 2)
        jac = np.column_stack((-horizontal - y[3:] / radius, np.ones(len(p)), tilt))
        lhs = jac.T * weights
        system = lhs @ jac
        require(np.linalg.cond(system) < 350.0, "center_unobservable", UNKNOWN)
        step = np.linalg.solve(system, lhs @ residual)
        y += step
        require(
            np.isfinite(y).all()
            and np.linalg.norm(y[:2] - start[:2]) <= min(0.012, 0.15 * radius)
            and abs(y[2] - start[2]) < 0.015
            and np.linalg.norm(y[3:]) < 0.06 * radius,
            "unstable_rim_fit",
            UNKNOWN,
        )
    require(np.linalg.norm(step) < 0.0001, "rim_fit_not_converged", UNKNOWN)
    good = abs(residual) < 0.0016
    outer = (abs(derivative) > 0.20) & (r > 0.6 * radius) & good
    bins = (np.arctan2(p[outer, 1], p[outer, 0]) + np.pi) * (16.0 / (2.0 * np.pi))
    counts = np.bincount(np.floor(bins).astype(int) % 16, minlength=16)
    p90 = float(np.percentile(abs(residual), 90))
    require(
        outer.sum() >= 140
        and (counts >= 4).sum() >= 12
        and np.minimum(counts[:8], counts[8:]).astype(bool).sum() >= 5,
        "missing_opposed_arcs",
        UNKNOWN,
    )
    require(p90 < 0.0013 and good.mean() > 0.88, "rim_depth_disagreement", UNKNOWN)
    return y, {
        "rim_inliers": int(outer.sum()),
        "sectors": int((counts >= 4).sum()),
        "fit_samples": len(p),
        "interior_residual_p90_m": p90,
        "tilt_xy": (y[3:] / radius).tolist(),
    }


def _estimate(points, shape, origin):
    profile = contour(shape)
    require(origin[2, 2] > 0.9982, "level_dish_required", UNKNOWN)
    initial = origin[:3, 3] + origin[:3, :3] @ shape.center
    world = np.asarray(points, float)
    require(
        world.ndim == 2 and world.shape[1] == 3 and 800 <= len(world) <= 600000,
        "visible_rim_required",
        UNKNOWN,
    )
    # Reuse the verified pixel rays of the support-height query.
    stride = max(1, (len(world) + 5999) // 6000)
    pts = world[::stride]
    fit_a, quality = fit(pts, initial, profile)
    # Check angular spread on two disjoint pixel samples without extrapolating.
    a, _ = fit(pts[::2], initial, profile)
    b, _ = fit(pts[1::2], initial, profile)
    diff = float(np.linalg.norm(a[:2] - b[:2]))
    require(diff < 0.0015, "split_estimates_disagree", UNKNOWN)
    return {
        "status": "estimated",
        "xy_m": fit_a[:2].tolist(),
        "observed_origin_xy_m": initial[:2].tolist(),
        "split_difference_m": diff,
        **quality,
    }


def estimate(points, shape, origin):
    result = {
        "schema": "radial-support-center/1",
        "authorizes_motion": False,
        "physics_advanced": False,
        "requires_new_preview": True,
        "requested_goal_changed": False,
        "source": "registered_cad_and_visible_depth",
        "clearance_verified": False,
        "frame": "world",
        "on_xy_change": "reestimate_support_then_preview",
    }
    try:
        result.update(_estimate(points, shape, origin))
    except Rejection as error:
        result.update(status=UNKNOWN, reason=error.reason)
    except np.linalg.LinAlgError:
        result.update(status=UNKNOWN, reason="degenerate_fit")
    return result
