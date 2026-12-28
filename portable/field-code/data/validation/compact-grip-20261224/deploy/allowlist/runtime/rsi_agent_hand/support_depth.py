"""Read-only metric placement estimate from registered visible depth.

All dimensions are metres. The planned footprint comes from a mesh. Depth is
never filled in from an episode or physics state. Only an approximately upright,
flat-bottomed payload over an observed near-horizontal patch is supported.
"""

import numpy as np

from .common import require, rigid, scalar
from .support_patch import dense_patch

UNKNOWN = "observation_insufficient"


def _footprint(surface, goal):
    vertices = surface.vertices @ goal[:3, :3].T
    require(goal[2, 2] > 0.9998, "upright_payload_required", UNKNOWN)
    z = vertices[:, 2]
    lo = float(z.min())
    bottom = vertices[z <= lo + 0.0016]
    center = goal[:2, 3]
    require(len(bottom) >= 12, "unknown_base_shape", UNKNOWN)
    polar = np.arctan2(bottom[:, 1], bottom[:, 0])
    radius = np.linalg.norm(bottom[:, :2], axis=1)
    outer = radius.max()
    require(0.009 <= outer <= 0.12, "base_size_out_of_range", UNKNOWN)
    keys = np.floor((polar % (2 * np.pi)) / (2 * np.pi) * 12).astype(int)
    require(
        len(set(keys[radius >= 0.9 * outer])) == 12,
        "irregular_or_offset_footprint",
        UNKNOWN,
    )
    return center, lo, float(outer)


def _height_check(dish, origin, xy, radius):
    """Use the known surface for evidence alignment, not as a depth substitute."""
    require(
        dish.kind == "lathe" and dish.meridian is not None and origin[2, 2] > 0.997,
        "observed_upright_surface_of_revolution_required",
        UNKNOWN,
    )
    local = origin[:2, :2].T @ (xy - origin[:2, 3]) - dish.center[:2]
    reach = np.linalg.norm(local) + radius
    require(
        reach < dish.meridian.radius - 0.003,
        "footprint_outside_registered_support",
        UNKNOWN,
    )
    radii = np.array(
        [max(0.0, np.linalg.norm(local) - radius), np.linalg.norm(local), reach]
    )
    rings = dish.meridian.profile[:, 0]
    for r in np.r_[radii, rings[(rings > radii.min()) & (rings < reach)]]:
        hits = dish.meridian.at_radius(r)
        require(hits is not None, "ambiguous_registered_seat", UNKNOWN)
        j = hits[0].argmax()
        require(hits[1][j, 1] > 0.985, "raised_or_sloped_rim", UNKNOWN)
    center = dish.meridian.at_radius(radii[1])[0].max()
    return float(
        origin[2, 3] + origin[2, :2] @ (local + dish.center[:2]) + origin[2, 2] * center
    )


def estimate(
    *,
    camera,
    depth,
    instance,
    robot,
    payload,
    support,
    world_T_support,
    world_T_payload,
    gap_m,
):
    """Give the caller an inspectable Z suggestion. Never change XY or rotation."""
    gap = scalar(gap_m, "requested_gap_m", 0.0, 0.015)
    current = rigid(world_T_payload)
    origin = rigid(world_T_support)
    xy, base, radius = _footprint(payload, current)
    reference = _height_check(support, origin, xy, radius)
    m = rigid(camera["world_T_camera"])
    k = np.asarray(camera["K"], dtype=float)
    h, w = camera["height"], camera["width"]
    require(
        camera["axes"] == "OpenCV: right, down, forward"
        and camera["pixel_origin"] == "top_left_pixel_center"
        and camera["depth_unit"] == "metre"
        and camera["depth_kind"] == "optical_z"
        and k.shape == (3, 3)
        and np.isfinite(k).all()
        and np.allclose(k[[0, 1, 2, 2, 2], [1, 0, 0, 1, 2]], [0, 0, 0, 0, 1])
        and min(k[0, 0], k[1, 1]) > 0
        and 0 < k[0, 2] < w
        and 0 < k[1, 2] < h
        and depth.shape == instance.shape == robot.shape == (h, w)
        and depth.dtype.kind == "f"
        and instance.dtype == robot.dtype == np.bool_,
        "calibrated_aligned_rgbd_required",
        "source_mismatch",
    )
    visible = instance & ~robot & np.isfinite(depth) & (depth > 0.025)
    y, x = np.nonzero(visible)
    require(64 <= len(x) <= 600000, "instance_pixel_count", UNKNOWN)
    z = depth[y, x]
    vec = np.column_stack(
        ((x - k[0, 2]) / k[0, 0], (y - k[1, 2]) / k[1, 1], np.ones(len(x)))
    )
    world = (vec * z[:, None]) @ m[:3, :3].T + m[:3, 3]
    rel = world[:, :2] - xy
    inside = np.einsum("ij,ij->i", rel, rel) <= (radius + 0.0015) ** 2
    p = rel[inside]
    levels = world[inside, 2]
    require(len(p) >= 64, "footprint_pixels_missing", UNKNOWN, count=len(p))
    design = np.column_stack((p / radius, np.ones(len(p))))
    coeff, _, rank, _ = np.linalg.lstsq(design, levels, rcond=None)
    require(rank == 3, "singular_surface", UNKNOWN)
    height = float(coeff[2])
    slope = coeff[:2] / radius
    error = levels - design @ coeff
    residual = float(np.percentile(np.abs(error), 95))
    require(
        np.linalg.norm(slope) <= 0.05
        and residual <= 0.0015
        and np.max(np.abs(error)) <= 0.003,
        "nonflat_or_occupied_patch",
        UNKNOWN,
    )
    require(abs(height - reference) <= 0.006, "cad_depth_disagreement", UNKNOWN)
    fit = dense_patch(k,m,visible,xy,radius,height,slope,depth,robot)
    # Conservative top of the fitted disk, plus requested air gap. The
    # configured residual thresholds do not imply hardware accuracy.
    bound = radius * float(np.linalg.norm(slope))
    target = current.copy()
    target[2, 3] = height + bound + gap - base
    from .dish_center import estimate as rim_estimate
    return {
        "schema": "registered-support-depth/2",
        "status": "estimated",
        "completed": True,
        "physics_advanced": False,
        "authorizes_motion": False,
        "measured_support": None,
        "release_verified": False,
        "pressure_used": False,
        "requires_new_preview": True,
        "estimated_center_z_m": height,
        "support_center": rim_estimate(world, support, origin),
        "estimated_slope_xy": slope.tolist(),
        "nominal_patch_high_m": height + bound,
        "cad_center_z_m": reference,
        "sample_residual_p95_m": residual,
        "sample_residual_peak_m": float(np.max(np.abs(error))),
        "request_gap_m": gap,
        "projected_base_radius_m": radius,
        "base_offset_z_m": base,
        "on_patch_pixels": len(p),
        **fit,
        "proposed_gap_m": float(current[2, 3] + base - height - bound),
        "suggested_z_change_m": float(target[2, 3] - current[2, 3]),
        "suggested_world_T_object": target.tolist(),
        "next_skill": "preview_held_placement",
        "limits": [
            "sampled_footprint_only",
            "support_load_unmeasured",
            "recheck_if_moved",
            "no_reachability_or_path_check",
            "uncalibrated_hardware",
        ],
    }
