"""Index *measured* returns by the sampling sensor for neighbourhood operations.

RGB pixels remain the coordinates of projections, masks and point queries. A
registered Insight9 frame is sparse on that grid. Recover only the winning
source samples. Do not fill disocclusions, interpolate or replace masked points.
"""
import numpy as np

from . import insight9


def neighbourhood(camera, depth, valid, *selections):
    """Return optical Z, validity, K, world pose and selections on the left grid.

    The registered image stores Z along the RGB optical axis. The RGB pixel
    centres are rounded. With these two calibrated lenses the roundoff is
    smaller than half a left pixel. Verify the reverse assignment by forward
    reprojection. An ambiguous assignment has no neighbourhood.
    """
    left = camera.get("depth_source") or {}
    rgb = insight9.lens()
    native = insight9.lens("depth")
    if (camera.get("profile_sha256") != insight9.PIN
            or camera.get("depth_registration") != "left_to_rgb_zbuffer"
            or camera.get("orientation") != "upright"
            or depth.shape != (rgb["height"], rgb["width"])
            or any(item.shape != depth.shape for item in (valid, *selections))
            or any((meta.get("width"), meta.get("height")) != (lens["width"], lens["height"])
                   or not np.array_equal(meta.get("K"), lens["K"])
                   for meta, lens in ((camera, rgb), (left, native)))):
        raise ValueError("unverified_depth_registration")
    rgb_T_left = np.linalg.inv(rgb["body_T_camera"]) @ native["body_T_camera"]
    world, optical = (np.asarray(frame["world_T_camera"], float) for frame in (camera, left))
    if (world.shape != (4, 4) or optical.shape != (4, 4)
            or not np.isfinite([world, optical]).all()
            or not np.allclose(world @ rgb_T_left, optical, atol=1e-6, rtol=0)
            or not np.allclose(world[3], [0., 0., 0., 1.], atol=1e-7)
            or not np.allclose(world[:3, :3].T @ world[:3, :3], np.eye(3), atol=1e-6)
            or np.linalg.det(world[:3, :3]) <= 0):
        raise ValueError("inconsistent_depth_source_pose")
    h, w = native["height"], native["width"]
    k, l = np.asarray(rgb["K"]), np.asarray(native["K"])
    y, x = np.nonzero(valid & np.isfinite(depth) & (depth > 0))
    z = depth[y, x].astype(float)
    rays = np.stack(((x-k[0, 2])/k[0, 0], (y-k[1, 2])/k[1, 1], np.ones_like(z)))
    r, t = rgb_T_left[:3, :3], rgb_T_left[:3, 3:4]
    # Recover the emitting pixel, then solve along its exact original ray.
    approx = l @ r.T @ (rays * z - t)
    u, v = np.rint(approx[:2] / np.where(approx[2] > 0, approx[2], 1.)).astype(np.int64)
    inside = (u >= 0) & (v >= 0) & (u < w) & (v < h) & (approx[2] > 0)
    direction = r @ np.stack(((u-l[0, 2])/l[0, 0], (v-l[1, 2])/l[1, 1], np.ones_like(z)))
    distance = (z-t[2, 0]) / np.where(direction[2] > 0, direction[2], 1.)
    pixels = k @ (direction * distance + t)
    # Source Z is float32 in the saved frame. Allow for quantisation at a bin edge.
    inside &= ((distance > 0) & (direction[2] > 0)
               & (np.abs(pixels[0]/z - x) <= .5001)
               & (np.abs(pixels[1]/z - y) <= .5001))
    index = v[inside]*w + u[inside]
    unique = np.bincount(index, minlength=h*w)[index] == 1
    index = index[unique]
    native_depth = np.zeros((h, w), dtype=float)
    native_depth.flat[index] = distance[inside][unique]
    native_masks = []
    for selected in selections:
        mask = np.zeros((h, w), dtype=bool)
        mask.flat[index] = selected[y[inside][unique], x[inside][unique]]
        native_masks.append(mask)
    return native_depth, native_depth > 0, l, optical, *native_masks
