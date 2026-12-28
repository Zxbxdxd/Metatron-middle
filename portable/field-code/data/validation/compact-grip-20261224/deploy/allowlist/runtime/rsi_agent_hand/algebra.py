"""Small dense kernels for repeated contact queries. Same samples and tolerances.

Inputs are already checked, in object metres or Revo2's reference frame. Do not
store anything from an observation. Segment ties and hull vertex ties both
resolve to the earliest index in the supplied order.
"""

import numpy as np


def meridian_distance(profile, r, z, *, normals=True):
    # Keep the longer point dimension contiguous. Thin profiles have only a
    # handful of segments but each of the swept hand meshes has many points.
    a, u = profile.a, profile.steps
    x = r[None, :] - a[:, 0, None]
    h = z[None, :] - a[:, 1, None]
    dx, dz = u[:, 0, None], u[:, 1, None]
    t = (x * dx + h * dz) * profile.inv[:, None]
    np.clip(t, 0.0, 1.0, out=t)
    dr = x - t * dx
    dh = h - t * dz
    square = dr * dr + dh * dh
    hit = ((h > 0) != (z[None, :] > profile.b[:, 1, None])) & (
        x < profile.x_per_z[:, None] * h
    )
    inside = np.bitwise_xor.reduce(hit, axis=0)
    if not normals:
        gap = np.sqrt(square.min(axis=0))
        gap[inside] = -gap[inside]
        return gap, None
    which = square.argmin(axis=0)
    j = np.arange(len(z))
    gap = np.sqrt(square[which, j])
    valid = gap > 1.0e-10
    gap[inside] = -gap[inside]
    n = profile.outward[which]
    np.divide(dr[which, j], gap, out=n[:, 0], where=valid)
    np.divide(dh[which, j], gap, out=n[:, 1], where=valid)
    return gap, n


def cross3(axes, arms):
    """3-D cross products on matching arrays of rigid-joint axes and lever arms."""
    result = np.empty_like(axes)
    result[..., 0] = axes[..., 1] * arms[..., 2] - axes[..., 2] * arms[..., 1]
    result[..., 1] = axes[..., 2] * arms[..., 0] - axes[..., 0] * arms[..., 2]
    result[..., 2] = axes[..., 0] * arms[..., 1] - axes[..., 1] * arms[..., 0]
    return result


def contiguous_ranges(ids):
    # The hull order remains constant throughout a least-squares iteration.
    # Rebuild the ranges whenever refinement inserts a new support vertex.
    ends = (np.flatnonzero(ids[1:] != ids[:-1]) + 1).tolist()
    return tuple(zip([0, *ends], [*ends, len(ids)], strict=True))


def minima(values, ranges):
    return np.array([a + values[a:b].argmin() for a, b in ranges])
