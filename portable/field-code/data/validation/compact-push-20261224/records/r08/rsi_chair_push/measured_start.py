"""Bound a *reference* at a compliant hardware stop without altering the estimate."""
from __future__ import annotations

import numpy as np

# A measured initial joint may lie just past the nominal angle of a soft
# stop. This is an input sanity threshold, not slack on any output limit.
MAX_SOFT_STOP_RAD = 0.002


def first_reference(measured, indices, limits):
    """Project only the command seed. All FK, IMU and clearance use measured values."""
    q = np.array(measured, dtype=float, copy=True)
    indices = np.asarray(indices, dtype=int)
    band = np.asarray(limits, dtype=float)
    if (q.ndim != 1 or indices.ndim != 1 or not len(indices)
            or band.shape != (len(indices), 2)
            or not np.isfinite(q).all() or not np.isfinite(band).all()
            or (band[:, 0] >= band[:, 1]).any()
            or (indices < 0).any() or (indices >= len(q)).any()
            or len(np.unique(indices)) != len(indices)):
        raise ValueError("invalid measured joint seed")
    bounded = np.clip(q[indices], band[:, 0], band[:, 1])
    if np.max(np.abs(q[indices] - bounded)) > MAX_SOFT_STOP_RAD:
        raise ValueError("measured joint beyond compliant start envelope")
    q[indices] = bounded
    return q

