"""Time law for measured, planted G1 reaches. Radians, seconds, no gains.

The IK solves a path parameter. The sampler then chooses a common duration
for the two arms, legs, floating reference and hands. Bounds are on the
actual 50 Hz output, including transitions to and from a stationary sample.
"""

from __future__ import annotations

import math
import numpy as np
from scipy.interpolate import BSpline
from scipy.spatial.transform import Rotation

DT = 0.02
# Simulation reference limits. Arm speed and acceleration use the standing
# differential IK defaults. A full acceleration ramp takes >= 100 ms.
MAX_RATE = np.repeat([1.5, 1.35, 1.4], [12, 3, 14])
MAX_ACCEL = np.full(29, 7.0)
MAX_JERK = np.full(29, 70.0)


def progress(x):
    return x * x * x * (10.0 + x * (6.0 * x - 15.0))


def derivatives(rows):
    a = np.asarray(rows, dtype=float)
    if a.ndim != 2 or a.shape[1] != 29 or len(a) < 2 or not np.isfinite(a).all():
        raise ValueError("finite 29-joint reference required")
    x = np.pad(a, ((2, 2), (0, 0)), mode="edge")
    peaks = []
    for _ in range(3):
        x = np.diff(x, axis=0) / DT
        peaks.append(np.abs(x).max(axis=0))
    return np.array(peaks)


def parameterize(ik, knots, samples, count, indices):
    """Uniform samples of a C2 path. Never clip selected joints independently."""
    root = ik.rq
    poses = Rotation.from_quat(np.roll(samples[:, root + 3 : root + 7], -1, axis=1))
    local = (poses * poses[0].inv()).as_rotvec()
    raw = np.column_stack((samples[:, indices], samples[:, root : root + 3], local))
    # Control vertices inside the joint box guarantee a bounded C2 curve.
    # The two extra Greville vertices retain the slope of a straight path.
    if len(knots) < 3 or not np.allclose(knots, np.linspace(0.0, 1.0, len(knots))):
        raise ValueError("uniform geometric path expected")
    polygon = np.vstack(
        (
            raw[0],
            raw[0] + (raw[1] - raw[0]) / 3.0,
            raw[1:-1],
            raw[-1] + (raw[-2] - raw[-1]) / 3.0,
            raw[-1],
        )
    )
    curve = BSpline(np.r_[np.zeros(3), knots, np.ones(3)], polygon, 3, axis=0)
    count = max(2, int(count))
    while count <= 1250:
        t = np.linspace(0.0, 1.0, count + 1)
        u = progress(t)
        pts = curve(u)
        pts[0], pts[-1] = raw[0], raw[-1]
        body = pts[:, :29]
        rate, accel, jerk = derivatives(body)
        need = max(
            np.max(rate / MAX_RATE),
            math.sqrt(np.max(accel / MAX_ACCEL)),
            float(np.cbrt(np.max(jerk / MAX_JERK))),
        )
        if need <= 1.0 + 1e-9:
            quat = np.roll(
                (Rotation.from_rotvec(pts[:, 32:]) * poses[0]).as_quat(), 1, axis=1
            )
            base = np.column_stack((pts[:, 29:32], quat))
            return (
                body,
                base,
                u,
                dict(
                    first_change_deg=round(
                        float(np.degrees(np.max(abs(body[1] - body[0])))), 6
                    ),
                    max_speed_rad_s=round(float(max(rate)), 6),
                    max_accel_rad_s2=round(float(max(accel)), 6),
                    max_jerk_rad_s3=round(float(max(jerk)), 6),
                    sample_count=count,
                ),
            )
        count = max(count + 1, math.ceil(count * min(need * 1.015, 3.0)))
    raise ValueError("discontinuous IK")
