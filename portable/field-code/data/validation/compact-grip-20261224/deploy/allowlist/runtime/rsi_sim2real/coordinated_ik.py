"""Task-independent two-sole IK with motion prior and a neutral trunk target."""

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation as R

from .posture import PELVIS, TORSO, posture_row, sight_rows


def _bounded(H, g, lo, hi):
    """Identical bound QP for both full MAIN and standalone measured workers."""
    n = len(g)
    y = np.clip(np.zeros(n), lo, hi)
    if mj.mju_boxQP(y, np.empty((n, n + 7)), None, H, g, lo, hi) < 0:
        raise RuntimeError("coupled_reach_solver_failed")
    return y


def arm_envelope(ik):
    """Convert a conservative elbow-spread prior to a soft posture preference.

    Robot joint stops remain hard constraints. The actual torso and both
    forearm collision meshes replace the proxy minimum abduction angle.
    """
    if not hasattr(ik, "arm_bounds"):
        ids = [int(np.flatnonzero(ik.m.jnt_qposadr == q)[0]) for q in ik.q]
        ik.arm_bounds = ik.m.jnt_range[ids].copy()
    hard = ik.arm_bounds
    low = ik.lo.copy()
    high = ik.hi.copy()
    for j, side in ((15, 1), (22, -1)):
        a = j + 1
        if side > 0 and low[a] > 0.045:
            low[a] = max(0.045, hard[a, 0] + 0.10)
        if side < 0 and high[a] < -0.045:
            high[a] = min(-0.045, hard[a, 1] - 0.10)
        high[j + 3] = min(hard[j + 3, 1] - 0.16, max(high[j + 3], 1.54))
        for k in (j + 5, j + 6):
            margin = 0.12 if k == j + 6 else 0.24
            low[k] = hard[k, 0] + margin
            high[k] = hard[k, 1] - margin
    return low, high


def fixed(
    ik,
    seed,
    feet,
    wrists,
    pelvis,
    prior,
    iterations,
    com_target=None,
    bias=0.0,
    orient=1.0,
    free=None,
    keepout=None,
    separation=None,
    base_gain=None,
    posture_cost=None,
    measured_posture=False,
    posture_bounds=None,
):
    k, m = ik.scratch, ik.m
    y = k.qpos
    y[:] = seed
    V = ik.V
    root = ik.rq
    q = ik.q
    clearance = getattr(ik, "arm_clearance", None)
    low_j, high_j = arm_envelope(ik) if clearance is not None else (ik.lo, ik.hi)
    if posture_bounds is not None:
        low_j = np.maximum(low_j, posture_bounds[0])
        high_j = np.minimum(high_j, posture_bounds[1])
        if np.any(low_j > high_j):
            raise ValueError("incompatible posture bounds")
    if clearance is not None and separation is None:
        separation = clearance
    center = (
        np.mean([f[0][:2] for f in feet], 0) + np.array([0.038, 0.0])
        if com_target is None
        else np.array(com_target)
    )
    # Protect the leg chain when the wrist target approaches its reach limit.
    # Keep the two wrists at the requested poses together.
    post = np.r_[[0.098, 0.09, 0.088], [0.018, 0.019, 0.017], np.full(len(q), 0.004)]
    post[6 + 12 : 6 + 15] = [0.009, 0.016, 0.013]
    post[6 + 15 :] = 0.006
    if base_gain is not None:
        if not 0.0 < base_gain <= 1.0:
            raise ValueError("invalid base tracking weight")
        post[:3] = base_gain
    cont = np.r_[np.full(3, 0.02), np.full(3, 0.008), np.full(len(q), 0.004)]
    if bias:
        cont *= bias
    if free is not None:
        post[21 + 7 * free : 28 + 7 * free] = 0.44
        if getattr(getattr(ik, "sweep", None), "closing", False):
            post[21 + 7 * free : 28 + 7 * free] = 0.146
        post[18:21] = [0.014, 0.022, 0.022]
    attitude = getattr(ik, "camera_prior", None)
    if attitude is not None:
        prior = prior.copy()
        prior[q[12:15]] = attitude
        post[18:21] = [0.29, 0.13, 0.23]
    wpost = post * post
    wcont = cont * cont
    w = np.r_[
        [13.5, 13.5, 13.5, 2.4, 2.4, 2.4] * 2,
        [2.4, 2.4, 2.4, 0.32 * orient, 0.32 * orient, 0.32 * orient] * 2,
    ]
    if free is not None:
        w[12 + 6 * free : 18 + 6 * free] = 0.0
    swept = getattr(ik, "sweep", None)
    extra = 4 if swept is not None else 0
    size = (35 if separation is None else 38) + extra
    A = np.zeros((size, len(V)))
    B = np.zeros(size)
    diag = np.diag(wpost + wcont)
    h = np.empty_like(diag)
    eta = 4.0e-4
    mj.mj_kinematics(m, k)
    mj.mj_comPos(m, k)
    for it in range(iterations + 1):
        for j, (b, (pos, rot)) in enumerate(zip(ik.feet + ik.wrists, feet + wrists)):
            z = 6 * j
            B[z : z + 3] = pos - k.xpos[b]
            B[z + 3 : z + 6] = R.from_matrix(
                rot @ k.xmat[b].reshape(3, 3).T
            ).as_rotvec()
            mj.mj_jacBody(m, k, ik.jp, ik.jr, b)
            A[z : z + 3] = ik.jp[:, V]
            A[z + 3 : z + 6] = ik.jr[:, V]
        err = B[:24].reshape(4, 2, 3)
        if it == iterations:
            break
        # Under reach saturation prefer a small rotation residual to an
        # unsupported lean. Never relax the planted feet or the contact point.
        weights = w.copy()
        for side in range(2):
            miss = np.linalg.norm(err[2 + side, 0])
            first = 15 + 6 * side
            weights[first : first + 3] *= max(0.38, min(1.0, 0.022 / max(0.0001, miss)))
        A[:24] *= weights[:, None]
        B[:24] *= weights
        mj.mj_jacSubtreeCom(m, k, ik.jp, ik.root)
        offset = center - k.subtree_com[ik.root, :2]
        # Continuous gain ramp protects against losing the stance between
        # IK knots, including the hold while the next path is computed.
        cw = 0.78 + 4.8 * np.clip((np.abs(offset) - 0.006) / 0.018, 0.0, 1.0)
        A[24:26] = cw[:, None] * ik.jp[:2, V]
        B[24:26] = cw * offset
        low = float(pelvis[2] - y[root + 2]) - 0.065
        A[-3, 2] = 0.64 if low > 0 else 0.0
        B[-3] = 0.64 * max(0.0, low)
        # Use the same limits in every stance, including idle-arm posture tracking.
        zaxis = k.xmat[ik.torso].reshape(3, 3)[:, 2]
        for index, body, limit in ((28, ik.root, PELVIS), (26, ik.torso, TORSO)):
            axis = k.xmat[body].reshape(3, 3)[:, 2]
            mj.mj_jacBody(m, k, None, ik.jr, body)
            A[index], B[index] = posture_row(axis, ik.jr[:, V], limit)
            if measured_posture and axis[2] >= np.cos(limit):
                # Orientation is a bound here. A neutral task does not ask
                # the pelvis to stand up or yaw away from its measured pose.
                B[index] = 0.0
        A[27] = 0.015 * ik.jr[0, V]
        B[27] = 0.0 if measured_posture else zaxis[1] * 0.015
        if keepout is not None:
            start, end, extra = keepout
            ray = end - start
            for j, (z, radius) in enumerate(
                ((0.138, 0.133), (0.25, 0.118), (0.379, 0.091))
            ):
                point = k.xpos[ik.torso] + z * zaxis
                rel = point[:2] - start
                dist = rel - ray * np.clip((ray @ rel) / (ray @ ray), 0.0, 1.0)
                length = np.linalg.norm(dist)
                if length < radius + extra:
                    mj.mj_jac(m, k, ik.jp, None, point, ik.torso)
                    A[29 + j] = 3.3 * (dist / max(length, 1e-8)) @ ik.jp[:2, V]
                    B[29 + j] = 3.3 * (radius + extra - length)
                else:
                    A[29 + j] = 0.0
                    B[29 + j] = 0.0
        if separation is not None:
            separation.rows(ik, A[32:35], B[32:35])
        if swept is not None:
            swept.rows(ik, A[-7:-3], B[-7:-3])
        sight_rows(ik, k, getattr(ik, "focus", None), A[-2:], B[-2:], weight=0.046)
        mj.mj_differentiatePos(m, ik.dv, 1.0, y, prior)
        prop = ik.dv[V]
        prop[:3] = pelvis - y[root : root + 3]
        mj.mj_differentiatePos(m, ik.dv, 1.0, y, seed)
        h[:] = A.T @ A + diag
        h.flat[:: len(V) + 1] += eta
        grad = A.T @ B + wpost * prop + wcont * ik.dv[V]
        if posture_cost is not None:
            posture_cost(ik, h, grad)
        if clearance is not None:
            deviation = np.clip(y[q], ik.lo, ik.hi) - y[q]
            active = np.flatnonzero(abs(deviation) > 0.0001)
            h[6 + active, 6 + active] += 0.00035
            grad[6 + active] += 0.00035 * deviation[active]
        lo = -ik.cap.copy()
        hi = ik.cap.copy()
        lo[6:] = np.maximum(lo[6:], low_j - y[q])
        hi[6:] = np.minimum(hi[6:], high_j - y[q])
        delta = _bounded(
            h,
            -grad,
            np.minimum(lo, ik.cap - 1.0e-8),
            np.maximum(hi, np.minimum(lo, ik.cap - 1.0e-8) + 1.0e-8),
        )
        ik.dv.fill(0.0)
        ik.dv[V] = delta
        mj.mj_integratePos(m, y, ik.dv, 1.0)
        mj.mj_kinematics(m, k)
        mj.mj_comPos(m, k)
        eta = max(0.000058, eta * 0.8)
        if it >= 3 and np.max(np.abs(delta)) < 4.0e-5:
            for j, (b, (pos, rot)) in enumerate(
                zip(ik.feet + ik.wrists, feet + wrists)
            ):
                err[j, 0] = pos - k.xpos[b]
                err[j, 1] = R.from_matrix(rot @ k.xmat[b].reshape(3, 3).T).as_rotvec()
            break
    pe, ae = np.linalg.norm(err, axis=2).T
    return y.copy(), dict(
        ankle_error_m=pe[:2],
        ankle_error_rad=ae[:2],
        wrist_error_m=pe[2:],
        wrist_error_rad=ae[2:],
        pelvis_m=y[root : root + 3].copy(),
        com_delta_m=k.subtree_com[ik.root, :2] - center,
        iterations=it,
        tilt_deg=float(np.degrees(np.arccos(np.clip(k.xmat[ik.torso, 8], -1.0, 1.0)))),
    )
