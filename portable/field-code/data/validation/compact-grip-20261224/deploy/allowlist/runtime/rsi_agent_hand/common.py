"""Strict transport types and right-handed metre, radian and XYZW conventions."""
import hashlib
import json
import math
import os
from pathlib import Path
import tempfile

import numpy as np
from scipy.spatial.transform import Rotation

from . import SIDES


class Rejection(ValueError):
    """Recoverable, classified preflight failure. Never implies physical success."""

    def __init__(self, status: str, reason: str, **detail):
        self.status, self.reason, self.detail = status, reason, detail
        super().__init__(f"{status}: {reason}")

    def receipt(self, **progress):
        return dict(completed=False, status=self.status, reason=self.reason,
                    recoverable=self.status not in ("source_mismatch", "result_unknown"),
                    candidates=[], physics_advanced=False, detail=self.detail, **progress)


def require(ok, reason, status="invalid_request", **detail):
    if not ok:
        raise Rejection(status, reason, **detail)


def canonical(value):
    try:
        return json.dumps(value, sort_keys=True, allow_nan=False,
                          separators=(",", ":")).encode("utf-8")
    except (ValueError, TypeError, OverflowError) as exc:
        raise Rejection("invalid_request", "strict_finite_JSON_required") from exc


def digest(value):
    return hashlib.sha256(canonical(value)).hexdigest()


def file_hash(path):
    state = hashlib.sha256()
    with Path(path).open("rb") as file:
        for chunk in iter(lambda: file.read(1 << 20), b""):
            state.update(chunk)
    return state.hexdigest()


def is_hash(s):
    return isinstance(s, str) and len(s) == 64 and set(s) <= set("0123456789abcdef")


def seal(path, payload):
    """Write once, including under concurrent writers. Never replace an archive."""
    path = Path(path)
    path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as tmp:
        name = Path(tmp.name)
        try:
            tmp.write(payload)
            tmp.flush()
            os.fsync(tmp.fileno())
            try:
                os.link(name, path)
            except FileExistsError:
                require(not path.is_symlink() and path.read_bytes() == payload,
                        "archive_collision", "source_mismatch")
        finally:
            name.unlink(missing_ok=True)


def scalar(x, name, lower=-math.inf, upper=math.inf):
    require(type(x) in (float, int) and math.isfinite(x) and lower <= x <= upper,
            name, lower=lower if math.isfinite(lower) else None,
            upper=upper if math.isfinite(upper) else None)
    return float(x)


def vector(x, n=3, name="xyz"):
    a = np.asarray(x)
    require(a.shape == (n,) and a.dtype.kind in "fiu" and np.all(np.isfinite(a)), name)
    require(not isinstance(x, (list, tuple)) or all(type(v) is not bool for v in x), name)
    return a.astype(float)


def unit(a):
    a = np.asarray(a, float)
    return a / np.maximum(np.linalg.norm(a, axis=-1, keepdims=True), 1.e-12)


def axis(x):
    a = vector(x)
    require(abs(np.linalg.norm(a) - 1) <= 1.e-4, "expected_unit_direction")
    return unit(a)


def rigid(t):
    a = np.asarray(t)
    require(a.shape==(4,4) and a.dtype.kind in "fiu" and np.all(np.isfinite(a))
            and np.allclose(a[3], (0,0,0,1), atol=1.e-8,rtol=0)
            and np.allclose(a[:3,:3].T @ a[:3,:3], np.eye(3), atol=1.e-5, rtol=0)
            and np.linalg.det(a[:3,:3]) > 0, "SE3_required")
    return a.astype(float)


def tf(x, r):
    t = np.eye(4)
    t[:3,:3], t[:3,3] = r, x
    return t


def transform(x, xyzw):
    q = vector(xyzw, 4, "quaternion_xyzw")
    require(abs(np.linalg.norm(q)-1) <= 1.e-5, "unit_quaternion_xyzw")
    return tf(vector(x), Rotation.from_quat(q).as_matrix())


def frame(point):
    return transform(point["position_in_object_m"],point["orientation_in_object_xyzw"])


def mount(config, side):
    require(side in SIDES, "hand_side")
    spec = config[side]
    require(spec["hand_prefix"] == f"revo2_{side}/", "hand_mount_side")
    return transform(spec["position_m"], np.roll(vector(spec["quaternion_wxyz"],4), -1))


def compose(world_object, point, wrist_hand):
    hand = rigid(world_object) @ frame(point)
    return hand, hand @ np.linalg.inv(rigid(wrist_hand))


def interpolate(a, b, t):
    dr = Rotation.from_matrix(a[:3,:3].T @ b[:3,:3]).as_rotvec()
    return tf((1-t)*a[:3,3]+t*b[:3,3], a[:3,:3] @ Rotation.from_rotvec(t*dr).as_matrix())


def rotation_distance(a,b):
    return float(Rotation.from_matrix(a[:3,:3].T @ b[:3,:3]).magnitude())
