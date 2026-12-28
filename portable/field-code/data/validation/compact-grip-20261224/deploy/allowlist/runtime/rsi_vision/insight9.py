"""G1 Insight9 optical geometry, shared by simulation, visibility checks and the viewer.

The saved factory intrinsics refer to rectified native pixels. The two optical
frames are mounted upside down. A 180 degree rotation of both image axes gives
the upright OpenCV frame used in the physical perception pipeline.
"""
import hashlib
import json
from pathlib import Path

import numpy as np

PROFILE = Path(__file__).with_name("insight9_20261218.json")
PIN = "ef0d06f612e0cd2c03e2bc0ea8bcbbb6536bf4b36a2ff91d2003e47cee50713a"


def _read():
    raw = PROFILE.read_bytes()
    if hashlib.sha256(raw).hexdigest() != PIN:
        raise ValueError("Insight9 calibration digest mismatch")
    return json.loads(raw)


RIG = _read()
ROTATE = np.diag([-1., -1., 1., 1.])
NEAR_M = RIG["near_m"]  # Clears the static G1 head housing surrounding the optical centre.


def lens(channel="rgb", *, upright=True):
    """Calibrated intrinsics and rigid pose in torso_link, with pixel centres at integers."""
    raw = RIG[channel]
    w, h = raw["size"]
    k = np.array(raw["K"], dtype=float)
    pose = np.array(raw["torso_T_optical"], dtype=float)
    if upright:
        k[0, 2] = w - 1 - k[0, 2]
        k[1, 2] = h - 1 - k[1, 2]
        pose = pose @ ROTATE
    return dict(width=w, height=h, K=k.tolist(), body_T_camera=pose.tolist())


def camera_config(body="robot_1/torso_link"):
    """Complete public binding. Retain the centre ray for aim-only consumers."""
    if body.split("/")[-1] != RIG["parent"]:
        raise ValueError("Insight9 must be attached to the G1 torso_link")
    rgb = lens()
    pose = np.asarray(rgb["body_T_camera"])
    return dict(id=RIG["id"], body=body, profile=RIG["schema"], profile_sha256=PIN,
                calibration_qualified=RIG["calibration_qualified"], near_m=NEAR_M,
                position_m=pose[:3, 3].tolist(), look_at_m=(pose[:3, 3]+pose[:3, 2]).tolist(),
                orientation="upright", **rgb, depth=lens("depth"))


def checked(config):
    """Never silently reinterpret a partial or stale versioned calibration."""
    if config != camera_config(config["body"]):
        raise ValueError("Inconsistent G1 Insight9 camera binding")
    return config


def mounted(lens_config, position, rotation):
    """Apply all three components of the measured body rotation, including roll."""
    rot = np.asarray(rotation, float).reshape(3, 3)
    pos = np.asarray(position, float).reshape(3)
    transform = np.asarray(lens_config["body_T_camera"], float)
    result = np.eye(4)
    result[:3] = rot @ transform[:3]
    result[:3, 3] += pos
    if (not np.isfinite(result).all() or np.linalg.det(result[:3, :3]) <= 0
            or not np.allclose(result[:3, :3].T @ result[:3, :3], np.eye(3), atol=1e-6, rtol=0)):
        raise ValueError("Invalid optical pose")
    return result


def configure_gl(cameras, pose, intrinsics, width, height, near=NEAR_M):
    """Off-axis pinhole frustum. MuJoCo's nonzero frustum_width is a *half* width."""
    k = np.asarray(intrinsics, float)
    fx, fy, cx, cy = k[0, 0], k[1, 1], k[0, 2], k[1, 2]
    for c in cameras:
        c.pos[:] = pose[:3, 3]
        c.forward[:] = pose[:3, 2]
        c.up[:] = -pose[:3, 1]
        c.frustum_near = near
        c.frustum_width = near * width / (2 * fx)
        c.frustum_center = near * ((width - 1) / 2 - cx) / fx
        c.frustum_top = near * (cy + .5) / fy
        c.frustum_bottom = -near * (height - cy - .5) / fy


class Registration:
    """Left optical Z to upright RGB optical Z. No fill or use of object poses."""
    def __init__(self, config):
        self.rgb = checked(config)
        left = config["depth"]
        self.left_shape = left["height"], left["width"]
        self.shape = config["height"], config["width"]
        k = np.asarray(left["K"])
        self.transform = np.linalg.inv(config["body_T_camera"]) @ left["body_T_camera"]
        # Cache the projected rays. Only the 3-D translation depends on depth
        # after homogeneous division. The third component is optical Z.
        v, u = np.indices(self.left_shape)
        rays = np.stack(((u - k[0, 2]) / k[0, 0], (v - k[1, 2]) / k[1, 1],
                         np.ones_like(u))).reshape(3, -1)
        p = config["K"] @ self.transform[:3]
        self.rays = p[:, :3] @ rays
        self.translation = p[:, 3, None]

    def align(self, depth, *, own=None):
        if depth.shape != self.left_shape or (own is not None and own.shape != depth.shape):
            raise ValueError("Left/depth image shape differs from calibration")
        d = depth.reshape(-1)
        valid = np.isfinite(d) & (d > 0)
        uvz = self.rays * np.where(valid, d, 0.) + self.translation
        valid &= uvz[2] > 0
        x, y = np.rint(uvz[:2] / np.where(valid, uvz[2], 1.)).astype(np.int64)
        h, w = self.shape
        valid &= (x >= 0) & (x < w) & (y >= 0) & (y < h)
        target = y[valid] * w + x[valid]
        z = uvz[2, valid].astype(np.float32)
        aligned = np.full(h * w, np.inf, dtype=np.float32)
        np.minimum.at(aligned, target, z)
        mask = None
        if own is not None:
            mask = np.zeros(h * w, bool)
            mask[target[own.ravel()[valid] & (z == aligned[target])]] = True
            mask = mask.reshape(self.shape)
        aligned[~np.isfinite(aligned)] = 0.
        return aligned.reshape(self.shape), mask
