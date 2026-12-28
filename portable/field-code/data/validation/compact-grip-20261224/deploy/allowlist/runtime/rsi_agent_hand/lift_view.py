"""Field of view at a planned lift, from camera calibration and registered geometry only.

A projected outline is advisory. It cannot establish identity, support,
current visibility through other objects, contact, or a path authorization.
"""

import hashlib
import json
import re
from pathlib import Path

import numpy as np

from .common import rigid
from .geometry import Surface
from .support_query import bound_file

RULE = "lift-camera-outline/1"


def _unit(vector):
    length = float(np.linalg.norm(vector))
    if not np.isfinite(length) or length < 1e-7:
        raise ValueError("degenerate camera")
    return vector / length


def mounted(config, position, rotation):
    """Match the world-level horizon of the calibrated RGBDCamera."""
    rot = np.asarray(rotation, dtype=float).reshape(3, 3)
    body = np.asarray(position, dtype=float).reshape(3)
    origin = np.asarray(config["position_m"], dtype=float).reshape(3)
    look = np.asarray(config["look_at_m"], dtype=float).reshape(3)
    if not (
        np.isfinite(body).all()
        and np.isfinite(origin).all()
        and np.allclose(rot.T @ rot, np.eye(3), atol=1e-6, rtol=0.0)
        and np.linalg.det(rot) > 0.0
    ):
        raise ValueError("bad mount")
    front = _unit(rot @ (look - origin))
    right = _unit(np.cross(front, [0.0, 0.0, 1.0]))
    down = _unit(np.cross(front, right))
    pose = np.eye(4)
    pose[:3, :3] = np.stack([right, down, front], axis=1)
    pose[:3, 3] = body + rot @ origin
    return pose


def outline(points, camera, pose):
    """Signed distance to image edges. No extrapolation through the focal plane."""
    k = np.asarray(camera["K"], dtype=float)
    w, h = camera["width"], camera["height"]
    if (
        type(w) is not int
        or type(h) is not int
        or min(w, h) < 2
        or k.shape != (3, 3)
        or not np.isfinite(k).all()
        or min(k[0, 0], k[1, 1]) <= 0
        or not np.array_equal(k[2], [0, 0, 1])
        or min(k[0, 2], k[1, 2]) < 0
        or k[0, 2] >= w
        or k[1, 2] >= h
    ):
        raise ValueError("intrinsics")
    t = rigid(np.asarray(pose).tolist())
    x = np.asarray(points, dtype=float)
    if x.ndim != 2 or x.shape[1] != 3 or not len(x) or not np.isfinite(x).all():
        raise ValueError("points")
    local = (x - t[:3, 3]) @ t[:3, :3]
    z = local[:, 2]
    if min(z) <= 0.0:
        return {
            "status": "outside" if max(z) <= 0.0 else "unknown",
            "reason": "behind_camera" if max(z) <= 0.0 else "intersects_camera_plane",
        }
    uv = (local @ k.T)[:, :2] / z[:, None]
    if not np.isfinite(uv).all():
        raise ValueError("projection")
    x0, y0 = uv.min(0)
    x1, y1 = uv.max(0)
    borders = np.array([x0, y0, w - 1 - x1, h - 1 - y1])
    status = "inside" if borders.min() >= 0 else "cropped"
    if x1 < 0 or y1 < 0 or x0 > w - 1 or y0 > h - 1:
        status = "outside"
    return {
        "status": status,
        "margin_px": float(borders.min()),
        "nearest_edge": ("left", "top", "right", "bottom")[int(np.argmin(borders))],
        "bounds_xyxy_px": [float(v) for v in (x0, y0, x1, y1)],
    }


def _neighbor(session, key, current, config, mount):
    from rsi_vision.identity import verified_pose

    tok = current["observation_id"]
    fid = current["frame_id"]
    if (
        current.get("source") != "sam3_wapr_rgbd"
        or not all(
            type(t) is str and re.fullmatch("[0-9a-f]{32}", t) for t in (tok, fid)
        )
        or not verified_pose(current, key, tok)
    ):
        raise ValueError("registration")
    if key in (getattr(session, "disturbed_visual_objects", {}) or {}):
        raise ValueError("disturbed")
    record = session.visual_frames[fid]
    root = Path(session.output).resolve() / "vision"
    if (
        root.is_symlink()
        or Path(record["directory"]).resolve() != root / fid
        or Path(current["artifact_directory"]).resolve() != root / tok
    ):
        raise ValueError("frame")
    path = bound_file(root, fid, "camera.json")
    raw = path.read_bytes()
    cam = json.loads(raw)
    timestamp = cam["time_s"]
    age = float(session.data.time) - timestamp
    if (
        not np.isfinite(age)
        or age < 0
        or record["time_s"] != timestamp
        or current["time_s"] != timestamp
        or not config.get("id")
        or cam["camera_id"] != config["id"]
        or cam["extrinsics_source"] != "calibrated_mount_and_robot_proprioception"
        or any(cam[k] != config[k] for k in ("width", "height"))
    ):
        raise ValueError("camera")
    cad = Path(session.runtime_directory).resolve() / "registered"
    if cad.is_symlink():
        raise ValueError("cad")
    surface = Surface.read(
        bound_file(cad, key, "shape.obj"), current["identity"]["mesh_sha256"]
    )
    w = rigid(current["world_T_object"])
    result = outline(surface.vertices @ w[:3, :3].T + w[:3, 3], cam, mount)
    pin = hashlib.sha256(raw).hexdigest()
    if path.read_bytes() != raw:
        raise ValueError("changed")
    return {
        **result,
        "observation_id": tok,
        "frame_id": fid,
        "camera_sha256": pin,
        "mesh_sha256": surface.sha,
        "source_age_at_preview_s": age,
    }


def predict(session, data):
    """Input data is the separate planner at its final predicted lift sample."""
    answer = {
        "schema": RULE,
        "status": "unknown",
        "neighbors": {},
        "measured_visibility": None,
        "authorizes_motion": False,
        "requires_new_localization": True,
        "assumptions": ["static_registered_geometry", "estimated_robot_posture"],
        "unchecked": ["occlusion", "segmentation", "support", "camera_tracking_error"],
    }
    conf = (getattr(session, "vision_config", None) or {}).get("camera") or {}
    body = conf.get("body")
    if not isinstance(body, str) or not body.startswith("robot_1/"):
        return answer
    try:
        part = data.body(body)
        mount = mounted(conf, part.xpos, part.xmat)
    except (TypeError, ValueError, KeyError):
        return answer
    for key, current in sorted(
        (getattr(session, "visual_objects", None) or {}).items()
    ):
        if key == session.manipulation_id or not re.fullmatch(
            "[a-zA-Z0-9_]{1,96}", key
        ):
            continue
        try:
            answer["neighbors"][key] = _neighbor(session, key, current, conf, mount)
        except (
            AttributeError,
            KeyError,
            OSError,
            TypeError,
            ValueError,
            IndexError,
            OverflowError,
        ):
            answer["neighbors"][key] = {
                "status": "unknown",
                "reason": "unverified_view_or_geometry",
            }
    if any(x["status"] != "unknown" for x in answer["neighbors"].values()):
        answer["status"] = "estimated"
    return answer
