"""R1 direct-pose encoding for the 37-input policy, including both hand mounts.

The NumPy encoder below is shared semantically with the frozen bare G1 R1
module. A loaded or walking session never imports its controller or model.
"""
import numpy as np
from scipy.spatial.transform import Rotation as Rot
from .metatron_walk import AHEAD, DT, SIDES

SLOTS = [16, 7, 13, 24, 32]
LOOK = DT * AHEAD


def encode(x, xyz, r):
    """37-input direct-pose reference. xyz includes the two virtual hand markers."""
    z = {k[13:]: a[0] for k, a in x.items() if k.startswith("masked_mimic_")}
    z["anchor_rotation_mask"][:, 0] = True
    z["anchor_translation_mask"][:] = True
    z["velocity_command_mask"][:] = True
    z["style_condition_masks"][:, :6] = z["style_condition_masks"][:, -1] = True
    z["style_frame_masks"][:] = True
    floor = xyz[0, 1:3, 2].min()
    quat = Rot.from_matrix(r.reshape(-1, 3, 3)).as_quat().reshape(5, 5, 4)
    for prefix in ("", "local_"):
        z[prefix+"target_bodies_masks"][:] = True
        z[prefix+"target_poses_masks"][:] = True
        z[prefix+"time_offsets"][:] = LOOK
        p, q = z[prefix+"ref_pos"], z[prefix+"ref_rot"]
        p[:, :, 2], q[:, :, 3] = floor, 1.
        p[:, SLOTS], q[:, SLOTS] = xyz, quat
    order = [0, 2, 1]  # native style stream: anchor, right ankle, left ankle
    yaw = np.arctan2(r[0, 0, 1, 0], r[0, 0, 0, 0])
    inv = Rot.from_euler("z", -yaw).as_matrix()
    local = inv @ r[0, order]
    a = z["style_pose_samples"].reshape(5, 5, 9)
    a[:, :3, :3] = (xyz[0, order] - [*xyz[0, 0, :2], floor]) @ inv.T
    a[:, :3, 3:6], a[:, :3, 6:] = local[:, :, 0], local[:, :, 2]


def planted(inputs, window):
    # A preceding gait has different masks, velocities and padding. Clear
    # just the prompt channels, never the proprioception or action history.
    for name, channel in inputs.items():
        if name.startswith("masked_mimic_"):
            channel.fill(0)
    r = window["planted_rotations"].copy()
    xyz = window["points"]
    carry = window["carry"]
    if window.get("precision"):
        for j, side in enumerate(SIDES):
            r[:, j + 3] = Rot.from_quat(carry["palm_arc"][side]).as_matrix()
        pitch, roll = window.get("upright_cue", (0., 0.))
        yaw = np.arctan2(r[:, 0, 1, 0], r[:, 0, 0, 0])
        r[:, 0] = (Rot.from_euler("z", (np.asarray(carry["headings"]) - yaw)[:, None]).as_matrix()
                   @ r[:, 0] @ Rot.from_euler("YX", [window.get("support_pitch", 0.) + pitch, roll]).as_matrix())
    if not np.isfinite(xyz).all() or not np.isfinite(r).all():
        raise ValueError("nonfinite five-point window")
    encode(inputs, xyz, r)
