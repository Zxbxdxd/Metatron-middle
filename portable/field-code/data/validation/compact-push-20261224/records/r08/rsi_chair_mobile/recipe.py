"""Five registered hand phases with a free-space wrist approach."""
import numpy as np
from scipy.spatial.transform import Rotation


def approach_pitch(shoulder, target, forward, up, upper, distal):
    """Forearm elevation for a relaxed wrist on the lower-elbow branch."""
    ray = np.asarray(target) - shoulder
    radius = np.linalg.norm(ray)
    if not np.isfinite(radius) or min(radius, upper, distal) < .01:
        raise ValueError("degenerate reach")
    cosine = (radius**2 + distal**2 - upper**2) / (2. * radius * distal)
    angle = np.arctan2(ray @ up, ray @ forward) + np.arccos(np.clip(cosine, -1., 1.))
    return float(np.clip(angle * .86, 0., .57))


def align_free(sequence, controller, walker, forward, up):
    """Fix the approach before preview. Preserve the original registered
    lower, grasp and secure targets, aperture commands and secure duration.
    """
    span = walker.native.tracking.span
    axis = np.cross(forward, up)
    if abs(np.linalg.norm(axis)-1.) > 1.e-5:
        raise ValueError("non-orthogonal approach frame")
    shoulders = walker.data.xpos[span.pivot].copy()
    for row, duration, dwell, clearance, inward in zip(
            sequence[:2], (2.30, 1.54), (.42, .34), (.028, .009), (.11, .0495)):
        row.update(seconds=duration, settle_s=dwell)
        sides = ("left", "right")
        goals = [controller.waypoint(s, row[s])[0] for s in sides]
        lateral = goals[0][:3,3] - goals[1][:3,3]
        lateral = axis * np.sign(lateral @ axis)
        for j, side in enumerate(("left", "right")):
            spec = row[side]
            goal = goals[j]
            spec["delta_m"] = (np.asarray(spec["delta_m"]) + (1-2*j)*clearance*lateral).tolist()
            end = goal[:3, 3] + np.array(spec["delta_m"])
            fore = span.fore[j] + controller.mount[side][0, 3]
            pitch = approach_pitch(shoulders[j], end, forward, up, span.upper[j], fore)
            # Select the endpoint orientation before interpolation. Rotating
            # the whole incoming segment about its end sweeps the open fingers
            # sideways while the forearm is still near the body.
            spec["xyzw"] = (Rotation.from_rotvec((2*j-1)*inward*np.asarray(up)) *
                            Rotation.from_rotvec(pitch * axis) *
                            Rotation.from_matrix(goal[:3, :3])).as_quat().tolist()
    sequence[2].update(seconds=1.04, settle_s=.24)
    return sequence


def approach(proposals,forward,up):
    image=dict(forward=forward,up=up)
    cfg=proposals["grip_recipe"]
    def step(label,seconds,phase,forward,up,aperture):
        row=dict(label=label,seconds=seconds)
        for side in ("left","right"):
            target=proposals[side]
            offset=[forward*a+up*b for a,b in zip(image["forward"],image["up"])]
            fingers=[a+aperture*(b-a) for a,b in zip(target["open"],target["closed"])]
            row[side]=dict(candidate=target["id"],stage=phase,delta_m=offset,joints_rad=fingers)
        return row
    sequence=[
        step("raise",1.64,"grasp",-cfg["raise_back"],cfg["raise_up"],0.),
        step("over",1.1,"pregrasp",cfg["dx"],cfg["dz"]+.038,0.),
        step("lower",.74,"grasp",cfg["dx"],cfg["dz"]+.009,cfg["portion"]),
        step("grip",.64,"grasp",cfg["dx"],cfg["dz"],1.),
        dict(label="secure",seconds=.36)
    ]
    return sequence
