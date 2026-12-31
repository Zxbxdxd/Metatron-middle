"""Default, measured G1 walking references. No actuator or object-state access.

Body and feet describe one goal, regardless of how many swings it needs.
The two wrists are independent. A constraint is supplied by the caller, never
inferred from the task name, the object, a clock or a simulator contact.
Custom five-point programs do not pass through this generator.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from types import MethodType
from types import SimpleNamespace as NS

import numpy as np
from scipy.spatial.transform import Rotation

DT = 0.020
SIDES = ("left", "right")
AHEAD = np.array([3, 8, 15, 24, 35])
GRAPH = "8022fb53f9d73d35ec6f15d92d7d9f8046c30ff7e98a0df35ff38eb42e5b9344"
ENCODER = "4739e880e05b95d6c7d5319bd7f18706d5a51f925ce8b7f45de362a030a62cef"
VERSION = "metatron-fk11-walk/2"


def smooth(u):
    u = np.clip(u, 0.0, 1.0)
    return u**3 * (10.0 + u * (-15.0 + 6.0 * u))


def rz(theta):
    # Newer SciPy requires an explicit single-axis dimension for a series.
    angles = np.asarray(theta)
    return Rotation.from_euler("z", angles[..., None] if angles.ndim else float(angles)).as_matrix()


def heading(t):
    return math.atan2(t[1, 0], t[0, 0])


def axes(x, z):
    x = np.asarray(x, float)
    x /= np.linalg.norm(x)
    z = z - x * (x @ z)
    z /= np.linalg.norm(z)
    return np.column_stack((x, np.cross(z, x), z))


def sides(names):
    if isinstance(names, str):
        names = (names,)
    names = tuple(names)
    if len(names) != len(set(names)) or set(names) - set(SIDES):
        raise ValueError("each occupied side is left or right, at most once")
    return tuple(s for s in SIDES if s in names)


@dataclass
class Reference:
    markers: np.ndarray  # torso, left/right ankle and left/right policy hand marker
    rotations: np.ndarray  # world orientations in the same semantic order
    yaw: np.ndarray
    land: int
    held: tuple
    transfers: int
    mode: str = "walk"

    def __post_init__(self):
        n = len(self.yaw)
        self.held = sides(self.held)
        if (
            self.markers.shape != (n, 5, 3)
            or self.rotations.shape != (n, 5, 3, 3)
            or not 0 < self.land < n
            or self.mode not in ("walk", "push")
            or (self.mode == "push" and self.held != SIDES)
            or not all(np.isfinite(v).all() for v in (self.yaw, self.markers, self.rotations))
        ):
            raise ValueError("invalid measured gait")

    @property
    def n(self):
        return len(self.markers) - 1

    @property
    def free(self):
        return tuple(s for s in SIDES if s not in self.held)

    def window(self, i, floor, shift=None):
        if not 0 <= i <= self.n or not math.isfinite(floor):
            raise ValueError("invalid gait cursor")
        at = np.minimum(self.n, i + AHEAD)
        xyz = self.markers[at].copy()
        if shift is not None:
            xyz[:, :, :2] += np.asarray(shift).reshape(2)
        quat = Rotation.from_matrix(self.rotations[at].reshape(-1, 3, 3)).as_quat().reshape(len(at), 5, 4)
        arms = {s: quat[:, 3 + j].tolist() for j, s in enumerate(SIDES)}
        # Both free and occupied use the exact positions delivered to the graph.
        # Only a loaded wrist can additionally receive a measured arm correction.
        carry = dict(
            headings=self.yaw[at].tolist(),
            foot_rotations=quat[:, 1:3].transpose(1, 0, 2).tolist(),
            hands=[dict(side=s, rotations=arms[s], height_delta_m=0.0) for s in self.held],
            idle_palms={s: arms[s][0] for s in self.free},
            palm_arc={s: arms[s] for s in self.free},
        )
        window = dict(points=xyz, times=AHEAD * DT, height=floor, yaw=self.yaw[i], carry=carry)
        if not self.transfers:
            window["planted_rotations"] = self.rotations[at].copy()
        return window

    def audit(self):
        return dict(
            version=VERSION,
            role=self.mode,
            active=list(self.held),
            free=list(self.free),
            swings=self.transfers,
            ticks=self.n,
            land=self.land,
            vertical_reserve_m=float(self.markers[0, 0, 2] - self.markers[:, 0, 2].min()),
            ankle_excursion_m=np.ptp(self.markers[:, 1:3, 2], axis=0).tolist(),
            graph=GRAPH,
        )


def generate(
    five,
    displacement,
    turn,
    *,
    held=(),
    mount=None,
    shoulders=None,
    edge=None,
    clearance=0.034,
    base_heading=None,
):
    """A coherent preview with alternating feet, one acceleration and one stop.

    Inputs are the starting measured policy frames, world XY displacement and
    relative heading. No motion is issued here. An occupied wrist follows the
    yaw arc at its starting height, without the trunk's roll or vertical bob.
    """
    f = np.asarray(five, dtype=float)
    delta = np.asarray(displacement, dtype=float)
    held = sides(held)
    if (
        f.shape != (5, 4, 4)
        or delta.shape != (2,)
        or not np.isfinite(f).all()
        or not np.isfinite(delta).all()
        or not math.isfinite(turn)
        or not 0.0 < clearance <= 0.08
        or abs(turn) > 2.0 * math.pi + 1e-6
    ):
        raise ValueError("finite measured five points and planar intent required")
    torso_yaw = heading(f[0])
    yaw0 = torso_yaw if base_heading is None else float(base_heading)
    if not math.isfinite(yaw0):
        raise ValueError("invalid odometry heading")
    initial = f[:, :3, 3]
    local = rz(-yaw0)[:2, :2] @ delta
    dist = np.linalg.norm(delta)
    if dist > 8.0:
        raise ValueError("split a long approach at an observed waypoint")
    # One inter-foot advance, with room for the trailing foot. Side motion
    # leads with the outside foot to avoid a crossing step.
    stride = (0.155 if held else 0.19) if local[0] >= 0 else 0.127
    steps = max(
        1, math.ceil(np.linalg.norm(local / [stride, 0.077 if held else 0.09])), math.ceil(abs(turn) / 0.21)
    )
    if dist + abs(turn) < 1.0e-7:
        raise ValueError("a stationary request must use hold")
    # Preserve the signed lateral/turn cadence. Shorten the forward landing
    # for larger translations, with the same net route and final foot yaw.
    soften=np.clip((abs(local[0])-.24)/.32,0.,1.)*max(0.,1.-abs(local[1])/max(.01,abs(local[0])))
    if soften>.25:steps+=1
    step_weights=np.ones(steps)
    if steps>1:step_weights[-1]-=.34*soften
    advance_at=np.cumsum(step_weights)/step_weights.sum()
    delay = 0.68 if held else 0.54
    period = 0.56 if held else 0.48
    swing = period - 0.13
    finish = delay + steps * period + swing
    t = np.arange(1 + math.ceil((finish + 0.70) / DT)) * DT
    anchors = initial[1:3].copy()
    center = anchors[:, :2].mean(0)
    feet = np.broadcast_to(anchors, (len(t), 2, 3)).copy()
    angles = np.zeros((len(t), 2))
    prev = anchors.copy()
    turns = np.zeros(2)
    first = (
        int(local[1] < 0)
        if abs(local[1]) > 0.012
        else int(((anchors[0, :2] - anchors[1, :2]) @ rz(yaw0)[:2, 0]) * np.sign(local[0]) > 0)
    )
    for j in range(steps + 1):
        side = (first + j) % 2
        u = np.clip((t - delay - period * j) / swing, 0.0, 1.0)
        progress = float(advance_at[min(j,steps-1)])
        theta = progress * turn
        dest = anchors[side].copy()
        dest[:2] = center + progress * delta + rz(theta)[:2, :2] @ (anchors[side, :2] - center)
        feet[:, side] += smooth(u)[:, None] * (dest - prev[side])
        feet[:, side, 2] += clearance * (64 * u**3 * (1.0 - u) ** 3)
        angles[:, side] += smooth(u) * (theta - turns[side])
        prev[side], turns[side] = dest, theta
    # Integrate a trapezoidal speed profile instead of stopping at each footfall.
    a = delay - 0.18
    b = finish + .18 - .14*soften
    ramp = min(period, (b - a) * 0.38)
    x = np.clip(t - a, 0.0, b - a)
    u = (
        np.minimum(x, ramp) ** 2 / (2 * ramp)
        + np.maximum(0.0, x - ramp)
        - np.maximum(0.0, x - (b - a - ramp)) ** 2 / (2 * ramp)
    ) / (b - a - ramp)
    u = np.clip(u, 0.0, 1.0)
    # A prior camera sweep may have turned the chest independently of the
    # pelvis. Bring that offset back once without changing the foot goal.
    scan = math.remainder(torso_yaw - yaw0, math.tau)
    yaw = yaw0 + turn * u + scan * (1.0 - smooth(t / max(0.65, abs(scan) / 1.35)))
    arc = rz(turn * u)
    world = rz(yaw)
    markers = np.empty((len(t), 5, 3))
    rotations = np.empty((len(t), 5, 3, 3))
    advance = np.c_[u[:, None] * delta, np.zeros(len(t))]
    markers[:, 0] = initial[0] + advance
    # A single, modest extension reserve per goal. Never a prescribed
    # down-up cycle during individual steps, including lateral transfers.
    reach = math.hypot(dist / steps, 0.12 * turn / steps)
    reserve = min(0.020, reach**2 / 0.98)
    markers[:, 0, 2] -= reserve * smooth(t / delay) * smooth((t[-1] - t) / 0.55)
    rotations[:, 0] = world
    markers[:, 1:3] = feet
    for j in range(2):
        rotations[:, 1 + j] = rz(angles[:, j]) @ f[1 + j, :3, :3]
    foot_difference = np.einsum("nij,nj->ni", rz(-yaw0 - turn * u), feet[:, 1] - feet[:, 0])
    foot_difference[:, :2] -= (rz(-yaw0) @ (anchors[1] - anchors[0]))[:2]
    # Opposite the ipsilateral leg; decay at double support at the destination.
    swing_x = np.clip(0.45 * foot_difference[:, 0], -0.092, 0.092)
    swing_y = np.clip(0.14 * foot_difference[:, 1], -0.025, 0.025)
    swing_x *= smooth((t[-1] - t) / 0.55)
    swing_y *= smooth((t[-1] - t) / 0.55)
    for j, side in enumerate(SIDES):
        slot = 3 + j
        offset = initial[slot] - initial[0]
        if side in held:
            markers[:, slot] = initial[0] + advance + arc @ offset
            rotations[:, slot] = arc @ f[slot, :3, :3]
            continue
        sign = 1.0 - 2.0 * j
        start = rz(-torso_yaw) @ offset
        lateral = 0.245
        if shoulders is not None:
            pivot = rz(-torso_yaw) @ (np.asarray(shoulders[j]) - initial[0])
            lateral = float(np.clip(sign * pivot[1] + 0.112, 0.225, 0.272))
        # A small forward elbow bend clears the hip. Use the actual mount
        # rotation to express an inward palm in policy-marker coordinates.
        rest = np.r_[0.045, sign * lateral, -0.246]
        neutral = axes([0.18, -sign, -0.29], np.array([0.36, 0.0, -1.0]))
        if mount is not None:
            neutral = neutral @ np.asarray(mount[side])[:3, :3]
        origin = rz(-torso_yaw) @ f[slot, :3, :3]
        omega = Rotation.from_matrix(neutral @ origin.T).as_rotvec()
        duration = max(0.62, np.linalg.norm(rest - start) / 0.46, np.linalg.norm(omega) / 3.2)
        blend = smooth(t[:, None] / duration)
        pose = start + blend * (rest - start)
        pose[:, 0] += sign * swing_x
        pose[:, 1] += sign * swing_y
        # An elevated arm over a measured edge must come back before it drops.
        if edge is not None:
            normal = np.asarray(edge["forward"], float)[:2]
            front = np.asarray(edge["front"], float)
            over = (markers[:, 0] + world @ start)[:, :2] - front[:2]
            if np.max(over @ normal) > -0.105 and initial[slot, 2] > front[2] - 0.08:
                pose[:, 0] = start[0] + smooth(1.65 * t / duration) * (rest[0] - start[0]) + sign * swing_x
                pose[:, 2] = start[2] + smooth((t / duration - 0.47) / 0.53) * (rest[2] - start[2])
        markers[:, slot] = markers[:, 0] + np.einsum("nij,nj->ni", world, pose)
        rotations[:, slot] = world @ Rotation.from_rotvec(blend * omega).as_matrix() @ origin
    return Reference(markers, rotations, yaw, round(finish / DT), held, steps + 1)


def encode(policy, window):
    """Use the release's native five-point packet incl. masks and normalizations."""
    if "planted_rotations" in window:
        from .direct_pose import planted
        return planted(policy.inputs, window)
    for name, channel in policy.inputs.items():
        if name.startswith("masked_mimic_"):
            channel.fill(0)
    tt = policy.torch
    tensor = lambda x: tt.as_tensor(x, dtype=tt.float32)
    yaw = float(window["yaw"])
    carry = window["carry"]
    c = NS(
        feedback_steering=None,
        five_count=[5],
        support_mode=[0],
        recovering=[False],
        _clock=lambda: tt.zeros(1),
        hand_slot=[-1],
        wrist_only=[False],
        forward_axis=(1.0, 0.0),
        five_ids=[16, 7, 13, 24, 32],
        body_ids=[16, 13, 7, 24, 32],
        slots=5,
        anchor=16,
        balance_position=[False],
        balance_world=[False],
        five_world=tensor(window["points"][None]),
        five_deadline=tensor(window["times"][None]),
        five_heading=tensor([[0.0, 0.0, math.sin(0.5 * yaw), math.cos(0.5 * yaw)]]),
        body_pos=tt.zeros(1, 33, 3),
        carry=carry,
        config=NS(canvas=NS(style_frames=5)),
        inputs=NS(
            robot=NS(kinematic_info=NS(num_bodies=33)), ground_height=lambda _: tensor([window["height"]])
        ),
    )
    c._motion_packet = MethodType(policy.encoder._motion_packet, c)
    packet = policy.encoder._pack_prompt(c)
    policy._write(packet)
    return packet


def policy_step(policy, robot, prompt):
    """Match metatron_v1_sensor.hpp and the signed 37-input export.

    The torso anchor and pelvis-frame angular rate are different sensors.
    A waist turn must not be reported as pelvis motion. Fill missing state
    history from the first measurement, never from a future or later row.
    """
    policy.prompt(prompt)
    d = robot.data
    m = robot.model
    torso = d.body("robot_1/torso_link")
    pelvis = m.body("robot_1/pelvis").id
    root_dof = int(m.jnt_dofadr[m.body_jntadr[pelvis]])
    sample = dict(
        dof_pos=d.qpos[robot.q].copy(),
        dof_vel=d.qvel[robot.v].copy(),
        anchor_rot=np.roll(torso.xquat, -1),
        root_local_ang_vel=d.qvel[root_dof + 3 : root_dof + 6].copy(),
        raw_actions=policy.previous.copy(),
    )
    x = policy.inputs
    x["noisy_anchor_pos"][0] = torso.xpos
    x["current_action"][0] = sample["raw_actions"]
    history = policy.yesterday
    for key, value in sample.items():
        if key != "raw_actions":
            x["noisy_" + key][0] = value
        slots = x["noisy_historical_" + key][0]
        for j in range(len(slots)):
            slots[j] = history[min(j, len(history) - 1)][key] if history else value
    outputs = ["joint_pos_targets", "stiffness_targets", "damping_targets", "actions"]
    result = policy.graph.run(outputs, x)
    if policy.reference_graph is not None:
        cpu = policy.reference_graph.run(outputs, x)
        policy.max_abs = [float(np.max(abs(i - j))) for i, j in zip(cpu, result)]
        for i, j in zip(cpu, result):
            np.testing.assert_allclose(i, j, atol=0.001, rtol=0.001)
        policy.reference_graph = None
    if not np.isfinite(result).all():
        raise ValueError("nonfinite policy output")
    target, kp, kd, predicted = [a[0] for a in result]
    # Standalone consumers of this encoder submit immediately. Every OneCode
    # controller defers history to the physical actuator receipt in Native.
    if getattr(policy, "defer_history", False):
        if getattr(policy, "uncommitted_sample", None) is not None:
            raise RuntimeError("missing history receipt")
        policy.uncommitted_sample = sample
    else:
        history.appendleft(sample)
        policy.previous = predicted.copy()
    return target, kp, kd
