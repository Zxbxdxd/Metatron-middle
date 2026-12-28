"""Sensor and motor adapters for the simulation-only native G1 graph.

No physical advancement here. The calling plant owns integration, finger
servos, the 20 degree interlock, the entire action history and the judge.
"""

from __future__ import annotations

import importlib.util
import os
import sys
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from .io import read, sha
from .metatron_walk import ENCODER, GRAPH, SIDES, encode, generate, heading

BASE_SHA = "2f4fadb579abbceaa23f7ae398ad94ff548d4543330ffae5e76ef4714de26024"
META_SHA = "7c882e56e2238830ed11dd0bea254c8c1c72251776c3e64c8363065391876f82"
EXT = Path("data/validation/demos1216-20261217/v12/worker/source/extensions")


def release(pool=None):
    if pool is None:
        root = Path(__file__).resolve().parents[2]
        bundle = root / "data/validation/real-time-observations-20261218/cup"
        graph = root / "data/hardware/put_cup-20261217/metatron/one-code-v3/assets/unified_pipeline.onnx"
        extensions = root / EXT
        proto = (
            root
            / "data/hardware/put_cup-20261217/packages/RSI-G1-PaperCup-Flow-v2-20261216-Full/reference/dependencies/ProtoMotions"
        )
        extra = ()
    else:
        from .gpu0_bridge import local_base

        root = local_base(pool)
        bundle = root / "cup"
        graph = bundle / "assets/unified_pipeline.onnx"
        extensions = root / "assets" / EXT
        lib = root.parents[1] / "metatron-v1-13de0cc"
        proto = lib / "ProtoMotions"
        extra = (lib / "venv/lib/python3.10/site-packages",)
    return bundle / "robot", graph, extensions, proto, extra


def verify_release(pool=None):
    robot, graph, ext, proto, _ = release(pool)
    paths = {
        robot / "base.py": BASE_SHA,
        graph: GRAPH,
        robot / "robot37.json": META_SHA,
        ext / "rsi_metatron/five_point.py": ENCODER,
    }
    for path, expected in paths.items():
        if sha(path) != expected:
            raise RuntimeError("unexpected walking dependency " + path.name)
    if not (proto / "protomotions/envs/control/masked_mimic_tasks/goals.py").is_file():
        raise RuntimeError("missing release prompt encoder")
    return {p.name: h for p, h in paths.items()}


def _module(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def policy_from_release(pool=None, *, diagnostic_cpu=False):
    """The original 37-input policy, in a private worker only. No fallback."""
    robot, graph, ext, proto, extra = release(pool)
    verify_release(pool)
    # The original robot module adds its manipulation package to sys.path.
    # Do not switch the B74 namespace or any other controller binding.
    saved = list(sys.path)
    try:
        base = _module(robot / "base.py", "_onecode_g1_policy")
        sys.path[:] = saved
        sys.path[:0] = [str(proto), str(ext)]
        if pool is not None:
            sys.path.insert(0, str(robot.parent / "cache/gpuort"))
        sys.path.extend(map(str, extra))
        encoder = _module(ext / "rsi_metatron/five_point.py", "_onecode_native_packet")
        base.FULL = graph.parent.parent

        class Policy(base.Policy):
            def forward(self, b, ref):
                from .metatron_walk import policy_step

                return policy_step(self, b, ref)

            def prompt(self, ref, *, reuse=True):
                return encode(self, ref)

        # The caller selects the same GPU used for physics, or a CPU-only
        # process for the local projected worker. Never silently move GPUs.
        old = os.environ.get("USE_GPU")
        try:
            os.environ["USE_GPU"] = "1" if pool is not None and not diagnostic_cpu else "0"
            policy = Policy(accelerate=False)
        finally:
            if old is not None:
                os.environ["USE_GPU"] = old
            else:
                os.environ.pop("USE_GPU", None)
        policy.encoder = encoder.FivePointControl
        if len(policy.inputs) != 37:
            raise RuntimeError("incorrect policy input specification")
        return policy, read(robot / "robot37.json")
    finally:
        sys.path[:] = saved


def matrix(data, body):
    out = np.eye(4)
    out[:3, :3] = data.xmat[body].reshape(3, 3)
    out[:3, 3] = data.xpos[body]
    return out


class MotorPacket:
    """One source of body PD effort for the entire 20 ms control sample."""

    def __init__(self, parent, target, kp, kd, feed):
        self.parent = parent
        self.a, self.q, self.v = parent.a, parent.q, parent.v
        if np.any(feed):
            raise ValueError("feedforward torque is not a Metatron action")
        self.ref, self.kp, self.kd = target, kp, kd
        if (
            any(np.shape(x) != (29,) or not np.isfinite(x).all() for x in (target, kp, kd, feed))
            or np.any(kp <= 0)
            or np.any(kd < 0)
            or np.any(parent.gear == 0) or not np.isfinite(parent.gear).all()
        ):
            raise ValueError("invalid native motion output")

    def update(self, q):
        # Host.command / Actuated.tick must pass the exact packet target,
        # never a second position reference or another support controller.
        if not np.allclose(q[self.q], self.ref, rtol=0, atol=1e-8):
            raise RuntimeError("conflicting body reference")

    def effort(self):
        e = self.parent
        torque = self.kp * (self.ref - e.d.qpos[self.q]) - self.kd * e.d.qvel[self.v]
        return np.clip(torque / e.gear, *e.band.T)


class Walker:
    """The graph sees only encoders, torso IMU and the delayed root estimate."""

    def __init__(self, m, effort, pool=None, *, runtime=None):
        import mujoco as mj

        self.model = m
        self.e = effort
        self.q, self.v = effort.q, effort.v
        self.data = mj.MjData(m)
        self.policy, self.cfg = runtime if runtime is not None else policy_from_release(pool)
        joints = m.actuator_trnid[effort.a, 0]
        if [m.joint(i).name.rsplit("/", 1)[-1] for i in joints] != self.cfg["joint_names"]:
            raise RuntimeError("Metatron actuator order mismatch")
        self.limits = m.jnt_range[joints].T

        def body(name):
            return m.body("robot_1/" + name).id

        self.base = body("pelvis")
        self.torso = body("torso_link")
        self.rq = int(m.jnt_qposadr[m.body_jntadr[self.base]])
        self.feet = [body(s + "_ankle_roll_link") for s in SIDES]
        self.wrists = [body(s + "_wrist_yaw_link") for s in SIDES]
        self.shoulders = [body(s + "_shoulder_pitch_link") for s in SIDES]
        self.palms = [body("revo2_" + s + "/" + s + "_hand_base_link") for s in SIDES]
        robot = m.body_rootid[m.jnt_bodyid] == self.base
        self.channels = np.concatenate(
            [
                np.arange(
                    m.jnt_qposadr[j],
                    m.jnt_qposadr[j] + (7 if m.jnt_type[j] == mj.mjtJoint.mjJNT_FREE else 1),
                )
                for j in np.flatnonzero(robot)
            ]
        )
        self.marker = np.eye(4)
        self.marker[0, 3] = 0.120  # signed G1 policy hand marker in its wrist frame
        self.arm_indices = [
            np.flatnonzero(
                [
                    name.startswith(s + "_")
                    and not any(name.startswith(s + "_" + joint) for joint in ("hip", "knee", "ankle"))
                    for name in self.cfg["joint_names"]
                ]
            )
            for s in SIDES
        ]
        if any(len(rows) != 7 for rows in self.arm_indices):
            raise ValueError("unknown G1 arm layout")
        self.native = None

    def sense(self, q, velocity, t, *, device=None):
        import mujoco as mj

        m, d = self.model, self.data
        d.time = float(t)
        # No workpiece joint, root or velocity may be fed to this projection.
        d.qpos[self.channels] = q[self.channels]
        d.qvel[self.e.coordinates] = velocity[self.e.coordinates]
        if device is not None:
            # The graph's torso orientation and angular rate must describe
            # the same instant. Keep the old odometry as the only absolute
            # measurement. Propagate it with encoder/FK and gyro increments.
            from .balance import propagate_root

            pose = propagate_root(self, device, t)
            d.qpos[self.rq : self.rq + 3] = pose[:3, 3]
            d.qpos[self.rq + 3 : self.rq + 7] = np.roll(Rotation.from_matrix(pose[:3, :3]).as_quat(), 1)
        mj.mj_kinematics(m, d)
        mj.mj_comPos(m, d)
        mj.mj_comVel(m, d)
        return d

    def measured(self):
        d = self.data
        poses = [matrix(d, i) for i in [self.torso, *self.feet]]
        markers = [matrix(d, i) @ self.marker for i in self.wrists]
        mounts = {s: np.linalg.inv(matrix(d, b)) @ v for s, b, v in zip(SIDES, self.palms, markers)}
        return np.array([*poses, *markers]), mounts, d.xpos[self.shoulders].copy()

    def plan(self, xy, turn, held, *, edge=None):
        five, mounts, shoulders = self.measured()
        return generate(
            five,
            xy,
            turn,
            held=held,
            mount=mounts,
            shoulders=shoulders,
            edge=edge,
            base_heading=heading(matrix(self.data, self.base)),
        )

    def preview(self):
        """Freeze FK while the time pump continues running policy and physics."""
        import copy
        view = copy.copy(self)
        view.data = copy.copy(self.data)
        view.policy = None
        view.native = None
        return view

    def bind_native(self, log, *, require_cuda=True):
        from .minimal import Native
        if self.native is not None or self.policy is None:
            raise RuntimeError("cannot replace body owner or bind a planning copy")
        five, self.mounts, _ = self.measured()
        self.native = Native(self, self.cfg, log, five, self.floor_z(), require_cuda=require_cuda)
        return self.native

    def floor_z(self):
        # Use only the robot's own collision soles at the measured start.
        m, d = self.model, self.data
        g = np.flatnonzero(np.isin(m.geom_bodyid, self.feet) & (m.geom_contype != 0))
        if not len(g):
            raise ValueError("no identifiable sole geometry")
        import mujoco as mj

        heights = []
        for idx in g:
            b = m.geom_bodyid[idx]
            z = d.xmat[b].reshape(3, 3)[2]
            position = d.xpos[b, 2] + z @ m.geom_pos[idx]
            if m.geom_type[idx] == mj.mjtGeom.mjGEOM_SPHERE:
                extent = m.geom_size[idx, 0]
            elif m.geom_type[idx] == mj.mjtGeom.mjGEOM_CAPSULE:
                axis = Rotation.from_quat(np.roll(m.geom_quat[idx], -1)).as_matrix()[:, 2]
                extent = m.geom_size[idx, 0] + abs(z @ axis) * m.geom_size[idx, 1]
            else:
                continue
            heights.append(position - extent)
        if not heights:
            raise ValueError("unrecognized G1 sole geometry")
        return float(min(heights))
