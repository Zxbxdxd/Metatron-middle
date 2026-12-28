"""Time-aligned proprioception and a single paired Insight9 exposure.

History is private to the simulated device. No poses, past frames or unknown
error parameters are made available to the program from this buffer.
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass

import numpy as np
from scipy.spatial.transform import Rotation


def ns(data):
    return round(float(data.time) * 1e9)


def pose(q):
    t = np.eye(4)
    t[:3, :3] = Rotation.from_quat(np.roll(q[3:7], -1)).as_matrix()
    t[:3, 3] = q[:3]
    return t


def root_pose(a, b, u):
    # Interpolate one timestamp on SE(3). Never average image detections.
    t = a.copy()
    t[:3, 3] += u * (b[:3, 3] - a[:3, 3])
    arc = Rotation.from_matrix(b[:3, :3] @ a[:3, :3].T)
    t[:3, :3] = Rotation.from_rotvec(u * arc.as_rotvec()).as_matrix() @ a[:3, :3]
    return t


@dataclass(frozen=True)
class Sample:
    time: int
    q: np.ndarray
    v: np.ndarray


class Device:
    def __init__(self, episode, root_index, state):
        self.episode = episode
        self.sl = slice(int(root_index), int(root_index) + 7)
        self.samples = deque()
        self.push(state)
        self.initial = self.samples[0].time
        self.age_ns = episode.age_ns

    def push(self, state):
        now = ns(state)
        if self.samples and now <= self.samples[-1].time:
            raise RuntimeError("duplicate or decreasing sensor clock")
        self.samples.append(Sample(now, state.qpos.copy(), state.qvel.copy()))
        while len(self.samples) > 2 and self.samples[1].time < now - 200_000_000:
            self.samples.popleft()

    def bracket(self, at):
        if at < self.initial:
            at = self.initial  # no pre-start motion
        if not self.samples[0].time <= at <= self.samples[-1].time:
            raise ValueError("late or future sample")
        a = self.samples[0]
        for b in self.samples:
            if b.time == at:
                return b, b, 0.
            if b.time > at:
                return a, b, (at - a.time) / (b.time - a.time)
            a = b
        raise ValueError("clock gap")

    def odom(self, at=None):
        when = self.samples[-1].time if at is None else at
        if when > self.samples[-1].time:
            raise ValueError("future observation")
        a, b, u = self.bracket(when - self.age_ns)
        return root_pose(pose(a.q[self.sl]), pose(b.q[self.sl]), u)

    def transform(self, sample):
        return self.odom(sample.time) @ np.linalg.inv(pose(sample.q[self.sl]))

    def feedback(self, obs):
        sample = self.samples[-1]
        root = self.odom(sample.time)
        return dict(obs, root=root[:3, 3].copy(),
                    root_xyzw=Rotation.from_matrix(root[:3, :3]).as_quat(),
                    odometry_time_s=max(self.initial, sample.time - self.age_ns) / 1e9)

    def records(self, obs):
        # Current joints and IMU remain current. Change the floating origin
        # once, for the whole robot, including the hand and foot transforms.
        sample = self.samples[-1]
        delta = self.transform(sample)
        def point(x):
            return delta[:3, :3] @ x + delta[:3, 3]
        return dict(obs, base=delta @ obs["base"], soles=[delta @ f for f in obs["soles"]],
                    palms={s: delta @ p for s, p in obs["palms"].items()},
                    shoulders={s: point(p) for s, p in obs["shoulders"].items()},
                    com=point(obs["com"]),
                    odometry_time_s=max(self.initial, sample.time - self.age_ns) / 1e9)

    def image_at(self, mj, m, at):
        a, b, u = self.bracket(at)
        q = a.q.copy()
        if u:
            tangent = np.empty(m.nv)
            mj.mj_differentiatePos(m, tangent, 1., a.q, b.q)
            mj.mj_integratePos(m, q, tangent, u)
        return Sample(max(self.initial, at), q, a.v + u * (b.v - a.v))

    def pair(self, mj, model, index):
        end = self.samples[-1].time
        skew = self.episode.skew_ns(index)
        rgb = self.image_at(mj, model, end + min(0, skew))
        left = self.image_at(mj, model, end - max(0, skew))
        if rgb.time - left.time != skew:
            raise RuntimeError("no complete pair yet")
        return Pair(rgb, left, self.transform(rgb), max(self.initial, rgb.time - self.age_ns))


@dataclass(frozen=True)
class Pair:
    rgb: Sample
    left: Sample
    delta: np.ndarray
    odom_time: int

    def times(self):
        return dict(rgb_ns=self.rgb.time, depth_ns=self.left.time, odometry_ns=self.odom_time,
                    raw_rgb_minus_depth_ns=self.rgb.time-self.left.time)


def optical_change(config, rotation):
    mount = np.array(config['body_T_camera'])
    turn = np.eye(4)
    turn[:3, :3] = Rotation.from_euler("xyz", rotation, degrees=True).as_matrix()
    return mount @ turn @ np.linalg.inv(mount)


class Camera:
    def __init__(self, mj, model, rgbd, config, pin, episode, hand_bodies):
        if config['profile_sha256'] != pin or config['calibration_qualified'] is not False:
            raise ValueError("unexpected camera binding")
        change = optical_change(config, episode.rotation)
        self.model, self.mj, self.pin = model, mj, pin
        self.hands = dict(hand_bodies)
        from .alignment import wrist_surfaces
        self.surfaces = wrist_surfaces(model)

        class Rig(rgbd):
            def _mount(rig, data, renderer, lens):
                # Registration assumes the nominal two-lens rig mounted on
                # the estimated torso at RGB time. Rendering alone has access
                # to the actual transform and each shutter's acquisition time.
                b = data.body(config["body"])
                nominal = rig.delta @ rig.rig.mounted(lens, b.xpos, b.xmat)
                physical = rig.left_frame if renderer is rig.left else data
                b = physical.body(config["body"])
                altered = dict(lens, body_T_camera=change @ np.array(lens["body_T_camera"]))
                actual = rig.rig.mounted(altered, b.xpos, b.xmat)
                renderer.update_scene(physical, scene_option=rig.option)
                rig.rig.configure_gl(renderer.scene.camera, actual, lens["K"], lens["width"], lens["height"])
                return nominal

        self.rig = Rig(model, config)

    def _frame(self, sample):
        # Detached scratch data, never a second writer to the active world.
        data = self.mj.MjData(self.model)
        data.time = sample.time / 1e9
        data.qpos[:] = sample.q
        data.qvel[:] = sample.v
        self.mj.mj_forward(self.model, data)
        return data

    def capture(self, pair):
        rgb = self._frame(pair.rgb)
        self.rig.left_frame = self._frame(pair.left)
        self.rig.delta = pair.delta
        try:
            pixels, z, _, cal = self.rig.arrays(rgb, robot_depth=False)
        finally:
            self.rig.left_frame = None
        if (cal['profile_sha256'] != self.pin or abs(cal['time_s'] - rgb.time) > 1e-8 or
                pixels.shape != (1920, 1088, 3) or z.shape != pixels.shape[:2]):
            raise RuntimeError("unbound or cropped RGB-D")
        palms = {}
        for s, idx in self.hands.items():
            value = np.eye(4)
            value[:3, :3] = rgb.xmat[idx].reshape(3, 3)
            value[:3, 3] = rgb.xpos[idx]
            palms[s] = pair.delta @ value
        from .alignment import register
        shells = []
        for ix, local in self.surfaces:
            world = local @ rgb.geom_xmat[ix].reshape(3,3).T+rgb.geom_xpos[ix]
            shells.append(world @ pair.delta[:3,:3].T+pair.delta[:3,3])
        # Reproject with measured odometry at exposure, not a target transform.
        if getattr(self,'retain_robot_surface',False):
            self.visible_housing_candidates=shells
        info=register(cal,z,shells,mount=getattr(self,'mount',None))
        if info["single_exposure_alignment"]["calibrated"] and not hasattr(self,'mount'):
            nominal=np.asarray(cal["world_T_camera"])[:3,:3]
            self.mount=nominal.T@np.asarray(info["world_T_camera"])[:3,:3]
        return (pixels, z, info), palms

    def close(self):
        self.rig.close()

