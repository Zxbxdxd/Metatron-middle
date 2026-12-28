"""One immutable setup per independent start. This module needs no physics backend."""
from __future__ import annotations

from dataclasses import asdict, dataclass
import hashlib
import math
from numbers import Integral

import numpy as np

from . import VERSION


# Keep the stream namespace unchanged for paired layout, navigation and sensor
# draws. The effective settings and revision below identify new experiments.
OBSERVATION_PROFILE = 'onecode-sync-wapr/1'
RANDOMIZE_PHYSICS = False


@dataclass(frozen=True)
class Limits:
    version: str = VERSION
    base_xy_m: float = 0.50
    base_yaw_deg: float = 20.0
    goal_radius_m: float = 0.15
    goal_yaw_deg: float = 10.0
    table_dz_m: float = 0.15
    object_abs_xy_m: tuple = (0.05, 0.15)
    # In-plane rotation for unattached props. No free rotation of fixtures.
    object_yaw_deg: float = 10.0
    material: tuple = (0.5, 1.5) if RANDOMIZE_PHYSICS else (1., 1.)
    mass: tuple = (0.9, 1.1) if RANDOMIZE_PHYSICS else (1., 1.)
    scale: tuple = (0.98, 1.02) if RANDOMIZE_PHYSICS else (1., 1.)
    com_m: float = 0.005 if RANDOMIZE_PHYSICS else 0.
    rig_component_deg: tuple = (0.5, 1.0, 2.0)
    common_xyz_m: tuple = (0.03, 0.05)
    wapr_max_angle_deg: float = 1.0
    rgb_minus_depth_ns: int = 0
    odometry_ms: tuple = (100, 150)
    attempts: int = 256


LIMITS = Limits()


def signed(g, limits, n):
    return g.choice([-1., 1.], n) * g.uniform(*limits, n)


def yaw_matrix(radians):
    c, s = math.cos(radians), math.sin(radians)
    return np.array([[c, -s], [s, c]])


@dataclass(frozen=True)
class Shift:
    xy: tuple[float, float]
    yaw: float  # radians, positive about world Z

    def at(self, xy, yaw):
        return np.add(xy, self.xy), math.remainder(yaw + self.yaw, 2 * math.pi)


@dataclass(frozen=True)
class Load:
    mass: float
    scale: float
    com_m: tuple[float, float, float]


@dataclass(frozen=True)
class Episode:
    seed: int

    def __post_init__(self):
        if isinstance(self.seed, bool) or not isinstance(self.seed, Integral) or not 0 <= self.seed < 2**63:
            raise ValueError("one nonnegative 63-bit seed is required")
        object.__setattr__(self, "seed", int(self.seed))

    def rng(self, domain, *key):
        # Never let scene rejection, detector order or the number of IK calls
        # change another disturbance. No global random state.
        raw = repr((VERSION, self.seed, domain, key)).encode()
        return np.random.Generator(np.random.PCG64(int.from_bytes(hashlib.sha256(raw).digest(), 'big')))

    @property
    def common(self):
        return signed(self.rng('shared-registration'), LIMITS.common_xyz_m, 3)

    @property
    def rotation(self):
        g = self.rng('physical-mount')
        return g.choice(LIMITS.rig_component_deg, 3) * g.choice([-1., 1.], 3)

    @property
    def age_ns(self):
        lo, hi = LIMITS.odometry_ms
        return int(self.rng('odometry').integers(lo * 10**6, hi * 10**6 + 1))

    def skew_ns(self, idx):
        return LIMITS.rgb_minus_depth_ns

    def wapr_pose(self, key, pose):
        """Perturb the object-local orientation prior once, before geometric fitting.

        Draw one isotropic axis and one bounded angle per (episode, detection key).
        Right multiplication leaves the measured centre and camera pose unchanged.
        """
        if pose is None:
            return None
        from scipy.spatial.transform import Rotation
        out = np.array(pose, dtype=float, copy=True)
        if out.shape != (4, 4) or not np.isfinite(out).all():
            return out  # Let the original detector handle invalid measurements.
        rng = self.rng('wapr-orientation', key)
        axis = rng.normal(size=3)
        angle = math.radians(rng.uniform(0., LIMITS.wapr_max_angle_deg))
        rv = axis * (angle / max(1.e-12, np.linalg.norm(axis)))
        out[:3, :3] = out[:3, :3] @ Rotation.from_rotvec(rv).as_matrix()
        return out

    def base(self, attempt, nominal_yaw):
        g = self.rng('spawn', attempt)
        xy = yaw_matrix(nominal_yaw) @ g.uniform(-LIMITS.base_xy_m, LIMITS.base_xy_m, 2)
        return Shift(tuple(xy), math.radians(g.uniform(-LIMITS.base_yaw_deg, LIMITS.base_yaw_deg)))

    def table(self, key, attempt=0):
        return self.rng('support', key, attempt).uniform(-LIMITS.table_dz_m, LIMITS.table_dz_m)

    def prop(self, key, attempt):
        g = self.rng('layout', key, attempt)
        return Shift(tuple(signed(g, LIMITS.object_abs_xy_m, 2)),
                     math.radians(g.uniform(-LIMITS.object_yaw_deg, LIMITS.object_yaw_deg)))

    def load(self, key):
        if not RANDOMIZE_PHYSICS:
            return Load(1., 1., (0., 0., 0.))
        g = self.rng('load', key)
        return Load(g.uniform(*LIMITS.mass), g.uniform(*LIMITS.scale),
                    tuple(g.uniform(-LIMITS.com_m, LIMITS.com_m, 3)))

    def material(self, *key):
        if not RANDOMIZE_PHYSICS:
            return 1.
        return self.rng('contact', *key).uniform(*LIMITS.material)

    def arrival(self, command_id):
        """Uniform in area. The two Cartesian bounds alone are insufficient."""
        g = self.rng('locomotion', command_id)
        a = g.uniform(-math.pi, math.pi)
        r = LIMITS.goal_radius_m * math.sqrt(g.random())
        return Shift((r * math.cos(a), r * math.sin(a)),
                     math.radians(g.uniform(-LIMITS.goal_yaw_deg, LIMITS.goal_yaw_deg)))

    def readout(self, value):
        """The very same transform for every visible target, including the housing."""
        if value is None:
            return None
        x = np.array(value, dtype=float, copy=True)
        if x.shape == (4, 4):
            x[:3, 3] += self.common
        elif x.shape == (3,):
            x += self.common
        else:
            raise ValueError("expected XYZ or a rigid transform")
        return x

    def manifest(self):
        return dict(seed=self.seed, limits=asdict(LIMITS), fixed_xyz_m=self.common.tolist(),
                    observation_profile=OBSERVATION_PROFILE, physical_randomization=RANDOMIZE_PHYSICS,
                    wapr_rotation_scope='episode_and_detection_key_before_fit',
                    optical_rotation_xyz_deg=self.rotation.tolist(), odometry_age_ns=self.age_ns,
                    control="nominal", timing="live", time_policy="soft_reference_only",
                    independent_pose_offsets=False, frame_noise=False)

