"""Compact, unloaded Metatron approach and current-exposure obstacle sampling.

Only used for manipulation approaches in tight spaces. Free wrists continue to
swing in the torso frame. A declared loaded hand keeps the original controller.
"""
from __future__ import annotations

import numpy as np
from scipy.spatial import cKDTree

from rsi_sim2real.free_arm_arrival import ApproachWalker
from rsi_sim2real.metatron_walk import SIDES, rz, smooth


class CompactApproach(ApproachWalker):
    """Bend the elbows in the five-point reference. Keep the native motor packet."""

    # Lift the wrists towards chest height and bend the elbows. A partial
    # rotation from the measured start keeps the free fingers clear of the hip.
    rest = (.23, .25, -.04)
    arc_fraction = .6


class ConfinedApproach(CompactApproach):
    """Keep both open hands inside a narrow approach corridor."""
    rest = (.21, .215, .08)
    arc_fraction = .23
    # A lateral approach can saturate one wrist's reference before the
    # palm descends. The integrator rate and actual actuator limits stay
    # unchanged. This is only for a planted, two-wrist correction.
    paired_position_limit = .215
    paired_pitch = -.22

    def plan(self, xy, turn, held, *, edge=None):
        gait = super().plan(xy, turn, held, edge=edge)
        if edge is None:
            short_transfer(gait, xy, turn)
        return gait


def short_transfer(gait, xy, turn):
    """Cue a free short step by shifting weight toward the next support foot.

    The input is the walking planner's displacement, including navigation
    uncertainty. Keep its steps, clocks, yaw and landing points unchanged.
    """
    if gait.held or gait.mode != "walk" or not gait.transfers:
        return
    travel = np.asarray(xy, float)
    distance = np.linalg.norm(travel)
    strength = float(smooth((.225 - distance) / .075) *
                     smooth((.42 - abs(turn)) / .20) * smooth(distance / .045))
    if not strength:
        return
    feet = gait.markers[:, 1:3]
    lateral = np.mean(feet[:, 0, :2] - feet[:, 1, :2], axis=0)
    width = np.linalg.norm(lateral)
    if width < .05:
        return
    height = feet[:, :, 2] - feet[0, :, 2]
    # Advance the smooth support cue by 6 policy frames (120 ms). Lift
    # only the swing ankle. Both the entry and exit remain double support.
    signal = (height[:, 1] - height[:, 0]) / .034
    cue = np.convolve(np.r_[signal[6:], np.zeros(6)], np.hanning(15) / 7., mode="same")
    cue[[0, -1]] = 0.
    u = np.sin(np.linspace(0., np.pi, gait.n + 1)) ** 2
    u[-1] = 0.
    horizontal = .030 * cue[:, None] * lateral / width + .026 * u[:, None] * travel / distance
    feet[:, :, 2] += 1.05 * strength * height
    gait.markers[:, [0, 3, 4]] += strength * np.c_[horizontal, -.008 * u][:, None]


def settle_free(p):
    """Finish a commanded empty gait without sweeping back through the hips."""
    if getattr(p.walker.native.ref, "correct", ()):
        raise ValueError("empty stance required")
    for _ in range(34):
        p.tick("stance_settle", p.q, p.f, False)
    p.controller.solved = p.body()
    p.controller.goal = {s: np.asarray(v["fk"]).copy() for s, v in p.sense()["hands"].items()}
    # A fresh wrist after the first transfer already has the free-hand
    # orientation. Repeatedly blending towards the same inward turn
    # progressively brings both upper arms into the thorax.
    p.walker.arc_fraction = 0.
    return dict(settled_s=.68, free_arm_ready_s=0.)


def visible_points(depth, intrinsics, pose, sensor_readout, correction, robot_centers, radii):
    """Unproject all measured pixels once, including unlabeled fixtures.

    Remove the robot's own measured surfaces. Empty and obscured areas are
    unknown. This does not estimate or change a grasped object's pose.
    """
    z = np.asarray(depth)[::4, ::4]
    v, u = np.nonzero(np.isfinite(z) & (z > .045) & (z < 2.4))
    if not len(u):
        return np.empty((0, 3))
    K = np.asarray(intrinsics)
    T = np.asarray(pose)
    ray = np.stack(((u * 4 - K[0, 2]) / K[0, 0], (v * 4 - K[1, 2]) / K[1, 1], np.ones_like(v)), 1)
    points = ray * z[v, u, None] @ T[:3, :3].T + sensor_readout(T[:3, 3])
    if correction is not None:
        points -= correction
    if len(radii):
        tree = cKDTree(points)
        self_points = tree.query_ball_point(robot_centers, np.asarray(radii) + .035)
        mask = np.ones(len(points), bool)
        for i in self_points:
            mask[i] = False
        points = points[mask]
    return points


def observed_corridor(points, base, xy, yaw):
    """A measured lateral clearance estimate for advisories only."""
    if not len(points):
        return {}
    angle = np.arctan2(base[1, 0], base[0, 0])
    local = (points - base[:3, 3]) @ rz(angle)
    destination = (local - np.r_[xy, 0.]) @ rz(yaw)
    vertical = (destination[:, 2] > -.28) & (destination[:, 2] < .46)
    slab = vertical & (destination[:, 0] > -.12) & (destination[:, 0] < .30)
    out = {}
    for sign, side in [(1., "left"), (-1., "right")]:
        wall = destination[slab & (sign * destination[:, 1] > .08)]
        if len(wall) >= 24 and np.ptp(wall[:, 2]) > .15:
            out[side] = round(float(np.quantile(wall[:, 1] * sign, .025)), 4)
    return out


def sensed_path(p,view,base):
    """Read only this exposure's paired depth and measured robot links."""
    import mujoco as mj
    from rsi_sim2real.io import read
    path=p.image.parent
    cam=read(path/'camera.json')
    # Distinct scratch data, robot encoders only. No object body transforms.
    d=mj.MjData(p.m)
    d.qpos[p.p.robot_rows]=p.body_at_capture[p.p.robot_rows]
    mj.mj_kinematics(p.m,d)
    active=(p.m.body_rootid[p.m.geom_bodyid]==p.p.root)&((p.m.geom_contype!=0)|(p.m.geom_conaffinity!=0))
    ids=p.m.geom_bodyid[active]
    centers=d.xpos[ids]+np.einsum('nij,nj->ni',d.xmat[ids].reshape(-1,3,3),p.m.geom_pos[active])
    with np.load(path/'depth.npz',allow_pickle=False) as data:
        points=visible_points(data['z'],cam['K'],cam['world_T_camera'],p.ep.readout,
                              p.calibration,centers,p.m.geom_rbound[active])
    p.current_environment=points
    hint=view.get('guidance')
    if hint:
        sides=observed_corridor(points,base,np.asarray(hint['xy_m']),hint['yaw_rad'])
        hint['observed_side_distance_m']=sides
        hint['side_unobserved']=[s for s in SIDES if s not in sides]
    return len(points)


def arrival(p, q, *, confined=False):
    """Use the last registered depth points only to avoid sweeping into a surface."""
    import mujoco as mj
    cfg=p.empty_ready.copy()
    # In a confined approach, keep open fingers forward of the hips.
    if confined:
        for i,rows in enumerate(p.walker.arm_indices):
            cfg[rows[1]]*=.91
            cfg[rows[2]]+=(-.23 if i==0 else .23)
    clouds=list(getattr(p.sensor,'depth_samples',{}).values())
    if clouds:
        clouds=[np.concatenate(clouds)-(p.calibration if p.calibration is not None else 0.)]
    if len(getattr(p,'current_environment',[])):
        clouds.append(p.current_environment)
    if not clouds:return cfg
    tree=cKDTree(np.concatenate(clouds))
    data=mj.MjData(p.m)
    data.qpos[:]=q
    robot=p.m.body_rootid[p.m.geom_bodyid]==p.p.root
    moving=np.asarray([any(x in p.m.body(int(n)).name for x in ('wrist','revo2','elbow'))for n in p.m.geom_bodyid])
    ids=np.flatnonzero(robot & moving & ((p.m.geom_contype!=0)|(p.m.geom_conaffinity!=0)))
    if not len(ids):return None
    chosen=cfg.copy()
    for s,rows in zip(SIDES,p.walker.arm_indices):
        arm=p.host.arm.q[rows]
        start=q[arm]
        side_id=ids[[s in p.m.body(int(b)).name for b in p.m.geom_bodyid[ids]]]
        room=np.clip(p.m.geom_rbound[side_id],.006,.063)
        found=False
        for angle in np.arange(0.,.81,.08):
            end=cfg[rows].copy()
            end[0]+=angle
            for u in np.linspace(.12,1.,15):
                data.qpos[arm]=(1-u)*start+u*end
                mj.mj_kinematics(p.m,data)
                links=p.m.geom_bodyid[side_id]
                xyz=data.xpos[links]+np.einsum('nij,nj->ni',data.xmat[links].reshape(-1,3,3),p.m.geom_pos[side_id])
                nearest=tree.query(xyz)[0]
                if np.min(nearest-room)<.032:break
            else:
                chosen[rows]=end
                found=True;break
        if not found:
            chosen[rows]=start
            data.qpos[arm]=start
    return chosen
