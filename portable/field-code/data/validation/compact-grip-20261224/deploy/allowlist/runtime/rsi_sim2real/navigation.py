"""One error per submitted walking goal, upstream of trajectory generation."""
from __future__ import annotations

from dataclasses import asdict
import math

import numpy as np
from scipy.spatial.transform import Rotation

from .profile import yaw_matrix


class Navigation:
    def __init__(self, episode, log):
        self.episode, self.log = episode, log
        self.commands = {}

    def submit(self, xy, yaw, *, key=None):
        xy = np.array(xy, dtype=float, copy=True)
        if xy.shape != (2,) or not np.isfinite(xy).all() or not math.isfinite(yaw):
            raise ValueError("finite XY and heading required")
        if key is None:
            key = len(self.commands)
        spec = (*xy, float(yaw))
        if key in self.commands:
            prior, move = self.commands[key]
            if prior != spec:
                raise ValueError("motion id reused for another goal")
            return move
        move = self.episode.arrival(key)
        executed, heading = move.at(xy, yaw)
        self.log.append(dict(command=key, requested_xy=xy.tolist(), requested_yaw=float(yaw),
                             disturbance=asdict(move), driven_xy=executed.tolist(), driven_yaw=heading))
        self.commands[key] = (spec, move)
        return move


def retarget_frames(points_world, origin, start_yaw, frames, shift):
    """Preserve each user-specified relative offset and Z. The rigid SE(2)
    error is applied about the pelvis of each frame in the initial body axes.
    """
    rot = yaw_matrix(start_yaw)
    points = (np.asarray(points_world)[:, :2]-origin) @ rot
    if points.shape != (5, 2):
        raise ValueError("expected pelvis, two ankles, two wrists")
    out = []
    for frame in frames:
        t = float(frame['fraction'])
        u = min(1., t/.8)
        u = u*u*(3.-2.*u)
        off = np.array(frame['offsets_m'], dtype=float, copy=True)
        if off.shape != (5, 3):
            raise ValueError("bad five point reference")
        world_local = points + off[:, :2]
        center = world_local[0].copy()
        warped = (world_local-center) @ yaw_matrix(u*shift.yaw).T + center
        off[:, :2] = warped - points + u * (np.array(shift.xy) @ rot)
        out.append(dict(frame, offsets_m=off.tolist()))
    return out


def bind_metatron(session, nav):
    """Install on a private simulated UnifiedMovementSession only.

    Validation and acceptance run on the original skill arguments. The native
    planner and the stop controller receive one common disturbed reference.
    No samples are consumed by build_move_reference, settle_base or waits.
    """
    if hasattr(session, '_rsi_private_motion') or not hasattr(session, 'model'):
        raise RuntimeError("a fresh simulation session is required")
    from rsi_metatron.unified_navigation import POINTS, UnifiedMovementSession
    if not isinstance(session, UnifiedMovementSession):
        raise TypeError("unsupported motion interface")
    start = session.start_base_motion

    def start_base_motion(arguments, xy, yaw, duration):
        if not getattr(session, '_record_move_execution', False):
            return start(arguments, xy, yaw, duration)
        robot = session.observe()['robot']
        origin = np.asarray(robot['position_m'][:2])
        if np.linalg.norm(np.subtract(xy, origin)) < 1.e-8 and abs(
                math.remainder(yaw-robot['yaw_rad'], 2*math.pi)) < 1.e-8:
            return start(arguments, xy, yaw, duration)
        move = nav.submit(xy, yaw)
        goal, facing = move.at(xy, yaw)
        points = [robot['move_points_world_m'][name] for name in POINTS]
        frames = retarget_frames(points, origin, robot['yaw_rad'], arguments['point_frames'], move)
        args = dict(arguments, target_xy_m=goal.tolist(), target_yaw_rad=facing, point_frames=frames)
        return start(args, goal, facing, duration)

    session.start_base_motion = start_base_motion
    session._rsi_private_motion = nav


def bind_transfers(transport, support, nav):
    """Existing foot-transfer planners consume targets. No qpos mutation."""
    relocate, generate = transport.relocate, support.generate

    def passage(r, goal, heading, opts=None, tag="passage", *, held=()):
        xy = np.array(goal, dtype=float, copy=True)
        base=r.p.records()['base']
        optional={'held':held} if held else {}
        if (np.linalg.norm(xy[:2]-base[:2,3]) < 1e-8 and
                abs(math.remainder(heading-math.atan2(base[1,0],base[0,0]),math.tau))<1e-8):
            return relocate(r, goal, heading, opts, tag, **optional)
        shift = nav.submit(xy[:2], heading)
        xy[:2], facing = shift.at(xy[:2], heading)
        return relocate(r, xy, facing, opts, tag, **optional)

    def transfer(p, n, delta):
        if np.linalg.norm(np.asarray(delta)[:2]) < 1e-8:
            return generate(p, n, delta)
        base = p.records()['base']
        heading = math.atan2(base[1, 0], base[0, 0])
        xy = base[:2, 3]+np.asarray(delta)[:2]
        shift = nav.submit(xy, heading)
        goal, facing = shift.at(xy, heading)
        # Preserve the caller's single transfer, ticks and braking policy.
        # Only the yaw-capable IK sees the altered horizontal reference.
        displacement = np.asarray(delta, dtype=float).copy()
        displacement[:2] = goal - base[:2, 3]
        return transport.reference(p, displacement, facing, n, dict(drop=.073, align=1.))

    support.generate = transfer
    transport.relocate = passage


def foot_progress(xy, forward):
    # The two feet do not necessarily begin at the same longitudinal
    # position. Normalize each swing against its own total travel to avoid
    # moving a planted foot in the last sample.
    distance = (xy - xy[0]) @ forward
    if distance[-1] <= 1.e-8:
        raise ValueError("expected forward steps")
    return np.clip(distance / distance[-1], 0., 1.)


def bind_continuous(gait, nav):
    """Bind the existing continuous push to one body controller.

    Preserve the original contact phases, target, grip actuator and scoring
    loop. The old additive gait stabilizer cannot contribute a second torque.
    """
    from .locomotion import push_plan
    from .contact_tracking import CoupledHands
    previous=gait.walk

    def walking(r):
        p=r.p
        p.paired=CoupledHands(p,r.F,r.events)
        try:
            if hasattr(r,'open'):
                p.paired.increase_grip(r)
            with p.measured_positions():
                return previous(r)
        finally:
            p.servo=None
            r.events.append(dict(type='paired_complete',ticks=p.paired.samples,
                                 estimated_weak=p.paired.weak.tolist()))
            del p.paired

    gait.walk=walking
    gait.plan=lambda r,count,total:push_plan(r,count,total,gait,nav)
