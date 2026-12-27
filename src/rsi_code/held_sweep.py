"""Combine live finger contact with observation-bound RGB-D evidence for transport."""
import hashlib
import math
import re


def transport(observation):
    """Mirror the worker's live lift ownership, including its detachment debounce."""
    reg = observation.get('registered_grasp_object') or {}
    by_hand = observation.get('registered_targets_by_hand') or {}
    for side in ('left', 'right'):
        hand = (observation.get('hand_resources') or {}).get(side) or {}
        binding = by_hand.get(side) or {}
        target = binding if binding.get('active') else reg
        key = target.get('object_id')
        if not key or target.get('object_region') == 'backrest_top' or (
                key == reg.get('object_id') and reg.get('object_region') == 'backrest_top'):
            continue
        if (hand.get('object_id') == key and hand.get('transport') is True
                and hand.get('occupied') is not False and hand.get('state') in ('stable_hold', 'slipped')):
            return key, side


def contact(observation):
    # A lifted object can slip to the palm. Only the worker has all contact
    # pairs and the confirmed separation window. Never infer release from tips.
    carried = transport(observation)
    if carried:
        return carried
    reg = observation.get('registered_grasp_object') or {}
    fingers = (observation.get('tactile') or {}).get('target_contact_fingers') or {}
    # A confirmed lift can precede the very first carry step. The focused
    # registration may already refer to the handle being approached.
    for side,binding in (observation.get('registered_targets_by_hand') or {}).items():
        hand = (observation.get('hand_resources') or {}).get(side) or {}
        if (binding.get('active') and binding.get('object_region')!='backrest_top'
                and binding.get('object_id') and binding['object_id']!=reg.get('object_id')
                and hand.get('object_id')==binding['object_id'] and hand.get('occupied')
                and hand.get('state')=='stable_hold' and len(set(fingers.get(side) or ()))>=2):
            return binding['object_id'],side
    backrest = reg.get('object_region') == 'backrest_top'
    sides = []
    for side in ('left', 'right'):
        tips = set(fingers.get(side) or ())
        hand = (observation.get('hand_resources') or {}).get(side) or {}
        if hand.get('state') in ('slipped', 'lost') or (backrest and hand.get('state') == 'settled_off_target'):
            continue
        stable = (hand.get('state') == 'stable_hold' and hand.get('object_id') == reg.get('object_id'))
        # On a backrest each hand must currently oppose the thumb. A previous
        # stable hold cannot stand in for a missing thumb on the second hand.
        if hand.get('object_id') and hand['object_id'] != reg.get('object_id'):
            continue
        if reg.get('object_id') and ('thumb' in tips or (stable and not backrest)) and len(tips) >= 2:
            if not backrest:
                return reg['object_id'], side
            sides.append(side)
    if sides:
        return reg['object_id'], 'both' if len(sides) == 2 else sides[0]


def _edge_masks(np, depth, valid, seed, initial):
    """Grow along measured depth only in a fixed two-pixel band of the original instance."""
    def dilate(mask):
        padded = np.pad(mask, 1)
        h, w = mask.shape
        out = mask.copy()
        for i in range(3):
            for j in range(3):
                out |= padded[i:i+h, j:j+w]
        return out

    edge = valid & initial & ~seed & dilate(dilate(seed))
    repaired = seed.copy()
    uncertain = np.zeros_like(seed)
    y, x = np.nonzero(edge)
    # A fragmented or extremely small mask gives no reliable boundary estimate.
    if not len(x) or len(x) > min(65536, seed.sum() // 4):
        return repaired, uncertain
    dy, dx = np.mgrid[-1:2, -1:2]
    ny, nx = y[:, None]+dy.ravel(), x[:, None]+dx.ravel()
    h, w = depth.shape
    neighbor = (ny >= 0) & (ny < h) & (nx >= 0) & (nx < w)
    ny, nx = ny.clip(0,h-1), nx.clip(0,w-1)
    neighbor &= valid[ny,nx]
    with np.errstate(invalid='ignore'):
        dz = depth[y,x,None] - depth[ny,nx]
    continuous = neighbor & (np.abs(dz) <= .005)
    # Several links may be needed along a slanted edge; none can expand the band.
    for _ in range(8):
        attach = (continuous & repaired[ny,nx]).any(axis=1) & ~repaired[y,x]
        if not attach.any():
            break
        repaired[y[attach],x[attach]] = True
    # At silhouettes a few rays return just behind the surface. Mark them
    # uncertain, never verified object or visible free space. Require support
    # from the nearer surface and a visible drop to the background.
    support = neighbor & repaired[ny,nx] & (dz > 0.) & (dz <= .030)
    background = neighbor & (dz < -.08)
    fringe = ~repaired[y,x] & (support.sum(1) >= 3) & (background.sum(1) >= 3)
    uncertain[y[fringe],x[fringe]] = True
    return repaired, uncertain


def check(observation, target, yaw, frame, read_mask):
    """Mask only a fresh, verified instance near the occupied hand. No prior-box subtraction."""
    import numpy as np
    from .navigation_clearance import _back_project, _body_bounds, _visible_rays
    from rsi_vision.identity import verified_pose

    key, side = contact(observation)
    info = dict(status='unknown', object_id=key, side=side, reason='current_held_instance_required',
                recommended_action='capture_and_locate_held_object_without_releasing')
    obj = observation.get('held_navigation_observation') or {}
    job = obj.get('observation_id')
    if (not isinstance(job, str) or not re.fullmatch('[a-zA-Z0-9_-]{1,96}', job)
            or not verified_pose(obj, key, job) or obj['frame_id'] != observation['vision']['frame_id']
            or obj.get('time_s') != observation['time_s']):
        return info, None
    robot = observation['robot']
    camera, depth = frame['camera'], np.asarray(frame['depth'])
    k, t = np.array(camera['K']), np.array(camera['world_T_camera'])
    lo, hi = np.array(obj['bounds_world_m'], dtype=float)
    sides = ('left','right') if side == 'both' else (side,)
    wrists = [np.array(robot['move_points_world_m'].get(s + '_wrist_yaw_link')) for s in sides]
    if (lo.shape != (3,) or hi.shape != (3,) or not np.isfinite([lo, hi]).all() or np.any(lo >= hi)
            or np.max(hi-lo) > 3. or any(w.shape != (3,) or not np.isfinite(w).all()
                                        or np.linalg.norm(w-w.clip(lo,hi)) > .19 for w in wrists)):
        return dict(info, reason='held_pose_inconsistent_with_wrist'), None
    mask = np.ascontiguousarray(read_mask(job), dtype=bool)
    if mask.shape != depth.shape or hashlib.sha256(mask.tobytes()).hexdigest() != obj['identity']['mask_sha256']:
        return dict(info, reason='held_mask_unverified'), None
    valid = np.isfinite(depth) & (depth > 0)
    if frame.get('self_mask') is not None:
        valid &= ~frame['self_mask']
    y,x = np.nonzero(valid)
    cloud = _back_project(np,x,y,depth[valid],k,t)
    initial = np.zeros_like(valid)
    initial[valid] = ((cloud >= lo-.015) & (cloud <= hi+.015)).all(axis=1)
    own = mask[valid] & initial[valid]
    if own.sum() < 20 or any(np.min(np.linalg.norm(cloud[own]-w,axis=1)) > .22 for w in wrists):
        return dict(info, reason='held_depth_inconsistent_with_wrist'), None
    seed = mask & initial
    repaired, uncertain = _edge_masks(np, depth, valid, seed, initial)
    start = np.array(robot['position_m'][:2])
    delta = np.array(target) - start
    # An uncertain silhouette must never suppress a return in the body sweep.
    if uncertain.any():
        bounds = _body_bounds(np, robot, np.asarray(robot['position_m']))
        if bounds is None:
            uncertain[:] = False
        else:
            near_edge = uncertain[valid]
            rel = cloud[near_edge,:2] - start
            u = (rel @ delta / max(delta @ delta, 1e-12)).clip(0.,1.)
            outside = np.linalg.norm(rel-u[:,None]*delta, axis=1) > bounds[0]
            uncertain[y[near_edge],x[near_edge]] = outside
    # Neither the occupied object nor an uncertain edge can certify free space.
    ignore = repaired | uncertain
    external_index = ~ignore[valid]
    valid &= ~ignore
    angle = math.remainder(yaw-robot['yaw_rad'], math.tau)
    center = (lo+hi)/2
    half = (hi-lo)/2
    extent = np.linalg.norm(center[:2]-start)+np.linalg.norm(half[:2])
    travel = np.linalg.norm(delta) + abs(angle)*extent
    if travel > 2.:
        return dict(info, reason='inspect_shorter_held_segment'), None
    steps = max(1,math.ceil(travel/.025))
    external = cloud[external_index]
    near = np.linalg.norm(external[:,:2]-start,axis=1) <= extent+travel+.04
    floor = np.mean([robot['move_points_world_m'][s+'_ankle_roll_link'][2] for s in ('left','right')])-.035
    nearby = near & (external[:,2]>max(floor+.035,lo[2]-.015)) & (external[:,2]<hi[2]+.015)
    external = external[nearby,:2]-start
    indices = np.flatnonzero(external_index)[nearby]
    initial_hit = initial[y[indices],x[indices]]
    info.update(mask_pixels=int(own.sum()), observation_id=job, sweep_steps=steps,
                frame_id=obj['frame_id'], edge_repaired_pixels=int(repaired.sum()-own.sum()),
                uncertain_edge_pixels=int(uncertain.sum()), initial_overlap_pixels=int(initial_hit.sum()),
                new_sweep_obstacle_pixels=0,
                envelope='rotated_visual_bounds', recommended_action='inspect_held_sweep_from_offset')
    grid = [np.linspace(a,b,max(2,math.ceil((b-a)/.055)+1)) for a,b in zip(lo,hi)]
    probes = np.stack(np.meshgrid(*grid,indexing='ij'),axis=-1).reshape(-1,3)
    probes = probes[((probes==lo)|(probes==hi)).any(axis=1)]
    # Retain RGB coordinates for obstacle reports and the verified instance
    # mask. Use native sampling for the four-neighbour visibility test only.
    if camera.get('depth_registration'):
        try:
            from rsi_vision.registered_depth import neighbourhood
            depth, valid, k, t = neighbourhood(camera, depth, valid)
        except (ImportError, KeyError, TypeError, ValueError, OverflowError):
            return dict(info, reason='invalid_depth_registration'), None
    count = seen = 0
    for u in np.linspace(0,1,steps+1)[1:]:
        c,s = math.cos(u*angle),math.sin(u*angle)
        rotation = np.array([[c,-s],[s,c]])
        local = (external-u*delta) @ rotation + start-center[:2]
        hit = (np.abs(local) <= half[:2]+.015).all(axis=1) & ~initial_hit
        if hit.any():
            idx = indices[np.argmax(hit)]
            return dict(info, status='blocked', reason='external_return_in_held_sweep',
                        new_sweep_obstacle_pixels=int(hit.sum()), first_contact_fraction=float(u),
                        obstacle_xy_m=cloud[idx,:2].tolist(), obstacle_pixel=[int(x[idx]),int(y[idx])],
                        recommended_action='change_segment_or_stance'), ignore
        moved = probes.copy()
        moved[:,:2] = (probes[:,:2]-start) @ rotation.T + start + u*delta
        new = moved[((moved < lo-1e-6)|(moved > hi+1e-6)).any(axis=1)]
        if len(new):
            z,surface = _visible_rays(np,new,depth,valid,k,t)
            count += len(new)
            seen += int((surface > z+.015).sum())
    if initial_hit.any():
        idx = indices[np.argmax(initial_hit)]
        return dict(info, status='blocked', reason='external_return_at_held_start',
                    first_contact_fraction=0., obstacle_xy_m=cloud[idx,:2].tolist(),
                    obstacle_pixel=[int(x[idx]),int(y[idx])],
                    recommended_action='inspect_existing_overlap_from_offset'), ignore
    info.update(sampled_clear_fraction=round(seen/max(count,1),4),reason='held_sweep_occluded')
    if count and seen == count and not uncertain.any():
        info.update(status='observed_clear',reason='sampled_held_sweep_visible',recommended_action='carry_hand')
    return info, ignore
