"""Estimate a straight move or turn from the robot's current calibrated RGB-D."""

from collections.abc import Mapping
import copy
import math
from numbers import Real


def valid_clock(value):
    return isinstance(value, Real) and not isinstance(value, bool) and math.isfinite(value)


def snapshot_input(value, *, dtype=None):
    """Detach numeric buffers, including strided memoryviews, before hashing or projection."""
    import numpy as np

    if isinstance(value, np.ndarray):
        readonly = not value.flags.writeable
    else:
        try:
            readonly = memoryview(value).readonly
        except TypeError:
            return copy.deepcopy(value) if dtype is None else np.array(value, dtype=dtype)
    owned = np.array(value, dtype=dtype, copy=True)
    if owned.dtype.hasobject:
        owned = copy.deepcopy(owned)
    if readonly:
        owned.flags.writeable = False
    return owned


def requires_registration(camera):
    """Recognise the rig independently of the two fields needed to use it."""
    if not isinstance(camera, Mapping):
        return False
    if 'depth_registration' in camera or 'depth_source' in camera:
        return True
    if isinstance(camera.get('source'), str) and camera['source'] == 'Insight9':
        return True
    if not any(k in camera for k in ('profile', 'profile_sha256', 'camera_id', 'id')):
        return False
    from rsi_vision import insight9
    return any(isinstance(camera.get(k), str) and camera[k] == value for k, value in (
        ('profile', insight9.RIG['schema']), ('profile_sha256', insight9.PIN),
        ('camera_id', insight9.RIG['id']), ('id', insight9.RIG['id'])))


def projection_camera(camera):
    """Own both lenses used by geometry without copying unrelated camera metadata."""
    def lens(meta):
        fields = {k: copy.deepcopy(meta[k]) for k in ('width', 'height') if k in meta}
        fields.update({k: snapshot_input(meta[k]) for k in ('K', 'world_T_camera') if k in meta})
        return fields

    fields = lens(camera)
    fields.update({k: copy.deepcopy(camera[k]) for k in ('depth_kind', 'depth_unit', 'time_s') if k in camera})
    if requires_registration(camera):
        fields.update({k: copy.deepcopy(camera.get(k)) for k in ('depth_registration', 'profile_sha256', 'orientation')})
        left = camera.get('depth_source')
        fields['depth_source'] = lens(left) if isinstance(left, Mapping) else {}
    return fields


def evaluate_clearance(observation, target_xy_m, target_yaw_rad=None, *, depth=None, camera=None, self_mask=None,
                       history=(), _sweep=None, _local=False, _frame_error=None, _prior_only=False):
    """Fuse calibrated observations along the active execution branch. Never treat unknown space as free."""
    import numpy as np

    vision = observation.get('vision') or {}
    robot = observation.get('robot') or {}
    stamp = vision.get('frame_time_s')
    result = {'status': 'unknown', 'frame_id': vision.get('frame_id'),
              'frame_time_s': stamp if valid_clock(stamp) else None, 'observed_width_upper_bound_m': None}
    history = tuple(history)
    for prior in history:
        if prior.get('integrity_error'):
            result.update(integrity_error=prior['integrity_error'], integrity_frame_id=prior['frame_id'])
            break
    path_issue = None
    try:
        start = np.asarray(robot['position_m'], dtype=float)
        target = np.asarray(target_xy_m, dtype=float)
        yaw = float(robot['yaw_rad'])
        target_yaw = yaw if target_yaw_rad is None else float(target_yaw_rad)
        if (start.shape != (3,) or target.shape != (2,) or not np.isfinite(start).all()
                or not np.isfinite(target).all() or not math.isfinite(yaw) or not math.isfinite(target_yaw)):
            raise ValueError('invalid path')
        angle = math.remainder(math.remainder(target_yaw, 2 * math.pi) -
                               math.remainder(yaw, 2 * math.pi), 2 * math.pi)
        delta = target - start[:2]
        distance = math.hypot(*delta)
        if not math.isfinite(distance):
            raise ValueError('invalid distance')
    except (KeyError, TypeError, ValueError, OverflowError):
        path_issue = 'invalid_pose_path_or_calibration'
        bounds = None
    else:
        bounds = _body_bounds(np, robot, start)
        axes = _axes(np, delta, distance, yaw)

    def check_prior_veto():
        # A bad current camera or mask cannot see through a trusted older hit.
        # Recheck only that veto against the independently measured body/path.
        if bounds and history:
            radius, floor, ceiling = bounds
            for old in history:
                if old.get('integrity_error') or abs(floor - old['floor']) > .035:
                    continue
                hit = _obstacles(np, old['cloud'], start, *axes, distance, floor, ceiling, radius, True)
                if hit['obstacle'] is not None:
                    return {**result, **hit, 'status': 'blocked', 'reason': 'observed_obstacle_in_local_memory',
                            'memory_frame_ids': [old['frame_id']], 'obstacle_frame_id': old['frame_id']}
        return result

    def invalid(reason):
        result.update(reason=reason, integrity_error=reason, integrity_frame_id=result['frame_id'])
        return check_prior_veto()

    if _prior_only:
        # No current exposure is usable. Only a measured veto can be added.
        result['reason'] = result.get('integrity_error', 'current_calibrated_frame_required')
        return check_prior_veto()
    if _frame_error:
        return invalid(_frame_error)
    camera = camera if camera is not None else vision.get('camera')
    if not result['frame_id'] or not isinstance(camera, Mapping) or not camera:
        return invalid('missing_calibrated_rgbd_frame')
    try:
        if _sweep is not None or _local:
            camera = projection_camera(camera)
        frame_time = result['frame_time_s']
        current_time = observation.get('time_s')
        camera_time = camera.get('time_s', frame_time)
        if frame_time is None or not valid_clock(current_time) or not valid_clock(camera_time):
            return invalid('invalid_rgbd_time')
        intrinsics = np.asarray(camera['K'], dtype=float)
        transform = np.asarray(camera['world_T_camera'], dtype=float)
        shape = (camera['height'], camera['width'])
        if (intrinsics.shape != (3, 3) or transform.shape != (4, 4)
                or not np.isfinite(intrinsics).all() or not np.isfinite(transform).all()
                or any(x <= 0 for x in (intrinsics[0, 0], intrinsics[1, 1]))
                or camera.get('depth_kind') != 'optical_z' or camera.get('depth_unit') != 'metre'
                or any(type(n) is not int or not 2 <= n <= 4096 for n in shape)
                or not np.allclose(transform[:3, :3].T @ transform[:3, :3], np.eye(3), atol=.005)):
            raise ValueError('invalid calibration or path')
        if not np.linalg.det(transform[:3, :3]) > 0:
            return invalid('reflected_camera_pose')
        if abs(camera_time - frame_time) > 1e-7:
            return invalid('stale_rgbd_frame')
        if path_issue is None:
            capture_xy = np.asarray(vision.get('capture_base_xy', start[:2]), dtype=float)
            capture_yaw = float(vision.get('capture_yaw_rad', yaw))
            if capture_xy.shape != (2,) or not np.isfinite(capture_xy).all() or not math.isfinite(capture_yaw):
                raise ValueError('invalid capture pose')
            if (abs(current_time - frame_time) > 1e-7
                    or math.dist(capture_xy, start[:2]) > 1e-5
                    or abs(math.remainder(capture_yaw - yaw, 2 * math.pi)) > 1e-5):
                path_issue = 'stale_rgbd_frame'
    except (KeyError, TypeError, ValueError, OverflowError):
        return invalid('invalid_pose_path_or_calibration')

    registered = requires_registration(camera)
    if registered and ('depth_registration' not in camera or 'depth_source' not in camera):
        return invalid('invalid_depth_registration')
    if registered and self_mask is None:
        return invalid('missing_self_mask')
    if self_mask is not None:
        try:
            self_mask = np.asarray(self_mask)
            if self_mask.dtype != np.bool_:
                return invalid('invalid_self_mask_dtype')
            if self_mask.shape != shape:
                return invalid('invalid_self_mask_shape')
            if _sweep is not None:
                self_mask = snapshot_input(self_mask)
        except (TypeError, ValueError, OverflowError):
            return invalid('invalid_self_mask')

    # A path issue alone retains its original outcome. It must not mask an
    # integrity fault on the same frame, including a bad registered lens.
    if bounds is None:
        path_issue = path_issue or 'missing_measured_body_envelope'
    else:
        radius, floor, ceiling = bounds
        if transform[2, 3] <= floor + .10:
            return invalid('camera_height_not_calibrated_above_floor')
        if path_issue is None:
            result.update(required_width_m=round(2 * radius, 3),
                          height_range_m=[round(floor, 3), round(ceiling, 3)],
                          start_xy_m=start[:2].tolist(), target_xy_m=target.tolist(), target_yaw_rad=target_yaw,
                          body_envelope='padded_proprioception')
    # Coarse observations cannot establish clearance. A missing registered
    # archive is reported by the loader, distinct from an optional coarse hint.
    if depth is None:
        if registered or (_local and not vision.get('depth_grid')):
            return invalid('full_rgbd_unavailable')
        if path_issue:
            result['reason'] = path_issue
            return check_prior_veto()
        if distance < .01 and abs(angle) < .02:
            return {**result, 'reason': 'no_translation_or_turn'}
        result = _coarse_hint(np, vision, result, intrinsics, transform, start, *axes,
                              distance, floor, ceiling, radius)
        return check_prior_veto()
    try:
        pixels = snapshot_input if _sweep is not None or _local else np.asarray
        depth = pixels(depth, dtype=None if _local else float)
        if not isinstance(depth, np.ndarray) or depth.dtype.kind not in 'iuf':
            depth = np.asarray(depth, dtype=float)
        if depth.shape != shape:
            return invalid('invalid_full_depth')
    except (TypeError, ValueError, OverflowError):
        return invalid('invalid_full_depth')

    valid = np.isfinite(depth) & (depth > 0)
    if self_mask is not None:
        valid &= ~self_mask
    if registered:
        try:
            from rsi_vision.registered_depth import neighbourhood
            left = camera.get('depth_source')
            if not isinstance(left, Mapping):
                return invalid('invalid_depth_registration')
            optical = np.asarray(left['world_T_camera'], dtype=float)
            if (optical.shape != (4, 4) or not np.isfinite(optical).all()
                    or not np.linalg.det(optical[:3, :3]) > 0):
                return invalid('invalid_depth_registration')
            # Validate both lenses, PIN and relative transform before even
            # constructing an RGB cloud. Only unregistered legacy views may
            # use the old unmasked starting-disk exclusion below.
            native = neighbourhood(camera, depth, valid)
        except (ImportError, KeyError, TypeError, ValueError, OverflowError):
            return invalid('invalid_depth_registration')

    def rgb_returns():
        py, px = np.nonzero(valid)
        return py, px, _back_project(np, px, py, depth[valid], intrinsics, transform)

    if path_issue:
        result['reason'] = path_issue
        return check_prior_veto()
    if distance < .01 and abs(angle) < .02:
        return {**result, 'reason': 'no_translation_or_turn'}
    if _local and self_mask is None:
        py, px, cloud = rgb_returns()
        own = np.linalg.norm(cloud[:, :2] - start[:2], axis=1) <= radius
        valid[py[own], px[own]] = False
        cloud = cloud[~own]
    else:
        cloud = rgb_returns()[2]
    if registered:
        depth, valid, intrinsics, transform = native
    if _local:
        return dict(frame_id=result['frame_id'], floor=floor, transform=transform,
                    intrinsics=intrinsics, depth=depth, valid=valid, cloud=cloud)
    view = (cloud, self_mask, depth, valid, intrinsics, transform)
    return _check_sweep(np, result, start, target, axes, distance, bounds, view, history, camera, _sweep)


def _axes(np, delta, distance, yaw):
    forward = delta / distance if distance >= .01 else np.array([math.cos(yaw), math.sin(yaw)])
    return forward, np.array([-forward[1], forward[0]])


def _check_sweep(np, result, start, target, axes, distance, bounds, view, history, camera=None, detail=None):
    """Check any one segment against fixed world rays and the same measured body bounds."""
    radius, floor, ceiling = bounds
    cloud, self_mask, depth, valid, intrinsics, transform = view
    shape = depth.shape
    forward, side = axes
    measured = _obstacles(np, cloud, start, forward, side, distance, floor, ceiling, radius,
                          self_mask is not None)
    result.update(source='full_rgbd', self_mask_available=self_mask is not None,
                  self_depth_pixels=int(self_mask.sum()) if self_mask is not None else 0, **measured)
    if measured['obstacle'] is not None:
        return {**result, 'status': 'blocked', 'reason': 'visible_obstacle_in_body_envelope'}
    if distance > 8.:
        return {**result, 'reason': 'segment_exceeds_depth_sampling_extent'}

    # Translation has always excluded the occupied starting disk. Densify only the
    # newly entered strip for short steps, including sub-grid displacements.
    close = .01 <= distance <= .35
    query = _swept_columns(np, start, forward, side, distance, radius)
    if close:
        offsets = np.linspace(-radius, radius, math.ceil(2 * radius / .04) + 1)
        edge = np.sqrt(np.maximum(0., radius**2 - offsets**2))
        advance = np.linspace(0., distance, math.ceil(distance / .04) + 1)[1:]
        x = (edge[:, None] + advance).reshape(-1)
        y = np.repeat(offsets, len(advance))
        strip = start[:2] + x[:, None] * forward + y[:, None] * side
        query = np.concatenate((query, strip))
    result.update(sweep_mode='near_step' if close else 'route' if distance >= .01 else 'turn',
                  sampled_columns=len(query))
    levels = np.linspace(floor + .06, ceiling, max(2, math.ceil((ceiling - floor) / .075) + 1))
    volume = np.empty((len(query), len(levels), 3))
    volume[:, :, :2] = query[:, None, :]
    volume[:, :, 2] = levels
    points = volume.reshape(-1, 3)
    floor_points = np.column_stack((query, np.full(len(query), floor)))

    def coverage(d, v, k, t):
        z, surfaces = _visible_rays(np, points, d, v, k, t)
        fz, fs = _visible_rays(np, floor_points, d, v, k, t)
        height_error = np.full(len(fz), np.inf)
        np.divide(np.abs(fs - fz) * abs(floor - t[2, 3]), fz, out=height_error, where=fz > .025)
        return surfaces > z + .025, height_error <= .035

    free, ground = coverage(depth, valid, intrinsics, transform)
    result.update(current_clear_fraction=round(float(free.mean()), 4),
                  current_floor_fraction=round(float(ground.mean()), 4), memory_frame_ids=[])
    if detail is not None:
        accepted = []
    # Reproject to this exact world sweep; a cached boolean verdict never transfers.
    # Current observations always veto earlier free space. Past external obstacles
    # remain obstacles until the local history is invalidated by contact or aging.
    for old in history:
        if old.get('integrity_error') or abs(floor - old['floor']) > .035:
            continue
        t, k, d, v = old['transform'], old['intrinsics'], old['depth'], old['valid']
        result['memory_frame_ids'].append(old['frame_id'])
        # An old hit can be retired only when the new exposure sees through
        # it. Unknown, out-of-frame and robot-occluded rays cannot clear it.
        prior_cloud = old['cloud']
        if self_mask is not None and len(prior_cloud) and not old.get('unmasked_current'):
            nearby = np.all((prior_cloud[:, :2] >= np.minimum(start[:2], target) - radius - .5)
                            & (prior_cloud[:, :2] <= np.maximum(start[:2], target) + radius + .5), axis=1)
            relevant = nearby & (prior_cloud[:, 2] > floor + .035) & (prior_cloud[:, 2] < ceiling)
            z, seen = _visible_rays(np, prior_cloud[relevant], depth, valid, intrinsics, transform)
            cleared = seen > z + .035
            if cleared.any():
                retain = np.ones(len(prior_cloud), dtype=bool)
                retain[np.flatnonzero(relevant)[cleared]] = False
                prior_cloud = prior_cloud[retain]
                result['superseded_returns'] = result.get('superseded_returns', 0) + int(cleared.sum())
        prior = _obstacles(np, prior_cloud, start, forward, side, distance, floor, ceiling, radius, True)
        if prior['obstacle'] is not None:
            return {**result, **prior, 'status': 'blocked', 'reason': 'observed_obstacle_in_local_memory',
                    'obstacle_frame_id': old['frame_id']}
        neighbour = prior['nearest_obstacle']
        if neighbour and (not result['nearest_obstacle'] or neighbour['estimated_envelope_gap_m']
                          < result['nearest_obstacle']['estimated_envelope_gap_m']):
            result['nearest_obstacle'] = neighbour
        if detail is not None:
            accepted.append(old)
        if result.get('integrity_error') or old.get('veto_only'):
            continue
        extra_free, extra_floor = coverage(d, v, k, t)
        free |= extra_free
        ground |= extra_floor

    result.update(sampled_clear_fraction=round(float(free.mean()), 4),
                  sampled_floor_fraction=round(float(ground.mean()), 4))
    if result.get('integrity_error'):
        return {**result, 'reason': result['integrity_error']}
    if free.all() and ground.all() and not measured['possible_self_or_near_obstacle']:
        return {**result, 'status': 'observed_clear'}
    if detail is not None:
        # Only this diagnostic request owns these references. No projected ray
        # is ever added to a frame, to history or to either measured bitset.
        detail.update(ground=floor_points[~ground], body=points[~free], bounds=bounds,
                      view=(cloud, self_mask, depth, valid, intrinsics, transform),
                      camera=camera, history=accepted)
    missing = query[~ground] if not ground.all() else query[~free.reshape(len(query), -1).all(axis=1)]
    if len(missing):
        focus = missing.mean(axis=0)
        result['missing_world_xy_m'] = focus.round(3).tolist()
        pitch = math.atan2(transform[2, 3] - floor, math.dist(focus, transform[:2, 3]))
        bottom = math.asin(np.clip(-transform[2, 2], -1., 1.)) + math.atan2(
            shape[0] - 1 - intrinsics[1, 2], intrinsics[1, 1])
        if not ground.all() and pitch > bottom + .015:
            result.update(missing_region='near_field_ground', yaw_only_expected_gain='low',
                          extra_pitch_estimate_rad=round(pitch - bottom, 3),
                          recommended_actions=['inspect_downward', 'inspect_from_offset', 'select_observed_alternative'])
        else:
            result.update(missing_region='ground' if not ground.all() else 'body_sweep',
                          recommended_actions=['inspect_from_offset', 'select_observed_alternative'])
    return {**result, 'reason': 'body_envelope_or_ground_not_fully_observed'}


def check_view_segment(sweep, origin, yaw, goal):
    """Re-sample an outbound or exit leg without relocating the measured camera."""
    import numpy as np

    start, target = np.asarray(origin), np.asarray(goal)
    delta = target - start
    distance = math.hypot(*delta)
    result = dict(status='unknown', start_xy_m=origin, target_xy_m=goal)
    return _check_sweep(np, result, start, target, _axes(np, delta, distance, yaw), distance,
                        sweep['bounds'], sweep['view'], sweep['history'])


def projected_gain(sweep, origin, xy, turn):
    """Nominal field-of-view upper bounds for the original missing samples only."""
    import numpy as np

    cloud, mask, depth, _, k, t = sweep['view']
    camera = sweep['camera']
    c, s = math.cos(turn), math.sin(turn)
    rotation = np.array([[c, -s], [s, c]])

    def moved(pose):
        # Rigid planar change about the measured base, preserving lens offset,
        # torso roll/pitch and (for registered depth) the stereo baseline.
        pose = np.array(pose, dtype=float)
        pose[:2, :3] = rotation @ pose[:2, :3]
        pose[:2, 3] = rotation @ (pose[:2, 3] - origin) + xy
        return pose

    points = np.concatenate((sweep['ground'], sweep['body']))
    rgb = moved(camera['world_T_camera'])
    intrinsics = np.asarray(camera['K'], dtype=float)
    z, inside, px, py = _project(np, points, mask.shape, intrinsics, rgb)
    own = mask[py, px] | mask[py+1, px] | mask[py, px+1] | mask[py+1, px+1]
    possible = inside.copy()
    possible[inside] &= ~own
    if camera.get('depth_registration'):
        possible &= _project(np, points, depth.shape, k, moved(t))[1]

    # Measured foreground returns can flag a possible occlusion. A gap in
    # this sparse projection cannot establish visibility at a future pose.
    front = np.full(mask.shape, np.inf)
    for returns in [cloud, *(old['cloud'] for old in sweep['history'] if not old.get('veto_only'))]:
        above = returns[returns[:, 2] > sweep['bounds'][1] + .035]
        distance, valid, u, v = _project(np, above, mask.shape, intrinsics, rgb)
        np.minimum.at(front, (v, u), distance[valid])
    occluded = possible.copy()
    occluded[inside] &= front[py, px] + .025 < z[inside]
    gain = {}
    offset = 0
    for component in ('ground', 'body'):
        total = len(sweep[component])
        if total:
            section = slice(offset, offset + total)
            count = int(possible[section].sum())
            gain[component] = dict(projected=count, missing=total, fraction=count / total,
                                   occlusion_risk=int(occluded[section].sum()))
            offset += total
    return gain


def local_view(observation, frame):
    """Validate and project one archived view without sampling a fictitious sweep."""
    robot = observation['robot']
    view = evaluate_clearance(observation, robot['position_m'][:2], robot['yaw_rad'] + .03,
                              _local=True, **frame)
    if 'cloud' not in view and view.get('source') != 'coarse_depth':
        view.update(integrity_error=view['reason'], integrity_frame_id=view['frame_id'])
    return view


def measured_floor(observation):
    """Apply the existing floor filter even when the camera files cannot be read."""
    import numpy as np

    robot = observation.get('robot') or {}
    try:
        start = np.asarray(robot.get('position_m'), dtype=float)
        if start.shape != (3,) or not np.isfinite(start).all():
            return None
        bounds = _body_bounds(np, robot, start)
    except (TypeError, ValueError, OverflowError):
        return None
    return bounds[1] if bounds else None


def _body_bounds(np, robot, start):
    """Enlarge the measured feet/wrist stance to include the torso and limb motion."""
    points = robot.get('move_points_world_m') or {}
    try:
        ankles = np.array([points[side + '_ankle_roll_link'] for side in ('left', 'right')], dtype=float)
        wrists = np.array([points[side + '_wrist_yaw_link'] for side in ('left', 'right')], dtype=float)
    except (KeyError, TypeError, ValueError):
        return None
    if ankles.shape != (2, 3) or wrists.shape != (2, 3) or not np.isfinite([ankles, wrists]).all():
        return None
    if abs(ankles[0, 2] - ankles[1, 2]) > .10:
        return None
    floor = float(np.mean(ankles[:, 2])) - .035
    radius = max(.27, float(np.linalg.norm(np.concatenate((ankles, wrists))[:, :2] - start[:2], axis=1).max())) + .11
    ceiling = max(float(start[2]) + .78, float(wrists[:, 2].max()) + .10)
    if not .45 <= start[2] - floor <= 1.4 or radius > 1.2:
        return None
    return radius, floor, ceiling


def _back_project(np, x, y, depth, k, transform):
    rays = np.column_stack(((x - k[0, 2]) / k[0, 0], (y - k[1, 2]) / k[1, 1], np.ones(len(depth))))
    return np.einsum('ij,kj->ik', rays, transform[:3, :3]) * depth[:, None] + transform[:3, 3]


def _obstacles(np, cloud, start, forward, side, distance, floor, ceiling, radius, masked):
    obstacles = cloud[(cloud[:, 2] > floor + .035) & (cloud[:, 2] < ceiling)]
    offsets = obstacles[:, :2] - start[:2]
    progress = np.einsum('ij,j->i', offsets, forward)
    cross = np.einsum('ij,j->i', offsets, side)
    distance_from_start = np.hypot(progress, cross)
    distance_from_segment = np.hypot(cross, progress - np.clip(progress, 0, distance))
    in_envelope = distance_from_segment < radius
    possible_self = (distance_from_start < radius) & (not masked)
    # Do not prevent translation away from occupied space already in the starting
    # footprint. A turn can sweep through known external obstacles within that disk.
    new_territory = (distance_from_start >= radius) if distance >= .01 else np.ones(len(obstacles), dtype=bool)
    external = new_territory & ~possible_self
    confirmed = in_envelope & external
    adjacent = external & (progress >= 0.) & (distance_from_segment < radius + .50)

    def describe(index):
        return {'world_xyz_m': obstacles[index].round(3).tolist(),
                'along_route_m': round(float(progress[index]), 3),
                'lateral_m': round(float(cross[index]), 3),
                'height_above_floor_m': round(float(obstacles[index, 2] - floor), 3),
                'estimated_envelope_gap_m': round(float(distance_from_segment[index] - radius), 3)}

    indexes = np.flatnonzero(confirmed)
    obstacle = describe(indexes[np.argmin(distance_from_start[indexes])]) if len(indexes) else None
    neighbors = np.flatnonzero(adjacent)
    nearest = describe(neighbors[np.argmin(distance_from_segment[neighbors])]) if len(neighbors) else None

    # An observed obstacle on each side bounds the free width from above.
    # Avoid comparing points from different axial sections of the path.
    eligible = (progress >= 0) & (progress <= min(distance, 8.)) & external & (np.abs(cross) <= 1.5)
    bins = np.floor(progress[eligible] / .10).astype(int)
    lateral = cross[eligible]
    left = np.full(int(bins.max()) + 1, np.inf) if len(bins) else np.empty(0)
    right = left.copy()
    positive = lateral > 0
    np.minimum.at(left, bins[positive], lateral[positive])
    np.minimum.at(right, bins[~positive], -lateral[~positive])
    widths = left + right
    pairs = np.isfinite(widths)
    return dict(obstacle=obstacle, nearest_obstacle=nearest, obstacle_sample_count=len(indexes),
                possible_self_or_near_obstacle=bool((in_envelope & possible_self).any()),
                observed_width_upper_bound_m=round(float(widths[pairs].min()), 3) if pairs.any() else None,
                two_sided_sections=int(pairs.sum()))


def _coarse_hint(np, vision, result, intrinsics, transform, start, forward, side, distance, floor, ceiling, radius):
    grid = vision.get('depth_grid') or {}
    if not grid:
        return {**result, 'reason': 'full_rgbd_unavailable'}
    try:
        depths = np.asarray(grid['optical_z_m'], dtype=float)
        tile_x, tile_y = grid['tile_size_px']
        ty, tx = np.indices(depths.shape)
        valid = np.isfinite(depths) & (depths > 0)
        cloud = _back_project(np, (tx[valid]+.5)*tile_x-.5, (ty[valid]+.5)*tile_y-.5,
                              depths[valid], intrinsics, transform)
    except (KeyError, TypeError, ValueError, OverflowError):
        return {**result, 'reason': 'invalid_coarse_depth'}
    hint = _obstacles(np, cloud, start, forward, side, distance, floor + .12, ceiling, radius, False)
    return {**result, 'reason': 'coarse_depth_cannot_certify_body_clearance', 'source': 'coarse_depth',
            'coarse_obstacle_hint': hint['obstacle']}


def _swept_columns(np, start, forward, side, distance, radius):
    x, y = np.meshgrid(np.linspace(-radius, distance + radius, math.ceil((distance + 2 * radius) / .075) + 1),
                       np.linspace(-radius, radius, math.ceil(2 * radius / .075) + 1))
    include = np.hypot(x - np.clip(x, 0, distance), y) <= radius
    if distance >= .01:
        # Translation checks new territory; a turn alone must consider the whole turn circle.
        include &= np.hypot(x, y) > radius
    return start[:2] + x[include, None] * forward + y[include, None] * side


def _project(np, points, shape, k, transform):
    optical = np.einsum('ij,jk->ik', points - transform[:3, 3], transform[:3, :3])
    z = optical[:, 2]
    seen = z > .025
    x = np.zeros(len(points))
    y = x.copy()
    x[seen] = k[0, 0] * optical[seen, 0] / z[seen] + k[0, 2]
    y[seen] = k[1, 1] * optical[seen, 1] / z[seen] + k[1, 2]
    seen &= (x >= 0) & (y >= 0) & (x < shape[1] - 1) & (y < shape[0] - 1)
    px, py = x[seen].astype(int), y[seen].astype(int)
    return z, seen, px, py


def _visible_rays(np, points, depth, valid, k, transform):
    z, seen, px, py = _project(np, points, depth.shape, k, transform)
    neighbours = np.array([np.where(valid[py + dy, px + dx], depth[py + dy, px + dx], np.nan)
                           for dy, dx in ((0, 0), (0, 1), (1, 0), (1, 1))])
    surfaces = np.full(len(points), np.nan)
    surfaces[seen] = neighbours.min(axis=0)
    return z, surfaces
