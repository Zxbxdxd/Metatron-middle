# Room 5 CAM4, v2 cell. All distances below are in metres in the indicated
# CAD or measured frame. Only the Toolkit owns motion, capture and elapsed time.
ctx['success'] = False
ctx['outcome'] = dict(status='blocked', phase='entry', reason='not_started')
state = dict(frames=[], identities={}, moved=False, stopped=False)
up = np.array([0., 0., 1.])
hinge = np.array([.0235, .3825, 0.])


def phase(name):
    ctx['outcome']['phase'] = name


def stop(reason, locked=False):
    state['stopped'] = True
    ctx['outcome'].update(status='locked' if locked else 'blocked', reason=reason)
    raise ValueError(reason)


def call(tool, optional=False, **args):
    if state['stopped']:
        stop('episode_end', True)
    cached = robo.observe()
    if cached.get('stopped_reason'):
        stop('stopped', True)
    if tool != 'hold' and cached['task'].get('success') is True:
        stop('terminal_before_verification')
    # A raised transport error may follow a dispatch. Never turn it into a
    # retryable refusal. Host cancellation/budget exceptions remain terminal.
    state['pending'] = tool
    try:
        r = robo.call(tool, **args)
    except RuntimeError as error:
        if str(error) == 'motion_declined':
            stop('host_motion_declined', True)
        raise
    state['pending'] = None
    if not isinstance(r, dict):
        stop('missing_receipt', True)
    status = r.get('status')
    o = r.get('outcome', {})
    if (not isinstance(o, dict) or not isinstance(r.get('observation', {}), dict)):
        stop('malformed_receipt', True)
    signals = (r, o, r.get('observation', {}))
    if (any(row.get(key) for row in signals
            for key in ('stop_run', 'physical_lock', 'physical_state_unknown', 'stopped_reason',
                        'stop_reason', 'error')) or
            any(row.get(k) in ('control_stop', 'attitude_protection', 'timeout', 'disconnected',
                                'unknown', 'transport_lost', 'physical_state_unknown', 'execution_unknown')
                for row in signals for k in ('code','status','reason','execution_status')) or
            o.get('physical_state_changed', r.get('physical_state_changed')) is not r.get('physical_state_changed') or
            status not in ('completed', 'declined')):
        stop(str(r.get('error') or o.get('code') or status or 'unknown_result'), True)
    if status == 'declined' or r.get('declined'):
        if (status != 'declined' or r.get('declined') is not True or r.get('completed') is not True or
                r.get('physical_state_changed') is not False or not r.get('reason') or
                any(row.get('dispatch', 'none') != 'none' or row.get('recoverable') is False
                    or row.get('action_completed') or row.get('physical_state_changed', False) is not False
                    or row.get('execution_status') not in (None, 'not_started', 'not_applicable')
                    for row in signals)):
            stop('ambiguous_decline', True)
        if optional and tool in ('generate_grasps', 'preview_bimanual'):
            return None
        if (optional and tool == 'change_stance' and args.get('held') == [] and
                'stance sweep' in r['reason'] and 'vs depth' in r['reason']):
            if r.get('dispatch', o.get('dispatch')) != 'none':
                stop('no_dispatch_proof', True)
            return None
        stop(r.get('reason') or 'declined')
    if r.get('completed') is not True:
        stop('incomplete_receipt', True)
    if tool in ('move_bimanual', 'change_stance'):
        if r.get('physical_state_changed') is not True or r.get('physics_advanced') is not True:
            stop('unconfirmed_motion', True)
        state['moved'] = True
    elif r.get('physical_state_changed') is not False:
        stop('unexpected_motion', True)
    if r.get('execution_status') == 'obstructed' or r.get('tracking', {}).get('stalled'):
        stop('motion_obstructed')
    if r.get('execution_status', 'completed') != 'completed':
        stop('unknown_execution', True)
    return r


def matrix(value):
    t = np.asarray(value, float)
    if (t.shape != (4, 4) or not np.isfinite(t).all() or
            not np.allclose(t[3], [0., 0., 0., 1.]) or
            not np.allclose(t[:3, :3].T @ t[:3, :3], np.eye(3), atol=.002) or
            np.linalg.det(t[:3, :3]) < .998):
        stop('invalid_transform')
    return t


def frame(first=False):
    if first:
        sample = robo.observe()
        if ctx.get('initial_rgb', sample['vision']).get('frame_id') != sample['vision'].get('frame_id'):
            stop('initial_frame_mismatch')
    else:
        if not state['moved']:
            stop('no_new_view')
        r = call('observe', mode='capture')
        sample = r['observation']
        if r['observation_id'] != sample['vision']['frame_id']:
            stop('exposure_mismatch')
    v = sample['vision']
    fid = v.get('frame_id')
    if (not fid or fid in state['frames'] or v.get('status') != 'captured' or
            v.get('stale') is not False or v.get('calibration') != 'current' or
            v.get('source') != 'sam3_wapr_rgbd' or
            not state.get('time', -1.) < v['frame_time_s'] <= sample['time_s']):
        stop('unusable_frame')
    state['frames'].append(fid)
    state.update(moved=False, time=v['frame_time_s'], sample=sample, vision=v)


def registered(cad):
    v = state['vision']
    items = [r for key, r in v['registered'].items()
             if r.get('cad') == cad and r.get('object_id') == key
             and key not in v.get('invalidated', {}) and r.get('pose_source') == 'current'
             and r.get('source') == v['source'] and r.get('calibration') == 'current'
             and r.get('frame_id') == v['frame_id'] and r.get('observation_id')
             and r.get('frame_time_s') == v['frame_time_s'] == r.get('depth_time_s')
             and r.get('fit_score', 0.) >= .25]
    if len(items) != 1:
        stop(cad + '_not_uniquely_registered')
    item = items[0]
    old = state['identities'].get(cad)
    if old and (item['object_id'] != old['object_id'] or
                (item['instance_id'] != old['instance_id'] and
                 not matches(item.get('associated_from') or {}, old))):
        stop('identity_changed')
    if cad == 'door':
        target = v['targets']['door']
        detected = target['instances'][item['instance_id']]
        component = detected.get('component', {})
        if (target.get('reason') or detected.get('reason') or
                detected.get('object_id') != item['object_id'] or
                component.get('supported') is not True or component.get('region') != 'vertical_handle'):
            stop('unconfirmed_handle')
    state['identities'][cad] = item
    return item, matrix(item['world_T_object'])


def binding(item):
    return dict(object_id=item['object_id'], observation_id=item['observation_id'])


def matches(row, item):
    return (row.get('pose_source') == 'current' and
            all(row.get(k) == item[k] for k in ('object_id', 'observation_id', 'frame_id', 'instance_id')))


def hand(side):
    return state['sample']['robot']['hands'][side]


def fingers(side):
    h = hand(side)
    cmd, enc = np.asarray(h['command_rad']), np.asarray(h['encoder_rad'])
    if cmd.shape != (6,) or enc.shape != (6,) or not np.isfinite(cmd - enc).all():
        stop('finger_feedback_missing')
    return cmd - enc


def arm_ok(fit):
    return fit.get('flags') == [] and 0. < fit.get('wrist_reach_fraction', 0.) <= 1.


def preview(rows, mode='direct'):
    r = call('preview_bimanual', optional=True, segments=rows, clearance_mode=mode)
    if not r:
        return None
    approved = rows if mode == 'direct' else r.get('clear_segments')
    a = r['assessment']
    env = a.get('environment', {})
    visibility = env.get('visibility', {})
    if (not approved or a.get('feasible') is not True or a.get('issues') != [] or
            a.get('arm_issues') != [] or not 0. <= a['max_tilt_deg'] < 20. or
            not min(a['com_margin_mm'], a['capture_margin_mm']) > 0. or
            env.get('checked') is not True or env.get('stale') is not False or
            env.get('frame_id') != state['frames'][-1] or env.get('hits') != [] or
            (visibility.get('required') and visibility.get('gaps')) or
            len(r['plan_envelope']) != len(approved)):
        return None
    for seg, plan in zip(approved, r['plan_envelope']):
        for side in ('left', 'right'):
            if side in seg and (not arm_ok(a['arm_fit'][side]) or
                                not plan['arm_clearance'][side]['min_rad'] >= 0.):
                return None
    bindings = r.get('registration_bindings')
    if not isinstance(bindings, list) or len(bindings) != len(approved):
        return None
    for seg, pair in zip(approved, bindings):
        if 'registration' in seg and pair.get('rigid') != seg['registration']:
            return None
        for side in ('left', 'right'):
            target = seg.get(side, {})
            if 'candidate' in target and pair.get(side, {}).get('candidate') != target['candidate']:
                return None
            if 'contact_object_id' in target and (
                    pair.get(side, {}).get('object_id') != target['contact_object_id'] or
                    pair.get(side, {}).get('observation_id') != target['contact_observation_id']):
                return None
    state['bindings'] = bindings
    return approved


def execute(approved):
    if not approved:
        stop('no_feasible_route')
    v = robo.observe()['vision']
    if v.get('frame_id') != state['frames'][-1] or v.get('stale') is not False:
        stop('preview_expired')
    r = call('move_bimanual', segments=approved)
    track = r.get('tracking', {})
    if (r.get('registration_bindings') != state.pop('bindings') or
            r.get('execution_status') != 'completed' or track.get('available') is not True or
            track.get('stalled') is not False or len(r.get('hand_readbacks', [])) != len(approved)):
        stop('unconfirmed_endpoint', True)
    for side in ('left', 'right'):
        if any(side in row for row in approved):
            read = r['hand_readbacks'][-1].get(side, {})
            residual = np.asarray(read.get('remaining_mm', []))
            rotation = np.asarray(read.get('remaining_rotvec_rad', []))
            if (not 0 <= track[side]['mm'] <= 26. or not 0 <= track[side]['deg'] <= 20. or
                    residual.shape != (3,) or rotation.shape != (3,) or
                    not np.linalg.norm(residual) <= 26. or
                    not np.linalg.norm(rotation) <= math.radians(20)):
                stop('wrist_residual')
    return r


def move(rows):
    return execute(preview(rows))


def surface(item):
    r = call('register_support_surface', **binding(item))
    p = r.get('patch') or {}
    bounds = p.get('bounds_object_m')
    # This is a geometric landing opportunity, not evidence of applied load.
    if (not matches(r, item) or r.get('found') is not True or
            not bounds or not all(bounds[0][j] <= 0 <= bounds[1][j] for j in (0, 1)) or
            not p['normal_world'][2] >= .993 or
            not abs(p['offset_m'] - item['profile']['bounds'][0][2]) <= .012):
        stop('missing_support_under_cup')


def grip(item, side, tail):
    cup = side == 'right'
    choices = [('body', 'power_wrap'), ('upper', 'tripod'), ('body', 'tripod')] if cup else [
        ('vertical_handle', 'tripod'), ('vertical_handle', 'hook')]
    for region, kind in choices:
        r = call('generate_grasps', optional=True, side=side, object_region=region,
                 grasp_type=kind, **binding(item))
        if not r or r.get('found') is not True:
            continue
        for c in r['candidates'][:5]:
            if (c.get('feasible') is not True or c.get('issues') != [] or
                    c['side'] != side or not matches(c['registration'], item) or
                    not arm_ok(c['arm_fit'])):
                continue
            rows = [dict(seconds=seconds, **{side: dict(candidate=c['id'], stage=stage)})
                    for stage, seconds in [('pregrasp', .9), ('grasp', .52), ('squeeze', .54)]]
            approved = preview(rows + tail, 'approach')
            if approved:
                return execute(approved)
    stop('no_reachable_' + item['cad'] + '_grasp')


def carried():
    item, cup = registered('cup')
    palm = matrix(hand('right')['fk'])
    local = palm[:3, :3].T @ (cup[:3, 3] - palm[:3, 3])
    if (not fingers('right').max() > .012 or not cup[2, 2] > math.cos(math.radians(50)) or
            not np.linalg.norm(local - state['load']) <= state['radius']):
        stop('unconfirmed_carry')
    return item, cup


def transport(item, via):
    r = call('rigid_hand_path', hands=['right'], use_measured=True, via=via, **binding(item))
    if (not matches(r, item) or len(r['segments']) != len(via) or
            any(not matches(s['registration'], item) for s in r['segments'])):
        stop('payload_binding_mismatch')
    move(r['segments'])


def delta(seconds, side, displacement, release=False):
    target = dict(delta_m=displacement.tolist())
    if release:
        target['joints_rad'] = state['rest'][side]
    return dict(seconds=seconds, **{side: target})


def pivot(door):
    return door[:3, 3] + door[:3, :3] @ hinge


def opening():
    item, leaf = registered('door')
    closed = state['closed']
    rel = closed[:3, :3].T @ leaf[:3, :3]
    angle = math.atan2(-rel[1, 0], rel[0, 0])
    if (not np.linalg.norm(pivot(leaf) - pivot(closed)) <= state['radius'] or
            not rel[2, 2] > .98):
        stop('inconsistent_hinge')
    return item, leaf, angle


def passage():
    item, leaf, angle = opening()
    # Project observed panel corners into the closed frame. Check the full
    # insertion lane, allowing room for both the cup and the carrying hand.
    lo, hi = item['profile']['bounds']
    inner = min((state['closed'][:3, 1] @ (leaf[:3, 3] - state['closed'][:3, 3] +
                 leaf[:3, :3] @ [x, y, z])) for x in (lo[0], hi[0])
                for y in (lo[1], hi[1]) for z in (lo[2], hi[2]))
    if not 0. < angle < math.pi or inner <= .116 + 2 * state['radius']:
        stop('doorway_not_clear')
    return item, leaf, angle


def close_door():
    door, leaf, angle = passage()
    rows = []
    # B74 palm geometry at measured start, then successive panel poses
    # about the observed hinge. The contact is unloaded before withdrawal.
    for i in range(8):
        yaw = -angle * (1. - max(0, i - 1) / 6.)
        rot = state['closed'][:3, :3] @ np.array([
            [math.cos(yaw), -math.sin(yaw), 0.],
            [math.sin(yaw), math.cos(yaw), 0.], [0., 0., 1.]])
        normal = rot[:, 0]
        anchor = pivot(leaf) - .281 * rot[:, 1] - .009 * normal - .017 * rot[:, 2]
        request = call('palm_contact_pose', side='left', zone='palm',
                       anchor_world=anchor.tolist(), normal_world=normal.tolist(),
                       fingers_world=(-rot[:, 2]).tolist(), clearance_m=.058 if i == 0 else 0.,
                       joints_rad=[.46, .28, .46, .46, .46, .46])
        if request.get('self_overlap') is not False:
            stop('press_geometry')
        pose = dict(request['pose'])
        if i == 7:
            pose.update(contact_object_id=door['object_id'], contact_observation_id=door['observation_id'])
        rows.append(dict(left=pose, seconds=1.1 if i == 0 else .52))
    forward = state['closed'][:3, 0]
    rows.extend([delta(.57, 'left', -.05 * forward),
                 delta(.76, 'left', -.152 * forward, True)])
    # Only the final segment may declare an explicit contact. Keep the
    # pressure and the measured separation as separate bound plans.
    move(rows[:8])
    frame()
    door, leaf, angle = opening()
    if abs(angle) > .15:
        stop('closure_not_reached')
    move(rows[8:])


def settled():
    robot = robo.observe()['robot']
    speed = np.asarray(robot['dq_rad_s'])
    if (speed.shape != (29,) or not np.isfinite(speed).all() or
            not matrix(robot['base_T'])[2, 2] > math.cos(math.radians(20.))):
        stop('unverified_stance')
    return np.max(np.abs(speed)) <= .20


def settle(when):
    # Only passive observation of measured joints. No new RGB-D exposure.
    for wait in range(2):
        if settled():
            return
        dwell = call('hold', seconds=.30)
        if dwell.get('physics_advanced') is not True or dwell.get('seconds', 0.) < .30:
            stop('settle_unconfirmed', True)
    if not settled():
        stop('unsettled_' + when + '_stance')


def useful_step(move_xy, turn, actual, angle):
    if (actual.shape != (2,) or not np.isfinite(actual).all() or
            not abs(angle - turn) <= .16):
        return False
    length = np.linalg.norm(move_xy)
    turned = abs(turn) >= .12 and abs(angle) >= .12 and angle * turn > 0.
    if length < .01:
        return turned and np.linalg.norm(actual) <= .16
    axis = move_xy / length
    progress = actual @ axis
    sideways = abs(axis[0] * actual[1] - axis[1] * actual[0])
    return (sideways <= .15 and 0. <= progress <= length + .12 and
            (progress >= .06 or turned))


def tuck_for_step():
    # Preflight a compact empty-handed posture from this frame's measured
    # wrists, with no finger action. Do not reuse this preview after motion.
    base = matrix(state['sample']['robot']['base_T'])
    row = dict(seconds=1.35)
    for side, sign in [('left',1.), ('right',-1.)]:
        start = matrix(hand(side)['fk'])[:3,3]
        point = base[:3,3] + base[:3,:3] @ [.094,sign*.253,.088]
        row[side] = dict(delta_m=(point - start).tolist(), use_measured=True)
    return preview([row])


def walk(shift, yaw):
    if np.linalg.norm(shift) < .09 and abs(yaw) < .12:
        stop('no_useful_view_change')
    phase('stance')
    compact = state.pop('near_counter',False)
    plan = tuck_for_step() if compact else None
    if not plan:
        plan = preview([dict(seconds=1.2, left=dict(use_measured=True),
                             right=dict(use_measured=True))], 'retract')
    execute(plan)
    # Sole forces are not exposed in CAM4. Rate checks cannot certify load.
    # The original stance planner and worker still check the whole sweep.
    settle('before')
    choices = [(shift, yaw)]
    if np.linalg.norm(shift) >= .19:
        choices.append((.60 * shift, 0.))
    if np.linalg.norm(shift) >= .09 and abs(yaw) >= .20:
        choices.append((np.zeros(2), yaw))
    for move_xy, turn in choices:
        step = call('change_stance', optional=True, xy_m=move_xy.tolist(), yaw_rad=turn, held=[])
        if step is None:
            # No successful motion to settle or expose. A host may instead
            # latch a declined motion and terminate the cell before return.
            if not settled():
                stop('unsettled_decline')
            continue
        actual = np.asarray(step['actual_xy_m'])
        angle = step['actual_yaw_rad']
        # A partial approach is useful when it moves in the intended
        # direction. Replan entirely from the next measured pose and image.
        if (step.get('held') != [] or step.get('vision_stale') is not True or
                step.get('held_clearance') not in (None, 'not_applicable') or
                not useful_step(move_xy, turn, actual, angle)):
            stop('stance_not_reached')
        settle('after')
        frame()
        return
    stop('stance_sweep_blocked')


def cup_waypoint(base, point):
    # CAM4 has a tall cabinet on the right of the counter. Use the heading
    # after the initial search turn as the approach direction. Carry only a
    # travel direction across exposures, never a past cup/door position.
    bearing = math.atan2(point[1],point[0])
    if 'counter_heading' not in state:
        state['counter_heading'] = math.atan2(base[1,0],base[0,0])
        if bearing >= .40:
            return .35 * point[:2] / np.linalg.norm(point[:2]), min(.42,bearing)
    heading = state['counter_heading'] - math.atan2(base[1,0],base[0,0])
    heading = math.atan2(math.sin(heading),math.cos(heading))
    forward = np.array([math.cos(heading),math.sin(heading)])
    left = np.array([-forward[1],forward[0]])
    x,y = point[:2] @ forward,point[:2] @ left
    if x <= 0.:
        stop('unreliable_view')
    # Traverse the aisle while there is still depth for the hand sweep.
    # Turn towards the front as the lateral offset is taken out by stepping.
    if y > .225:
        transverse = min(.33, y - .035)
        shift = transverse*left + min(.025, max(0., x - .72))*forward
        correction = math.atan2(y - transverse, x)
        return shift, float(np.clip(heading + correction, -.26, .26))
    if x > .535:
        if x <= .80:
            state['near_counter'] = True
            # Rotating while stepping would swing the outer wrist towards
            # the front edge. Keep both arms close and bound the full step.
            step = min(.18, x-.405)
            side = float(np.clip(y+.018,-.070,.090))
            offset = step*forward + side*left
            return offset * min(1.,.18/np.linalg.norm(offset)), 0.
        side = float(np.clip(y - .02, -.14,.14))
        return .29*forward + side*left, float(np.clip(heading, -.23,.23))
    if abs(bearing) >= .16:
        return np.zeros(2), float(np.clip(bearing,-.40,.40))
    stop('missing_view_direction')


def locate():
    # Up to eight distinct empty-handed waypoints. A bearing alone
    # permits a search turn but no contact or translation.
    for attempt in range(9):
        v = state['vision']
        visible = [r.get('cad') for r in v['registered'].values()
                   if r.get('pose_source') == 'current' and r.get('frame_id') == v['frame_id']]
        targets = [registered(cad) for cad in ('cup', 'door') if cad in visible]
        base = matrix(state['sample']['robot']['base_T'])
        shift = np.zeros(2)
        yaw = 0.
        if len(targets) == 2:
            cup, door = targets[0][1], targets[1][1]
            middle = (cup[:3, 3] + door[:3, 3]) / 2
            local = base[:3, :3].T @ (middle - base[:3, 3])
            if .27 <= local[0] <= .525 and abs(local[1]) <= .18:
                return targets
            # The fitted door gives a better normal than the search turn.
            # Do not turn a successful distant registration into a direct
            # reach across the cabinet. Keep using the same aisle approach.
            if door[2,2] < .96 or (door[:3,3] - base[:3,3]) @ door[:3,0] <= 0.:
                stop('inconsistent_door_normal')
            state['counter_heading'] = math.atan2(door[1,0],door[0,0])
            point = base[:3,:3].T @ (cup[:3,3] - base[:3,3])
            if (cup[:3,3] - base[:3,3]) @ door[:3,0] > .535:
                shift,yaw = cup_waypoint(base,point)
            else:
                shift = np.clip([local[0] - .405, local[1]], -.18, .18)
        else:
            rays = [row['bearing_rad'] for key, row in v.get('navigation_only', {}).items()
                    if key.split('_')[0] in ('door', 'cup') and row.get('bearing_rad') is not None]
            if len(rays) == 1 and .12 <= abs(rays[0]) <= math.pi / 2:
                yaw = float(np.clip(rays[0], -.45, .45))
            elif targets:
                point = base[:3, :3].T @ (targets[0][1][:3, 3] - base[:3, 3])
                if point[0] <= 0.:
                    stop('unreliable_view')
                if targets[0][0]['cad'] == 'cup':
                    shift, yaw = cup_waypoint(base, point)
                else:
                    yaw = float(np.clip(math.atan2(point[1], point[0]), -.42, .42))
                    if abs(yaw) < .12:
                        stop('missing_view_direction')
            elif (attempt == 0 and v['targets']['door'].get('reason') == 'ambiguous_alias'
                  and v['targets']['door'].get('found') is True):
                # One leftward search turn only. The ambiguous mask supplies
                # neither a position nor a bearing. Request no translation.
                yaw = math.radians(18.)
            else:
                stop('missing_view_direction')
        if attempt == 8:
            stop('view_budget')
        walk(shift, yaw)


def run():
    phase('locate')
    frame(first=True)
    (cup_id, cup), (door_id, door) = locate()
    state['rest'] = {s: list(hand(s)['command_rad']) for s in ('left', 'right')}
    state['radius'] = float(cup_id['profile']['bounds'][1][0])
    if not .01 < state['radius'] < .10:
        stop('invalid_cup_bounds')
    phase('pickup')
    surface(cup_id)
    lifted = grip(cup_id, 'right', [delta(.74, 'right', .093 * up)])
    frame()
    item, raised = registered('cup')
    palm = matrix(hand('right')['fk'])
    state['load'] = palm[:3, :3].T @ (raised[:3, 3] - palm[:3, 3])
    palm_travel = np.asarray(lifted['hand_readbacks'][-1]['right']['measured_delta_mm']) / 1000
    if (not raised[2, 3] - cup[2, 3] > .052 or
            not np.linalg.norm(raised[:3, 3] - cup[:3, 3] - palm_travel) <= state['radius'] or
            not np.linalg.norm(state['load']) < .20):
        stop('lift_unconfirmed')
    item, raised = carried()
    phase('clear_sweep')
    door_id, door = registered('door')
    fwd, lateral = door[:3, 0], door[:3, 1]
    safe = raised[:3, 3] - .135 * fwd - .195 * lateral + .019 * up
    # Keep the vessel outside the closed leaf's free edge over the pull.
    edge = door_id['profile']['bounds'][0][1]
    safe -= lateral * max(0., (safe - door[:3, 3]) @ lateral - edge + 2 * state['radius'])
    transport(item, [dict(seconds=1.2, origin_world_m=safe.tolist(), level=True)])
    frame()
    item, moved = carried()
    door_id, door = registered('door')
    if (not np.linalg.norm(moved[:3, 3] - safe) <= state['radius'] or
            not (moved[:3, 3] - door[:3, 3]) @ door[:3, 1] < edge - state['radius']):
        stop('payload_not_clear')
    state['closed'] = door
    fwd, lateral = door[:3, 0], door[:3, 1]
    phase('pull')
    # Six incremental rotations about the registered handle's actual pivot.
    pull = []
    last = 0.
    for angle in (.14, .34, .60, .87, 1.16, 1.46):
        pull.append(dict(seconds=.46, left=dict(pivot_m=pivot(door).tolist(),
                          rotvec=((last - angle) * door[:3, 2]).tolist())))
        last = angle
    grip(door_id, 'left', pull)
    frame()
    carried()
    door_id, leaf, angle = opening()
    if angle < 1. or np.linalg.norm(matrix(hand('left')['fk'])[:3, 3] - leaf[:3, 3]) > .20:
        stop('handle_slip_or_short_pull')
    phase('release_handle')
    move([dict(seconds=.4, left=dict(joints_rad=state['rest']['left'])),
          delta(.68, 'left', -.096 * fwd + .018 * lateral + .012 * up)])
    frame()
    if np.max(np.abs(fingers('left'))) > .085:
        stop('handle_not_released')
    phase('insert')
    door_id, leaf, angle = passage()
    item, moved = carried()
    origin = pivot(leaf) - door[:3, :3] @ hinge
    destination = origin + door[:3, :3] @ [.128, .116, -.076]
    mouth = origin + door[:3, :3] @ [-.115, .076, -.015]
    transport(item, [dict(seconds=1.36, origin_world_m=mouth.tolist(), level=True),
                     dict(seconds=1.38, origin_world_m=(destination + .061 * up).tolist(), level=True),
                     dict(seconds=.74, origin_world_m=destination.tolist(), level=True)])
    frame()
    phase('land')
    item, landed = registered('cup')
    if np.linalg.norm(landed[:3, 3] - destination) > state['radius'] or landed[2, 2] < .98:
        stop('landing_not_reached')
    surface(item)
    phase('release_cup')
    move([dict(seconds=.74, right=dict(joints_rad=state['rest']['right'])),
          delta(.54, 'right', -.055 * fwd - .040 * lateral + .006 * up)])
    frame()
    item, released = registered('cup')
    if (np.linalg.norm(landed[:3, 3] - released[:3, 3]) > .012 or
            np.max(np.abs(fingers('right'))) > .085):
        stop('release_unconfirmed')
    surface(item)
    phase('withdraw')
    move([delta(1.34, 'right', -.230 * fwd - .012 * lateral + .035 * up),
          delta(1.02, 'right', -.153 * fwd - .138 * lateral + .048 * up)])
    frame()
    item, placed = registered('cup')
    right = matrix(hand('right')['fk'])[:3, 3]
    if (np.linalg.norm(placed[:3, 3] - released[:3, 3]) > .012 or
            not (right - origin) @ fwd < -.20):
        stop('withdrawal_unconfirmed')
    phase('close')
    close_door()
    phase('verify')
    hold = call('hold', seconds=2.08)
    if hold.get('physics_advanced') is not True or hold.get('seconds', 0) < 2.:
        stop('hold_unconfirmed', True)
    # The CAM4 host permits passive hold alone once the independent judge
    # has accepted. If not yet terminal, check the unloaded panel for rebound.
    if robo.observe()['task'].get('success') is not True:
        frame()
        door_id, leaf, angle = opening()
        if abs(angle) > .08:
            stop('door_rebounded')
    if robo.observe()['task'].get('success') is not True:
        stop('task_unverified')
    ctx['success'] = True
    ctx['outcome'].update(status='verified', reason='public_task_success')


try:
    run()
except (ValueError, KeyError, TypeError, IndexError, ArithmeticError, RuntimeError) as error:
    if not state['stopped']:
        ctx['outcome'].update(status='locked' if state.get('pending') else 'blocked',
                              reason='tool_result_unknown' if state.get('pending') else 'invalid_public_data')
ctx['frames'] = state['frames']
