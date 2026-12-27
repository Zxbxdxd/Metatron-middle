"""Host skill for approaching an accepted observed grasp stance, without closing fingers."""
from math import cos, sin, dist, isfinite, remainder, tau
from .held_sweep import contact, transport

NAME = 'approach_grasp'
PREPARATION_FIELDS = ('object_id', 'observation_id', 'status', 'suggested_stance',
                      'repeat_prepare_arguments')
CONTRACT = {
    'description': ('Accept a prepare_grasp stance. For its receipt p pass preparation=p, '
                    'or **p["approach_grasp_arguments"]. p["approach"] is only a path diagnostic. '
                    'Walk checked segments with measured feedback and preview again at arrival. '
                    'Unknown segments require explicit exploration. Never closes the hand. '
                    'completed means the loop returned; only ready plus grasp_arguments permits grasp.'),
    'parameters': {'type': 'object', 'required': ['preparation'], 'additionalProperties': False,
                   'properties': {'preparation': {'type': 'object', 'required': list(PREPARATION_FIELDS)},
                                  'allow_exploration': {'type': 'boolean', 'default': False},
                                  'max_steps': {'type': 'integer', 'minimum': 1, 'maximum': 12, 'default': 12}}}
}
REQUIRED = {'prepare_grasp', 'move_base', 'settle_base', 'build_move_reference', 'observe'}
OPTIONAL_STANCE = 'grasp_adjustment_recommended'
ACCEPT = ('closer_stance_required', 'closer_stance_recommended', 'load_stance_recommended', OPTIONAL_STANCE)


def inputs(preparation):
    return {key: preparation[key] for key in PREPARATION_FIELDS if key in preparation}


def validate_preparation(prep, *, push=False):
    """Check the complete handoff before opening an intent or sampling the world."""
    message = ('approach_grasp not dispatched: pass preparation=p from prepare_grasp '
               "or **p['approach_grasp_arguments']. p['approach'] only describes the path.")
    if not isinstance(prep, dict) or not all(key in prep for key in PREPARATION_FIELDS):
        raise ValueError(message)
    req = prep['repeat_prepare_arguments']
    stance = prep['suggested_stance']
    if (not isinstance(req, dict) or not isinstance(stance, dict)
            or prep['status'] not in (('push_target_available',) if push else ACCEPT)
            or req.get('side', 'right') not in ('left','right')
            or any(not isinstance(prep[k], str) or not prep[k] or req.get(k) != prep[k]
                   for k in ('object_id','observation_id'))
            or req.get('intent', 'grasp') not in (('push',) if push else ('grasp', 'grasp_and_push','pull'))):
        raise ValueError(message + ' Use the matching prepare_grasp stance and observation.')
    goal = stance.get('target_xy_m')
    if (not isinstance(goal, (list, tuple)) or len(goal) != 2
            or not all(type(v) in (int, float) and isfinite(v)
                       for v in (*goal, stance.get('target_yaw_rad')))):
        raise ValueError(message + ' Expected finite target_xy_m and target_yaw_rad.')


def _binding(obs, obj, oid, side):
    hands = obs.get('registered_targets_by_hand') or {}
    focus = obs.get('registered_grasp_object') or {}
    if hands and side:
        candidates = [hands.get(side)]
    else:
        candidates = [focus, *hands.values()]
    for binding in candidates:
        if (isinstance(binding, dict) and binding.get('object_id') == obj
                and binding.get('observation_id') == oid and binding.get('current') is not False
                and (binding.get('active') is True or (binding is focus and 'active' not in binding))
                and (not side or binding.get('side') in (None, side))):
            return binding
    return {}


def bind_preparation(preparation, arguments, obs):
    """Copy a resolved region once, only for a matching live registration.
    Old workers omit the default region from repeat_prepare_arguments.
    """
    repeat = preparation.get('repeat_prepare_arguments')
    if not isinstance(repeat, dict):
        return preparation
    obj, oid = preparation.get('object_id'), preparation.get('observation_id')
    query = preparation.get('query') or {}
    side = repeat.get('side') or query.get('side') or arguments.get('side')
    if (not obj or not oid or side not in ('left', 'right')
            or any(source.get(k, v) != v for source in (repeat, query, arguments)
                   for k, v in (('side', side), ('object_id', obj), ('observation_id', oid)))):
        return preparation
    binding = _binding(obs, obj, oid, side)
    visual = (obs.get('objects') or {}).get(obj) or {}
    if (not binding or visual.get('observation_id') != oid or visual.get('disturbed')
            or obs.get('stopped_reason')):
        return preparation
    result = dict(repeat, side=side, object_id=obj, observation_id=oid)
    # Keep explicit choices (including conflicts) so verification rejects a mismatch.
    for source in (arguments, query):
        if source.get('object_region') is not None:
            result.setdefault('object_region', source['object_region'])
    if (binding.get('object_region') is not None and binding.get('current') is True
            and (obs.get('registered_targets_by_hand') or {}).get(side) is binding):
        result.setdefault('object_region', binding['object_region'])
    return dict(preparation, repeat_prepare_arguments=result)


def binding_issue(obs, obj, oid, region, side=None):
    reg = _binding(obs, obj, oid, side)
    visual = (obs.get('objects') or {}).get(obj) or {}
    if obs.get('stopped_reason'):
        return 'robot_stopped'
    if (reg.get('object_id') != obj or reg.get('observation_id') != oid
            or reg.get('object_region') != region or visual.get('observation_id') != oid
            or visual.get('disturbed')):
        return 'target_disturbed'
    carried = _other_load(obs,obj)
    fingers = (obs.get('tactile') or {}).get('target_contact_fingers') or {}
    if obs.get('contacts') or any(tips for side,tips in fingers.items()
            if not (carried and carried[0]!=obj and carried[1]==side)):
        return 'contact_or_stopped'


def _new_observation(previous, obs, obj, oid):
    """Report a refreshed instance, without treating its previous candidates as current."""
    view = (obs.get('objects') or {}).get(obj) or {}
    current = view.get('observation_id')
    if (not current or current == oid or obs.get('contacts') or obs.get('stopped_reason')
            or obs.get('time_s') is None or view.get('time_s') != obs['time_s']
            or any(((obs.get('tactile') or {}).get('target_contact_fingers') or {}).values())):
        return None
    for sample, frame in ((previous, oid), (view, current)):
        identity = sample.get('identity') or {}
        if (sample.get('source') != 'simulator_truth' or sample.get('disturbed')
                or identity.get('status') != sample['source'] or identity.get('object_id') != obj
                or any(token != frame for token in (sample.get('observation_id'), sample.get('frame_id'),
                                                    identity.get('frame_id')))):
            return None
    if all(view['identity'].get(key) and view['identity'][key] == previous['identity'].get(key)
           for key in ('mesh_sha256','instance_id')):
        return current


def _other_load(obs,obj):
    measured=transport(obs) or contact(obs)
    if measured and measured[0]!=obj and measured[1] in ('left','right'):
        hand=(obs.get('hand_resources') or {}).get(measured[1]) or {}
        if hand.get('transport') or hand.get('state')=='stable_hold':
            return measured


def approach_load(obs, prep):
    """Transfer only a confirmed load on the other hand to the approach sweep."""
    held = _other_load(obs, prep.get('object_id'))
    req = prep.get('repeat_prepare_arguments') or {}
    side = req.get('side')
    obj, oid = prep.get('object_id'), prep.get('observation_id')
    if (not held or not obj or not oid or held[0] == obj or side not in ('left', 'right')
            or held[1] == side or (obs.get('hand_resources', {}).get(side) or {}).get('occupied')
            or binding_issue(obs, obj, oid, req.get('object_region'), side)):
        return None
    return held


def run(robot, preparation, allow_exploration=False, max_steps=12):
    if type(max_steps) is not int or not 1 <= max_steps <= 12 or type(allow_exploration) is not bool:
        raise ValueError('Expected 1..12 steps and a boolean exploration choice')
    return _approach(robot, preparation, allow_exploration, max_steps, push=False)


def _palm_retreat(obs, obj, plan, axis):
    """Withdraw unladen wrists once, then require a fresh full-body sweep."""
    checks = plan.get('checks') or []
    visual = (obs.get('objects') or {}).get(obj) or {}
    instance = (visual.get('identity') or {}).get('instance_id') or ''
    if not checks or not instance.startswith('body:') or not instance[5:]:
        return None
    right = left = False
    for check in checks:
        obstacle = check.get('nearest_obstacle') or {}
        moving = obstacle.get('moving_body') or ''
        if check.get('movement_gate') != 'navigation_clearance_blocked':
            return None
        if (obstacle.get('body') == instance[5:]
                and (moving.startswith('robot_1/revo2_right/') or moving=='robot_1/right_wrist_yaw_link')):
            right = True
        elif obstacle.get('body') == 'world' and moving.startswith('robot_1/revo2_left/'):
            left = True
        else:
            return None
    if not right:
        return None
    body = obs['robot']
    points = dict(body.get('move_points_world_m') or {})
    wrist = points.get('right_wrist_yaw_link')
    if not wrist or len(points) != 5:
        return None
    points['right_wrist_yaw_link'] = [wrist[0]-.10*axis[0], wrist[1]-.10*axis[1], wrist[2]+.035]
    if left:
        commands = ((body.get('hands') or {}).get('left') or {}).get('command_rad')
        pose = points.get('left_wrist_yaw_link')
        if (not pose or not commands or body.get('yaw_rad') is None or obs.get('contacts')
                or any((obs.get('tactile') or {}).get('target_contact_fingers', {}).values())
                or any(not isfinite(x) or abs(x) > .20 for x in commands.values())):
            return None
        c, s = cos(body['yaw_rad']), sin(body['yaw_rad'])
        points['left_wrist_yaw_link'] = [pose[0]+.10*c+.065*s, pose[1]+.10*s-.065*c, pose[2]+.08]
    return dict(points_world_m=points, duration_s=1.25)


def _at_palm_patch(prep, body, remaining):
    """A caster swivel can shift the nominal stance sideways without losing reach."""
    patch = (prep.get('region_advice') or {}).get('push_point_world_m')
    if not patch or remaining > .12:
        return False
    yaw = body['yaw_rad']
    dx, dy = (patch[i] - body['position_m'][i] for i in range(2))
    forward = dx*cos(yaw) + dy*sin(yaw)
    left = dy*cos(yaw) - dx*sin(yaw)
    # Preserve the measured depth of the registered stroke. Only accept
    # a modest sideways change with the palm still facing the same patch.
    return .43 <= forward <= .51 and .02 <= left <= .18


def _approach(robot, preparation, allow_exploration, max_steps, *, push):
    from .scene_truth import full_space
    validate_preparation(preparation, push=push)
    obs = robot.observe()
    prep = bind_preparation(preparation, {}, obs)
    initial_load = approach_load(obs, prep)
    request = dict(prep['repeat_prepare_arguments'])
    request.pop('auto_raise', None)
    obj, oid = prep['object_id'], prep['observation_id']
    initial_view = (obs.get('objects') or {}).get(obj) or {}
    stance = prep['suggested_stance']
    goal = stance['target_xy_m']
    side = request.get('side', 'right')
    call = robot._approach_call
    history = []
    withdrew = False
    if 'time_s' not in obs and not full_space(robot):
        # The normal preflight and finish() both need the initial clock.
        return dict(robot._navigation.approach_integrity(obs), status='unknown', completed=True,
                    ready=False, observation=obs, object_id=obj, observation_id=oid, steps=history)
    initial = obs['time_s']
    start_range = dist(obs['robot']['position_m'][:2], goal)
    previous = None
    stagnant = 0

    def finish(status, **details):
        if status in ('step_budget_reached', 'exploration_required', 'path_deviation_exceeded',
                      'base_still_unsettled'):
            details['resume_preparation'] = inputs(prep)
        if status == 'target_disturbed':
            details['next_skill'] = 'locate_visible_object'
            # In full space, prepare_grasp itself registers the newly measured
            # pose. In camera mode only a fresh visual registration can do so.
            if history and full_space(robot):
                current = _new_observation(initial_view, obs, obj, oid)
                if current:
                    details.update(next_skill='prepare_grasp', reason='target_observation_changed',
                                   current_observation_id=current)
        return dict(completed=True, ready=False, status=status, object_id=obj, observation_id=oid,
                    observation=obs, suggested_stance=stance, steps=history,
                    remaining_m=dist(obs['robot']['position_m'][:2], goal),
                    physics_advanced=obs['time_s'] != initial, **details)

    def check():
        issue = binding_issue(obs, obj, oid, request.get('object_region'), side)
        if not issue and initial_load and approach_load(obs, prep) != initial_load:
            return 'carry_state_changed'
        return issue

    def integrity_stop(plan):
        return finish(plan['movement_gate'], movement_gate=plan['movement_gate'],
                      reason=plan['reason'], approach=plan)

    def unsettled(brake):
        return finish('base_still_unsettled', reason=brake.get('status'),
                      arrival=brake.get('arrival'), carry=brake.get('carry'),
                      grasp_handoff=brake.get('grasp_handoff'), retained_for_replanning=True)

    for index in range(max_steps + 1):
        issue = check()
        if issue:
            return finish(issue)
        body = obs['robot']
        needs_brake = (body.get('settling') or {}).get('steering_ready') is False
        plan = None
        vision = obs.get('vision') or {}
        if (needs_brake or push or not vision.get('frame_id') or vision.get('frame_time_s') != obs['time_s']):
            # These branches can dispatch a brake, recheck or capture before
            # the ordinary step planner gets to inspect the active evidence.
            issue = robot._navigation.approach_integrity(obs)
            if issue and issue.get('movement_gate') == 'navigation_integrity_blocked':
                return integrity_stop(issue)
        if needs_brake and initial_load and not push and index < max_steps:
            # A loaded translation has its own tracking and end brake. Forcing
            # an extra stationary brake between the wrist and gait can itself
            # drive the base out of the corridor. Keep the gate for pivots.
            candidate = robot._navigation.grasp_step(prep, previous=previous)
            if candidate.get('integrity_error') or candidate.get('movement_gate') == 'navigation_integrity_blocked':
                return integrity_stop(candidate)
            step = candidate.get('step') or {}
            swept = step.get('held_sweep') or {}
            if (candidate.get('status') == 'step_available' and step.get('kind') in ('advance', 'detour')
                    and step.get('status') == 'observed_clear' and not step.get('movement_gate')
                    and swept.get('status') == 'observed_clear'
                    and (swept.get('object_id'), swept.get('side')) == initial_load
                    and abs(remainder(step['target_yaw_rad'] - body['yaw_rad'], tau)) < 1e-6):
                plan = candidate
        if needs_brake and plan is None:
            brake = call('settle_base', target_xy_m=body['position_m'][:2],
                         target_yaw_rad=body['yaw_rad'], max_duration_s=6.,
                         position_tolerance_m=.1, yaw_tolerance_rad=.15)
            obs = brake['observation']
            if check():
                return finish(check())
            if (brake.get('completed') is False
                    or (obs['robot'].get('settling') or {}).get('steering_ready') is False):
                return unsettled(brake)
        if history:
            last = history[-1]
            pose = obs['robot']
            last['end_xy_m'] = pose['position_m'][:2]
            last['end_yaw_rad'] = pose['yaw_rad']
            last['remaining_m'] = dist(last['end_xy_m'], goal)
            gain = dist(last['start_xy_m'], goal) - last['remaining_m']
            last['gain_m'] = gain
            heading = last['target_yaw_rad']
            angular_gain = abs(remainder(heading-last['start_yaw_rad'], tau)) - abs(remainder(heading-pose['yaw_rad'], tau))
            # Side steps may initially buy clearance rather than reduce range.
            progressed = gain >= .005 or (last['kind']=='turn' and angular_gain >= .04)
            stagnant = 0 if progressed else stagnant + 1
            if stagnant >= 3:
                return finish('no_progress_step', reason='repeated_low_measured_gain')
        # A near, forward-facing palm stroke does not require a foot yaw correction.
        if push:
            body = obs['robot']
            remaining = dist(body['position_m'][:2], goal)
            yaw = body['yaw_rad']
            if ((remaining < .05 or _at_palm_patch(prep, body, remaining))
                    and push[0]*cos(yaw) + push[1]*sin(yaw) >= cos(tau/8)):
                result = call('prepare_grasp', **request)
                return dict(result, steps=history, remaining_m=remaining,
                            approach_stop='at_stance_recheck_operation',
                            physics_advanced=obs['time_s'] != initial or result.get('physics_advanced', False))
        vision = obs.get('vision') or {}
        if not full_space(robot) and (not vision.get('frame_id') or vision.get('frame_time_s') != obs['time_s']):
            obs = call('observe', mode='capture')['observation']
            if check():
                return finish(check())
        if push and full_space(robot) and .05 <= remaining <= .25 and not stagnant:
            # Walking toward the bearing of a small lateral error can turn the
            # back on the chair. Check a short translation with the hand facing
            # the patch, including the actual wrist/arm swept geometry.
            final = stance['target_yaw_rad']
            turn = remainder(final-yaw, tau)
            if abs(turn) < .45:
                motion = dict(target_xy_m=goal, target_yaw_rad=final)
                clearance = robot._navigation.check(**motion)
                if (clearance.get('status') == 'observed_clear' and not clearance.get('movement_gate')
                        and clearance.get('source')=='simulator_truth'):
                    plan = dict(status='step_available', start_xy_m=body['position_m'][:2],
                                start_yaw_rad=yaw, target_xy_m=goal,
                                step=dict(motion,kind='advance',duration_s=2.4))
        if plan is None:
            plan = robot._navigation.grasp_step(prep, allow_exploration=allow_exploration, previous=previous)
        if plan.get('integrity_error') or plan.get('movement_gate') == 'navigation_integrity_blocked':
            return integrity_stop(plan)
        status = plan['status']
        # A preferred stance can overlap the table's swept envelope. After
        # genuine progress, check reach once from the last free stance within
        # one normal stride. No movement or closure is authorized by this check.
        remaining = dist(obs['robot']['position_m'][:2], goal)
        near_block = (not push and status == 'no_progress_step' and remaining <= .22
                      and start_range - remaining >= .08)
        if status == 'at_stance_recheck_operation' or near_block:
            request.pop('current_stance_only', None)
            result = call('prepare_grasp', **request)
            # A turn-ready pelvis can still be following a live gait reference.
            # Only consume the worker's in-place handoff for this exact binding.
            args = result.get('settle_base_arguments') or {}
            if (not push and result.get('status') == 'settle_base_recommended'
                    and args.get('grasp_handoff') is True and result.get('object_id') == obj
                    and result.get('observation_id') == oid
                    and args['target_xy_m'] == obs['robot']['position_m'][:2]
                    and args['target_yaw_rad'] == obs['robot']['yaw_rad']):
                brake = call('settle_base', **args)
                obs = brake['observation']
                if check():
                    return finish(check())
                if not brake.get('completed') or not (brake.get('grasp_handoff') or {}).get('ready'):
                    return unsettled(brake)
                remaining = dist(obs['robot']['position_m'][:2], goal)
                result = dict(call('prepare_grasp', **request), grasp_handoff=brake['grasp_handoff'])
            return dict(result, steps=history, remaining_m=remaining, approach_stop=status,
                        physics_advanced=obs['time_s'] != initial or result.get('physics_advanced', False))
        if status != 'step_available':
            gates = {c.get('movement_gate') for c in plan.get('checks', [])}
            if gates == {'navigation_clearance_blocked'}:
                status = 'navigation_clearance_blocked'
                if (push and full_space(robot) and not withdrew and index < max_steps
                        and remaining <= .16 and 'move_hand' in robot._backend.api()
                        and push[0]*cos(yaw) + push[1]*sin(yaw) >= cos(tau/8)):
                    retreat = _palm_retreat(obs, obj, plan, push)
                    if retreat:
                        move = call('move_hand', **retreat)
                        withdrew = True
                        obs = move['observation']
                        previous = None
                        history.append(dict(kind='withdraw_palm', start_xy_m=body['position_m'][:2],
                                            start_yaw_rad=yaw, target_yaw_rad=yaw,
                                            movement_status=move['status']))
                        if move.get('contact_event') or move.get('contacts'):
                            return finish(check() or 'contact_or_stopped')
                        continue
            elif gates == {'navigation_view_required'}:
                status = 'navigation_view_required'
            return finish(status, approach=plan)
        if index == max_steps:
            return finish('step_budget_reached', approach=plan)
        if plan.get('exploration_required') and not allow_exploration:
            return finish('exploration_required', approach=plan)
        step = plan['step']
        target = {k:step[k] for k in ('target_xy_m','target_yaw_rad')}
        frames = call('build_move_reference', **target)['point_frames']
        load = approach_load(obs, prep)
        carry = dict(carry_hand=load[1]) if load else ({} if push else dict(preserve_hand=side))
        move = call('move_base', **target, point_frames=frames, duration_s=step['duration_s'],
                    end_behavior='stop', position_tolerance_m=.04, **carry)
        obs = move['observation']
        history.append(dict(target, kind=step['kind'], start_xy_m=plan['start_xy_m'],
                            start_yaw_rad=plan['start_yaw_rad'], movement_status=move['status'],
                            exploration_required=plan.get('exploration_required',False)))
        if move.get('contact_event') or move.get('contacts'):
            return finish(check() or 'contact_or_stopped')
        if move.get('recovery_action') in ('recheck_loaded_translation','recheck_loaded_approach'):
            issue = check()
            if issue:
                return finish(issue)
            history[-1].update(end_xy_m=obs['robot']['position_m'][:2],
                               end_yaw_rad=obs['robot']['yaw_rad'],
                               actual_max_path_deviation_m=move['reference']['actual_max_path_deviation_m'])
            if (move['recovery_action'] == 'recheck_loaded_approach' or index + 1 >= max_steps
                    or (len(history)>1 and
                        history[-2].get('movement_status') == 'path_deviation_exceeded')):
                return finish('path_deviation_exceeded', retained_for_replanning=True)
        previous = plan
