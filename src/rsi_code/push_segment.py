"""One Agent-authorized open-palm segment, with measured approach and post-stroke RGB."""
import math
from . import grasp_approach

NAME = 'push_segment'
REQUIRED = grasp_approach.REQUIRED | {'push_object', 'locate_visible_object'}
CONTRACT = dict(description=(
    'Open palm only. Choose one world direction and distance. From the current registration, '
    'approach the measured walking stance in checked steps, recheck, call push_object once, '
    'then capture a new RGB for localization. No grasp or automatic second stroke. Inspect '
    'stroke_executed, status and next_skill. In full truth a free right hand blocking the target '
    'can be withdrawn once, including tucking the free left hand if blocked by fixed scenery. Recheck the sweep. Use parking guidance and settle once '
    'the wheel geometry is ready. Unknown routes require explicit exploration.'),
    parameters=dict(type='object', additionalProperties=False,
        required=['object_id','observation_id','direction_xy','distance_m'],
        properties=dict(object_id=dict(type='string'), observation_id=dict(type='string'),
            direction_xy=dict(type='array', minItems=2,maxItems=2,items=dict(type='number')),
            distance_m=dict(type='number',minimum=.02,maximum=.145),
            max_steps=dict(type='integer',minimum=1,maximum=12,default=6),
            allow_exploration=dict(type='boolean',default=False))))


def partial_contact(response):
    """Reobserve after a measured press followed by a clean separation at finish."""
    steps = response.get('steps') or []
    obs = response.get('observation') or {}
    return (response.get('error') == response.get('status') == 'push_contact_lost'
            and response.get('completed') is False and response.get('physics_advanced') is True
            and response.get('contact_event') is True and response.get('target_contact_samples',0)>0
            and bool(obs.get('robot')) and not obs.get('stopped_reason') and not obs.get('contacts')
            and bool(steps) and steps[-1].get('phase')=='finish'
            and any(step.get('phase')=='press' and step.get('target_contact_samples',0)>0 for step in steps))


def contact_stance(prep, axis):
    """Rotate the measured palm approach with the requested stroke, not caster yaw."""
    patch = (prep.get('region_advice') or {}).get('push_point_world_m')
    if not patch:
        return prep['suggested_stance']
    x, y = axis
    target = [patch[0]-.50*x+.085*y, patch[1]-.50*y-.085*x]
    return dict(target_xy_m=target, target_yaw_rad=math.atan2(y,x),
                approach_from_xy_m=[target[0]-.25*x, target[1]-.25*y])


def recovery_pose(obs):
    """Give the Agent one measured five-point tuck for an unsettled split stance."""
    body = obs.get('robot') or {}
    points = dict(body.get('move_points_world_m') or {})
    if (obs.get('contacts') or obs.get('stopped_reason')
            or any(((obs.get('tactile') or {}).get('target_contact_fingers') or {}).values())
            or (body.get('settling') or {}).get('steering_ready') is not False
            or (body.get('body_control') or {}).get('mode') != 'standing_ik'
            or set(points) != {'pelvis', 'left_ankle_roll_link', 'right_ankle_roll_link',
                               'left_wrist_yaw_link', 'right_wrist_yaw_link'}
            or body.get('yaw_rad') is None
            or abs(points['left_ankle_roll_link'][2]-points['right_ankle_roll_link'][2]) < .02):
        return None
    for side in ('right', 'left'):
        commands = ((body.get('hands') or {}).get(side) or {}).get('command_rad')
        if not commands or any(not math.isfinite(x) or abs(x)>.20 for x in commands.values()):
            return None
    c, s = math.cos(body['yaw_rad']), math.sin(body['yaw_rad'])
    x, y, z = points['pelvis']
    points['right_wrist_yaw_link'] = [x+.25*c+.18*s, y+.25*s-.18*c, z+.17]
    points['left_wrist_yaw_link'] = [x+.17*c-.17*s, y+.17*s+.17*c, z+.12]
    return dict(points_world_m=points, duration_s=1.4)


def parking_guidance(stroke, axis):
    chair = stroke.get('chair_state') or {}
    if 'wheel_geometry_ready' not in chair:
        return {}
    if chair['wheel_geometry_ready']:
        return dict(next_action='settle_and_check_parking', next_skill='wait')
    if chair.get('needs_reorientation'):
        return dict(next_action='reorient_chair', next_skill='prepare_grasp')
    vector = chair['to_parking_xy_m']
    # This is a desired direction, never authorization to exceed the newly
    # registered patch cone. A fresh observation supplies that constraint.
    angle = math.atan2(vector[1], vector[0])
    forward, lateral = stroke.get('forward_m', 0.), stroke.get('lateral_m', 0.)
    if forward > .005 and abs(lateral) > .02:
        angle -= max(-.18, min(.18, .5*math.atan2(lateral, forward)))
    distance = min(.09 if stroke.get('correction_required') else .13,
                   max(.02, chair['remaining_m']))
    desired = [math.cos(angle), math.sin(angle)]
    return dict(next_action='recheck_patch_and_correct' if stroke.get('correction_required') else 'recheck_patch',
                parking_guidance=dict(desired_direction_xy=desired, distance_m=distance,
                                      previous_direction_xy=axis, recheck_registration=True))


def run(robot, object_id, observation_id=None, direction_xy=None, distance_m=None, max_steps=6, allow_exploration=False):
    from .scene_truth import full_space
    truth = full_space(robot)
    auto = truth and observation_id is None
    if (not all(isinstance(v,str) and v for v in ((object_id,) if auto else (object_id,observation_id)))
            or type(allow_exploration) is not bool or type(max_steps) is not int or not 1 <= max_steps <= 12
            or not isinstance(direction_xy,(list,tuple)) or len(direction_xy)!=2
            or not all(type(x) in (int,float) and math.isfinite(x) for x in (*direction_xy,distance_m))
            or not .02 <= distance_m <= .145 or not 1e-8 < math.hypot(*direction_xy) < math.inf):
        raise ValueError('Expected a registered target, finite XY, 0.02..0.145 m and 1..12 approach steps')
    axis = [x/math.hypot(*direction_xy) for x in direction_xy]
    if auto:
        located = robot.call('locate_visible_object', object_id=object_id)
        if not (located.get('registration') or {}).get('completed'):
            return dict(completed=True, stroke_executed=False, status='registration_required',
                        observation=robot.observe(), physics_advanced=False, next_skill='prepare_grasp')
        observation_id = located['observation_id']
    obs = robot.observe()
    start = obs['time_s']
    binding = dict(object_id=object_id,observation_id=observation_id)
    region = (obs.get('registered_grasp_object') or {}).get('object_region')
    request = dict(binding, intent='push', side='right')
    if region:
        request['object_region'] = region

    def stop(status, **fields):
        return dict(binding, completed=True, status=status, stroke_executed=False,
                    physics_advanced=obs['time_s']!=start, observation=obs, **fields)

    def preflight():
        issue = grasp_approach.binding_issue(obs, object_id, observation_id, region)
        if issue:
            return stop(issue, next_skill='locate_visible_object' if issue=='target_disturbed' else ('scene_truth' if truth else 'observe'))
        hand = obs['robot']['hands']['right']['command_rad']
        if not hand or any(not math.isfinite(x) or abs(x)>.20 for x in hand.values()):
            return stop('open_right_hand_before_push')

    def aligned(prep):
        patch = (prep.get('push_inputs') or {}).get('suggested_direction_xy') or []
        return (len(patch)==2 and math.hypot(*patch)>1e-8 and
                sum(a*b for a,b in zip(axis,patch))/math.hypot(*patch) >= math.cos(math.radians(30)))

    issue = preflight()
    if issue:
        return issue
    prep = robot.call('prepare_grasp', **request)
    if prep['status']!='push_target_available' or not prep.get('suggested_stance'):
        return stop(prep['status'], next_skill=prep.get('next_skill'))
    if not aligned(prep):
        return stop('push_direction_outside_registered_patch', push_inputs=prep.get('push_inputs'))
    # Only worker-produced walking targets enter this loop. The closer contact
    # reference is a palm-planning hint, never a footstep.
    walking = dict(prep, repeat_prepare_arguments=request)
    if truth:
        walking['suggested_stance'] = contact_stance(prep, axis)
    result = grasp_approach._approach(robot, walking,
                                      allow_exploration, max_steps, push=axis)
    obs = robot.observe()
    details = dict(steps=result.get('steps',[]), remaining_m=result.get('remaining_m'))
    if result.get('approach_stop') != 'at_stance_recheck_operation' or result['status']!='push_target_available':
        return stop(result['status'], next_skill=result.get('next_skill'), approach=result.get('approach'), **details)
    issue = preflight()
    if issue:
        return issue
    if not aligned(result) or result.get('suggested_stance') != prep['suggested_stance']:
        return stop('push_target_changed', next_skill='prepare_grasp', **details)
    stroke = robot._execute('push_object', dict(binding,direction_xy=axis,distance_m=distance_m), 'palm_push')
    partial = stroke.get('retained_for_replanning') is True
    if truth:
        measured = {k:stroke[k] for k in ('displacement_verified','displacement_xy_m','forward_m',
                    'lateral_m','current_observation_id','chair_state','repeat_prepare_arguments',
                    'displacement_basis','displacement_source','yaw_delta_rad','target_gain_m',
                    'effective_push','correction_required','method_evidence','handoff') if k in stroke}
        guidance = parking_guidance(stroke, axis)
        if (guidance.get('parking_guidance') and (stroke.get('method_evidence') or {}).get('verified')):
            tuck = recovery_pose(robot.observe())
            if tuck:
                guidance.update(next_action='recover_stance_then_recheck_patch', next_skill='move_hand',
                                move_hand_arguments=tuck)
        next_skill = guidance.pop('next_skill', stroke.get('next_skill', 'scene_truth'))
        return dict(binding, **details, **measured, **guidance, status='partial_contact_recheck' if partial else stroke['status'],
                    reason=stroke.get('error'), completed=True, stroke_executed=not partial,
                    target_contact_samples=stroke.get('target_contact_samples'), peak_normal_force_N=stroke.get('peak_normal_force_N'),
                    direction_xy=axis, requested_stroke_m=distance_m, physics_advanced=stroke.get('physics_advanced',True),
                    observation=robot.observe(), next_skill=next_skill)
    frame = robot.call('observe', mode='capture')
    return dict(binding, **details, status='partial_contact_recheck' if partial else stroke['status'],
                reason=stroke.get('error'), completed=True, stroke_executed=not partial,
                target_contact_samples=stroke.get('target_contact_samples'), peak_normal_force_N=stroke.get('peak_normal_force_N'),
                direction_xy=axis, requested_stroke_m=distance_m, displacement_verified=False,
                method_evidence=stroke.get('method_evidence'), handoff=stroke.get('handoff'),
                physics_advanced=True, observation=frame['observation'], frame_id=frame.get('frame_id'),
                next_skill='locate_visible_object')
