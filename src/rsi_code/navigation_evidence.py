"""Shared host preflight using calibrated views or explicit simulator geometry."""

from collections import OrderedDict
from collections.abc import Mapping
import copy
import hashlib
import io
import json
import math
from numbers import Real
from pathlib import Path, PurePosixPath
import re
import shlex
import subprocess
import zipfile

from .contracts import digest
from .navigation_clearance import (check_view_segment, evaluate_clearance, local_view, measured_floor,
                                   projected_gain, projection_camera, requires_registration, snapshot_input,
                                   valid_clock as _clock)


SKILL = 'check_navigation_clearance'
INTEGRITY_GATE = 'navigation_integrity_blocked'
CONTRACT = {
    'description': ('Check the estimated straight full-body sweep toward a world XY/yaw using current RGB-D and recent calibrated views. Inspect missing_region, recommended_actions and view_progress. '
                    'For active transport or opposing target contact inspect held_sweep. Capture and locate the held object in the current '
                    'frame without releasing to distinguish it from external obstacles. '
                    'Read-only. blocked means an observed obstruction, unknown means incomplete '
                    'coverage, and observed_clear is a sampled estimate. A movement_gate may require '
                    'a better view before advancing close to an observed obstacle. The width upper bound '
                    'from two observed edges is not a measured crossing success.'),
    'parameters': {
        'type': 'object',
        'properties': {
            'target_xy_m': {'type': 'array', 'items': {'type': 'number'}, 'minItems': 2, 'maxItems': 2},
            'target_yaw_rad': {'type': 'number'},
            'view_plan': {'type': 'boolean', 'description': 'Include read-only viewpoint diagnostics. No movement or capture.'},
        },
        'required': ['target_xy_m'],
        'additionalProperties': False,
    },
}
FRAME_FILES = ('camera.json', 'depth.npy', 'robot_depth_matches.npy')
MAX_FRAME_BYTES = 32 * 1024 * 1024
# Approach proposals leave an extra 6 cm between the measured obstacle and
# the padded body sweep. This is a selection margin, not a passable-width
# estimate. A missing obstacle does not change unknown into observed_clear.
MIN_APPROACH_GAP_M = .06


def catalog(backend):
    from . import grasp_approach, push_segment
    from .helpers.compat import public_catalog
    skills = public_catalog(backend.api())
    full = getattr(getattr(backend, 'scene_truth', None), 'full', False) is True
    if getattr(backend, 'scene_truth', None):
        from . import scene_truth
        skills = {**skills, scene_truth.NAME:scene_truth.CONTRACT}
    if push_segment.REQUIRED <= skills.keys():
        skills = {**skills, push_segment.NAME: push_segment.CONTRACT}
    if grasp_approach.REQUIRED <= skills.keys():
        skills = {**skills, grasp_approach.NAME: grasp_approach.CONTRACT}
        prep = skills.get('prepare_grasp')
        if isinstance(prep, dict) and prep.get('description'):
            from .public_contract import hook_targets
            task = getattr(backend, 'task', {})
            task = task if isinstance(task, dict) else {}
            text = prep['description'].replace(
                'check approach.step and re-preview with repeat_prepare_arguments after moving.',
                'use approach_grasp with this preparation if you accept the recommended stance.')
            if not hook_targets(task, skills):
                text = text.replace('Use intent=pull for a recessed hinged handle. '
                                    'A hook preview alone does not authorize a grasp, lift or place.',
                                    'For an ordinary articulated handle use intent=pull and an available '
                                    'hand. Only ready with grasp_arguments authorizes closure.')
            if any(isinstance(item, dict) and item.get('cad_name') == 'apple'
                   for item in (task.get('grasp_object_catalog') or {}).values()):
                text += (' Supported apple previews expose grasp_options. Compare wrist turn, pelvis travel, '
                         'support margin and prior failures. Select a live option or supply your own contacts.')
            skills['prepare_grasp'] = dict(prep, description=text)
    if {'move_base', 'observe'} <= skills.keys():
        contract = CONTRACT
        if full:
            if push_segment.NAME in skills:
                skills[push_segment.NAME] = dict(push_segment.CONTRACT,
                    parameters=dict(push_segment.CONTRACT['parameters'], required=['object_id','direction_xy','distance_m']),
                    description=(
                    'Open palm only. Supply object_id, world direction and distance. Omit observation_id to bind the live chair. '
                    'Approach in checked steps and execute one push. Inspect stroke_executed, '
                    'forward_m, lateral_m and current_observation_id before the next stroke.'))
            contract = dict(CONTRACT, description=(
                'Read-only sampled sweep from current simulator collision geometry. '
                'Use measured world XY and yaw directly. No image or localization needed. '
                'Active transport includes a slipping load until confirmed detachment. Opposing finger contact '
                'also adds the held object to the sweep. Only move_base accepts carry_hand. Use its matching held_sweep.side. '
                'For blocked paths inspect nearest_obstacle. clearance_option, if present, is a separately checked '
                'alternative, never an executed change. held_sweep alone cannot clear the body. '
                'For a turn, approach or retreat, optionally add 1-2 followup world waypoints. '
                'Inspect blocked_leg and legs, then recheck after every real motion. '
                'status=observed_clear estimates rigid motion. Also check movement_gate before moving.'))
            contract['parameters'] = copy.deepcopy(CONTRACT['parameters'])
            del contract['parameters']['properties']['view_plan']
            waypoint = copy.deepcopy(contract['parameters'])
            offset = skills['move_base'].get('parameters',{}).get('properties',{}).get('carry_setdown_offset_world_m')
            if offset:
                contract['description'] += (' For a registered setdown, pass the same carry_setdown_offset_world_m '
                                            'on a single leg to include the occupied wrist and load path.')
                contract['parameters']['properties']['carry_setdown_offset_world_m'] = copy.deepcopy(offset)
            contract['parameters']['properties']['followup'] = dict(type='array',minItems=1,maxItems=2,
                                                                   items=waypoint)
        return {**skills, SKILL: contract}
    return skills


def _remote_frame(backend, frame_id, names=FRAME_FILES):
    from .connection import ssh_command

    # Read only canonical files of the current frame from the owned worker.
    script = """
from pathlib import Path
import sys, zipfile
root = Path(sys.argv[1]).resolve(strict=True)
folder = (root / sys.argv[2]).resolve(strict=True)
if folder.parent != root:
    raise ValueError('Frame outside owned worker')
with zipfile.ZipFile(sys.stdout.buffer, 'w', zipfile.ZIP_DEFLATED, compresslevel=1) as archive:
    for name in sys.argv[3:]:
        file = folder / name
        if file.is_file() and not file.is_symlink() and file.stat().st_size <= 32 * 1024 * 1024:
            archive.write(file, name)
        elif name == 'robot_depth_matches.npy' and (file.is_symlink() or file.exists()):
            raise ValueError('Unreadable self-mask')
"""
    folder = str(PurePosixPath(backend.remote_output) / 'vision')
    command = shlex.join(['python3', '-c', script, folder, frame_id, *names])
    raw = subprocess.run(ssh_command() + [backend.host, command], capture_output=True,
                         check=True, timeout=20).stdout
    with zipfile.ZipFile(io.BytesIO(raw)) as archive:
        if any(item.file_size > MAX_FRAME_BYTES for item in archive.infolist()):
            raise ValueError('Oversized RGB-D frame')
        return {name: archive.read(name) for name in names if name in archive.namelist()}


def _local_frame(backend, frame_id, names=FRAME_FILES):
    root = (Path(backend.output) / 'physics' / 'vision').resolve(strict=True)
    folder = (root / frame_id).resolve(strict=True)
    if folder.parent != root:
        raise ValueError('Frame outside owned worker')
    files = {}
    for name in names:
        file = folder / name
        try:
            if file.is_file() and not file.is_symlink() and file.stat().st_size <= MAX_FRAME_BYTES:
                files[name] = file.read_bytes()
            elif name == 'robot_depth_matches.npy' and (file.is_symlink() or file.exists()):
                raise _MaskUnavailable('Unreadable self-mask')
        except OSError as error:
            if name == 'robot_depth_matches.npy':
                raise _MaskUnavailable('Unreadable self-mask') from error
            raise
    return files


def _movement_gate(result):
    if result['status'] == 'blocked':
        return 'navigation_clearance_blocked'
    if result.get('integrity_error'):
        return INTEGRITY_GATE
    obstacle = result.get('nearest_obstacle') or {}
    if (result['status'] == 'unknown' and 'sampled_clear_fraction' in result
            and result['sampled_clear_fraction'] < .15
            and obstacle.get('estimated_envelope_gap_m', math.inf) < .20
            and math.dist(result['start_xy_m'], result['target_xy_m']) >= .08):
        # A single, short probe may be proposed only with measured clearance
        # beyond its full sweep. Hidden floor remains explicitly unknown.
        length = math.dist(result['start_xy_m'], result['target_xy_m'])
        if (result.get('missing_region') == 'near_field_ground'
                and result.get('source') == 'full_rgbd' and result.get('self_mask_available')
                and result.get('sweep_mode') == 'near_step' and not result.get('held_sweep')
                and not result.get('possible_self_or_near_obstacle') and not result.get('obstacle')
                and result.get('two_sided_sections') == 0 and result['sampled_clear_fraction'] >= .08
                and length <= .12 + 1e-8 and obstacle['estimated_envelope_gap_m'] >= .12):
            return None
        # This is a visibility gate near observed clutter, not a historical
        # passage width or a prohibition on exploring new geometries.
        return 'navigation_view_required'
    return None


def _integrity_stop(plan, result, *, stale_frame_id=None):
    gate = 'navigation_clearance_blocked' if result.get('status') == 'blocked' else INTEGRITY_GATE
    # Preserve the preview's sensor-availability hint for the current
    # exposure. The independent movement veto remains explicit, including
    # before an approach could try to capture again.
    status = gate
    if gate == INTEGRITY_GATE and result['integrity_error'] == 'missing_self_mask':
        if stale_frame_id is not None and result.get('frame_id') == stale_frame_id:
            status = 'capture_required'
        elif result.get('integrity_frame_id') == result.get('frame_id'):
            status = 'self_depth_unavailable'
    return dict(plan, status=status, movement_gate=gate, physics_advanced=False,
                reason=result.get('reason', result['integrity_error']), integrity_error=result['integrity_error'],
                integrity_frame_id=result.get('integrity_frame_id', result.get('frame_id')))


def _optional_mask_stop(observation, plan, frame, history):
    # An optional absence precludes an approach. For damaged evidence let
    # the segment evaluator retain any independently confirmed obstacle.
    if frame.get('self_mask') is None and not frame.get('_frame_error') and not any(
            old.get('integrity_error') for old in history):
        view = local_view(observation, frame)
        if view.get('integrity_error'):
            return _integrity_stop(plan, view)
        return dict(plan, status='self_depth_unavailable')


def _view_candidates(start, yaw):
    """Small independent moves in measured body axes. No turn-and-step sequences."""
    for direction in (1, -1):
        yield list(start), math.remainder(yaw + direction * .35, math.tau)
    c, s = math.cos(yaw), math.sin(yaw)
    for distance in (.10, .16):
        for dx, dy in ((c, s), (-c, -s), (-s, c), (s, -c)):
            yield [start[0] + distance * dx, start[1] + distance * dy], yaw


def _view_kind(start, yaw, xy, turn):
    if math.dist(start, xy) < .01:
        if abs(turn) < .02:
            return None
        return 'turn_left' if turn > 0 else 'turn_right'
    dx, dy = xy[0] - start[0], xy[1] - start[1]
    c, s = math.cos(yaw), math.sin(yaw)
    forward, left = c * dx + s * dy, c * dy - s * dx
    if abs(forward) >= abs(left):
        return 'advance' if forward > 0 else 'retreat'
    return 'left' if left > 0 else 'right'


def rank_views(query, evidence, sweep, candidates=None, limits=None):
    """Rank (world XY, yaw) pairs for the supplied observation and its measured sweep.

    The optional max_candidates limits geometry work. Only missed ground columns
    and body samples enter the score, in that order. No backend or persistent map.
    """
    plan = dict(schema='rsi-navigation-view-plan/1', advisory_only=True, physics_advanced=False,
                query_id=sweep.get('query_id'), frame_id=query.get('frame_id'),
                history_ids=list(query.get('memory_frame_ids', ())), missing_components={},
                candidates=[], rejected=[], stop_reason=None)
    if query['status'] == 'blocked':
        return dict(plan, stop_reason='blocked')
    if query.get('integrity_error'):
        return dict(plan, stop_reason=query['integrity_error'])
    if query.get('held_sweep'):
        return dict(plan, stop_reason='held_sweep')
    if query['status'] == 'observed_clear':
        return dict(plan, stop_reason='already_observed')
    if 'ground' not in sweep:
        return dict(plan, stop_reason='capture_required' if query.get('source') != 'full_rgbd'
                    else query['reason'])

    missing = plan['missing_components']
    missing.update(ground=len(sweep['ground']), body=len(sweep['body']))
    robot = evidence['robot']
    idle = robot.get('idle_hand') or {}
    fingers = (evidence.get('tactile') or {}).get('target_contact_fingers') or {}
    if (evidence.get('contacts') or evidence.get('stopped_reason') or any(fingers.values())
            or idle.get('bearing') or idle.get('palm_support') or idle.get('role') == 'bearing'
            or any(h.get('occupied') or h.get('state') in ('slipped', 'stable_hold')
                   for h in (evidence.get('hand_resources') or {}).values())):
        return dict(plan, stop_reason='contact_or_stopped')
    if (robot.get('settling') or {}).get('steering_ready') is not True:
        return dict(plan, stop_reason='steering_not_ready')
    if not query['self_mask_available'] or query['possible_self_or_near_obstacle']:
        return dict(plan, stop_reason='self_depth_unavailable')

    start, yaw = query['start_xy_m'], float(robot['yaw_rad'])
    if candidates is None:
        candidates = _view_candidates(start, yaw)
    primary = 'ground' if missing['ground'] else 'body'
    avoid = sweep.get('avoid_kind')
    limit = (limits or {}).get('max_candidates', 10)
    ranked = []
    for index, (xy, heading) in enumerate(candidates):
        if index >= limit:
            return dict(plan, stop_reason='budget_exhausted')
        distance = math.dist(start, xy)
        turn = math.remainder(heading - yaw, math.tau)
        kind = _view_kind(start, yaw, xy, turn)
        row = dict(kind=kind, target_xy_m=list(xy), target_yaw_rad=heading)
        if not kind or (distance and turn):
            plan['rejected'].append(dict(row, reason='not_a_single_view_change'))
            continue
        if kind == avoid or (distance < .01 and query.get('missing_region') == 'near_field_ground'):
            plan['rejected'].append(dict(row, reason='no_coverage_gain'))
            continue
        out = check_view_segment(sweep, start, yaw, xy)
        row.update(checked_status=out['status'], movement_gate=_movement_gate(out))
        if out['status'] != 'observed_clear' or row['movement_gate']:
            plan['rejected'].append(dict(row, reason=out['reason']))
            continue
        back = check_view_segment(sweep, xy, heading, start)
        exit_gate = _movement_gate(back)
        row['exit_evidence'] = dict(checked_status=back['status'], movement_gate=exit_gate,
                                    reason=back.get('reason'), sampled_columns=back.get('sampled_columns'))
        if back['status'] != 'observed_clear' or exit_gate:
            plan['rejected'].append(dict(row, reason='exit_not_observed_clear'))
            continue
        gain = projected_gain(sweep, start, xy, turn)
        main = gain[primary]
        if main['projected'] <= main['occlusion_risk']:
            plan['rejected'].append(dict(row, reason='no_coverage_gain'))
            continue
        gap = min((leg.get('nearest_obstacle') or {}).get('estimated_envelope_gap_m', math.inf)
                  for leg in (out, back))
        row.update(projected_gain_upper_bound=gain, requires_explicit_exploration=False, recheck_after_step=True,
                   risk=dict(unknown_occlusion=True, pose_error_unbounded=True,
                             nearest_gap_m=gap if math.isfinite(gap) else None))
        coverage = tuple((-v['projected'], v['occlusion_risk']) for v in gain.values())
        ranked.append(((coverage, -gap, distance, abs(turn)), row))
    plan['candidates'] = [row for _, row in sorted(ranked, key=lambda pair: pair[0])]
    if not ranked:
        plan['stop_reason'] = ('no_candidates' if not plan['rejected'] else
                               'no_coverage_gain' if all(r['reason'] == 'no_coverage_gain' for r in plan['rejected'])
                               else 'no_safe_view')
    return plan


def _grasp_segments(plan, previous):
    """Generate bounded prefixes. Actual displacement, not command length, guides recovery."""
    start, target = plan['start_xy_m'], plan['target_xy_m']
    yaw, turn, distance = plan['start_yaw_rad'], plan['heading_error_rad'], plan['remaining_m']
    old = previous or {}
    last = old.get('step') or {}
    stalled = False
    avoid = None
    if last and math.dist(old['target_xy_m'], target) < .05:
        gain = math.dist(old['start_xy_m'], target) - distance
        yaw_gain = abs(math.remainder(last['target_yaw_rad'] - old['start_yaw_rad'], math.tau)) - abs(
            math.remainder(last['target_yaw_rad'] - yaw, math.tau))
        stalled = yaw_gain < .08 if last['kind'] == 'turn' else gain < .015
        plan.update(measured_gain_m=gain, measured_turn_gain_rad=yaw_gain)
        if stalled and last['kind'] != 'turn':
            dx, dy = (b-a for a, b in zip(old['start_xy_m'], last['target_xy_m']))
            avoid = math.atan2(dy, dx)

    # Align for travel first. Reserve the final wrist-friendly pelvis yaw
    # for the operation stance, particularly when walking around a counter.
    bearing = math.atan2(target[1]-start[1], target[0]-start[0])
    align = turn if distance <= .05 else math.remainder(bearing-yaw, math.tau)
    # A nearby load stance can be behind the current feet. Check its short
    # lateral/backward transfer before proposing a turn away from the object.
    if plan.get('load_stance') and not stalled and distance <= .22 and abs(turn) <= .7:
        yield ('turn' if distance <= .05 else 'advance'), target, yaw + turn
    pivot = abs(align) > (1.1 if distance > .05 else .15)
    if stalled:
        pivot = avoid is not None and abs(align) > .30
    if pivot:
        yield 'turn', start, yaw + max(-.7, min(.7, align))
    if distance <= .05:
        return
    for length, offset in ((.22, 0.), (.16, 0.), (.10, 0.), (.16, .35), (.16, -.35),
                           (.10, .35), (.10, -.35), (.16, .65), (.16, -.65),
                           (.16, 1.1), (.16, -1.1), (.10, 1.2), (.10, -1.2),
                           (.12, .70), (.12, -.70)):
        angle = bearing + offset
        if avoid is not None and abs(math.remainder(angle-avoid, math.tau)) < .30:
            continue
        length = min(distance, length)
        xy = [start[0]+length*math.cos(angle), start[1]+length*math.sin(angle)]
        if distance-math.dist(xy, target) < .02:
            continue
        # Keep lateral transfers separate from the subsequent pivot.
        heading = plan['target_yaw_rad'] if not offset and distance <= .22 and abs(turn) <= .34 else yaw
        yield ('detour' if offset else 'advance'), xy, heading


class _MaskUnavailable(ValueError):
    """A mask was supplied but cannot be read under the archive policy."""


class _ArchivedFrame(dict):
    """Decoded files can be reused within a check, but must be read again at the next one."""


def _capture_metadata(observation):
    vision = observation['vision']
    return dict(time_s=observation['time_s'],
                robot={k: (observation.get('robot') or {}).get(k) for k in
                       ('position_m', 'yaw_rad', 'move_points_world_m')},
                vision={k: vision[k] for k in ('frame_id', 'frame_time_s', 'capture_base_xy',
                                               'capture_yaw_rad') if k in vision})


def _disputed_locator(vision, supplied):
    """Compare the capture fields declared by both sides of a receipt."""
    import numpy as np

    return any(k in supplied and k in vision and not np.array_equal(vision[k], supplied[k])
               for k in ('frame_id', 'frame_time_s', 'capture_base_xy', 'capture_yaw_rad'))


def _clock_error(observation):
    if not _clock(observation.get('time_s')):
        return 'invalid_observation_time'
    vision = observation.get('vision') or {}
    if (vision.get('frame_id') or 'frame_time_s' in vision) and not _clock(vision.get('frame_time_s')):
        return 'invalid_capture_time'
    camera = vision.get('camera')
    if isinstance(camera, Mapping) and 'time_s' in camera and not _clock(camera['time_s']):
        return 'invalid_rgbd_time'


def _in_window(item, now):
    stamp = item.get('conflict_time_s', item['time_s'])
    # An undated dispute cannot prove its own expiry.
    return not _clock(now) or not _clock(stamp) or now - stamp <= 60.


def _same_capture(first, other, *, live=False, preview=False):
    # A live body check measures its own extremities (including loaded wrists).
    # A second capture admission, by contrast, must agree on the whole envelope.
    import numpy as np

    a, b = _capture_metadata(first), _capture_metadata(other)
    if a['time_s'] != b['time_s'] or a['vision'].keys() != b['vision'].keys():
        return False
    if _disputed_locator(a['vision'], b['vision']):
        return False
    # Legacy previews without a declared capture pose read live odometry.
    # They cannot revise the first locator or admit a different pose.
    located = 'capture_base_xy' in a['vision'] or 'capture_yaw_rad' in a['vision']
    if (located or not preview) and any(
            not np.array_equal(a['robot'][k], b['robot'][k]) for k in ('position_m', 'yaw_rad')):
        return False
    if live:
        return True
    points = a['robot']['move_points_world_m'] or {}
    other_points = b['robot']['move_points_world_m'] or {}
    return (isinstance(points, Mapping) and isinstance(other_points, Mapping)
            and points.keys() == other_points.keys()
            and all(np.array_equal(v, other_points[k]) for k, v in points.items()))


def _capture_calibration(camera):
    # A legal scalar supplied as a NumPy buffer can deliberately disable
    # result caching. It still has a comparable value at capture admission.
    import numpy as np

    camera = dict(camera)
    for key in ('depth_kind', 'depth_unit', 'orientation', 'depth_registration', 'profile_sha256'):
        value = camera.get(key)
        if isinstance(value, (np.ndarray, np.generic)) and value.size == 1:
            camera[key] = value.item()
    return _evidence_key({}, dict(camera=camera))


def _frame_snapshot(observation, frame):
    # A file decode already owns its buffers. External producers may recycle
    # even a read-only slice, so isolate their inputs before taking the key.
    camera = frame.get('camera')
    if isinstance(frame, _ArchivedFrame) and camera is not None:
        return frame
    if camera is None:
        camera = (observation.get('vision') or {}).get('camera')
    if isinstance(camera, Mapping):
        camera = dict(camera, **projection_camera(camera))
    return dict(frame, camera=camera,
                **{k: snapshot_input(frame[k]) for k in ('depth', 'self_mask') if k in frame})


def _same_measurement(supplied, archive):
    import numpy as np

    if archive.get('_frame_error'):
        return False
    a, b = supplied.get('camera'), archive.get('camera')
    if not isinstance(a, Mapping) or not isinstance(b, Mapping):
        return False
    # Compare geometry itself, even for valid inputs without a cache key.
    a, b = projection_camera(a), projection_camera(b)
    left_a, left_b = a.pop('depth_source', {}), b.pop('depth_source', {})
    for x, y in ((a, b), (left_a, left_b)):
        if x.keys() != y.keys() or any(not np.array_equal(x[k], y[k]) for k in x):
            return False
    for field in ('depth', 'self_mask'):
        x, y = supplied.get(field), archive.get(field)
        if x is None or y is None:
            if x is not y:
                return False
            continue
        if field == 'self_mask' and np.asarray(x).dtype != y.dtype:
            return False
        if not np.array_equal(x, y, equal_nan=True):
            return False
    return True


def _frame_key(frame):
    """Fingerprint the inputs to projection and calibration, excluding camera telemetry."""
    import numpy as np

    camera = frame.get('camera')
    if not isinstance(camera, Mapping) or frame.get('_frame_error'):
        return None
    calibration = projection_camera(camera)
    for lens in (calibration, calibration.get('depth_source', {})):
        for k in ('K', 'world_T_camera'):
            if k in lens:
                lens[k] = np.asarray(lens[k]).tolist()
    if 'time_s' in calibration:
        if not _clock(calibration['time_s']):
            return None
        calibration['time_s'] = float(calibration['time_s'])
    pixels = {}
    for k in ('depth', 'self_mask'):
        if frame.get(k) is not None:
            v = np.asarray(frame[k])
            pixels[k] = (v.dtype.str, v.shape, hashlib.sha256(v.tobytes()).hexdigest())
    return digest([calibration, pixels])


def _evidence_key(observation, frame, *query):
    # An unencodable key disables reuse, never the underlying measurement.
    try:
        vision = observation.get('vision') or {}
        if 'camera' in vision:
            vision = dict(vision)
            vision.pop('camera')
            observation = dict(observation, vision=vision)
        frame_key = _frame_key(frame)
        return None if frame_key is None else digest([observation, frame_key, *query])
    except (TypeError, ValueError, OverflowError):
        return None


class NavigationEvidence:
    def __init__(self, backend):
        from .grasp_choices import Choices
        self.grasp_choices = Choices()
        self.backend = backend
        self._truth = None
        if getattr(getattr(backend, 'scene_truth', None), 'full', False) is True:
            from .truth_navigation import Sweep
            self._truth = Sweep(backend.scene_truth)
        self._frames = OrderedDict()
        self._views = {}
        self.restore(None)

    def restore(self, state):
        # Only saved public capture metadata is restorable. Rejected branches
        # can leave immutable files in the worker, never memberships in the map.
        self._capture_epoch = getattr(self, '_capture_epoch', 0) + 1
        self._last_check = None
        self._last_held_diagnosis = None
        previous = getattr(self, '_sources', {})
        known = previous.copy()
        known.update((item['vision']['frame_id'], item) for item in getattr(self, '_history', []))
        state = copy.deepcopy(state or {})
        self._history = state.get('history', [])
        self._progress = state.get('progress', [])
        self._sources = {}
        entries = self._history + state.get('pending_sources', [])
        # Older snapshots know the two lists but not their interleaving.
        # At a tie keep the possibly newer pending veto rather than losing it.
        self._arrival = state.get('source_order') or [
            item['vision']['frame_id'] for item in sorted(
                entries, key=lambda row: row['time_s'] if _clock(row.get('time_s')) else math.inf)]
        allowed = set()
        for index, item in enumerate(entries):
            name = item['vision']['frame_id']
            allowed.add(name)
            old = known.get(name, {})
            if _clock_error(item) or 'conflict_time_s' in old or 'conflict_time_s' in item:
                # Keep the identifiable source without treating damaged
                # snapshot clocks as epoch zero or as a proof of expiry.
                if not _clock(item.get('time_s')):
                    item['time_s'] = None
                if not _clock(item['vision'].get('frame_time_s')):
                    item['vision'].pop('frame_time_s', None)
                # A rollback may drop an ID. A retained disputed ID still
                # has to honour every known clock on either snapshot.
                self._conflict(item, old.get('conflict_time_s'), old.get('time_s'),
                               (old.get('vision') or {}).get('frame_time_s'))
            # Restoring an older snapshot of a retained ID cannot erase a
            # requirement already learned about that source on this branch.
            source = self._note_source(item, required=item.get('self_mask_required') or name in previous,
                                       registered=item.get('registration_required') or
                                       previous.get(name, {}).get('registration_required'))
            if source:
                if 'conflict_time_s' in item and index >= len(self._history):
                    source['conflict_time_s'] = item['conflict_time_s']
                if item.pop('private_required', False) or previous.get(name, {}).get('private_required'):
                    source['private_required'] = True
        self._views = {k:v for k,v in self._views.items() if k in allowed}
        self._frames = OrderedDict((k,v) for k,v in self._frames.items() if k in allowed)

    def snapshot(self):
        # An injected frame may have arrived since admission. Seal its
        # declarations too, without consulting files or copying any pixels.
        for item in self._history:
            frame = self._frames.get(item['vision']['frame_id'])
            if frame is not None and not isinstance(frame, _ArchivedFrame):
                self._note_source(item, frame)
        state = copy.deepcopy(dict(history=self._history, progress=self._progress))
        pending = self._sources.copy()
        for item in state['history']:
            source = pending.pop(item['vision']['frame_id'], None)
            if source:
                item['self_mask_required'] = True
                if source.get('registration_required'):
                    item['registration_required'] = True
                if source.get('private_required'):
                    item['private_required'] = True
        if pending:
            state['pending_sources'] = copy.deepcopy(list(pending.values()))
            if self._history:
                state['source_order'] = self._arrival.copy()
        return state

    def _note_source(self, observation, frame=None, *, required=False, registered=False):
        """Keep positive source obligations, including before the capture callback.

        The locator carries just enough public metadata to apply the original
        lifetime/body filters. It never grants membership or free coverage.
        """
        vision = observation['vision']
        name = vision['frame_id']
        frame = frame or {}
        known = self._sources.get(name)
        registered = (registered or vision.get('registration_required')
                      or requires_registration(vision) or requires_registration(vision.get('camera'))
                      or requires_registration(frame.get('camera')))
        if known and (not registered or known.get('registration_required')):
            return known
        if not (registered or required or observation.get('artifact_directory') or vision.get('status') == 'captured'
                or vision.get('artifact_directory') or vision.get('self_mask_required')
                or frame.get('_frame_error') in ('unreadable_self_mask', 'rgbd_archive_unavailable')
                or ('self_mask' in frame and (frame.get('depth') is not None or
                    not (vision.get('depth_grid') or observation.get('coarse_only'))))):
            return None
        source = dict(known) if known else copy.deepcopy(_capture_metadata(observation))
        source['self_mask_required'] = True
        if registered:
            source['registration_required'] = True
        self._sources[name] = source
        if name not in self._arrival:
            self._arrival.append(name)
        return source

    def _expire_pending(self, now):
        if not _clock(now):
            return
        # The first sighting fixes the place in the window. Re-reads and
        # promotions never make a pending source younger. Formal membership
        # itself is changed only by admission, not by diagnostic reads.
        members = {o['vision']['frame_id'] for o in self._history}
        self._arrival = [k for k in self._arrival if k in members or k in self._sources]
        recent = self._arrival[-7:]
        self._sources = {k: v for k, v in self._sources.items()
                         if k in members or (k in recent and _in_window(v, now))}
        self._arrival = [k for k in self._arrival if k in members or k in self._sources]

    def after_call(self, name, response):
        if self._truth:
            return
        obs = response.get('observation') or {}
        if (any(row.get('contacts') for row in response.get('raise_steps', []))
                or response.get('contact_event') or response.get('contacts') or obs.get('contacts')
                or obs.get('stopped_reason') or (name in ('grasp_object', 'lift_grasp', 'recover_grasp', 'release_object', 'push_object', 'fill_kettle')
                and response.get('physics_advanced') is not False)):
            self.restore(None)
        if name == 'observe' and response.get('completed') and response.get('status') == 'captured':
            # The public capture producer requests robot_depth=True. A legacy
            # embedded camera or an independently supplied frame can omit it.
            declared = response.get('artifact_directory') or response.get('self_mask_required')
            camera = response.get('camera')
            if not isinstance(obs.get('vision'), Mapping):
                obs = dict(obs, vision={})
            if isinstance(camera, Mapping) and response.get('frame_id') == obs['vision'].get('frame_id'):
                declared = True
            self._remember(obs, captured=True, public_archive=declared, camera=camera,
                           registered=requires_registration(response), receipt=response)

    def _rewound(self, now):
        if not _clock(now):
            return False
        latest = next((s['time_s'] for s in reversed(self._history) if _clock(s['time_s'])), -math.inf)
        members = {o['vision']['frame_id'] for o in self._history}
        pending = (s['time_s'] for k, s in self._sources.items() if k not in members and _clock(s['time_s']))
        return now < max(latest, max(pending, default=-math.inf)) - 1e-7

    def _conflict(self, entry, *times):
        # A disputed location or the earlier of two clocks cannot prove
        # expiration. Keep the ID unusable until expiry, eviction or rollback.
        clocks = (entry.get('conflict_time_s'), entry['time_s'], entry['vision'].get('frame_time_s'), *times)
        entry['conflict_time_s'] = max(filter(_clock, clocks), default=None)
        name = entry['vision']['frame_id']
        self._views.pop(name, None)
        if isinstance(self._frames.get(name), _ArchivedFrame):
            self._frames.pop(name)
        self._progress = [r for r in self._progress if r['frame_id'] != name]
        self._last_check = self._last_held_diagnosis = None

    def _first(self, name):
        return next((item for item in self._history if item['vision']['frame_id'] == name),
                    self._sources.get(name))

    def _remember(self, observation, *, captured=False, public_archive=False, camera=None,
                  registered=False, receipt=None):
        receipt = receipt or {}
        vision = observation.get('vision') or {}
        frame_id = vision.get('frame_id')
        now = observation.get('time_s')
        frame_time = vision.get('frame_time_s')
        names = [k for k in (frame_id, receipt.get('frame_id'))
                 if isinstance(k, str) and re.fullmatch(r'[a-zA-Z0-9_-]{1,96}', k)]
        if not names:
            return
        clocks = (now, frame_time, receipt.get('frame_time_s'))
        if (not isinstance(frame_id, str) or names[0] != frame_id or _clock_error(observation)
                or (('frame_id' in receipt or 'frame_time_s' in receipt) and not _clock(receipt.get('frame_time_s')))
                or (isinstance(camera, Mapping) and 'time_s' in camera and not _clock(camera['time_s']))
                or abs(now - frame_time) > 1e-7 or _disputed_locator(vision, receipt)):
            # Quarantine a traceable completed capture before any inner
            # rejection or rewind. No disputed pose is admitted as a view.
            known = [item for k in dict.fromkeys(names) if (item := self._first(k))]
            if captured and not known:
                # Only the lower bound can establish a branch rewind. The
                # upper bound below controls expiry, never a projection.
                locator = dict(time_s=min(filter(_clock, clocks), default=None),
                               vision=dict(frame_id=names[0]))
                known.append(self._note_source(locator, required=True, registered=registered))
            for item in known:
                self._conflict(item, *clocks)
            return
        entry = next((o for o in self._history if o['vision']['frame_id'] == frame_id), None)
        first = entry or self._sources.get(frame_id)
        if not first and self._rewound(now):
            self.restore(None)
        supplied = self._frames.get(frame_id)
        private = supplied is not None and not isinstance(supplied, _ArchivedFrame)
        archived_capture = (captured and not private and not isinstance(vision.get('camera'), Mapping)
                            and (getattr(self.backend, 'output', None) or getattr(self.backend, 'remote_output', None)))
        if camera is None:
            camera = vision.get('camera')
        required = self._note_source(observation, supplied if private else None,
                                     required=public_archive or archived_capture,
                                     registered=registered or requires_registration(camera))
        compact = _capture_metadata(observation)
        if captured and camera is None and private:
            camera = supplied.get('camera')
        if captured and isinstance(camera, Mapping):
            compact['capture_calibration'] = _capture_calibration(camera)
        if first:
            changed = ('capture_calibration' in compact and 'capture_calibration' in first
                       and first['capture_calibration'] != compact['capture_calibration'])
            if changed or 'conflict_time_s' in first or not _same_capture(first, compact):
                # Do not promote a conflicting pending locator, even if the
                # revised coordinates would put it outside the spatial cut.
                self._conflict(entry or required, *clocks)
                return
        if entry:
            if 'capture_calibration' in compact:
                entry['capture_calibration'] = compact['capture_calibration']
            if required:
                entry['self_mask_required'] = True
            return
        if required:
            compact['self_mask_required'] = True
        elif vision.get('depth_grid'):
            compact['coarse_only'] = True
        before = {o['vision']['frame_id'] for o in self._history}
        self._history = [old for old in self._history if _in_window(old, now)][-6:]
        self._history.append(copy.deepcopy(compact))
        if frame_id not in self._arrival:
            self._arrival.append(frame_id)
        elif first:
            # Promotion retains the slot of the pending locator.
            self._history.sort(key=lambda item: self._arrival.index(item['vision']['frame_id']))
        allowed = {o['vision']['frame_id'] for o in self._history}
        for name in before - allowed:
            self._sources.pop(name, None)
        self._expire_pending(now)
        self._views = {k:v for k,v in self._views.items() if k in allowed}

    def _resolve(self, observation):
        name = observation['vision']['frame_id']
        entry = next((old for old in self._history if old['vision']['frame_id'] == name), None)
        first = entry or self._sources.get(name)
        if first and ('conflict_time_s' in first or
                      (first is not observation and not _same_capture(first, observation, live=bool(entry),
                                                                     preview=entry is None))):
            if first is not observation and (not entry or first['time_s'] != observation['time_s']):
                self._conflict(first, observation['time_s'], observation['vision'].get('frame_time_s'))
            return dict(_frame_error='conflicting_frame_registration')
        frame = self._load(name)
        source = self._note_source(observation, frame, required=entry and entry.get('self_mask_required'))
        private = frame and not isinstance(frame, _ArchivedFrame) and not frame.get('_frame_error')
        disputed = source and source.get('private_required')
        archive = None
        if private and getattr(self.backend, 'output', None) and not getattr(self.backend, 'remote_output', None):
            archive = self._read_archive(name)
        if disputed and not archive:
            return dict(_frame_error='conflicting_frame_sources')
        coarse = (not source and not (entry and 'self_mask_required' in entry)
                  and (observation['vision'].get('depth_grid') or (entry and entry.get('coarse_only'))))
        if not frame:
            if coarse:
                return _frame_snapshot(observation, {})
            return dict(_frame_error='rgbd_archive_unavailable')
        if entry is not None:
            if frame.get('depth') is not None:
                entry.pop('coarse_only', None)
            if source:
                entry['self_mask_required'] = True
            elif frame.get('depth') is not None:
                entry.setdefault('self_mask_required', False)
        if frame.get('_frame_error'):
            return frame
        try:
            owned = _frame_snapshot(observation, frame)
            if archive:
                other = _frame_snapshot(observation, archive)
                invalid_side = None
                if disputed:
                    # Numeric equality alone does not establish that either
                    # input is projectable (e.g. an integral float width).
                    for side in (owned, other):
                        view = local_view(observation, side)
                        if 'cloud' not in view:
                            invalid_side = view['reason']
                            break
                # Keep the first mismatch and subsequent reads consistent,
                # even if one of the conflicting sources is also malformed.
                if not _same_measurement(owned, other):
                    source = self._note_source(observation, archive, required=True)
                    source['private_required'] = True
                    return dict(_frame_error='conflicting_frame_sources')
                if invalid_side:
                    return dict(_frame_error=invalid_side)
        except (TypeError, ValueError, OverflowError, BufferError):
            if archive:
                self._note_source(observation, archive, required=True)['private_required'] = True
            return dict(_frame_error='unreadable_rgbd_input')
        camera = frame.get('camera')
        if camera is None:
            camera = observation['vision'].get('camera')
        if source and source.get('registration_required') and (
                not isinstance(camera, Mapping) or 'depth_registration' not in camera or 'depth_source' not in camera):
            return dict(_frame_error='invalid_depth_registration')
        if frame.get('self_mask') is None and ('self_mask' in frame or source):
            return dict(_frame_error='missing_self_mask')
        if frame.get('depth') is None and (source or (entry and 'self_mask_required' in entry)):
            return dict(_frame_error='missing_full_depth')
        if disputed:
            # Only two matching, valid measurements reconcile a prior split.
            source.pop('private_required')
        return owned

    def _prior(self, observation):
        if not self._history and not self._sources:
            return
        floor = measured_floor(observation)
        members = {o['vision']['frame_id'] for o in self._history}
        pending = [s for k, s in self._sources.items() if k not in members]
        for old in reversed(pending + self._history):
            name = old['vision']['frame_id']
            if name == (observation.get('vision') or {}).get('frame_id'):
                continue
            if 'conflict_time_s' in old:
                if _in_window(old, observation['time_s']):
                    yield dict(frame_id=name, integrity_error='conflicting_frame_registration', evidence_id=None)
                continue
            if _clock(observation['time_s']) and not 0 <= observation['time_s'] - old['time_s'] <= 60.:
                continue
            try:
                xy = old['robot']['position_m'][:2]
                if math.dist(observation['robot']['position_m'][:2], xy) > 2.:
                    continue
                previous = measured_floor(old)
                if floor is not None and previous is not None and abs(floor - previous) > .035:
                    continue
                frame = self._resolve(old)
                if (old.get('coarse_only') and 'self_mask_required' not in old and name not in self._sources
                        and frame.get('depth') is None and not frame.get('_frame_error')):
                    continue
                key = _evidence_key(_capture_metadata(old), frame) if name in members else None
                view = self._views.get(name)
                if key is not None and view is not None and view['evidence_id'] == key:
                    yield view
                    continue
                view = local_view(old, frame)
            except (KeyError, TypeError, ValueError, OverflowError, IndexError):
                view = dict(reason='invalid_history_frame')
            self._views.pop(name, None)
            if 'cloud' not in view:
                # Keep an active gap in the batch. It is neither a projection
                # nor an unkeyed measurement and cannot supply free space.
                yield dict(frame_id=name, integrity_error=view['reason'], evidence_id=None)
                continue
            view['evidence_id'] = key
            if name not in members:
                view['veto_only'] = True
            if key is not None:
                self._views[name] = view
            yield view

    def _refresh_archives(self):
        # A missing or replaced archive must be detected before any cached
        # verdict or executable prefix. Resolve each file once per batch.
        self._frames = OrderedDict((k, v) for k, v in self._frames.items()
                                   if not isinstance(v, _ArchivedFrame))

    def _batch(self, observation):
        self._refresh_archives()
        frame = self._resolve(observation)
        self._expire_pending(observation['time_s'])
        return frame, list(self._prior(observation))

    def _stale_history(self, observation):
        """A stale live pose cannot disprove a hit in the recorded world frame."""
        self._refresh_archives()
        vision = observation.get('vision') or {}
        name = vision.get('frame_id')
        first = self._first(name) if isinstance(name, str) else None
        if first and _disputed_locator(first['vision'], vision):
            self._conflict(first, observation['time_s'], vision.get('frame_time_s'))
        yield from self._prior(dict(observation, vision={}))

    def approach_integrity(self, observation):
        """Check only evidence integrity before a brake, recheck or implicit capture."""
        if self._truth:
            return
        vision = observation.get('vision') or {}
        issue = _clock_error(observation)
        if issue:
            return _integrity_stop({}, dict(integrity_error=issue, frame_id=vision.get('frame_id')))
        if (not isinstance(vision.get('frame_id'), str) or not re.fullmatch(r'[a-zA-Z0-9_-]{1,96}', vision['frame_id'])
                or vision.get('frame_time_s') != observation.get('time_s')):
            # A stale frame can still be relevant history.
            history = self._stale_history(observation)
        else:
            frame, history = self._batch(observation)
            view = local_view(observation, frame)
            if view.get('integrity_error'):
                return _integrity_stop({}, view)
        for prior in history:
            if prior.get('integrity_error'):
                return _integrity_stop({}, prior, stale_frame_id=vision.get('frame_id'))

    def _feedback(self, result):
        if 'sampled_floor_fraction' not in result or result.get('sweep_mode') != 'near_step':
            return
        row = {k:result[k] for k in ('frame_id', 'start_xy_m', 'target_xy_m', 'sampled_floor_fraction',
                                     'sampled_clear_fraction')}
        previous = [r for r in self._progress if r['frame_id'] != row['frame_id']
                    and math.dist(r['start_xy_m'],row['start_xy_m']) < .15
                    and math.dist(r['target_xy_m'],row['target_xy_m']) < .30]
        if previous and result.get('status') == 'unknown':
            last = previous[-1]
            deficit = result.get('missing_region') == 'near_field_ground'
            key = 'sampled_floor_fraction' if deficit else 'sampled_clear_fraction'
            if row[key] <= last[key] + .005:
                result.update(view_progress='no_coverage_gain', avoid_repeat='same_view_or_yaw_only' if deficit
                              else 'same_view', previous_frame_id=last['frame_id'])
        self._progress = [r for r in self._progress if r['frame_id'] != row['frame_id']][-6:] + [row]

    def _load(self, frame_id):
        if frame_id in self._frames:
            return self._frames[frame_id]
        frame = self._read_archive(frame_id)
        # Cache space belongs only to decodes. Loading additional veto-only
        # evidence must not evict a live producer's explicit frame.
        if isinstance(frame, _ArchivedFrame) and len(self._frames) < 7:
            self._frames[frame_id] = frame
        return frame

    def _read_archive(self, frame_id):
        import numpy as np

        files = {}
        camera = None
        try:
            files = (_remote_frame(self.backend, frame_id) if getattr(self.backend, 'remote_output', None)
                     else _local_frame(self.backend, frame_id))
            camera = json.loads(files['camera.json'])
            frame = _ArchivedFrame(camera=camera, depth=np.load(io.BytesIO(files['depth.npy']), allow_pickle=False))
            if 'robot_depth_matches.npy' in files:
                try:
                    frame['self_mask'] = np.load(io.BytesIO(files['robot_depth_matches.npy']), allow_pickle=False)
                except (EOFError, OSError, TypeError, ValueError, zipfile.BadZipFile):
                    return dict(camera=camera, _frame_error='unreadable_self_mask')
        except _MaskUnavailable:
            return dict(_frame_error='unreadable_self_mask')
        except (AttributeError, EOFError, KeyError, OSError, subprocess.SubprocessError, TypeError, ValueError, zipfile.BadZipFile):
            if 'robot_depth_matches.npy' in files or requires_registration(camera):
                # Even a partial archive can establish a source obligation.
                return dict(camera=camera, _frame_error='rgbd_archive_unavailable')
            return {}
        return frame

    def grasp_approach(self, response):
        """Check ranked wrist-IK alternatives with current navigation evidence. No implicit walking."""
        obs = response.get('observation') or {}
        comparison = response.get('stance_comparison') or {}
        choices = comparison.get('alternatives') or [response['suggested_stance']]
        yaw = (obs.get('robot') or {}).get('yaw_rad')
        plans = []
        for choice in choices[:4]:
            stance = {k:choice[k] for k in ('target_xy_m', 'target_yaw_rad')}
            # For a large final reorientation, check a smaller heading change
            # along this prefix. Preserve the full goal for the next preview.
            step_goal = dict(stance)
            if isinstance(yaw, Real):
                turn = math.remainder(stance['target_yaw_rad']-yaw, 2*math.pi)
                step_goal['target_yaw_rad'] = yaw + max(-.34, min(.34, turn))
            plan = self.approach(obs, step_goal, compare_lateral=True)
            if plan['status'] not in ('step_available', 'no_progress_step'):
                return plan
            plans.append((stance, plan))
            if plan['status'] == 'step_available' and not plan['exploration_required']:
                break
        stance, plan = min(plans, key=lambda pair: (pair[1]['status'] != 'step_available',
                                                   pair[1].get('exploration_required', False)))
        response['suggested_stance'] = stance
        plan['alternatives_checked'] = len(plans)
        return plan

    def grasp_step(self, preparation, *, allow_exploration=False, previous=None):
        """Plan just the next checked motion from the live pose, never a stored prefix."""
        from .held_sweep import contact

        obs = self.backend.observe()
        robot = obs.get('robot') or {}
        stance = preparation.get('suggested_stance') or {}
        start = (robot.get('position_m') or [])[:2]
        target = stance.get('target_xy_m')
        yaw = robot.get('yaw_rad')
        final = stance.get('target_yaw_rad', yaw)
        plan = dict(physics_advanced=False)
        if (not isinstance(target, (list, tuple)) or len(target) != 2 or len(start) != 2 or
                any(isinstance(v, bool) or not isinstance(v, Real) or not math.isfinite(v)
                    for v in [*start, *target, yaw, final])):
            return dict(plan, status='missing_stance')
        distance = math.dist(start, target)
        turn = math.remainder(final-yaw, math.tau)
        plan.update(start_xy_m=start, start_yaw_rad=yaw, target_xy_m=target, target_yaw_rad=final,
                    remaining_m=distance, heading_error_rad=turn)
        from .grasp_approach import approach_load
        load = approach_load(obs, preparation)
        if obs.get('stopped_reason') or obs.get('contacts') or (contact(obs) and not load):
            return dict(plan, status='contact_or_stopped')
        if preparation.get('status') == 'load_stance_recommended':
            plan['load_stance'] = True
        xy_limit, yaw_limit = .05, .12 if plan.get('load_stance') else .15
        if plan.get('load_stance') and stance.get('source') == 'predicted_load_transition':
            # The ordinary stance tolerance can already include the pose
            # whose predicted squeeze just failed. Recheck inside both margins.
            for key in ('margin_m', 'margin_rad'):
                margin = stance.get(key)
                if not isinstance(margin, Real) or not math.isfinite(margin) or margin <= 0:
                    return dict(plan, status='missing_stance')
            xy_limit = min(xy_limit, stance['margin_m'])
            yaw_limit = min(yaw_limit, stance['margin_rad'])
        if distance <= xy_limit and abs(turn) <= yaw_limit:
            return self.approach_integrity(obs) or dict(plan, status='at_stance_recheck_operation')
        if self._truth:
            fid = None
            evaluate = self._truth.check
        else:
            vision = obs.get('vision') or {}
            fid = vision.get('frame_id')
            if (not isinstance(fid, str) or not re.fullmatch(r'[a-zA-Z0-9_-]{1,96}', fid)
                    or _clock_error(obs) or vision.get('frame_time_s') != obs['time_s']):
                return self.approach_integrity(obs) or dict(plan, status='capture_required')
            frame, history = self._batch(obs)
            stop = _optional_mask_stop(obs, plan, frame, history)
            if stop:
                return stop

            def evaluate(current, xy, heading):
                if load:
                    return self.check(xy, heading)
                return evaluate_clearance(current, xy, heading, history=history, **frame)
        candidates = _grasp_segments(plan, previous)

        checks = []
        seen = set()
        unknown = False
        for kind, xy, heading in candidates:
            heading = math.remainder(heading, math.tau)
            key = (*xy, heading)
            if key in seen:
                continue
            seen.add(key)
            result = evaluate(obs, xy, heading)
            if result.get('integrity_error'):
                return _integrity_stop(plan, result)
            gate = _movement_gate(result)
            if load:
                swept = result.get('held_sweep') or {}
                if ((swept.get('object_id'), swept.get('side')) != load
                        or swept.get('status') != 'observed_clear'):
                    gate = gate or 'held_sweep_not_clear'
            row = dict(kind=kind, target_xy_m=xy, target_yaw_rad=heading, duration_s=2.,
                       distance_gain_m=distance-math.dist(xy, target), movement_gate=gate,
                       **{k:result.get(k) for k in ('status', 'reason', 'sampled_clear_fraction',
                                                    'sampled_floor_fraction', 'nearest_obstacle')})
            if load:
                row['held_sweep'] = swept
            checks.append(row)
            if (gate or result.get('source') not in ('full_rgbd', 'simulator_truth') or result.get('possible_self_or_near_obstacle')
                    or (result.get('nearest_obstacle') or {}).get('estimated_envelope_gap_m', math.inf) < MIN_APPROACH_GAP_M
                    or (kind == 'detour' and result.get('two_sided_sections'))):
                continue
            explore = result['status'] == 'unknown'
            if explore:
                if (result.get('reason') != 'body_envelope_or_ground_not_fully_observed'
                        or result.get('sampled_clear_fraction', 0.) <= 0.):
                    continue
                unknown = True
                if not allow_exploration:
                    continue
            elif result['status'] != 'observed_clear':
                continue
            return dict(plan, status='step_available', step=row, frame_id=fid, exploration_required=explore,
                        next_skill='build_move_reference', recheck_after_step=True)
        if not checks:
            stop = self.approach_integrity(obs)
            if stop:
                return stop
        return dict(plan, status='exploration_required' if unknown else 'no_progress_step',
                    exploration_required=unknown, checks=checks, frame_id=fid)

    def approach(self, observation, stance, *, compare_lateral=False, _evidence=None):
        """Return one checked, distance-reducing step. Never authorize a full route."""
        from .held_sweep import contact
        robot = observation.get('robot') or {}
        start = robot.get('position_m', [])[:2]
        target = stance.get('target_xy_m')
        yaw = robot.get('yaw_rad')
        if (not isinstance(target, (list, tuple)) or len(target) != 2 or len(start) != 2 or
                any(not isinstance(v, Real) or not math.isfinite(v) for v in [*start, *target, yaw])):
            return dict(status='missing_stance')
        distance = math.dist(start, target)
        plan = dict(remaining_m=distance, target_xy_m=target, physics_advanced=False)
        if distance < .05:
            return self.approach_integrity(observation) or dict(plan, status='at_stance_recheck_operation')
        if observation.get('stopped_reason') or observation.get('contacts') or contact(observation):
            return dict(plan, status='contact_or_stopped')
        if self._truth:
            fid = None
            evaluate = self._truth.check
        else:
            vision = observation.get('vision') or {}
            if (not isinstance(vision.get('frame_id'), str) or not re.fullmatch(r'[a-zA-Z0-9_-]{1,96}', vision['frame_id'])
                    or _clock_error(observation) or vision.get('frame_time_s') != observation.get('time_s')):
                return self.approach_integrity(observation) or dict(plan, status='capture_required')
            frame, history = self._batch(observation) if _evidence is None else _evidence
            stop = _optional_mask_stop(observation, plan, frame, history)
            if stop:
                return stop
            # Keep unknown distinct from observed_clear. Never suppress the target
            # surface or move the worker here. Re-evaluate each distinct prefix.
            fid = vision['frame_id']

            def evaluate(current, xy, heading):
                return evaluate_clearance(current, xy, heading, history=history, **frame)

        dx, dy = ((b-a)/distance for a,b in zip(start, target))
        end_yaw = stance.get('target_yaw_rad', yaw)
        if not isinstance(end_yaw, Real) or not math.isfinite(end_yaw):
            return dict(plan, status='missing_stance')
        turn = math.remainder(end_yaw-yaw, 2*math.pi)
        if abs(turn) > .35:
            return self.approach_integrity(observation) or dict(plan, status='align_heading_first')
        attempts = []
        prefixes = [(.24, 0.), (.16, 0.), (.10, 0.), (.16, .45), (.16, -.45)]
        # A raised wrist can leave the padded envelope very near a counter.
        # Compare a short lateral detour with the same sweep, masks and gate.
        if compare_lateral:
            prefixes.extend([(.10, 1.2), (.10, -1.2)])
        for length, offset in prefixes:
            length = min(length, distance)
            c, s = math.cos(offset), math.sin(offset)
            xy = [start[0]+length*(c*dx-s*dy), start[1]+length*(s*dx+c*dy)]
            if math.dist(xy, target) >= distance or any(r['target_xy_m'] == xy for r in attempts):
                continue
            heading = math.remainder(yaw + turn*length/distance, 2*math.pi)
            result = evaluate(observation, xy, heading)
            if result.get('integrity_error'):
                return _integrity_stop(plan, result)
            gate = _movement_gate(result)
            row = dict(target_xy_m=xy, target_yaw_rad=heading, status=result['status'],
                       movement_gate=gate, reason=result.get('reason'),
                       distance_gain_m=distance-math.dist(xy, target),
                       sampled_floor_fraction=result.get('sampled_floor_fraction'),
                       sampled_clear_fraction=result.get('sampled_clear_fraction'),
                       nearest_obstacle=result.get('nearest_obstacle'))
            attempts.append(row)
            if (gate or result.get('source') not in ('full_rgbd', 'simulator_truth') or
                    result.get('possible_self_or_near_obstacle') or
                    (result.get('nearest_obstacle') or {}).get('estimated_envelope_gap_m', math.inf) < MIN_APPROACH_GAP_M):
                continue
            if abs(offset) > 1.:
                if row['distance_gain_m'] < .02 or result.get('two_sided_sections'):
                    continue
                row.update(lateral_detour=True, recheck_after_step=True)
            if result['status'] == 'observed_clear' or (
                    result.get('reason') == 'body_envelope_or_ground_not_fully_observed'
                    and result.get('sampled_clear_fraction', 0.) > 0.):
                return dict(plan, status='step_available', step=row, frame_id=fid,
                            exploration_required=result['status'] == 'unknown',
                            next_skill='build_move_reference', recheck_after_step=True)
        return dict(plan, status='no_progress_step', checks=attempts)

    @staticmethod
    def _validate_target(target_xy_m, target_yaw_rad=None):
        if (not isinstance(target_xy_m, (list, tuple)) or len(target_xy_m) != 2
                or any(isinstance(x, bool) or not isinstance(x, Real) or not math.isfinite(x) for x in target_xy_m)
                or (target_yaw_rad is not None
                    and (isinstance(target_yaw_rad, bool) or not isinstance(target_yaw_rad, Real)
                         or not math.isfinite(target_yaw_rad)))):
            raise ValueError('Provide two finite world XY coordinates and an optional finite yaw')

    def check(self, target_xy_m, target_yaw_rad=None, followup=None, carry_setdown_offset_world_m=None,
              *, view_plan=False):
        self._validate_target(target_xy_m, target_yaw_rad)
        if followup is not None:
            if not self._truth or not isinstance(followup,list) or not 1 <= len(followup) <= 2:
                raise ValueError('Expected one or two additional waypoints in full_truth')
            for waypoint in followup:
                if not isinstance(waypoint,dict) or 'target_xy_m' not in waypoint or set(waypoint)-{'target_xy_m','target_yaw_rad'} or ('target_yaw_rad' in waypoint and waypoint['target_yaw_rad'] is None):
                    raise ValueError('Expected waypoint with target_xy_m and optional target_yaw_rad')
                self._validate_target(**waypoint)
        observation = self.backend.observe()
        if self._truth:
            options = {'followup':followup} if followup else {}
            if carry_setdown_offset_world_m is not None:
                if followup:
                    raise ValueError('Check each setdown leg from the measured state')
                options['setdown_offset'] = carry_setdown_offset_world_m
            result = self._truth.check(observation, target_xy_m, target_yaw_rad, **options)
            return dict(result, movement_gate=_movement_gate(result))
        # A check has no after_call callback. Revoke pre-event evidence on
        # the owner before forking private bookkeeping for a diagnostic.
        vision = observation.get('vision') or {}
        current = vision.get('frame_id')
        now = observation.get('time_s')
        stamp = vision.get('frame_time_s')
        clock_error = _clock_error(observation)
        first = self._first(current) if isinstance(current, str) else None
        if observation.get('contacts') or observation.get('stopped_reason'):
            self.restore(None)
        elif not clock_error and first and stamp != first['vision'].get('frame_time_s'):
            # A revision of the same exposure is not a branch reset. Record
            # the disputed capture clock before forking a diagnostic.
            self._conflict(first, now, stamp)
        elif not clock_error and self._rewound(now):
            # An unchanged, undisputed exposure can accompany a real
            # telemetry rewind. A disputed ID cannot clear its own history.
            if not first or ('conflict_time_s' not in first and _clock(stamp) and now < stamp
                             and any(first is old for old in self._history)
                             and not self._sources.get(current, {}).get('private_required')
                             and _same_capture(first, dict(observation, time_s=first['time_s']))):
                self.restore(None)
        if view_plan is True or clock_error:
            # Run the same check once on private bookkeeping. Frames and views
            # are read-only arrays; even eviction order stays local to this call.
            branch = copy.copy(self)
            branch._views = self._views.copy()
            branch._sources = {k: dict(v) for k, v in self._sources.items()}
            branch._arrival = self._arrival.copy()
            branch._history, branch._progress = copy.deepcopy(self._history), self._progress.copy()
            sweep = {}
            if clock_error:
                # No usable time base. Recheck independent vetoes, never
                # expire evidence, register the bad state or infer free space.
                branch._refresh_archives()
                history = branch._prior(dict(observation, time_s=None, vision={}))
                check = evaluate_clearance(observation, target_xy_m, target_yaw_rad,
                                           history=history, _frame_error=clock_error)
                receipt = dict(check, completed=True, physics_advanced=False, movement_gate=_movement_gate(check))
            else:
                receipt = branch._check_rgbd(observation, target_xy_m, target_yaw_rad, sweep)
            # Only positive source requirements cross this boundary. The
            # diagnostic cannot publish a membership, cache or verdict.
            for name, source in branch._sources.items():
                if self._sources.get(name, {}).get('private_required'):
                    source['private_required'] = True
                self._sources[name] = source
            for name in branch._arrival:
                if name in self._sources and name not in self._arrival:
                    self._arrival.append(name)
            if not clock_error:
                self._expire_pending(now)
            if view_plan is not True:
                return receipt
            if (receipt.get('view_progress') == 'no_coverage_gain'
                    and receipt['previous_frame_id'] in receipt.get('memory_frame_ids', ())):
                for old in branch._history:
                    if old['vision']['frame_id'] == receipt['previous_frame_id']:
                        robot = old['robot']
                        yaw = float(robot['yaw_rad'])
                        turn = math.remainder(float(observation['robot']['yaw_rad']) - yaw, math.tau)
                        sweep['avoid_kind'] = _view_kind(robot['position_m'][:2], yaw,
                                                         receipt['start_xy_m'], turn)
            return dict(receipt, view_plan=rank_views(receipt, observation, sweep))
        return self._check_rgbd(observation, target_xy_m, target_yaw_rad)

    def _check_rgbd(self, observation, target_xy_m, target_yaw_rad, sweep=None):
        vision = observation.get('vision') or {}
        frame_id = vision.get('frame_id')
        frame_time = vision.get('frame_time_s')
        if (not isinstance(frame_id, str) or not re.fullmatch(r'[a-zA-Z0-9_-]{1,96}', frame_id)
                or abs(observation['time_s'] - frame_time) > 1e-7):
            result = dict(completed=True, physics_advanced=False, status='unknown',
                          reason='current_calibrated_frame_required', frame_id=frame_id)
            if self._history or self._sources:
                history = list(self._stale_history(observation))
                if history:
                    check = evaluate_clearance(observation, target_xy_m, target_yaw_rad,
                                               history=history, _prior_only=True)
                    if check.get('integrity_error') or check['status'] == 'blocked':
                        result.update(check, movement_gate=_movement_gate(check))
            return result
        if not any(old['vision']['frame_id'] == frame_id for old in self._history):
            self._remember(observation)
        frame, history = self._batch(observation)
        history_keys = [v['evidence_id'] for v in history]
        key = None if None in history_keys else _evidence_key(
            observation, frame, history_keys, [float(v) for v in target_xy_m],
            None if target_yaw_rad is None else float(target_yaw_rad))
        cached = key is not None and self._last_check and self._last_check[0] == key
        if cached and sweep is None:
            return copy.deepcopy(self._last_check[1])
        if sweep is not None:
            sweep['query_id'] = key
        result = evaluate_clearance(observation, target_xy_m, target_yaw_rad,
                                    history=history, _sweep=sweep, **frame)
        from .held_sweep import check as held_check, contact
        if contact(observation) and result.get('source') == 'full_rgbd':
            import numpy as np
            def read_mask(job):
                load = _remote_frame if getattr(self.backend, 'remote_output', None) else _local_frame
                raw = load(self.backend, job, ('selected_mask.npy',))['selected_mask.npy']
                return np.load(io.BytesIO(raw), allow_pickle=False)
            try:
                held, ignore = held_check(observation, target_xy_m, result['target_yaw_rad'], frame, read_mask)
            except (KeyError, TypeError, ValueError, OSError, EOFError, subprocess.SubprocessError, zipfile.BadZipFile):
                held, ignore = dict(status='unknown',reason='held_evidence_unavailable'), None
            if ignore is not None:
                masked = dict(frame, self_mask=ignore | frame.get('self_mask', False))
                # The held-object pass has never earned free space from memory.
                # Retain independent vetoes and defects without widening that pass.
                vetoes = [dict(old, veto_only=True, unmasked_current=frame.get('self_mask') is None)
                          for old in history]
                result = evaluate_clearance(observation, target_xy_m, target_yaw_rad, history=vetoes, **masked)
            # Diagnose retries without caching a verdict or sharing it across restores.
            prior = self._last_held_diagnosis
            if held.get('observation_id'):
                source = (frame_id, held['observation_id'], held['side'])
                segment = (tuple(target_xy_m), result['target_yaw_rad'])
                if prior and prior[0] == source:
                    held['repeated_evidence'] = ('same_frame_same_segment' if prior[1] == segment
                                                 else 'same_frame_different_segment')
                    if held.get('obstacle_pixel') and held['obstacle_pixel'] == prior[2]:
                        held['repeated_obstacle_pixel'] = True
                self._last_held_diagnosis = (source, segment, copy.deepcopy(held.get('obstacle_pixel')))
            else:
                self._last_held_diagnosis = None
            result['held_sweep'] = held
            if held['status'] == 'blocked':
                result.update(status='blocked', reason=held['reason'])
            elif held['status'] == 'unknown' and result['status'] == 'observed_clear':
                result.update(status='unknown', reason=held['reason'])
        else:
            self._last_held_diagnosis = None
        if cached:
            # The first check may have evicted the comparison row. Preserve
            # only that feedback, never splice an old verdict into this sweep.
            last = self._last_check[1]
            result.update({k: last[k] for k in ('view_progress', 'avoid_repeat', 'previous_frame_id') if k in last})
        elif not result.get('integrity_error'):
            self._feedback(result)
        receipt = {'completed': True, 'physics_advanced': False,
                   **result, 'movement_gate': _movement_gate(result)}
        if (receipt['movement_gate'] == 'navigation_view_required'
                and result.get('missing_region') == 'near_field_ground'
                and not result.get('held_sweep') and not result.get('possible_self_or_near_obstacle')
                and math.dist(result['start_xy_m'], result['target_xy_m']) > .12):
            # Reproject the same observations on the actual shorter sweep.
            # Do not change the gate, coordinates or yaw of the requested move.
            prefix = self.approach(observation, dict(target_xy_m=result['target_xy_m'],
                                                    target_yaw_rad=result['target_yaw_rad']),
                                   _evidence=(frame, history))
            if prefix.get('step') and math.dist(result['start_xy_m'], prefix['step']['target_xy_m']) <= .12:
                receipt['alternative_step'] = prefix['step']
                receipt['recheck_after_step'] = True
        if (receipt['status'] == 'unknown' and not receipt['movement_gate']
                and result.get('source') == 'full_rgbd' and result.get('sweep_mode') == 'near_step'
                and not result.get('possible_self_or_near_obstacle') and not result.get('held_sweep')
                and not observation.get('contacts') and not observation.get('stopped_reason')
                and result.get('sampled_clear_fraction', 0.) > 0.):
            receipt.update(exploration_required=True, recheck_after_step=True)
        if (key is not None and result.get('source') == 'full_rgbd'
                and not result.get('held_sweep') and not result.get('integrity_error')):
            self._last_check = key, copy.deepcopy(receipt)
        else:
            self._last_check = None
        return receipt
