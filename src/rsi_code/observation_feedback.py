"""Small public decision fields, serialized before verbose stage evidence."""
import math


def base_changed(record, robot):
    position, yaw = record.get('capture_base_xy'), record.get('capture_yaw_rad')
    if position is None or yaw is None or 'position_m' not in robot or 'yaw_rad' not in robot:
        return None
    return (math.dist(position, robot['position_m'][:2]) > 1e-6
            or abs(math.remainder(float(robot['yaw_rad']) - yaw, 2*math.pi)) > 1e-6)


def instance_query(vision, objects):
    """Describe what this RGB query established, independently of prior usable poses."""
    status = vision.get('status')
    segmentation = vision.get('segmentation') or {}
    if not vision.get('frame_id') or not (segmentation or status in ('identity_unverified', 'identity_conflict')):
        return None
    result = {k: vision[k] for k in ('frame_id', 'prompt', 'object_id', 'instance_index', 'failure_stage')
              if k in vision}
    result['query_status'] = status
    boxes = segmentation.get('boxes_xyxy', [])
    # Indices follow the native SAM3 order, as on the numbered contact sheet.
    result['mask_count'] = segmentation.get('count')
    index = vision.get('instance_index')
    if isinstance(index, int) and 0 <= index < len(boxes):
        result['selected_box_xyxy_px'] = boxes[index]
    elif boxes:
        result['boxes_xyxy_px_by_index'] = boxes[:12]
    result['association'] = 'unverified'
    if status == 'localized':
        obj = objects.get(vision.get('object_id')) or {}
        binding = vision.get('identity') or {}
        if (binding.get('status') == 'class_supported' and binding == obj.get('identity')
                and binding.get('object_id') == vision.get('object_id')
                and binding.get('frame_id') == vision['frame_id'] == obj.get('frame_id')
                and binding.get('mask_sha256') and binding['mask_sha256'] == vision.get('mask_sha256')
                and binding.get('mesh_sha256') and binding['mesh_sha256'] == vision.get('mesh_sha256')
                and binding.get('instance_index') == index
                and vision.get('observation_id') and vision['observation_id'] == obj.get('observation_id')):
            result.update(association='class_supported', registered_prompt=binding.get('registered_prompt'),
                          observation_id=vision['observation_id'])
    elif status == 'segmented':
        result['association'] = 'no_instance_detected' if segmentation.get('count') == 0 else 'appearance_only'
    elif status == 'not_found':
        result['association'] = 'no_instance_detected'
    elif status == 'ambiguous_target':
        result['association'] = 'multiple_candidates'
    return result


def decision_feedback(observation, failure=None, last_object_queries=None):
    observation = observation or {}
    robot = observation.get('robot', {})
    vision = observation.get('vision', {})
    latest = {key:vision[key] for key in ('status','object_id','frame_id','frame_time_s','prompt',
              'failure_stage','error_kind','instance_index','mask_pixels','valid_depth_pixels',
              'artifact_directory','error') if key in vision}
    latest['base_pose_changed_since_frame'] = base_changed(vision, robot)
    association = instance_query(vision, observation.get('objects', {}))
    if association:
        latest['instance_query'] = association
    cache = {}
    for key, obj in observation.get('objects', {}).items():
        if not isinstance(obj, dict):
            continue
        entry = {k:obj.get(k) for k in ('observation_id','frame_id','time_s','age_s')}
        binding = obj.get('identity') or {}
        entry['identity_status'] = binding.get('status', 'unverified')
        entry['usable_observation_id'] = (entry['observation_id'] if binding.get('status') == 'class_supported'
            and binding.get('object_id') == key and binding.get('frame_id') == entry['frame_id']
            and binding.get('mask_sha256') and binding.get('mesh_sha256') else None)
        if (obj.get('source') == binding.get('status') == 'simulator_truth'
                and binding.get('object_id') == key and binding.get('instance_id') and binding.get('mesh_sha256')
                and binding.get('frame_id') == entry['frame_id'] == entry['observation_id']
                and obj.get('time_s') == observation.get('time_s') and not obj.get('disturbed')):
            entry['usable_observation_id'] = entry['observation_id']
        entry['base_pose_changed_since_measurement'] = base_changed(obj, robot)
        entry['memory_status'] = 'unverified'
        if entry['usable_observation_id']:
            entry.update(memory_status='available', position_m=obj.get('position_m'),
                         orientation_xyzw=obj.get('orientation_xyzw'))
        cache[key] = entry
    for key, obj in observation.get('last_known_objects', {}).items():
        if key not in cache:
            cache[key] = dict(memory_status='possibly_moved', usable_observation_id=None,
                              last_position_m=obj['position_m'], last_orientation_xyzw=obj['orientation_xyzw'],
                              observation_id=obj['observation_id'], frame_id=obj['frame_id'],
                              time_s=obj['time_s'], age_s=obj['age_s'], disturbance=obj['disturbance'])
    summary = {k:failure[k] for k in ('kind','stage','cell') if failure and k in failure}
    result = dict(time_s=observation.get('time_s'), latest_query=latest, cached_objects=cache, failure=summary)
    if last_object_queries:
        result['last_object_queries'] = last_object_queries
    return result


class LocalizationFeedback:
    """Track failed localization requests outside the rewindable observation state."""

    retry_limit = 2
    failures = frozenset({'identity_unverified', 'identity_conflict', 'not_found',
                          'ambiguous_target', 'empty_mask', 'insufficient_depth'})

    def __init__(self):
        self.attempts = {}

    def record(self, report):
        failure = report.get('failure') or {}
        for call in failure.get('calls') or []:
            arguments = call.get('arguments') or {}
            if call.get('name') not in ('locate_visible_object', 'locate_box', 'observe'):
                continue
            result = call.get('response') or {}
            target = result.get('object_id') or arguments.get('object_id')
            frame = result.get('frame_id') or arguments.get('frame_id')
            if not isinstance(target, str) or not target or not isinstance(frame, str) or not frame:
                continue
            signal = result.get('error') or result.get('reason') or result.get('status')
            if not isinstance(signal, str) or signal not in self.failures:
                if result.get('completed') is True and result.get('status') == 'localized':
                    self.attempts.pop(target, None)
                continue
            previous = self.attempts.get(target, {})
            count = previous.get('consecutive_failures', 0) if previous.get('frame_id') == frame else 0
            self.attempts[target] = {
                'object_id': target, 'frame_id': frame, 'consecutive_failures': count + 1,
                'last_error': signal, 'failure_stage': result.get('failure_stage'),
                'evidence_id': call.get('evidence_id'),
            }

    def summary(self, observation):
        observation = observation or {}
        frame = (observation.get('vision') or {}).get('frame_id')
        objects = observation.get('objects') or {}
        retries = []
        for target, attempt in self.attempts.items():
            current = objects.get(target) or {}
            if (attempt['frame_id'] != frame or attempt['consecutive_failures'] < self.retry_limit
                    or (current.get('frame_id') == frame and current.get('observation_id'))):
                continue
            retries.append({
                **attempt, 'recommended_next_action': 'change_viewpoint_and_capture',
                'guidance': '同一对象在当前帧已连续定位失败。请选择可行的小幅转身、换站位或移开遮挡，'
                            '采集并查看不同视角的新 RGB 后再定位。继续只改框或描述无法提供新视角证据。'
                            '如果无法安全换视角，请说明定位阻塞。',
            })
        return retries[-4:]
