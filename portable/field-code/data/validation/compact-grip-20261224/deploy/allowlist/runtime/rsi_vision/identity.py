"""Bind pose queries to observations of a registered class, in the same frame."""
import hashlib
import os

import numpy as np


POSE_SOURCE = 'sam3_wapr_rgbd'
TRUTH_SOURCE = 'simulator_truth'


def truth_enabled():
    return os.environ.get('RSI_SCENE_TRUTH') == '1'


def prompt_status(prompt, registered):
    words = prompt.casefold().split()
    label = registered.casefold().split()
    # A bare registered label or a simple visual refinement is a class query.
    modifiers = {'the', 'a', 'an', 'small', 'large', 'big', 'red', 'green', 'blue',
                 'yellow', 'black', 'white', 'brown', 'orange', 'round', 'wooden'}
    if label and words[-len(label):] == label and set(words[:-len(label)]) <= modifiers:
        return 'class_query'
    if words and words[-1] in {'ball', 'sphere', 'apple', 'bowl', 'table', 'cube'} and words[-1:] != label[-1:]:
        return 'identity_conflict'
    return 'identity_unverified'


def mask_evidence(mask, depth):
    mask = np.ascontiguousarray(mask, dtype=bool)
    if mask.shape != depth.shape or mask.ndim != 2:
        raise ValueError('Depth and instance mask must share image coordinates')
    return dict(mask_pixels=int(mask.sum()),
                valid_depth_pixels=int((mask & np.isfinite(depth) & (depth > 0)).sum()),
                mask_sha256=hashlib.sha256(mask.tobytes()).hexdigest())


def class_instance(mask, class_masks):
    """A box-selected mask must correspond to exactly one unboxed class mask."""
    matches = []
    for index, other in enumerate(class_masks):
        overlap = np.count_nonzero(mask & other)
        if 2 * overlap > max(np.count_nonzero(mask), np.count_nonzero(other)):
            matches.append(index)
    return matches[0] if len(matches) == 1 else None


def verified_pose(obj, object_id, observation_id):
    binding = (obj or {}).get('identity') or {}
    if obj and obj.get('source') == TRUTH_SOURCE:
        return bool(truth_enabled() and observation_id and obj.get('observation_id') == observation_id
                    and binding.get('object_id') == object_id and binding.get('instance_id')
                    and binding.get('frame_id') == obj.get('frame_id') == observation_id
                    and binding.get('mesh_sha256') and binding.get('status') == TRUTH_SOURCE)
    return bool(obj and obj.get('source') == POSE_SOURCE
                and observation_id and obj.get('observation_id') == observation_id
                and binding.get('object_id') == object_id
                and binding.get('frame_id') and binding['frame_id'] == obj.get('frame_id')
                and binding.get('mask_sha256') and binding.get('mesh_sha256')
                and binding.get('status') == 'class_supported')
