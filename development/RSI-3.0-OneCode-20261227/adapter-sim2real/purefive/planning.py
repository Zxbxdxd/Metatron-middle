"""OneCode planning boundary. This part runs once, before the S0 input translator."""
from copy import deepcopy
import numpy as np
def compile_declared(motion,intent,snap,candidates):
    if any(r.get('tracking')!='native' or 'fk_start_s' in r for r in intent['hands'].values()):
        raise ValueError("pure_five_requires_tracking_native; submit explicit palm waypoints")
    if 'landing_blend_s' in intent['feet']:raise ValueError('landing feedback is not part of pure_five')
    task=deepcopy(intent)
    points={}
    for j,row in enumerate(task['segments']):
        for side in ('left','right'):
            goal=row.get(side,{})
            if 'reference_palm' not in goal:continue
            r=goal.pop('reference_palm')
            if (task['hands'][side]['mode']!='move' or 'pivot_m' in goal or
                not ('xyz' in goal or 'stage' in goal)):
                raise ValueError('reference_palm needs a move with an explicit physical goal')
            if set(r)!={'xyz','xyzw'}:raise ValueError('world reference requires xyz and xyzw')
            points[j,side]=r
    # Completion is always tied to physical goals; the independent judge is unchanged.
    target=motion.Timeline(task,snap,candidates=candidates)
    if not points:return target
    if task['feet']['mode']!='fixed':raise ValueError('explicit separate palms require fixed stance')
    prompt=deepcopy(task)
    for (j,side),pose in points.items():
        spec=prompt['segments'][j][side]
        for key in ('frame','delta_m','rotvec'):spec.pop(key,None)
        spec.update(deepcopy(pose))
    plan=motion.Timeline(prompt,snap,candidates=candidates)
    if not np.array_equal(plan.digits,target.digits) or not np.array_equal(plan.arr[:,:3],target.arr[:,:3]):
        raise RuntimeError('changed clock, fingers or non-hand slots')
    plan.reference_palms=plan.goals
    # Physical objectives remain a separate immutable input to the existing judge.
    plan.goals=target.goals
    plan.intent=intent
    return plan
