"""Pure prompt generation. The G1 observation encoder and motor submission path are unchanged."""
from __future__ import annotations
from dataclasses import dataclass
import numpy as np
import hashlib

class ReferenceOnly:
    """Remove execution-side offsets at their source. No torque or pose writer."""
    @staticmethod
    def observe(*args, **kw):
        return None

def install(native):
    """Bind once in a fresh private simulation worker before the first proposal."""
    if native.stats['committed'] or native.pending is not None:raise ValueError('fresh worker required')
    native.tracking.reset()
    native.landing.reset()
    native.tracking.correct=ReferenceOnly.observe
    native.landing.update=ReferenceOnly.observe

@dataclass(frozen=True)
class Window:
    points: np.ndarray
    rotations: np.ndarray
    yaw: np.ndarray
    floor: float
    def sample(self,i,*,gait=False,held=()):
        from .metatron_walk import Reference
        if not 0<=i<len(self.points):raise IndexError(i)
        plan=Reference(self.points,self.rotations,self.yaw,len(self.points)-1,tuple(held) if gait else (),int(gait))
        return plan.window(i,self.floor,None)

def freeze(ref,floor,held=()):
    """Only the task-approved nominal trajectory and fixed coordinate anchor are captured."""
    arrays=[np.asarray(t,dtype=float).copy() for t in (ref.markers,ref.rotations,ref.yaw)]
    for a in arrays:a.flags.writeable=False
    timeline=Window(*arrays,float(floor))
    ref.markers,ref.rotations,ref.yaw=arrays
    ref.correct=()
    ref.feedback_start={}
    ref.walk_slots=tuple(held)
    ref.transition=None
    def sample(i,ground,shift=None):
        if shift is not None or ground!=timeline.floor:raise ValueError('submit a new anchored plan')
        frame=timeline.sample(i,gait=bool(ref.transfers),held=ref.held)
        ref.current_frame=frame
        ref.desired=frame['points'].copy()
        ref.frame_translation=np.zeros((5,2))
        return frame
    ref.window=sample
    return timeline

def prompt_signature(inputs):
    h=hashlib.sha256()
    for k in sorted(inputs):
        if k.startswith('masked_mimic_'):
            h.update(k.encode());h.update(np.ascontiguousarray(inputs[k]).tobytes())
    return h.digest()
