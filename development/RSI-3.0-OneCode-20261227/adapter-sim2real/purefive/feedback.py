"""D0444 SIM-B input adapter. No actuator calls, observation writes or controller changes."""
from .aligner import Align
import numpy as np

class FeedbackAtSlot:
    """One instance per worker/episode. Methods receive only snapshots and accepted S0 input history.

    Call prepare with a private Walker whose .data has just been populated via the original
    propagated measurement path. Use the returned Walker for both Tracking and S0 observation
    packing. The input scratch is updated in place. Never pass the physical data object.
    Call committed after a full motor response, or held after a complete 20 ms hold.
    """
    def __init__(self, measured_walker):
        self._align=Align(measured_walker,'observer_arms')
        self._walker=measured_walker
    def prepare(self, mapped_ms, slot_ms):
        w=self._walker
        if w.data is w.e.d:
            raise ValueError('Separate observation FK data required')
        if not np.isfinite([mapped_ms,slot_ms]).all() or slot_ms<mapped_ms or slot_ms-mapped_ms>28:
            raise ValueError('Expected a sensor admitted within one SIM-B cycle plus the 8 ms freshness window')
        # raw and cycle are unused by observer_arms. No nominal hand goals enter this module.
        return self._align.read(w,None,None,float(mapped_ms),float(slot_ms))
    def committed(self, applied_slots):
        a=np.asarray(applied_slots)
        if a.shape!=(8,3,29) or not np.isfinite(a).all():
            raise ValueError('The complete accepted native eight-slot packet is required')
        self._align.last=a.copy()
    def held(self, last_native_endpoint):
        self.committed(np.repeat(np.asarray(last_native_endpoint)[None],8,axis=0))
