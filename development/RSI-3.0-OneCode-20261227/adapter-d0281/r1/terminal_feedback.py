"""Experimental fixed-support empty-hand endpoint tracking. Only R1 XYZ slots 3 and 4.

The signed path, endpoint goal and independent acceptance conditions are not
edited. The caller supplies a private, uncommitted copy of tracking state.
"""
import copy
import numpy as np

# Private path header. The reference worker never infers this mode from a frame.
HAND_XYZ = -2
LIMIT_M = .037
RATE_M = .00075
SPREAD_LIMIT_M = .009
SPREAD_RATE_M = .0004
ARRIVAL_M = .014
TRACK = 80
DWELL = 100
VERSION = "fixed-support-hand-targets/6"


def bounded(v, limit):
    return v * np.minimum(1.,limit/np.maximum(np.linalg.norm(v,axis=1,keepdims=True),1.e-12))


def endpoint(state, walker, ref, index, frame, *, spread=False):
    """Use the existing r08 measured-palm estimate. Do not forward its
    torso/pitch, orientation, contact, or gait adjustments into a free reach.
    At the end of settle, latch the offset for all 100 hold samples.
    """
    first = ref.n - DWELL - TRACK + 1 + 6
    limit = SPREAD_LIMIT_M if spread else LIMIT_M
    rate = SPREAD_RATE_M if spread else RATE_M
    if index < first:
        return
    if index == first:
        state.terminal_estimator = copy.deepcopy(state.tracking)
        state.endpoint_offset = np.zeros((2,3))
    if index <= ref.n - DWELL:
        # Draft objects must be private even if a proposal is eventually dropped.
        estimator = copy.deepcopy(state.terminal_estimator)
        probe = copy.copy(ref)
        probe.correct = (3,4)
        estimator.correct(walker,probe,index,copy.deepcopy(frame))
        estimator.history.clear()
        target = estimator.bias[:,:3].copy()
        residual = np.linalg.norm(estimator.error[:,:3],axis=1)
        if spread:
            yaw = ref.yaw[index]
            forward = np.array([np.cos(yaw),np.sin(yaw),0.])
            lateral = np.array([-np.sin(yaw),np.cos(yaw),0.])
            target -= np.outer(target@forward,forward)
            side=np.array([1.,-1.])
            target -= np.outer(side*np.minimum(0.,side*(target@lateral)),lateral)
            target = bounded(target,limit)
        else:
            # A small initial residual needs less reference travel. Freeze
            # that budget for the remainder of the approach. No escalation.
            if index == first:
                excess=max(0.,float(residual.max())-.017)
                state.travel_budget=min(limit,1.5*excess+4.*max(0.,excess-.008))
            target = bounded(target,state.travel_budget)
        delta = bounded(target-state.endpoint_offset,rate)
        # The FK measurement is relative to the original two palm goals.
        # Stop consuming reference room once that hand is inside the margin.
        delta *= np.clip((residual-ARRIVAL_M)/.004,.0,1.)[:,None]
        state.endpoint_offset = bounded(state.endpoint_offset+delta,limit)
        state.terminal_estimator = estimator
    offset = state.endpoint_offset
    if not np.isfinite(offset).all() or np.max(np.linalg.norm(offset,axis=1))>limit+1e-9:
        raise ValueError("endpoint correction out of range")
    frame["points"][:,3:5,:] += offset[None]
    state.last[3:5,:3,3] += offset

