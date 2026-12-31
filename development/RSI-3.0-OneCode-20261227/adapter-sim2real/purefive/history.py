"""Optional S0 observation packer. Use this only when the host does not own S0 history."""
from collections import deque
import numpy as np
from .api import _LAYOUT, _STATE

def _f(value, n, dtype=np.float32):
    vec = np.array(value, dtype=dtype, copy=True)
    if vec.shape != (n,) or not np.isfinite(vec).all():
        raise ValueError(f"expected finite ({n},)")
    return vec

class ObservationHistory:
    """One per episode. Pass measured arrays in robot37.joint_names order."""
    def __init__(self, robot37, initial_endpoint_rad):
        c = robot37["control"]
        self._scale = _f(c["action_scale"], 29, float)
        self._bias = _f(c["pd_action_offset"], 29, float)
        if np.any(self._scale == 0):
            raise ValueError("invalid action_scale")
        self._previous = self._action(initial_endpoint_rad)
        self._past = deque(maxlen=8)
        self._pending = None
        self.committed = 0

    def _action(self, endpoint_rad):
        return ((_f(endpoint_rad, 29, float) - self._bias) / self._scale).astype(np.float32)

    def prepare(self, *, chest_xyz, chest_xyzw, q, dq, pelvis_gyro_local):
        if self._pending is not None:
            raise RuntimeError("unresolved proposal")
        sample = dict(dof_pos=_f(q, 29), dof_vel=_f(dq, 29),
                      anchor_rot=_f(chest_xyzw, 4),
                      root_local_ang_vel=_f(pelvis_gyro_local, 3),
                      raw_actions=self._previous.copy())
        # Official disabled scene-box channels. Never import privileged scene geometry.
        out = {k: np.zeros(*_LAYOUT[k]) for k in _STATE}
        out["scene_boxes_object_rot"][..., 3] = 1
        out["noisy_anchor_pos"][0] = _f(chest_xyz, 3)
        out["current_action"][0] = self._previous
        for k, value in sample.items():
            if k != "raw_actions":
                out["noisy_" + k][0] = value
            for i, slot in enumerate(out["noisy_historical_" + k][0]):
                slot[:] = self._past[min(i, len(self._past) - 1)][k] if self._past else value
        self._pending = sample
        return out

    def accept(self, applied_endpoint_rad, *, confirmed_substeps):
        """Call after the original native/physics receipt confirms the complete packet."""
        if self._pending is None or confirmed_substeps != 8:
            raise RuntimeError("requires one full accepted eight-substep receipt")
        self._previous = self._action(applied_endpoint_rad)
        self._past.appendleft(self._pending)
        self._pending = None
        self.committed += 1
