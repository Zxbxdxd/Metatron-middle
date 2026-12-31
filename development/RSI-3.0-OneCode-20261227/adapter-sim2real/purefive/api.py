"""Portable host boundary for an already-bound OneCode move. No simulator state writes."""
from __future__ import annotations
from copy import deepcopy
from dataclasses import dataclass
from functools import lru_cache
import json
from pathlib import Path
import sys
from types import SimpleNamespace
import numpy as np
from jsonschema import Draft202012Validator

from . import motion_contract, metatron_walk
from ._compile import build, sealed_reference, adapt
from collections import deque

_ROOT = Path(__file__).resolve().parent
_SCHEMA = json.loads((_ROOT / "onnx_schema.json").read_text())
_LAYOUT = {r["name"]: ((1, *r["shape"][1:]), np.dtype({"tensor(bool)": "bool",
             "tensor(float)": "float32"}[r["type"]])) for r in _SCHEMA["inputs"]}
_GOALS = frozenset(k for k in _LAYOUT if k.startswith("masked_mimic_"))
_STATE = _LAYOUT.keys() - _GOALS
_MOVE = Draft202012Validator(motion_contract.contract()["move_bimanual"]["parameters"])

def schema():
    return deepcopy(_SCHEMA)

@lru_cache(maxsize=1)
def _walk_backend():
    import torch
    vendor = _ROOT / "vendor"
    for name, module in tuple(sys.modules.items()):
        if name == "protomotions" or name.startswith("protomotions."):
            file = getattr(module, "__file__", None)
            if file and not Path(file).resolve().is_relative_to(vendor):
                raise RuntimeError("FK11 needs the bundled ProtoMotions. Use a separate Python process.")
    sys.path.insert(0, str(vendor))
    try:
        from .five_point import FivePointControl
    finally:
        sys.path.remove(str(vendor))
    return torch, FivePointControl

class _Canvas:
    def __init__(self, gait):
        self.inputs = {k: np.zeros(shape, dtype) for k, (shape, dtype) in _LAYOUT.items()
                       if k in _GOALS}
        if gait:
            self.torch, self.encoder = _walk_backend()

    def _write(self, packed):
        for key, x in packed.names().items():
            name = key.replace(".", "_")
            if name in self.inputs:
                arr = self.inputs[name]
                arr[...] = x.numpy().reshape(arr.shape)

def encode_window(window):
    """Translate a native reference window, never a live FK sample."""
    canvas = _Canvas("planted_rotations" not in window)
    metatron_walk.encode(canvas, window)
    return canvas.inputs

def merge_inputs(goals, observations):
    """Combine disjoint, complete inputs. No state estimation or implicit defaults."""
    for title, fields, names in (("goals", goals, _GOALS), ("observations", observations, _STATE)):
        if set(fields) != names:
            raise ValueError(f"{title}: missing={sorted(names - set(fields))}, extra={sorted(set(fields) - names)}")
    out = {}
    for k, (shape, dtype) in _LAYOUT.items():
        x = np.asarray((goals if k in _GOALS else observations)[k])
        if x.shape != shape or x.dtype != dtype or not np.isfinite(x).all():
            raise ValueError(f"{k} requires finite {dtype} {shape}, received {x.dtype} {x.shape}")
        out[k] = x.copy(order="C")
    return out

@dataclass(frozen=True)
class Sample:
    tick: int
    mode: str
    goals: dict
    fingers_rad: np.ndarray
    markers_m: np.ndarray
    rotations: np.ndarray
    points_m: np.ndarray

class Plan:
    """One operation per instance. The owner advances its own cursor on acceptance."""
    def __init__(self, line, floor):
        self._line = line
        self._floor = float(floor)
        self._ref = sealed_reference(line, self._floor)
        self.frames = line.N
        self._history = deque(maxlen=6)
        self._last_evaluation = 0

    def evaluate_step(self, tick, measured_walker):
        """Original task-layer FK selection. Optional, once before each accepted adaptive tick."""
        self._check_tick(tick)
        if self._line.feet["mode"] != "adaptive" or tick != self._last_evaluation + 1:
            raise ValueError("evaluate only an adaptive action, in order, starting at tick 1")
        result = adapt(self._line, self._ref, measured_walker, tick, self._history)
        if result is not None and result["selected"] is not None:
            self._ref = sealed_reference(self._line, self._floor)
        self._last_evaluation = tick
        return result

    def select_once(self, option_index, at_tick):
        """Optional task-authorized adaptive choice before encoding at_tick. No auto-step."""
        line = self._line
        if type(option_index) is not int or not 0 <= option_index < len(line.options):
            raise ValueError("unknown option")
        self._check_tick(at_tick)
        line.activate(option_index, at_tick)
        self._ref = sealed_reference(line, self._floor)

    def _check_tick(self, tick):
        if type(tick) is not int or not 1 <= tick <= self.frames:
            raise IndexError("expected 1..frames")

    def sample(self, tick):
        self._check_tick(tick)
        line, ref = self._line, self._ref
        walking = bool(line.swinging) and line.start <= tick <= line.start + line.span
        ref.schedule(walking, line.start + line.span if walking else line.N, len(line.swinging))
        w = ref.window(tick, self._floor)
        return Sample(tick, "FK11" if walking else "R1", encode_window(w),
                      line.digits[tick].copy(), ref.markers[tick].copy(),
                      ref.rotations[tick].copy(), np.array(w["points"], copy=True))

def compile_move(args, state):
    """args is the move_bimanual payload. state is the host's current, trusted snapshot."""
    args, state = deepcopy(args), deepcopy(state)
    _MOVE.validate(args)
    if args["state_id"] != state["state_id"]:
        raise ValueError("stale_state")
    frame = state.get("frame_id")
    if "frame_id" in args and args["frame_id"] != frame:
        raise ValueError("stale_frame")
    snap = state["snapshot"]
    if snap.get("objects") and (not frame or state.get("stale")):
        raise ValueError("expected current registered objects")
    candidates = state.get("candidates", {})
    for item in candidates.values():
        for field in ("poses", "digits"):
            item[field] = {k: np.asarray(v, float) for k, v in item[field].items()}
    # Supply the original builder with already resolved, single-exposure registrations.
    regs = {name: dict(frame_id=frame, observation_id=frame, pose_source="current",
                       world_T_object=value) for name, value in snap.get("objects", {}).items()}
    host = SimpleNamespace(motion_task="external", frame=frame,
              latest=dict(frame_id=frame, stale=bool(state.get("stale"))),
              registrations=regs, motion_registered=set(), motion_candidates=candidates,
              motion_holds=state.get("holds", {}), motion_pairs=state.get("pairs", {}))
    return Plan(build(host, args, snap), state["floor_m"])
