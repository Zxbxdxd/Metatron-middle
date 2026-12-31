"""Pure five-point 50 Hz prompt conversion engine backed directly by vendored `purefive`.

Strictly follows `RSI3-PureFive-Deploy-20261230` (`README.zh-CN.md` & `HOST.zh-CN.md`):
  - High-level OneCode `move_bimanual` -> `purefive.compile_move(args, state)` -> `plan.sample(i)`
  - Low-level 5-point trajectory (`C0020` / stationary Hold) -> `purefive.Window.sample(...)` -> `purefive.encode_window(...)`
  - Optional causal state alignment (`--observer-arms`) -> `purefive.feedback.FeedbackAtSlot` + `purefive.observer.Inertial`
  - Sensor time-sync (`FieldDevice`) aligns delayed VIO root (`pose_ns -> mapped`, `dt_us=0`) without injecting extra delay.

Zero execution-time compensation:
  - NO `Tracking.correct`, NO wrist error integrators, NO proportional palm feedback
  - NO `Landing.update`, NO `ArmSpan.guide` runtime rewrite, NO `StanceBrake`
  - NO execution-time IK, NO duplicate S0 action history (owned exclusively by C++ `sim2real-owner`)
  - NO duplicate SIM-B delay queue (`sensors_b.py` is never attached on real hardware)

Outputs the exact 10,979-byte 18-channel `masked_mimic_*` packet + 12 normalized
Revo2 finger targets consumed by `native/sim2real-owner`.
"""
from __future__ import annotations

from collections import deque
import copy
import math
from pathlib import Path
import sys
from types import SimpleNamespace as NS
import numpy as np
from scipy.spatial.transform import Rotation

from purefive import Plan, Sample, Window, encode_window, prompt_signature, schema as purefive_schema
from purefive.feedback import FeedbackAtSlot
from purefive.observer import Inertial

from .config import (
    ADAPTER_ROOT,
    AHEAD,
    DT,
    FLAG_ALIGNED_OBS,
    FLAG_EARLY_STOP,
    FLAG_GAIT,
    FLAG_WRITE_FINGERS,
    FREEZE,
    HARDWARE_DIR,
    HEAD,
    HOLD,
    MOTION,
    PROMPT_BYTES,
    PUREFIVE_PROTOCOL,
    SIDES,
    encode_aligned_obs,
    ensure,
    rad_to_revo,
    revo_to_rad,
)

# G1 policy hand marker rigid offset in ipsilateral `wrist_yaw_link` frame (+0.120 m along local X).
WRIST_TO_MARKER = np.array(
    [
        [1.0, 0.0, 0.0, 0.120],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ],
    dtype=float,
)


def _load_layout_tensors() -> tuple[dict[str, np.ndarray], tuple[str, ...]]:
    """Load the C++ 37-input tensor layout and verify 1-to-1 parity with purefive/onnx_schema.json."""
    layout_path = HARDWARE_DIR / "g0001_field" / "host" / "layout.txt"
    arrays: dict[str, np.ndarray] = {}
    prompt_keys: list[str] = []
    for row in layout_path.read_text().splitlines():
        name, kind, *sizes = row.split()
        arr = np.zeros(tuple(map(int, sizes)), dtype=np.bool_ if kind == "b" else np.float32)
        arrays[name] = arr
        if name.startswith("masked_mimic_"):
            prompt_keys.append(name)
    ensure(len(arrays) == 37 and len(prompt_keys) == 18, "robot37_layout_count")
    total = sum(arrays[k].nbytes for k in prompt_keys)
    ensure(total == PROMPT_BYTES, f"prompt_bytes_mismatch_{total}")

    # Cross-check exact order, shapes, and dtypes against purefive/onnx_schema.json.
    pf_inputs = [r for r in purefive_schema()["inputs"] if r["name"].startswith("masked_mimic_")]
    ensure([r["name"] for r in pf_inputs] == prompt_keys, "purefive_schema_prompt_order_mismatch")
    for r in pf_inputs:
        arr = arrays[r["name"]]
        expected_dtype = np.bool_ if r["type"] == "tensor(bool)" else np.float32
        expected_shape = (1, *r["shape"][1:])
        ensure(arr.dtype == expected_dtype and arr.shape == expected_shape, f"purefive_schema_mismatch_{r['name']}")

    arrays["scene_boxes_object_rot"][..., 3] = 1.0
    return arrays, tuple(prompt_keys)


def verify_palm_marker_frames(walker, palms: dict[str, np.ndarray], mounts: dict[str, np.ndarray], five: np.ndarray):
    """Enforce README.zh-CN.md §3 rigid palm-vs-policy-marker frame identity.

    Verifies that:
      - world_T_marker == world_T_wrist @ T(+0.120, 0, 0)
      - mounts[side]   == inv(world_T_palm) @ world_T_marker
    Prevents ever substituting world_T_palm for world_T_marker or double-adding 120 mm.
    """
    m, d = walker.model, walker.data
    for j, side in enumerate(SIDES):
        wrist_id = m.body(f"robot_1/{side}_wrist_yaw_link").id
        world_T_wrist = np.eye(4, dtype=float)
        world_T_wrist[:3, :3] = d.xmat[wrist_id].reshape(3, 3)
        world_T_wrist[:3, 3] = d.xpos[wrist_id]
        world_T_marker = world_T_wrist @ WRIST_TO_MARKER
        ensure(
            np.allclose(five[3 + j], world_T_marker, rtol=0.0, atol=1e-6),
            f"policy_marker_frame_mismatch_{side}",
        )
        expected_mount = np.linalg.inv(np.asarray(palms[side], dtype=float)) @ world_T_marker
        ensure(
            np.allclose(mounts[side], expected_mount, rtol=0.0, atol=1e-6),
            f"palm_T_marker_mount_mismatch_{side}",
        )


def level_torso_five(five: np.ndarray) -> np.ndarray:
    """Keep only torso heading at initial takeover, preserving ankles and policy hand markers."""
    out = np.array(five, dtype=float, copy=True)
    yaw = math.atan2(float(out[0, 1, 0]), float(out[0, 0, 0]))
    c, s = math.cos(yaw), math.sin(yaw)
    out[0, :3, :3] = [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]
    return out


class PromptPacker:
    """Packs purefive 18-channel goal dicts into the exact 10,979-byte C++ wire layout."""

    def __init__(self, _worker_ctx=None):
        self.inputs, self.prompt_keys = _load_layout_tensors()
        self.rows = tuple(self.inputs[k] for k in self.prompt_keys)

    def pack_goals(self, goals: dict[str, np.ndarray]) -> bytes:
        """Pack an 18-key purefive goals dict into 10,979 raw bytes for native/sim2real-owner."""
        ensure(len(goals) == 18, "purefive_goal_count_mismatch")
        for k in self.prompt_keys:
            src = goals[k]
            dst = self.inputs[k]
            ensure(
                src.shape == dst.shape and src.dtype == dst.dtype and np.isfinite(src).all(),
                f"purefive_goal_tensor_mismatch_{k}",
            )
            dst[...] = src
        return b"".join(memoryview(a).cast("B") for a in self.rows)

    def pack_window(self, window: dict) -> bytes:
        """Encode a purefive window dict via purefive.encode_window and pack into 10,979 bytes."""
        return self.pack_goals(encode_window(window))

    def pack_static(self, five: np.ndarray, floor_m: float) -> tuple[bytes, dict]:
        """Encode a stationary 5-point anchor via purefive.Window (R1 Direct Pose)."""
        pts = np.broadcast_to(np.asarray(five[:, :3, 3], dtype=float), (2, 5, 3)).copy()
        rots = np.broadcast_to(np.asarray(five[:, :3, :3], dtype=float), (2, 5, 3, 3)).copy()
        y0 = math.atan2(float(five[0, 1, 0]), float(five[0, 0, 0]))
        yaw = np.array([y0, y0], dtype=float)
        frame = Window(pts, rots, yaw, float(floor_m)).sample(0, gait=False, held=())
        return self.pack_window(frame), frame

    def goal_digest(self) -> bytes:
        """Exact purefive.prompt_signature over the last packed 18 masked_mimic_* channels."""
        return prompt_signature({k: self.inputs[k] for k in self.prompt_keys})

    def snapshot_prompt_hands(self) -> dict[str, np.ndarray]:
        """Extract first-lookahead left/right policy marker poses (slots 24, 32) for join_s prior_prompt."""
        pos = self.inputs.get("masked_mimic_ref_pos")
        quat = self.inputs.get("masked_mimic_ref_rot")
        if pos is None or quat is None:
            return {}
        out = {}
        for side, slot in zip(SIDES, (24, 32)):
            q = np.array(quat[0, 0, slot], dtype=float)
            x = np.array(pos[0, 0, slot], dtype=float)
            if q.shape != (4,) or x.shape != (3,) or not np.isfinite(x).all():
                continue
            nrm = float(np.linalg.norm(q))
            if not (0.999 < nrm < 1.001):
                continue
            tf = np.eye(4, dtype=float)
            tf[:3, :3] = Rotation.from_quat(q).as_matrix()
            tf[:3, 3] = x
            out[side] = tf
        return out


class PureWindowMotion:
    """Low-level purefive.Window motion stream (README.zh-CN.md §3, used by C0020 chair_push)."""

    def __init__(
        self,
        points_m: np.ndarray,
        rotations: np.ndarray,
        yaw: np.ndarray,
        floor_m: float,
        digits_rad: np.ndarray,
        *,
        walking: bool,
        held: tuple[str, ...] = (),
    ):
        pts = np.asarray(points_m, dtype=float).copy()
        rots = np.asarray(rotations, dtype=float).copy()
        y = np.asarray(yaw, dtype=float).copy()
        digits = np.asarray(digits_rad, dtype=float).copy()
        n = len(pts) - 1
        ensure(
            n >= 1
            and pts.shape == (n + 1, 5, 3)
            and rots.shape == (n + 1, 5, 3, 3)
            and y.shape == (n + 1,)
            and digits.shape == (n + 1, 2, 6)
            and all(np.isfinite(a).all() for a in (pts, rots, y, digits)),
            "invalid_pure_window_motion",
        )
        pts.flags.writeable = False
        rots.flags.writeable = False
        y.flags.writeable = False
        digits.flags.writeable = False
        self.frames = n
        self.walking = bool(walking)
        self.held = tuple(held) if self.walking else ()
        self._window = Window(pts, rots, y, float(floor_m))
        self._digits = digits

    def sample(self, tick: int) -> Sample:
        ensure(type(tick) is int and 1 <= tick <= self.frames, "pure_window_tick_out_of_range")
        frame = self._window.sample(tick, gait=self.walking, held=self.held)
        goals = encode_window(frame)
        return Sample(
            tick=tick,
            mode="FK11" if self.walking else "R1",
            goals=goals,
            fingers_rad=self._digits[tick].copy(),
            markers_m=self._window.points[tick].copy(),
            rotations=self._window.rotations[tick].copy(),
            points_m=np.array(frame["points"], copy=True),
        )


def _clone_adaptive_plan(plan: Plan) -> Plan:
    """Copy-on-commit clone of an adaptive purefive.Plan so dropped/late ticks never corrupt state."""
    cloned = copy.copy(plan)
    cloned._line = copy.deepcopy(plan._line)
    cloned._ref = copy.copy(plan._ref)
    cloned._history = deque(plan._history, maxlen=plan._history.maxlen)
    return cloned


class _FieldSample:
    """One measured 50 Hz field sample in the exact layout expected by balance.propagate_root."""

    __slots__ = ("time", "q", "v", "quat")

    def __init__(self, time: int, q: np.ndarray, v: np.ndarray, quat: np.ndarray):
        self.time = time
        self.q = q
        self.v = v
        self.quat = quat


class FieldDevice:
    """Real-hardware delayed VIO + current IMU/encoders sensor time-sync (zero added delay).

    Maintains the recent 200 ms window of measured 50 Hz samples and exposes
    `samples`, `initial`, `age_ns`, and `odom(at)` to `balance.propagate_root()`.
    Never injects virtual delay and never invents a root pose or velocity.
    """

    window_ns = 200_000_000

    def __init__(self, walker):
        self.w = walker
        self.samples: deque[_FieldSample] = deque()
        self.initial: int | None = None
        self.epoch_ns: int | None = None
        self.age_ns: int = 0
        self.latest: dict | None = None
        self._base_pose = np.eye(4)

    def _rel_ns(self, raw_ns: int) -> int:
        if self.epoch_ns is None:
            if round((raw_ns / 1e9) * 1e9) == raw_ns:
                self.epoch_ns = 0
            else:
                self.epoch_ns = raw_ns
        return int(raw_ns) - self.epoch_ns

    def refresh(self, history) -> bool:
        w, m = self.w, self.w.model
        last = self.samples[-1].time if self.samples else None
        for raw in history:
            raw_t = int(raw["mapped"])
            t = self._rel_ns(raw_t)
            if last is not None and t <= last:
                continue
            if last is not None and (t - last) > self.window_ns:
                self.samples.clear()
                self.initial = None
            q = np.zeros(m.nq, dtype=float)
            q[w.q] = raw["q"]
            v = np.zeros(m.nv, dtype=float)
            v[w.v] = raw["dq"]
            v[w.e.base[3:6]] = raw["imu"][4:7]
            quat = np.asarray(raw["imu"][:4], dtype=float)
            nrm = float(np.linalg.norm(quat))
            quat = quat / nrm if (np.isfinite(nrm) and nrm > 1e-8) else np.array([1.0, 0.0, 0.0, 0.0])
            self.samples.append(_FieldSample(t, q, v, quat))
            last = t
            if self.initial is None:
                self.initial = t
            while len(self.samples) > 2 and self.samples[1].time < t - self.window_ns:
                self.samples.popleft()
        self.latest = history[-1] if history else None
        return self.latest is not None

    def ready(self, raw_now: int) -> tuple[bool, float]:
        if self.latest is None or self.initial is None or len(self.samples) < 2:
            return False, float(raw_now) / 1e9
        if int(self.latest["mapped"]) != int(raw_now):
            return False, float(raw_now) / 1e9
        now_rel = self._rel_ns(int(raw_now))
        if self.samples[-1].time != now_rel:
            return False, float(raw_now) / 1e9
        t_s = float(now_rel) / 1e9
        if round(t_s * 1e9) != now_rel:
            return False, float(raw_now) / 1e9

        pose_raw = self.latest.get("pose_ns")
        if pose_raw is None:
            pose_raw = self.latest.get("pose")
        try:
            pose_raw = int(pose_raw)
        except (TypeError, ValueError):
            return False, float(raw_now) / 1e9
        if pose_raw <= 0:
            return False, float(raw_now) / 1e9
        pose_rel = pose_raw - (self.epoch_ns or 0)
        if pose_rel < self.initial or pose_rel > now_rel:
            return False, float(raw_now) / 1e9
        age = now_rel - pose_rel
        if age >= self.window_ns or self.samples[0].time > pose_rel:
            return False, float(raw_now) / 1e9

        pos = np.asarray(self.latest["root"], dtype=float)
        if pos.shape != (3,) or not np.isfinite(pos).all():
            return False, float(raw_now) / 1e9

        a = b = None
        prev = self.samples[0]
        if pose_rel <= prev.time:
            a = b = prev
        else:
            for cur in self.samples:
                if cur.time >= pose_rel:
                    a, b = prev, cur
                    break
                prev = cur
            if a is None:
                return False, float(raw_now) / 1e9

        ra = Rotation.from_quat(np.roll(a.quat, -1))
        if b is None or b.time == a.time or pose_rel <= a.time:
            rot = ra.as_matrix()
        elif pose_rel >= b.time:
            rot = Rotation.from_quat(np.roll(b.quat, -1)).as_matrix()
        else:
            rb = Rotation.from_quat(np.roll(b.quat, -1))
            u = (pose_rel - a.time) / (b.time - a.time)
            step = Rotation.from_matrix(rb.as_matrix() @ ra.as_matrix().T)
            rot = Rotation.from_rotvec(u * step.as_rotvec()).as_matrix() @ ra.as_matrix()

        base = np.eye(4)
        base[:3, :3] = rot
        base[:3, 3] = pos
        self._base_pose = base
        self.age_ns = age
        return True, t_s

    def odom(self, at=None) -> np.ndarray:
        return self._base_pose.copy()


class ConversionEngine:
    """Pure five-point OneCode -> Metatron S0 prompt engine (`onecode-pure-five/1`).

    Uses exclusively vendored `purefive`:
      - `purefive.Plan` (compiled via `purefive.compile_move`) for all `move_bimanual` OneCodes
      - `purefive.Window` + `purefive.encode_window` for stationary Hold and C0020 5-point motions
      - `purefive.feedback.FeedbackAtSlot` + `purefive.observer.Inertial` when `--observer-arms` is set

    Zero runtime prompt rewriting, zero execution-time IK, zero duplicate history.
    """

    protocol = PUREFIVE_PROTOCOL

    def __init__(
        self,
        worker_ctx,
        walker,
        hands: dict,
        *,
        level_initial_torso: bool = True,
        observer_arms: bool = False,
    ):
        self.x = worker_ctx
        self.w = walker
        self.hands = hands
        self.level_initial_torso = bool(level_initial_torso)
        self.observer_arms_enabled = bool(observer_arms)
        self.packer = PromptPacker(worker_ctx)

        self.live = None
        self.pending = None
        self.last_ack = 0
        self.latest_seq = 0
        self.device = FieldDevice(walker)
        self.sample_history: deque[dict] = deque(maxlen=128)
        self.last_sync_propagated = False
        self.last_sync_pose_age_ms = 0.0
        self.last_sync_root_update_mm = 0.0
        self.last_observer_applied = False
        self.last_observer_dt_ms = 0.0
        self._logged_sync_keys: set[tuple] = set()

        # Verbatim `purefive.feedback.FeedbackAtSlot` + `purefive.observer.Inertial`.
        # Pre-warmed at init so 50 Hz ticks never pay XML compile latency.
        import mujoco as mj

        self.feedback_align = None
        if hasattr(walker, "feet") and all(
            int(walker.model.geom_type[g]) == int(mj.mjtGeom.mjGEOM_SPHERE)
            for b in walker.feet
            for g in np.flatnonzero((walker.model.geom_bodyid == b) & (walker.model.geom_contype != 0))
        ):
            self.feedback_align = FeedbackAtSlot(walker)
            self.feedback_align._align.inertia = Inertial(walker)
        ctrl_cfg = walker.cfg["control"]
        self._kp = np.asarray(ctrl_cfg["stiffness"], dtype=float).copy()
        self._kd = np.asarray(ctrl_cfg["damping"], dtype=float).copy()
        self._kp.flags.writeable = False
        self._kd.flags.writeable = False

        # Active purefive motion stream (either Plan from compile_move or PureWindowMotion).
        self.active_token = 0
        self.active_plan: Plan | None = None
        self.active_window: PureWindowMotion | None = None
        self.active_progress = None  # Kept None: purefive never injects execution-time progress overrides.
        self.active_obstruction = None
        self.active_options: list[dict] = []
        self.active_steps: list[int] = []
        self.active_goal_digests: list[bytes] = []
        self.last_committed_prompt_hands: dict[str, np.ndarray] = {}
        self.last_committed_digits = np.zeros(12, dtype=float)
        self.committed_inputs = {k: v.copy() for k, v in self.packer.inputs.items()}

    def sense(self, sample: dict, *, record_history: bool = False):
        """Synchronize the MuJoCo FK model with one real measured Sample."""
        w = self.w
        d = w.data
        raw_root = np.asarray(sample["root"], dtype=float)
        d.qpos[:3] = raw_root
        q_wxyz = np.asarray(sample["imu"][:4], dtype=float)
        nrm = float(np.linalg.norm(q_wxyz))
        ensure(nrm > 1e-6, "invalid_imu_quat")
        d.qpos[3:7] = q_wxyz / nrm
        d.qpos[w.q] = sample["q"]
        d.qvel[:3] = sample["velocity"]
        d.qvel[3:6] = sample["imu"][4:7]
        d.qvel[w.v] = sample["dq"]
        for j, side in enumerate(SIDES):
            hand = self.hands.get(side)
            if hand is None:
                continue
            sl = slice(6 * j, 6 * j + 6)
            enc_rad = revo_to_rad(hand.profile, sample["fingers"][sl])
            d.qpos[hand.qadr] = hand.profile.expand(enc_rad)
            rates = sample.get("rates")
            if rates is not None:
                p = hand.profile
                d.qvel[hand.vadr] = p.mapping @ (
                    (p.upper - p.lower) * np.asarray(rates[sl], float)[np.array([1, 0, 2, 3, 4, 5])]
                )

        propagated = False
        mapped = int(sample["mapped"])
        pose_raw = sample.get("pose_ns")
        if pose_raw is None:
            pose_raw = sample.get("pose")
        if record_history:
            if not self.sample_history or mapped > int(self.sample_history[-1]["mapped"]):
                self.sample_history.append(
                    dict(
                        mapped=mapped,
                        pose_ns=int(pose_raw) if pose_raw is not None else 0,
                        q=np.asarray(sample["q"], dtype=float).copy(),
                        dq=np.asarray(sample["dq"], dtype=float).copy(),
                        imu=np.asarray(sample["imu"], dtype=float).copy(),
                        root=raw_root.copy(),
                        velocity=np.asarray(sample["velocity"], dtype=float).copy(),
                    )
                )
            if self.device.refresh(self.sample_history):
                ok, t_prop = self.device.ready(mapped)
                if ok:
                    w.sense(d.qpos, d.qvel, t_prop, device=self.device)
                    propagated = True

        if not propagated:
            w.sense(d.qpos, d.qvel, mapped / 1e9)
        if record_history:
            self.last_sync_propagated = propagated
            self.last_sync_pose_age_ms = (mapped - int(pose_raw or 0)) / 1e6 if pose_raw else 0.0
            self.last_sync_root_update_mm = float(np.linalg.norm(w.data.qpos[:3] - raw_root)) * 1000.0
        return w.measured()

    def _make_anchor(self, *, initial: bool = False):
        five, mounts, _ = self.w.measured()
        self.w.mounts = mounts
        if initial and self.level_initial_torso:
            five = level_torso_five(five)
        return NS(
            last=np.array(five, dtype=float, copy=True),
            floor=float(self.w.floor_z()),
            token=0,
            step=-1,
        )

    @staticmethod
    def _copy_state(state):
        return NS(
            last=state.last.copy(),
            floor=float(state.floor),
            token=int(state.token),
            step=int(state.step),
        )

    def sync_ack(self, accepted_seq: int):
        if self.pending is not None:
            seq, draft, prompt_hands, digits, prompt_snapshot, motion_commit = self.pending
            ensure(accepted_seq in (self.last_ack, seq), "reference_ack_mismatch")
            if accepted_seq == seq:
                self.live = draft
                self.last_ack = seq
                self.last_committed_prompt_hands = prompt_hands
                self.last_committed_digits = digits.copy()
                for k, arr in prompt_snapshot.items():
                    self.committed_inputs[k][...] = arr
                if motion_commit is not None:
                    tok, new_plan, decision, step_i, g_digest = motion_commit
                    if tok == self.active_token:
                        if new_plan is not None:
                            self.active_plan = new_plan
                        if decision is not None:
                            self.active_options.append(decision)
                        if step_i is not None:
                            self.active_steps.append(step_i)
                        if g_digest is not None:
                            self.active_goal_digests.append(g_digest)
            self.pending = None
        ensure(accepted_seq == self.last_ack, "reference_commit_gap")

    def flush_ack(self, committed_seq: int):
        if self.pending is not None and committed_seq == self.pending[0]:
            self.sync_ack(committed_seq)
        elif committed_seq <= self.last_ack:
            return
        else:
            ensure(False, "reference_flush_gap")

    def begin_pure_move(self, token: int, plan: Plan):
        """Attach a compiled `purefive.Plan` for an upcoming MOTION."""
        ensure(isinstance(plan, Plan), "expected_purefive_plan")
        self.active_token = int(token)
        self.active_plan = plan
        self.active_window = None
        self.active_options = []
        self.active_steps = []
        self.active_goal_digests = []
        self.active_obstruction = None

    def begin_pure_window(
        self,
        token: int,
        points_m: np.ndarray,
        rotations: np.ndarray,
        yaw: np.ndarray,
        floor_m: float,
        digits_rad: np.ndarray,
        *,
        walking: bool,
        held: tuple[str, ...] = (),
    ):
        """Attach a low-level `purefive.Window` motion stream (used by C0020 chair_push)."""
        self.active_token = int(token)
        self.active_plan = None
        self.active_window = PureWindowMotion(
            points_m,
            rotations,
            yaw,
            floor_m,
            digits_rad,
            walking=walking,
            held=held,
        )
        self.active_options = []
        self.active_steps = []
        self.active_goal_digests = []
        self.active_obstruction = None

    def end_motion(self):
        self.active_plan = None
        self.active_window = None
        self.active_token = 0

    def reanchor_anchor(self, sample: dict):
        """Update stationary five-point anchor at a completed walk boundary (never mid-motion)."""
        five, mounts, _ = self.sense(sample)
        self.w.mounts = mounts
        self.live = NS(
            last=np.array(five, dtype=float, copy=True),
            floor=float(self.w.floor_z()),
            token=0,
            step=-1,
        )

    def warm(self):
        """Warm purefive R1 + FK11 (vendored ProtoMotions/Torch) + Inertial caches before arming."""
        import mujoco as mj

        eye5 = np.tile(np.eye(4, dtype=float), (5, 1, 1))
        self.packer.pack_static(eye5, 0.0)
        pts = np.zeros((2, 5, 3), dtype=float)
        rots = np.tile(np.eye(3, dtype=float), (2, 5, 1, 1))
        w_fk11 = Window(pts, rots, np.zeros(2, dtype=float), 0.0).sample(0, gait=True, held=())
        self.packer.pack_window(w_fk11)
        if self.feedback_align is not None:
            saved_q = self.w.data.qpos.copy()
            saved_v = self.w.data.qvel.copy()
            saved_t = float(self.w.data.time)
            mj.mj_resetData(self.w.model, self.w.data)
            mj.mj_kinematics(self.w.model, self.w.data)
            try:
                self.feedback_align.prepare(0.0, 1.0)
            finally:
                self.feedback_align._align.last = None
                self.w.data.qpos[:] = saved_q
                self.w.data.qvel[:] = saved_v
                self.w.data.time = saved_t
                mj.mj_kinematics(self.w.model, self.w.data)

    def _apply_feedback_at_slot(self, sample: dict, feedback_req: dict | None, *, allow_observer: bool) -> dict | None:
        """Run verbatim `purefive.feedback.FeedbackAtSlot` (`observer_arms`) causally.

        Always ingests `prev_slots_q` (`committed` on accepted 8-slot ramp, `held` on
        deferred Hold, per `HOST.zh-CN.md` §4). Extrapolates forward ONLY when
        `allow_observer` is True and deterministic `slot_start_ns` lies in [1, 28] ms.
        """
        self.last_observer_applied = False
        self.last_observer_dt_ms = 0.0
        if feedback_req is None or self.feedback_align is None:
            return None
        prev_kind = int(feedback_req.get("prev_kind", 0))
        if prev_kind == 0:
            self.feedback_align._align.last = None
            return None
        prev_slots_q = np.asarray(feedback_req["prev_slots_q"], dtype=float)
        if prev_kind == 1:
            applied = np.empty((8, 3, 29), dtype=float)
            applied[:, 0, :] = prev_slots_q
            applied[:, 1, :] = self._kp
            applied[:, 2, :] = self._kd
            self.feedback_align.committed(applied)
        elif prev_kind == 2:
            endpoint = np.vstack([prev_slots_q[0], self._kp, self._kd])
            self.feedback_align.held(endpoint)
        else:
            raise ValueError(f"invalid_feedback_prev_kind_{prev_kind}")

        if not allow_observer:
            return None
        mapped_ns = int(sample["mapped"])
        slot_start_ns = int(feedback_req["slot_start_ns"])
        if slot_start_ns <= mapped_ns:
            return None
        dt_ns = slot_start_ns - mapped_ns
        if dt_ns < 1_000_000 or dt_ns > 28_000_000:
            return None
        view = self.feedback_align.prepare(float(mapped_ns) * 1e-6, float(slot_start_ns) * 1e-6)
        d = view.data
        w = self.w
        self.last_observer_applied = True
        self.last_observer_dt_ms = float(dt_ns) * 1e-6
        return dict(
            valid=True,
            q=d.qpos[w.q].copy(),
            dq=d.qvel[w.v].copy(),
            root=d.qpos[w.rq : w.rq + 3].copy(),
            velocity=d.qvel[w.e.base[:3]].copy(),
            imu=np.r_[d.qpos[w.rq + 3 : w.rq + 7], d.qvel[w.e.base[3:6]]].copy(),
            dt_us=int(round(dt_ns / 1000.0)),
        )

    def _synced_state_obs(self, sample: dict) -> dict | None:
        """Sensor-time-synced observation (`dt_us=0`, raw q/dq/imu + VIO-synced root)."""
        if not self.last_sync_propagated:
            return None
        w = self.w
        d = w.data
        return dict(
            valid=True,
            q=np.asarray(sample["q"], dtype=float).copy(),
            dq=np.asarray(sample["dq"], dtype=float).copy(),
            root=d.qpos[w.rq : w.rq + 3].copy(),
            velocity=np.asarray(sample["velocity"], dtype=float).copy(),
            imu=np.asarray(sample["imu"], dtype=float).copy(),
            dt_us=0,
        )

    def propose(
        self,
        sample: dict,
        ack: int,
        kind: int,
        token: int,
        step: int,
        feedback_req: dict | None = None,
    ) -> tuple[bytes, dict]:
        """Compute one 50 Hz ReferencePacket strictly via vendored `purefive`."""
        self.sync_ack(ack)
        ensure(sample["seq"] > self.latest_seq, "old_reference_sample")
        self.latest_seq = sample["seq"]
        self.sense(sample, record_history=True)

        # Determine whether the upcoming MOTION tick is FK11 gait before selecting state alignment.
        pre_gait = False
        if kind == MOTION:
            if self.active_plan is not None:
                line = self.active_plan._line
                i_next = step + 1
                pre_gait = bool(line.swinging) and line.start <= i_next <= line.start + line.span
            elif self.active_window is not None:
                pre_gait = self.active_window.walking
            allow_obs_pred = self.observer_arms_enabled and not pre_gait
            allow_obs_sync = not pre_gait
        else:
            allow_obs_pred = False
            allow_obs_sync = False

        aligned_obs = self._apply_feedback_at_slot(
            sample,
            feedback_req,
            allow_observer=(allow_obs_pred and self.last_sync_propagated),
        )
        if aligned_obs is None and allow_obs_sync and self.last_sync_propagated:
            aligned_obs = self._synced_state_obs(sample)

        if self.live is None:
            ensure(kind == HOLD, "initial_reference_must_be_hold")
            x = self._make_anchor(initial=True)
        else:
            x = self._copy_state(self.live)

        digits = self.last_committed_digits.copy()
        write_fingers = False
        is_gait = False
        motion_commit = None
        window_points = None

        if kind == MOTION:
            ensure(self.live is not None, "motion_before_live_anchor")
            ensure(token == self.active_token and (self.active_plan is not None or self.active_window is not None), "unbound_motion_token")
            i = int(step) + 1
            if self.active_plan is not None:
                base_plan = self.active_plan
                ensure(1 <= i <= base_plan.frames, "motion_step_out_of_range")
                if step == 0:
                    start_markers = base_plan._ref.markers[0]
                    origin_jump = float(np.max(np.linalg.norm(start_markers - x.last[:, :3, 3], axis=-1)))
                    ensure(origin_jump < 0.35, f"motion_origin_discontinuity_{origin_jump:.4f}m")
                    if origin_jump > 0.08:
                        print(
                            f"sim2real warning token={token} origin_jump={origin_jump:.4f}m (proceeding)",
                            file=sys.stderr,
                            flush=True,
                        )
                is_adaptive = base_plan._line.feet["mode"] == "adaptive"
                if is_adaptive:
                    plan_draft = _clone_adaptive_plan(base_plan)
                    decision = plan_draft.evaluate_step(i, self.w)
                    sampled = plan_draft.sample(i)
                else:
                    plan_draft = None
                    decision = None
                    sampled = base_plan.sample(i)
            else:
                win_motion = self.active_window
                ensure(1 <= i <= win_motion.frames, "motion_step_out_of_range")
                if step == 0:
                    start_markers = win_motion._window.points[0]
                    origin_jump = float(np.max(np.linalg.norm(start_markers - x.last[:, :3, 3], axis=-1)))
                    ensure(origin_jump < 0.35, f"motion_origin_discontinuity_{origin_jump:.4f}m")
                plan_draft = None
                decision = None
                sampled = win_motion.sample(i)

            task_bytes = self.packer.pack_goals(sampled.goals)
            goal_digest = self.packer.goal_digest()
            is_gait = sampled.mode == "FK11"
            x.last[:, :3, 3] = sampled.markers_m
            x.last[:, :3, :3] = sampled.rotations
            x.token = int(token)
            x.step = int(step)
            window_points = sampled.points_m.copy()
            write_fingers = True
            for j, side in enumerate(SIDES):
                digits[6 * j : 6 * j + 6] = rad_to_revo(self.hands[side].profile, sampled.fingers_rad[j])
            motion_commit = (int(token), plan_draft, decision, i if is_gait else None, goal_digest)

            obs_mode = (
                "observer_arms"
                if self.last_observer_applied
                else ("time_sync" if (aligned_obs is not None and aligned_obs.get("valid")) else "raw")
            )
            sync_key = (int(token), int(self.last_sync_propagated), obs_mode, sampled.mode)
            if sync_key not in self._logged_sync_keys:
                self._logged_sync_keys.add(sync_key)
                print(
                    f"sim2real purefive sync token={token} step={step} mode={sampled.mode} "
                    f"obs_mode={obs_mode} propagated={int(self.last_sync_propagated)} "
                    f"pose_age_ms={self.last_sync_pose_age_ms:.2f} "
                    f"root_update_mm={self.last_sync_root_update_mm:.2f} "
                    f"observer_arms={int(self.last_observer_applied)} "
                    f"slot_dt_ms={self.last_observer_dt_ms:.2f} "
                    f"samples={len(self.device.samples)}",
                    file=sys.stderr,
                    flush=True,
                )
        elif kind in (HOLD, FREEZE):
            task_bytes, static_frame = self.packer.pack_static(x.last, x.floor)
            goal_digest = self.packer.goal_digest()
            window_points = np.array(static_frame["points"], dtype=float, copy=True)
        else:
            ensure(False, f"unknown_reference_kind_{kind}")

        prompt_hands = self.packer.snapshot_prompt_hands()
        prompt_snapshot = {k: self.packer.inputs[k].copy() for k in self.packer.prompt_keys}
        self.pending = (sample["seq"], x, prompt_hands, digits.copy(), prompt_snapshot, motion_commit)

        flags = 0
        if is_gait:
            flags |= FLAG_GAIT
            aligned_obs = None
        if write_fingers:
            flags |= FLAG_WRITE_FINGERS
        if aligned_obs and aligned_obs.get("valid"):
            flags |= FLAG_ALIGNED_OBS

        packet = (
            HEAD.pack(sample["seq"], kind, token, step, 0, flags)
            + x.last.astype("<f8", copy=False).tobytes()
            + digits.astype("<f8", copy=False).tobytes()
            + encode_aligned_obs(aligned_obs)
            + task_bytes
        )
        meta = dict(
            flags=flags,
            mode="FK11" if is_gait else "R1",
            gait=is_gait,
            tracking=False,
            aligned=bool(flags & FLAG_ALIGNED_OBS),
            aligned_obs=aligned_obs,
            prompt_sha256=goal_digest.hex(),
            window_points=window_points,
            desired_points=window_points.copy(),
            reference_dt=(AHEAD * DT).copy(),
            digits_norm=digits.copy(),
            anchor=x.last.copy(),
        )
        return packet, meta
