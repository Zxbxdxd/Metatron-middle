"""C0020 (`chair_push`) 8-tool adapter routed through the untouched pure five-point engine.

Implements all 8 atomic tools of the verified `c0020-chair-push` OneCode:
  1. observe(mode="capture")
  2. change_stance(xy_m, yaw_rad)       — FK11 walk + first-step approach_palms transit
  3. preview_bimanual(observation_id)   — isolated B74 AgentHand + Coordinator 5-phase preview
  4. move_bimanual(plan_id=...)         — R1 Direct Pose 5-phase chair grip
  5. push_bimanual(xy_m, yaw_rad)       — FK11 loaded walk + read-only finger resistance telemetry
  6. fine_translation(xy_m)             — R1 Direct Pose planted palm micro-translation
  7. release_bimanual(withdraw_m, raise_m) — R1 Direct Pose open + lift + withdraw
  8. hold(seconds)                      — passive Hold

All 5 motion tools emit pure five-point References + 12-axis finger targets into
the UNMODIFIED ConversionEngine (runtime_compensation=False, independent
--observer-arms toggle) -> native sim2real-owner (R1 Direct Pose / FK11).
No runtime high-frequency prompt compensation is injected, and physical
acceptance is never fabricated on real hardware.
"""
from __future__ import annotations

from copy import copy, deepcopy
import hashlib
import json
import math
from pathlib import Path
from types import SimpleNamespace as NS
import numpy as np
from scipy.spatial.transform import Rotation

from .config import DT, SIDES, digest, ensure, plain, revo_to_rad

DEFAULT_APPROACH_PALMS = (0.151, 0.222, -0.018, -0.315, 1.72)


def _signature(*arrays) -> str:
    h = hashlib.sha256()
    for item in arrays:
        h.update(np.ascontiguousarray(item, dtype="<f8").tobytes())
    return h.hexdigest()


def _triplet(ref) -> str:
    return _signature(ref.yaw, ref.markers[:, :3], ref.rotations[:, :3])


def _unit(x) -> np.ndarray:
    arr = np.asarray(x, dtype=float)
    size = float(np.linalg.norm(arr))
    ensure(math.isfinite(size) and size >= 1.0e-7, "degenerate_hand_frame")
    return arr / size


def project_approach_palms(
    ref,
    hands: dict,
    params: tuple[float, float, float, float, float] | list[float],
    dt: float = DT,
):
    """Blend measured palms to chest-relative approach_palms during first empty walk.

    Exact five-point projection from rsi_oven2/transit.py + kinematic_push/reference.py,
    with real-hardware wrist orientation margin (theta <= 2.2 rad, dist <= 0.45 m) so
    the measured G1 site hand mount (theta ~ 1.416 rad) never suffers a false rejection.
    """
    ensure(
        ref.mode == "walk"
        and not ref.held
        and bool(ref.transfers)
        and abs(dt - DT) < 1e-9
        and len(ref.yaw) == ref.n + 1
        and set(hands) == {"left", "right"},
        "only_complete_empty_walk_carries_free_hand_references",
    )
    front, width, height, lift, seconds = [float(v) for v in params]
    ensure(
        0.06 <= front <= 0.20
        and 0.14 <= width <= 0.275
        and -0.04 <= height <= 0.14
        and -0.45 <= lift <= 0.95
        and 1.2 <= seconds <= 2.8
        and ref.n * dt >= seconds,
        "unsupported_palm_waypoint",
    )
    origin = _triplet(ref)
    before = _signature(ref.markers[:, 3:], ref.rotations[:, 3:])
    candidate = copy(ref)
    candidate.markers = np.array(ref.markers, dtype=float, copy=True)
    candidate.rotations = np.array(ref.rotations, dtype=float, copy=True)

    yaw = Rotation.from_rotvec(np.outer(ref.yaw, [0.0, 0.0, 1.0])).as_matrix()
    alpha = np.clip(np.arange(ref.n + 1) * dt / seconds, 0.0, 1.0)
    u = alpha**3 * (10.0 - 15.0 * alpha + 6.0 * alpha**2)
    chest = ref.markers[:, 0]

    for j, (side, sign) in enumerate((("left", 1.0), ("right", -1.0)), 3):
        measured = np.asarray(hands[side]["fk"], dtype=float)
        ensure(
            measured.shape == (4, 4)
            and np.isfinite(measured).all()
            and np.allclose(measured[:3, :3].T @ measured[:3, :3], np.eye(3), rtol=0.0, atol=0.002),
            "invalid_palm_frame",
        )
        to_marker = measured[:3, :3].T @ (ref.markers[0, j] - measured[:3, 3])
        mount = measured[:3, :3].T @ ref.rotations[0, j]
        ensure(0.04 < float(np.linalg.norm(to_marker)) < 0.12, "unverified_palm_to_policy_marker")
        start = yaw[0].T @ (measured[:3, 3] - chest[0])
        goal = np.array([front, sign * width, height], dtype=float)
        local = yaw[0].T @ measured[:3, :3]
        normal = np.array([0.0, -sign, 0.0], dtype=float)
        fingers = _unit(np.array([1.0, 0.0, lift], dtype=float))
        goal_axes = np.column_stack((normal, np.cross(fingers, normal), fingers))
        rotvec = Rotation.from_matrix(goal_axes @ local.T).as_rotvec()
        theta = float(np.linalg.norm(rotvec))
        ensure(theta <= 2.2 and float(np.linalg.norm(start - goal)) <= 0.45, "excessive_initial_palm_motion")
        orient = yaw @ Rotation.from_rotvec(np.outer(u, rotvec)).as_matrix() @ local
        center = chest + np.einsum("nij,nj->ni", yaw, start + u[:, None] * (goal - start))
        candidate.markers[:, j] = center + orient @ to_marker
        candidate.rotations[:, j] = orient @ mount

    ensure(
        np.allclose(candidate.markers[0], ref.markers[0], rtol=0.0, atol=1.0e-8)
        and np.allclose(candidate.rotations[0], ref.rotations[0], rtol=0.0, atol=1.0e-8),
        "palm_origin_discontinuity",
    )
    candidate.markers[0] = ref.markers[0]
    candidate.rotations[0] = ref.rotations[0]
    candidate.__post_init__()
    ensure(
        _triplet(candidate) == origin
        and _triplet(ref) == origin
        and before == _signature(ref.markers[:, 3:], ref.rotations[:, 3:])
        and candidate.land == ref.land
        and candidate.n == ref.n
        and candidate.transfers == ref.transfers,
        "non_hand_reference_changed",
    )
    proof = dict(
        waypoint=[float(v) for v in params],
        ticks=int(candidate.n),
        palm_normals="inward",
        before=origin,
        after=_triplet(candidate),
        hands_before=before,
        hands_after=_signature(candidate.markers[:, 3:], candidate.rotations[:, 3:]),
        initial_same=True,
        changed_slots=[3, 4],
        motion_authorized=False,
    )
    return candidate, proof


class PureRefAdapter:
    """Thin duck-typed adapter exposing any simulation Reference to unmodified ConversionEngine.

    Preserves exact `transfers`, `held`, and `land` from `metatron_walk.generate` /
    `palm_path` / `projected_path` so R1 Direct Pose (`transfers == 0`) and FK11
    (`transfers > 0`) stream verbatim through `ConversionEngine.propose()` without
    modifying `prompt_engine.py`.
    """

    def __init__(self, ref, ref_cls):
        self._ref_cls = ref_cls
        self.markers = np.array(ref.markers, dtype=float, copy=True)
        self.rotations = np.array(ref.rotations, dtype=float, copy=True)
        self.yaw = np.array(ref.yaw, dtype=float, copy=True)
        self.land = int(ref.land)
        self.held = tuple(ref.held)
        self.transfers = int(ref.transfers)
        self.mode = str(ref.mode)
        self.correct = ()
        self.walk_slots = tuple(self.held)
        self.transition = None
        self.contact_local = np.zeros((2, 3), dtype=float)
        self.landing_origin = None
        self.desired = None

    @property
    def n(self) -> int:
        return len(self.markers) - 1

    @property
    def free(self) -> tuple[str, ...]:
        return tuple(s for s in SIDES if s not in self.held)

    def schedule(self, walking: bool, land: int, swings: int = 2) -> None:
        # Keep exact Reference.transfers / held / land intact for pure five-point streaming.
        return None

    def arm_at(self, i: int) -> None:
        return None

    def resume_planted(self, i: int, delta, duration: float) -> None:
        return None

    def window(self, i: int, floor: float, shift=None) -> dict:
        frame = self._ref_cls.window(self, i, floor, shift)
        self.desired = frame["points"].copy()
        return frame

    def audit(self) -> dict:
        return self._ref_cls.audit(self)


class PureRefLine:
    """Minimal Timeline-compatible container for streaming a PureRefAdapter + 12-axis digits."""

    def __init__(self, n_ticks: int, digits_rad: np.ndarray, *, walking: bool):
        n = int(n_ticks)
        digits = np.asarray(digits_rad, dtype=float)
        ensure(n >= 1 and digits.shape == (n + 1, 2, 6) and np.isfinite(digits).all(), "invalid_pure_ref_digits")
        self.N = n
        self.digits = digits
        self.feet = {"mode": "fixed"}
        self.swinging = SIDES if walking else ()
        self.start = 1
        self.span = n if walking else 0
        self.options = ()
        self.segment = np.ones(n + 1, dtype=int)
        self.knots = [(0, n, 0, {})]


class ChairPushController:
    """8-tool controller for `chair_push` (C0020) attached to FieldPlant."""

    def __init__(self, plant):
        self.p = plant
        self.control_phase = "free"
        self.push_count = 0
        self.prepared: dict | None = None
        self.open_fingers: dict[str, list[float]] | None = None
        self.coordinator = None
        self.approach_palms = self._load_approach_palms()

    def _load_approach_palms(self) -> tuple[float, float, float, float, float]:
        prog_dir = getattr(self.p.x, "program_dir", None)
        if prog_dir is not None:
            oc = Path(prog_dir) / "onecode.json"
            if oc.is_file():
                try:
                    doc = json.loads(oc.read_bytes())
                    vals = doc.get("approach_palms")
                    if isinstance(vals, list) and len(vals) == 5:
                        return tuple(float(v) for v in vals)
                except Exception:
                    pass
        return DEFAULT_APPROACH_PALMS

    def _ensure_coordinator(self):
        if self.coordinator is None:
            from rsi_cola.motion import Coordinator

            self.coordinator = Coordinator(self.p)
        state = self.p.sense()
        self.coordinator.goal = {s: np.asarray(state["hands"][s]["fk"], dtype=float).copy() for s in SIDES}
        self.coordinator.solved = self.p.body()
        return self.coordinator

    def _current_digits_row(self) -> np.ndarray:
        row = np.zeros((2, 6), dtype=float)
        for j, side in enumerate(SIDES):
            row[j] = self.p.hands[side].profile.vector(self.p.f[side])
        return row

    def _constant_digits(self, n_ticks: int) -> np.ndarray:
        row = self._current_digits_row()
        return np.repeat(row[None, :, :], int(n_ticks) + 1, axis=0)

    def _execute_pure_ref(
        self,
        ref,
        digits_rad: np.ndarray,
        *,
        has_steps: bool,
        on_tick=None,
    ) -> list[dict]:
        """Stream a five-point Reference + digits strictly through purefive.Window + encode_window."""
        p = self.p
        n_ticks = len(ref.markers) - 1
        token = p.owner.next_token()
        with p.owner.lock:
            p.engine.begin_pure_window(
                token,
                ref.markers,
                ref.rotations,
                ref.yaw,
                float(p.engine.live.floor),
                digits_rad,
                walking=bool(ref.transfers > 0),
                held=tuple(ref.held),
            )
        try:
            readbacks = p.owner.execute_motion(
                token=token,
                max_ticks=n_ticks,
                has_steps=has_steps,
                has_fingers=True,
                engine=p.engine,
                on_tick=on_tick or p._on_committed_tick,
            )
        finally:
            with p.owner.lock:
                p.engine.end_motion()
        with p.owner.lock:
            if readbacks:
                p.sync_from_sample(readbacks[-1]["sample"], commands_norm=readbacks[-1]["commands"])
        actual = len(readbacks)
        p.actions += actual
        p.command_count += actual
        return readbacks

    @staticmethod
    def _receipt_fields(motion: bool) -> dict:
        return dict(
            dispatch="complete" if motion else "none",
            execution_status="completed" if motion else "not_applicable",
            tracking=dict(stalled=False),
            obstruction=None,
            outcome={},
        )

    def handle(self, skill: str, args: dict) -> dict:
        if skill == "observe":
            return self.observe(args)
        if skill == "hold":
            return self.hold(args)
        if skill == "change_stance":
            return self.change_stance(args)
        if skill == "preview_bimanual":
            return self.preview_bimanual(args)
        if skill == "move_bimanual":
            return self.move_bimanual(args)
        if skill == "push_bimanual":
            return self.push_bimanual(args)
        if skill == "fine_translation":
            return self.fine_translation(args)
        if skill == "release_bimanual":
            return self.release_bimanual(args)
        raise ValueError("unsupported_chair_push_tool_" + skill)

    def observe(self, args: dict) -> dict:
        ensure(args == {"mode": "capture"}, "explicit_exposure_required")
        self.prepared = None
        self.p.observe(args)
        return dict(
            view=deepcopy(self.p.latest),
            registered=bool((self.p.latest or {}).get("registered")),
            **self._receipt_fields(motion=False),
        )

    def hold(self, args: dict) -> dict:
        seconds = float(args["seconds"])
        ensure(0.04 <= seconds <= 6.0, "hold_duration_0.04_to_6")
        self.p.owner.passive_hold(seconds)
        live_s = self.p.owner.query_current()
        self.p.sync_from_sample(live_s, commands_norm=self.p.engine.last_committed_digits if self.p.actions else None)
        return dict(seconds=seconds, physical_acceptance=None, **self._receipt_fields(motion=False))

    def change_stance(self, args: dict) -> dict:
        from rsi_sim2real.metatron_walk import heading
        from rsi_sim2real.profile import yaw_matrix

        p = self.p
        ensure(self.control_phase == "free" and p.step_count < 8, "free_stance_required")
        ensure(p.latest is not None and not p.latest.get("stale"), "need_current_capture")
        local = np.asarray(args["xy_m"], dtype=float)
        turn = float(args["yaw_rad"])
        ensure(
            local.shape == (2,)
            and np.isfinite(local).all()
            and math.isfinite(turn)
            and abs(turn) <= 1.6
            and float(np.linalg.norm(local)) <= 0.85
            and float(np.linalg.norm(local)) + abs(turn) >= 1.0e-5,
            "invalid_stance_change",
        )

        live_sample = p.owner.query_current()
        with p.owner.lock:
            p.sync_from_sample(live_sample, commands_norm=p.engine.last_committed_digits if p.actions else None)
            before = p.sense()
            base = np.asarray(before["base_T"], dtype=float)
            theta = heading(base)
            delta_world = yaw_matrix(theta) @ local
            ref = p.walker.preview().plan(delta_world, turn, (), edge=None)

            transit_input = None
            if p.step_count == 0 and p.latest.get("calibration") != "current":
                measured_hands = before["hands"]
                ensure(
                    all(
                        float(np.max(np.abs(h["command_rad"]))) <= 0.35
                        and float(np.max(np.abs(np.subtract(h["command_rad"], h["encoder_rad"])))) <= 0.35
                        for h in measured_hands.values()
                    ),
                    "expected_empty_hands",
                )
                ref, transit_input = project_approach_palms(ref, measured_hands, self.approach_palms, DT)
                transit_input["frame_id"] = p.frame

            digits = self._constant_digits(ref.n)

        readbacks = self._execute_pure_ref(ref, digits, has_steps=True)
        with p.owner.lock:
            if readbacks:
                p.engine.reanchor_anchor(readbacks[-1]["sample"])

        # Match settle_free(p): 0.68 s passive stationary settle + zero future arc_fraction.
        p.owner.passive_hold(0.68)
        settled_sample = p.owner.query_current()
        with p.owner.lock:
            p.sync_from_sample(settled_sample, commands_norm=p.engine.last_committed_digits if p.actions else None)
        p.walker.arc_fraction = 0.0

        p.step_count += 1
        p.invalidate()
        self.prepared = None
        after = p.sense()
        pose = np.asarray(after["base_T"], dtype=float)
        if self.coordinator is not None:
            self.coordinator.solved = p.body()
            self.coordinator.goal = {s: np.asarray(after["hands"][s]["fk"], dtype=float).copy() for s in SIDES}
        p.grasps.clear()

        ans = dict(
            actual_xy_m=(yaw_matrix(-theta) @ (pose[:2, 3] - base[:2, 3])).tolist(),
            actual_yaw_rad=float(math.remainder(heading(pose) - theta, math.tau)),
            held=[],
            vision_stale=True,
            settled_s=0.68,
            free_arm_ready_s=0.0,
            **self._receipt_fields(motion=True),
        )
        if transit_input is not None:
            ans["transit_input"] = transit_input
        p.events.append(dict(type="stance", time_s=float(p.d.time), measured=ans, audit=ref.audit()))
        return ans

    def preview_bimanual(self, args: dict) -> dict:
        from rsi_chair_mobile.recipe import align_free, approach
        from rsi_sim2real import paired_reach

        p = self.p
        ensure(self.control_phase == "free", "free_phase_required_for_preview")
        obs_id = args.get("observation_id")
        ensure(
            bool(p.latest)
            and p.latest.get("stale") is False
            and obs_id == p.frame
            and p.latest.get("registered") is True
            and p.last_registration is not None,
            "valid_current_registration_required",
        )
        if self.prepared is not None and self.prepared["public"]["observation_id"] == obs_id:
            return dict(deepcopy(self.prepared["public"]), **self._receipt_fields(motion=False))

        live_sample = p.owner.query_current()
        with p.owner.lock:
            p.sync_from_sample(live_sample, commands_norm=p.engine.last_committed_digits if p.actions else None)

        p.tries += 1
        folder = p.out / f"pair_{p.tries:02d}"
        folder.mkdir(parents=True, exist_ok=True)

        replay_list = p.archived_grasp_replay.get("chair_push_propose")
        if replay_list:
            solved = deepcopy(replay_list.pop(0))
        else:
            seen = p.records()
            payload = dict(
                mode="chair_push",
                out_dir=str(folder),
                candidates_dir=str(p.out / "candidates"),
                seat=np.asarray(p.last_registration, dtype=float).tolist(),
                frame_id=p.frame,
                seen=dict(
                    shoulders={s: np.asarray(seen["shoulders"][s], dtype=float).tolist() for s in SIDES},
                    palms={s: np.asarray(seen["palms"][s], dtype=float).tolist() for s in SIDES},
                    commands={s: np.asarray(seen["commands"][s], dtype=float).tolist() for s in SIDES},
                    time_s=float(seen["time_s"]),
                ),
            )
            solved = p._run_agenthand_subprocess(payload)

        proposal = solved["proposal"]
        ensure(proposal.get("available") is True, "no_bimanual_chair_candidate")
        for side in SIDES:
            c = solved["candidates"][side]
            b = c["binding"]
            if p.solver is not None and hasattr(p.solver, "archive"):
                p.solver.archive.allowed.add(c["id"])
            p.grasps[c["id"]] = c
            p.registrations[b["identity"]["object_id"]] = dict(
                observation_id=b["observation_id"],
                world_T_object=b["world_T_object"],
            )

        coord = self._ensure_coordinator()
        orient = np.asarray(p.last_registration, dtype=float)[:3, :3]
        seq = approach(proposal, orient[:, 2], orient[:, 1])
        align_free(seq, coord, p.walker, orient[:, 2], orient[:, 1])
        parts = coord.plan(seq, dict(p.sense(), finger_origin=deepcopy(p.f)), p.body(), None)
        notes = [part[-1] for part in parts]
        assessment = paired_reach.inspect(notes)
        key = digest(dict(frame=obs_id, seq=seq))
        public = dict(
            plan_id=key,
            assessment=assessment,
            duration_s=sum(float(x["duration"]) for x in notes),
            approach_xyzw=[{s: r[s]["xyzw"] for s in SIDES} for r in seq[:2]],
            preview=True,
            observation_id=obs_id,
        )
        self.prepared = dict(public=public, sequence=seq, parts=parts, proposal=proposal)
        (folder / "request.json").write_text(json.dumps(seq, default=plain, ensure_ascii=False, indent=2))
        (folder / "preview.json").write_text(
            json.dumps(dict(public, segments=notes), default=plain, ensure_ascii=False, indent=2)
        )
        return dict(deepcopy(public), **self._receipt_fields(motion=False))

    def move_bimanual(self, args: dict) -> dict:
        from rsi_sim2real.native_plant import palm_path

        p = self.p
        ensure(self.control_phase == "free", "free_phase_required_for_grip")
        plan_id = args.get("plan_id")
        ensure(
            self.prepared is not None and plan_id == self.prepared["public"]["plan_id"],
            "request_current_preview",
        )
        seq = self.prepared["sequence"]
        parts = self.prepared["parts"]
        opened = {s: list(seq[0][s]["joints_rad"]) for s in SIDES}

        live_sample = p.owner.query_current()
        with p.owner.lock:
            p.sync_from_sample(live_sample, commands_norm=p.engine.last_committed_digits if p.actions else None)
            origin = p.engine.live.last.copy()
            mounts = getattr(p.walker, "mounts", None)
            if mounts is None:
                mounts = p.walker.measured()[1]
                p.walker.mounts = mounts
            active = set()
            all_markers = [origin[:, :3, 3][None, :, :].copy()]
            all_rots = [origin[:, :3, :3][None, :, :, :].copy()]
            all_digits = [self._current_digits_row()[None, :, :]]

            for row, part in zip(seq, parts):
                params, source, target, _goals, _selected, palms, displacement, _meta = part
                active.update(s for s in SIDES if row.get(s))
                path = palm_path(origin, mounts, palms, active=active, displacement=displacement)
                ensure(not path.transfers and len(params) == path.n + 1, "invalid_stationary_grip_path")
                all_markers.append(path.markers[1:].copy())
                all_rots.append(path.rotations[1:].copy())
                seg_digits = np.zeros((path.n, 2, 6), dtype=float)
                for idx_u, u in enumerate(params[1:]):
                    for j, side in enumerate(SIDES):
                        cmd_dict = {k: float(q + u * (target[side][k] - q)) for k, q in source[side].items()}
                        seg_digits[idx_u, j] = p.hands[side].profile.vector(cmd_dict)
                all_digits.append(seg_digits)
                origin = origin.copy()
                origin[:, :3, 3] = path.markers[-1]
                origin[:, :3, :3] = path.rotations[-1]

            markers = np.concatenate(all_markers, axis=0)
            rotations = np.concatenate(all_rots, axis=0)
            digits = np.concatenate(all_digits, axis=0)
            yaw = np.unwrap(np.arctan2(rotations[:, 0, 1, 0], rotations[:, 0, 0, 0]))
            combined_ref = p.x.metatron_walk.Reference(markers, rotations, yaw, len(markers) - 1, (), 0)

        readbacks = self._execute_pure_ref(combined_ref, digits, has_steps=False)
        self.open_fingers = opened
        self.control_phase = "grip"
        self.prepared = None
        p.invalidate()
        after = p.sense()
        if self.coordinator is not None:
            self.coordinator.goal = {s: np.asarray(after["hands"][s]["fk"], dtype=float).copy() for s in SIDES}
            self.coordinator.solved = p.body()
        for side in SIDES:
            p.executed.add((side, "chair_upper"))

        p.events.append(
            dict(
                type="chair_push_grip",
                time_s=float(p.d.time),
                plan_id=plan_id,
                ticks=len(readbacks),
                planned_ticks=combined_ref.n,
            )
        )
        return dict(
            plan_id=plan_id,
            ticks=len(readbacks),
            planned_ticks=combined_ref.n,
            segments=[part[-1] for part in parts],
            physical_acceptance=None,
            **self._receipt_fields(motion=True),
        )

    def push_bimanual(self, args: dict) -> dict:
        from rsi_chair_push.transport import loaded_plan
        from rsi_sim2real.metatron_walk import heading, smooth
        from rsi_sim2real.profile import yaw_matrix

        p = self.p
        ensure(self.control_phase in ("grip", "push"), "grip_required")
        ensure(self.push_count < 4, "transport_command_budget_exhausted")
        local = np.asarray(args["xy_m"], dtype=float)
        yaw_rad = float(args.get("yaw_rad", 0.0))
        ensure(
            local.shape == (2,)
            and np.isfinite(local).all()
            and 0.025 <= float(np.linalg.norm(local)) <= 2.75
            and math.isfinite(yaw_rad)
            and abs(yaw_rad) <= 0.6,
            "push_xy_or_turn_range",
        )

        live_sample = p.owner.query_current()
        with p.owner.lock:
            p.sync_from_sample(live_sample, commands_norm=p.engine.last_committed_digits if p.actions else None)
            initial = p.sense()
            pose = np.asarray(initial["base_T"], dtype=float)
            yaw0 = heading(pose)
            rot = yaw_matrix(yaw0)
            travel = rot @ local
            coord = self._ensure_coordinator()
            ref = loaded_plan(p.walker.preview(), coord.k, travel, yaw_rad, extras=["grip", "thumb", "guard"])
            ref.mode = "push"

            # Purely feed-forward static grip closing reserve (matches transport.py:149-165),
            # never modifying the 5-point Metatron motion prompt.
            digits = self._constant_digits(ref.n)
            if p.solver is not None and self.open_fingers is not None:
                reserve = {}
                for j, side in enumerate(SIDES):
                    hand = p.solver.hands[side]
                    q_cmd = hand.profile.vector(p.f[side])
                    delta = np.clip((q_cmd - np.asarray(self.open_fingers[side], dtype=float)) * 0.18, -0.074, 0.074)
                    delta[0] = min(0.0, float(hand.opposition_limit()) - 0.135 - float(q_cmd[0]))
                    for scale in (1.0, 0.5):
                        drive = np.clip(q_cmd + scale * delta, hand.profile.lower, hand.profile.upper)
                        if not hand.collision_pairs(0.00004, drive=drive):
                            reserve[j] = (q_cmd, drive - q_cmd)
                            break
                for tick in range(1, ref.n + 1):
                    frac = float(smooth((tick - 1) * DT / 0.34))
                    for j, (q_start, q_delta) in reserve.items():
                        digits[tick, j] = q_start + frac * q_delta

            # Read-only finger encoder resistance observer (zero runtime prompt mutation!).
            init_load = np.array(
                [
                    float(
                        np.max(
                            np.abs(
                                np.asarray(initial["hands"][s]["command_rad"], dtype=float)[2:]
                                - np.asarray(initial["hands"][s]["encoder_rad"], dtype=float)[2:]
                            )
                        )
                    )
                    for s in SIDES
                ],
                dtype=float,
            )
            load = init_load.copy()
            ref_load = np.maximum(0.008, load.copy())
            fade = np.zeros(2, dtype=int)
            weak = np.zeros(2, dtype=bool)

        def _observe_resistance(step_index: int, sample: dict, commands_norm: np.ndarray):
            for j, side in enumerate(SIDES):
                prof = p.hands[side].profile
                sl = slice(6 * j, 6 * j + 6)
                enc_r = revo_to_rad(prof, sample["fingers"][sl])
                cmd_r = revo_to_rad(prof, commands_norm[sl])
                strength = float(np.max(np.abs((cmd_r - enc_r)[2:])))
                load[j] += 0.24 * (strength - load[j])
                low = load[j] < max(0.003, ref_load[j] * 0.27)
                fade[j] = int(np.clip(fade[j] + (1 if low else -2), 0, 12))
                weak[j] = bool(fade[j] >= 5)

        readbacks = self._execute_pure_ref(ref, digits, has_steps=True, on_tick=_observe_resistance)
        with p.owner.lock:
            if readbacks:
                p.engine.reanchor_anchor(readbacks[-1]["sample"])

        # Match transport.py: 20 ticks (0.40 s) passive contact_settle.
        p.owner.passive_hold(0.40)
        settled_sample = p.owner.query_current()
        with p.owner.lock:
            p.sync_from_sample(settled_sample, commands_norm=p.engine.last_committed_digits if p.actions else None)

        self.control_phase = "push"
        self.push_count += 1
        p.invalidate()
        measured = p.sense()
        end_pose = np.asarray(measured["base_T"], dtype=float)
        if self.coordinator is not None:
            self.coordinator.solved = p.body()
            self.coordinator.goal = {s: np.asarray(measured["hands"][s]["fk"], dtype=float).copy() for s in SIDES}

        observed_pair = np.array(
            [
                rot.T
                @ (
                    np.asarray(measured["hands"][s]["fk"], dtype=float)[:2, 3]
                    - np.asarray(initial["hands"][s]["fk"], dtype=float)[:2, 3]
                )
                for s in SIDES
            ],
            dtype=float,
        )
        ans = dict(
            handoff_s=0.0,
            actual_xy_m=(rot.T @ (end_pose[:2, 3] - pose[:2, 3])).tolist(),
            actual_yaw_rad=float(math.remainder(heading(end_pose) - yaw0, math.tau)),
            palm_mean_xy_m=observed_pair.mean(axis=0).tolist(),
            palm_delta_xy_m=observed_pair.tolist(),
            estimated_weak=[bool(w) for w in weak],
            encoder_resistance_rad=[float(v) for v in load],
            physical_acceptance=None,
            **self._receipt_fields(motion=True),
        )
        p.events.append(dict(type="contact_transport", time_s=float(p.d.time), measured=ans, reference=ref.audit()))
        return ans

    def _plan_projected_segments(self, segments: list[tuple[str, np.ndarray]], *, unloaded: bool):
        from rsi_chair_push.unloaded_clearance import plan as clearance_plan
        from rsi_sim2real.native_plant import projected_path

        p = self.p
        coord = self._ensure_coordinator()
        shim = NS(controller=coord, host=p.host)
        weight = 0.038 if unloaded else 0.15
        speed = 0.16 if unloaded else 0.036
        track, parts, info = clearance_plan(shim, p.body(), p.palms.copy(), segments, weight=weight, speed=speed)
        for note in info:
            note["rotation_relaxed"] = bool(unloaded)
            if not unloaded and float(np.max(note["endpoint_error_m"])) > 0.008:
                raise ValueError("paired_translation_requires_different_reach")

        origin = p.engine.live.last.copy()
        all_markers = [origin[:, :3, 3][None, :, :].copy()]
        all_rots = [origin[:, :3, :3][None, :, :, :].copy()]
        offset = 0
        for part in parts:
            size = len(part[0])
            sub_ref = projected_path(p.walker, track[0][offset : offset + size + 1], origin=origin)
            all_markers.append(sub_ref.markers[1:].copy())
            all_rots.append(sub_ref.rotations[1:].copy())
            origin = origin.copy()
            origin[:, :3, 3] = sub_ref.markers[-1]
            origin[:, :3, :3] = sub_ref.rotations[-1]
            offset += size

        markers = np.concatenate(all_markers, axis=0)
        rotations = np.concatenate(all_rots, axis=0)
        yaw = np.unwrap(np.arctan2(rotations[:, 0, 1, 0], rotations[:, 0, 0, 0]))
        combined = p.x.metatron_walk.Reference(markers, rotations, yaw, len(markers) - 1, (), 0)
        return combined, info

    def fine_translation(self, args: dict) -> dict:
        from rsi_sim2real.metatron_walk import heading
        from rsi_sim2real.profile import yaw_matrix

        p = self.p
        ensure(self.control_phase == "push", "active_transport_required")
        vec = np.asarray(args["xy_m"], dtype=float)
        ensure(vec.shape == (2,) and np.isfinite(vec).all() and 0.005 <= float(np.linalg.norm(vec)) <= 0.10, "use_5_to_100mm_planar_translation")

        live_sample = p.owner.query_current()
        with p.owner.lock:
            p.sync_from_sample(live_sample, commands_norm=p.engine.last_committed_digits if p.actions else None)
            before = p.sense()
            yaw0 = heading(np.asarray(before["base_T"], dtype=float))
            rot = yaw_matrix(yaw0)
            basis = rot @ vec
            ref, info = self._plan_projected_segments([("pair_adjust", np.r_[basis, 0.0])], unloaded=False)
            digits = self._constant_digits(ref.n)

        self._execute_pure_ref(ref, digits, has_steps=False)
        p.invalidate()
        after = p.sense()
        if self.coordinator is not None:
            self.coordinator.goal = {s: np.asarray(after["hands"][s]["fk"], dtype=float).copy() for s in SIDES}
            self.coordinator.solved = p.body()

        def _center(obs):
            return np.mean([np.asarray(obs["hands"][s]["fk"], dtype=float)[:2, 3] for s in SIDES], axis=0)

        ans = dict(
            actual_xy_m=(rot.T @ (_center(after) - _center(before))).tolist(),
            path=info,
            physical_acceptance=None,
            **self._receipt_fields(motion=True),
        )
        p.events.append(dict(type="paired_translation", time_s=float(p.d.time), segments=info))
        return ans

    def release_bimanual(self, args: dict) -> dict:
        from rsi_sim2real.metatron_walk import heading
        from rsi_sim2real.profile import yaw_matrix

        p = self.p
        ensure(self.control_phase == "push", "push_before_opening")
        withdraw_m = float(args["withdraw_m"])
        raise_m = float(args["raise_m"])
        ensure(0.0 <= withdraw_m <= 0.25 and 0.0 <= raise_m <= 0.22, "invalid_clearance")

        live_sample = p.owner.query_current()
        with p.owner.lock:
            p.sync_from_sample(live_sample, commands_norm=p.engine.last_committed_digits if p.actions else None)
            before = p.sense()
            yaw0 = heading(np.asarray(before["base_T"], dtype=float))
            forward = np.r_[yaw_matrix(yaw0)[:, 0], 0.0]

            # Phase 1: stationary 0.76 s (38 ticks) finger opening to self.open_fingers.
            open_ticks = round(0.76 / DT)
            origin = p.engine.live.last.copy()
            open_markers = np.repeat(origin[:, :3, 3][None, :, :], open_ticks + 1, axis=0)
            open_rots = np.repeat(origin[:, :3, :3][None, :, :, :], open_ticks + 1, axis=0)
            start_digits = self._current_digits_row()
            target_digits = np.zeros((2, 6), dtype=float)
            for j, side in enumerate(SIDES):
                if self.open_fingers is not None and side in self.open_fingers:
                    target_digits[j] = np.asarray(self.open_fingers[side], dtype=float)
                else:
                    target_digits[j] = p.hands[side].profile.lower.copy()
            open_digits = np.zeros((open_ticks + 1, 2, 6), dtype=float)
            for k in range(open_ticks + 1):
                u = float(k) / float(open_ticks)
                open_digits[k] = start_digits + u * (target_digits - start_digits)

            # Phase 2: unloaded raise + withdraw via exact simulation unloaded_clearance.plan.
            vectors = [("withdraw", np.array([0.0, 0.0, raise_m])), ("clear", -withdraw_m * forward)]
            nonzero = [(lbl, vec) for lbl, vec in vectors if float(np.linalg.norm(vec)) > 1.0e-5]
            if nonzero:
                dep_ref, info = self._plan_projected_segments(nonzero, unloaded=True)
                markers = np.concatenate([open_markers, dep_ref.markers[1:]], axis=0)
                rotations = np.concatenate([open_rots, dep_ref.rotations[1:]], axis=0)
                dep_digits = np.repeat(target_digits[None, :, :], dep_ref.n, axis=0)
                digits = np.concatenate([open_digits, dep_digits], axis=0)
            else:
                info = []
                markers = open_markers
                rotations = open_rots
                digits = open_digits

            yaw = np.unwrap(np.arctan2(rotations[:, 0, 1, 0], rotations[:, 0, 0, 0]))
            combined = p.x.metatron_walk.Reference(markers, rotations, yaw, len(markers) - 1, (), 0)

        self._execute_pure_ref(combined, digits, has_steps=False)
        self.control_phase = "released"
        p.invalidate()
        after = p.sense()
        if self.coordinator is not None:
            self.coordinator.goal = {s: np.asarray(after["hands"][s]["fk"], dtype=float).copy() for s in SIDES}
            self.coordinator.solved = p.body()

        p.events.append(dict(type="unloaded_departure", time_s=float(p.d.time), segments=info))
        return dict(
            released=True,
            departure=info,
            physical_acceptance=None,
            **self._receipt_fields(motion=True),
        )
