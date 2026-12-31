"""FieldPlant: ducks cleanly into the unmodified simulation conversion layer.

Replaces ONLY MuJoCo stepping and virtual rendering with:
  - real hardware / mock owner IPC (via owner_client)
  - real single-exposure field vision (via vision_provider)

All OneCode tool dispatch, state_id binding, Timeline generation, adaptive
footstep selection, Landing / Tracking / ArmSpan / StanceBrake / PlantedProgress,
and R1 Direct Pose / FK11 prompt encoding run verbatim from the simulation package.
Physical acceptance is ALWAYS null/False on real hardware.
"""
from __future__ import annotations

import base64
from copy import deepcopy
import json
import math
from pathlib import Path
import sys
from types import SimpleNamespace as NS
import uuid
import numpy as np
from scipy.spatial.transform import Rotation

from jsonschema import ValidationError
from purefive import compile_move, support as pf_support
from purefive.motion_reference import VERSION as PUREFIVE_MOTION_VERSION

from .config import (
    DT,
    FLAG_EARLY_STOP,
    FLAG_GAIT,
    HOLD,
    MOTION,
    PUREFIVE_PROTOCOL,
    SIDES,
    apply_site_hand_mount,
    digest,
    ensure,
    plain,
    rad_to_revo,
    revo_to_rad,
)
from .prompt_engine import ConversionEngine, verify_palm_marker_frames


class _NativeViewShim:
    """Exposes the minimal `.stats['committed']`, `.last`, `.pending`, `.fault` fields
    expected by simulation motion_binding / motion_bridge / motion_direct."""

    def __init__(self, engine: ConversionEngine, owner_client):
        self._engine = engine
        self._owner = owner_client
        self.pending = None
        self.sequence = None
        self.fault = None
        self.policy = NS(uncommitted_sample=None, inputs=engine.committed_inputs)
        self.raw_log = []
        self.packet_log = []
        self.history = []

    @property
    def last(self):
        if self._engine.live is None:
            raise RuntimeError("uninitialized_native_anchor")
        return self._engine.live.last

    @property
    def stats(self):
        return dict(committed=int(self._owner.committed_ticks))


class _DummyDevice:
    """Identity odometry/records shim because real hardware Sample already carries VIO world root."""

    def transform(self, _sample=None):
        return np.eye(4)

    def records(self, rec):
        return rec

    def odom(self):
        return np.eye(4)


class FieldPlant:
    """Real-hardware duck-typed Plant for the simulation OneCode conversion layer."""

    def __init__(
        self,
        worker_ctx,
        model,
        owner_client,
        vision_provider,
        out_dir: Path,
        *,
        apply_field_mount: bool = True,
        level_initial_torso: bool = True,
        observer_arms: bool = False,
        archived_grasp_replay: dict | None = None,
    ):
        import mujoco as mj

        self.x = worker_ctx
        self.strict_purefive = bool(getattr(worker_ctx, "strict_purefive", False))
        self.out = Path(out_dir)
        self.out.mkdir(parents=True, exist_ok=True)
        self.m = model
        self.site_hand_mount = apply_site_hand_mount(self.m) if apply_field_mount else None
        self.d = mj.MjData(self.m)
        self.owner = owner_client
        self.vision_provider = vision_provider
        self.archived_grasp_replay = archived_grasp_replay or {}

        self.task = worker_ctx.release["task"]
        self.motion_task = self.task
        self.episode = uuid.uuid4().hex
        self.device = None

        layout = worker_ctx.native_plant.BodyLayout(self.m, self.d)
        cls = (
            worker_ctx.compact_approach.ConfinedApproach
            if worker_ctx.namespace == "rsi_chair_push"
            else worker_ctx.compact_approach.CompactApproach
        )
        # Pass runtime=(None, cfg) so Walker never constructs an ONNX/CUDA session in Python;
        # Metatron S0 TensorRT lives exclusively inside native sim2real-owner.
        cfg = self._load_robot37_cfg()
        self.walker = cls(self.m, layout, runtime=(None, cfg))
        if worker_ctx.namespace != "rsi_chair_push":
            self.walker.low_reach = True
            self.walker.raised_reach = True
            self.walker.track_contacts = True
            self.walker.palm_residual_feedback = True

        self.hands = {}
        self.joint_names = {}
        self.f = {}
        self.palms = {}
        self.wrists = {}
        from rsi_revo2.control import HandController

        hand_profiles = self._load_hand_profiles()
        for j, side in enumerate(SIDES):
            h = HandController(self.m, hand_profiles[side], prefix=f"robot_1/revo2_{side}/")
            self.hands[side] = h
            self.joint_names[side] = list(h.profile.active)
            self.f[side] = dict(zip(h.profile.active, h.state["command"]))
            self.palms[side] = self.m.body(f"robot_1/revo2_{side}/{side}_hand_base_link").id
            self.wrists[side] = self.m.body(f"robot_1/{side}_wrist_yaw_link").id

        self.host = NS(
            m=self.m,
            d=self.d,
            arm=layout,
            joints=self.m.actuator_trnid[:29, 0],
            hands=self.hands,
        )
        self.robot_rows = self.walker.channels
        self.engine = ConversionEngine(
            worker_ctx,
            self.walker,
            self.hands,
            level_initial_torso=level_initial_torso,
            observer_arms=observer_arms,
        )
        self.walker.native = _NativeViewShim(self.engine, self.owner)
        import mujoco as mj
        mj.mj_kinematics(self.m, self.d)
        self._metric_data = mj.MjData(self.m)
        # Static geometric arm-length cache for planning-only queries (arm_advice / palm_contact_pose /
        # C0020 align_free); immutable CAD constants never consulted or mutated at 50 Hz.
        self._arm_span = self._compute_static_arm_span()
        self._arm_upper = self._arm_span.upper_from_pitch
        self._arm_fore = self._arm_span.fore
        self.walker.native.tracking = NS(span=self._arm_span)
        self.controller = NS(
            solved=None,
            goal=None,
            mount={s: np.linalg.inv(self._body_tf(self.wrists[s])) @ self._body_tf(self.palms[s]) for s in SIDES},
        )

        self.q = np.zeros(29, dtype=float)
        self.actions = 0
        self.command_count = 0
        self.step_count = 0
        self.tries = 0
        self.calls = 0
        self.stopped = None
        self.complete = False
        self.unassisted = True
        self.frame = None
        self.latest = None
        self.image = None
        self.last_registration = None
        self.frame_lock = None
        self.registrations = {}
        self.grasps = {}
        self.planes = {}
        self.seen = []
        self.commands = []
        self.events = []
        self.scores = None
        self.door_stage = "empty"
        self.signed_bar = None
        self.released_frame = None
        self.handle_instance = None
        self.last_sample = None
        self.executed = set()
        self.motion_watch = {}
        self.retained_view = None
        self.hand_frames = {}
        self.diagnostic_intents = {}
        self.heading_offset = 0.0
        self.base = self._resolve_assets_dir()
        self.specs = self._load_cad_specs()
        self.solver = self._init_hand_kinematics_solver()

        # Bind the exact simulation motion_binding state fields.
        worker_ctx.motion_binding.start(self, self.episode, self.task)
        self.chair_push = None
        if self.task == "chair_push":
            from .chair_push_tools import ChairPushController

            self.chair_push = ChairPushController(self)

    def _init_hand_kinematics_solver(self):
        """Lightweight read-only AgentHand kinematics container (for shutter_finger_points / palm_geometry).

        Heavy grasp synthesis still runs in the isolated `sim2real.agenthand_worker` subprocess.
        """
        from .config import WS_ROOT

        try:
            from rsi_agent_hand.provider import AgentHand

            allowlist = WS_ROOT / "data" / "validation" / "compact-grip-20261224" / "deploy" / "allowlist"
            if (allowlist / "hands").is_dir():
                return AgentHand(allowlist / "hands", self.out / "candidates")
        except Exception:
            pass
        return None

    def _resolve_assets_dir(self) -> Path:
        from .config import SITE_VISION_DIR

        case_assets = getattr(self.x, "assets", None)
        if isinstance(case_assets, (str, Path)) and (Path(case_assets) / "vision").is_dir():
            return Path(case_assets)
        for attr in ("base_worker", "worker", "root"):
            val = getattr(self.x, attr, None)
            if isinstance(val, (str, Path)):
                cand = Path(val).parent / "assets"
                if (cand / "vision").is_dir():
                    return cand
        return SITE_VISION_DIR / "door_assets"

    def _load_cad_specs(self) -> dict:
        from .config import SITE_VISION_DIR, WS_ROOT
        from .vision_bridge import _cad_bounds_profile

        specs: dict[str, dict] = {}
        allowlist = WS_ROOT / "data" / "validation" / "compact-grip-20261224" / "deploy" / "allowlist"
        for root in (self.base, SITE_VISION_DIR / "door_assets", allowlist):
            vdir = Path(root) / "vision"
            if not vdir.is_dir():
                continue
            for obj_file in sorted(vdir.glob("*.obj")):
                name = obj_file.stem
                if name not in specs:
                    specs[name] = _cad_bounds_profile(obj_file, name)
        return specs

    def _compute_static_arm_span(self):
        """Compute immutable static CAD arm link lengths once at init for planning-only queries."""
        def _ids(link_name: str) -> list[int]:
            return [self.m.body(f"robot_1/{s}_{link_name}_link").id for s in SIDES]

        pivot = _ids("shoulder_roll")
        upper = np.array(
            [
                sum(float(np.linalg.norm(self.m.body_pos[k])) for k in pts)
                for pts in zip(_ids("shoulder_yaw"), _ids("elbow"))
            ],
            dtype=float,
        )
        upper_from_pitch = upper + np.array([float(np.linalg.norm(self.m.body_pos[k])) for k in pivot], dtype=float)
        fore = np.array(
            [
                sum(float(np.linalg.norm(self.m.body_pos[k])) for k in pts)
                for pts in zip(_ids("wrist_roll"), _ids("wrist_pitch"), _ids("wrist_yaw"))
            ],
            dtype=float,
        )
        pivot_arr = np.array(pivot, dtype=int)
        for arr in (pivot_arr, upper, upper_from_pitch, fore):
            arr.flags.writeable = False
        return NS(pivot=pivot_arr, upper=upper, upper_from_pitch=upper_from_pitch, fore=fore)

    def arm_advice(self, side: str, pose_spec: dict, rec: dict | None = None) -> dict:
        import importlib

        palm_geom = importlib.import_module(f"{self.x.namespace}.palm_geometry")
        seen = rec if rec is not None else self.records()
        j_side = SIDES.index(side)
        upper = float(self._arm_upper[j_side])
        fore = float(self._arm_fore[j_side])
        fit = palm_geom.arm_geometry(
            pose_spec,
            seen["shoulders"][side],
            self.controller.mount[side],
            upper,
            fore,
            seen["base"],
        )
        return palm_geom.pose_advice(fit)

    def _load_robot37_cfg(self) -> dict:
        import json
        from .config import REPO_ROOT, WS_ROOT

        for base in (WS_ROOT, REPO_ROOT):
            cfg_path = base / "data" / "hardware" / "put_cup-20261217" / "metatron" / "robot37.json"
            if cfg_path.is_file():
                return json.loads(cfg_path.read_bytes())
        # Fallback to simulation export minimal metadata if running on another host
        return json.loads((self.x.root / "release.json").read_bytes())

    def _load_hand_profiles(self) -> dict:
        import json
        from .config import SIM_EXPORT_ROOT, WS_ROOT

        candidates = (
            WS_ROOT / "data" / "validation" / "compact-grip-20261224" / "deploy" / "allowlist" / "config" / "geometry.json",
            SIM_EXPORT_ROOT / "parent" / "artifacts" / "geometry.json",
        )
        for cfg_path in candidates:
            if cfg_path.is_file():
                raw = json.loads(cfg_path.read_bytes())
                if "profiles" in raw:
                    return raw["profiles"]
                return raw
        raise FileNotFoundError("missing_revo2_geometry_profiles")

    def sync_from_sample(self, sample: dict, *, commands_norm=None):
        """Update MuJoCo kinematics and hand states from a live hardware Sample."""
        import mujoco as mj

        with self.owner.lock:
            self.last_sample = sample
            self.d.time = sample["mapped"] / 1e9
            self.q = np.asarray(sample["q"], dtype=float).copy()
            self.engine.sense(sample, record_history=False)
            # Keep self.d in sync with self.walker.data
            self.d.qpos[:] = self.walker.data.qpos
            self.d.qvel[:] = self.walker.data.qvel
            mj.mj_kinematics(self.m, self.d)
            for j, side in enumerate(SIDES):
                sl = slice(6 * j, 6 * j + 6)
                h = self.hands[side]
                enc_rad = revo_to_rad(h.profile, sample["fingers"][sl])
                if commands_norm is not None:
                    cmd_rad = revo_to_rad(h.profile, commands_norm[sl])
                else:
                    cmd_rad = enc_rad.copy()
                h.state["command"][:] = cmd_rad
                self.f[side] = dict(zip(h.profile.active, cmd_rad.tolist()))

    def body(self) -> np.ndarray:
        return self.d.qpos.copy()

    def _body_tf(self, body_id: int) -> np.ndarray:
        tf = np.eye(4)
        tf[:3, 3] = self.d.xpos[body_id]
        tf[:3, :3] = self.d.xmat[body_id].reshape(3, 3)
        return tf

    def records(self) -> dict:
        w = self.walker
        return dict(
            time_s=float(self.d.time),
            com=self.d.subtree_com[w.base].copy(),
            soles=[self._body_tf(i) for i in w.feet],
            base=self._body_tf(w.base),
            shoulders={s: self.d.xpos[w.shoulders[i]].copy() for i, s in enumerate(SIDES)},
            hinges=self.d.qpos[w.q].copy(),
            palms={s: self._body_tf(b) for s, b in self.palms.items()},
            commands={s: h.state["command"].copy() for s, h in self.hands.items()},
        )

    def sense(self) -> dict:
        rec = self.records()
        return dict(
            time_s=float(self.d.time),
            base_T=rec["base"],
            q_rad=self.d.qpos[self.walker.q].copy(),
            dq_rad_s=self.d.qvel[self.walker.v].copy(),
            hands={
                s: dict(
                    fk=rec["palms"][s],
                    wrist_fk=self._body_tf(self.wrists[s]),
                    command_rad=rec["commands"][s].copy(),
                    encoder_rad=self.d.qpos[h.qadr[h.active_rows]].copy(),
                )
                for s, h in self.hands.items()
            },
        )

    def public_state(self) -> dict:
        s = self.sense()
        vis = deepcopy(self.latest) if self.latest is not None else dict(status="unobserved", stale=True)
        task_info = dict(id=self.task, success=False, physical_acceptance=None)
        if self.chair_push is not None:
            s["control_phase"] = self.chair_push.control_phase
            s["kinematic_ready"] = True
            task_info["method_success"] = dict(observed_agent_hand_b74=False)
        return dict(
            time_s=float(self.d.time),
            robot=s,
            vision=vis,
            task=task_info,
        )

    def public(self) -> dict:
        out = self.public_state()
        out["motion_state"] = self.x.motion_binding.state(self)
        return out

    def invalidate(self):
        if self.latest is not None:
            self.latest = dict(self.latest, stale=True)

    # ------------------------------------------------------------------
    # Tool handlers (100% compatible with simulation OneCode tool calls)
    # ------------------------------------------------------------------

    def observe(self, args: dict) -> dict:
        ensure(args == {"mode": "capture"}, "explicit_capture_required")
        res = self.vision_provider(self)
        if res.get("sample") is not None:
            with self.owner.lock:
                self.sync_from_sample(
                    res["sample"],
                    commands_norm=self.engine.last_committed_digits if self.actions else None,
                )
        self.frame = res["frame_id"]
        self.hand_frames = {s: self.frame for s in SIDES}
        self.image = res["image_path"]
        if res.get("approach_dir"):
            self.retained_view = dict(
                frame=self.frame,
                source=Path(res["approach_dir"]),
                actions=self.actions,
                ns=int(round(float(res.get("frame_time_s") or self.d.time) * 1e9)),
            )
        else:
            self.retained_view = None
        self.grasps.clear()
        self.planes.clear()
        for item in self.registrations.values():
            item["pose_source"] = "historical"
        self.registrations.update(deepcopy(res["registrations"]))
        if res.get("last_chair_pose") is not None:
            self.last_registration = np.asarray(res["last_chair_pose"], dtype=float)
        self.latest = deepcopy(res["latest"])
        self.seen.append(
            dict(
                action_count=self.actions,
                frame=self.frame,
                phase=f"view_{len(self.seen):02d}",
                observation=deepcopy(self.latest),
            )
        )
        ans = dict(
            observation_id=self.frame,
            registered=list(res["registrations"].keys()),
            calibration=self.latest.get("calibration", "unknown"),
            targets=deepcopy(self.latest.get("targets") or {}),
            registrations={k: dict(object_id=k, frame_id=self.frame, observation_id=self.frame) for k in res["registrations"]},
        )
        if res.get("raw_answer"):
            # Preserve extra metadata in offline archive replay (e.g. hand_frames/shoulders)
            for extra_k in ("hand_frames", "shoulders", "unregistered", "capture_kinematics"):
                if extra_k in res["raw_answer"]:
                    ans[extra_k] = deepcopy(res["raw_answer"][extra_k])
        return ans

    def grasp_candidates(self, args: dict) -> dict:
        self.x.motion_binding.validate(self, "grasp_candidates", args)
        # In offline replay mode, reuse archived AgentHand candidate geometry when supplied.
        replay_list = self.archived_grasp_replay.get("grasp_candidates")
        if replay_list:
            row = replay_list.pop(0)
            for c in row.get("candidates", []):
                cid = c["candidate_id"]
                self.motion_candidates[cid] = dict(
                    side=c["side"],
                    object_id=c["object_id"],
                    frame=self.frame,
                    poses={k: _pose_from_dict(v) for k, v in c["geometry"].items()},
                    digits={k: np.asarray(v, dtype=float) for k, v in c["digits"].items()},
                    identity=digest(c),
                    public=c,
                )
            return dict(row, frame_id=self.frame, motion_authorized=False)
        return self._generate_field_chair_candidates(args)

    def _run_agenthand_subprocess(self, payload: dict) -> dict:
        """Run AgentHand in an isolated child process to avoid Python GIL stalls on the 50 Hz ref server."""
        import json
        import os
        import subprocess as sp
        import sys
        from .config import SUBPROCESS_PYTHONPATH

        paths = [p for p in sys.path if p]
        for p in SUBPROCESS_PYTHONPATH.split(os.pathsep):
            if p and p not in paths:
                paths.append(p)
        env = dict(
            os.environ,
            PYTHONPATH=os.pathsep.join(paths),
            RSI_SCENE_TRUTH="0",
            CUDA_VISIBLE_DEVICES="",
            OMP_NUM_THREADS="1",
        )
        env.pop("MUJOCO_GL", None)
        proc = sp.run(
            [sys.executable, "-B", "-m", "sim2real.agenthand_worker"],
            input=json.dumps(payload, default=plain, allow_nan=False),
            capture_output=True,
            text=True,
            env=env,
            timeout=60.0,
        )
        if proc.returncode != 0:
            raise RuntimeError(f"agenthand_worker_failed({proc.returncode}): {proc.stderr.strip()[-500:]}")
        return json.loads(proc.stdout)

    def _generate_field_chair_candidates(self, args: dict) -> dict:
        """Invoke simulation-packaged AgentHand (isolated subprocess) on live registered chair_upper pose."""
        seat = self.x.motion_binding.objects(self).get("chair_upper")
        ensure(seat is not None, "need_registered_chair")
        from rsi_agent_hand.common import frame as ah_frame

        seen = self.records()
        payload = dict(
            mode="chair",
            candidates_dir=str(self.out / "candidates"),
            seat=np.asarray(seat, dtype=float).tolist(),
            frame_id=self.frame,
            seen=dict(
                shoulders={s: np.asarray(seen["shoulders"][s], dtype=float).tolist() for s in SIDES},
                palms={s: np.asarray(seen["palms"][s], dtype=float).tolist() for s in SIDES},
                commands={s: np.asarray(seen["commands"][s], dtype=float).tolist() for s in SIDES},
                time_s=float(seen["time_s"]),
            ),
            requests=args["requests"],
        )
        solved = self._run_agenthand_subprocess(payload)
        results, queries = [], []
        for entry in solved["items"]:
            side = entry["side"]
            item = entry["item"]
            response = entry["response"]
            queries.append(dict(side=side, status=response.get("status"), reason=response.get("reason")))
            for c in response.get("candidates", []):
                poses = {ph: seat @ ah_frame(c[ph][-1]) for ph in ("pregrasp", "grasp", "squeeze")}
                fingers = {ph: self.hands[side].profile.vector(c[ph][-1]["joints_rad"]) for ph in poses}
                doc = dict(
                    candidate_id=c["id"],
                    side=side,
                    object_id="chair_upper",
                    instance_id="seat",
                    frame_id=self.frame,
                    generation=item,
                    geometry={k: _dump_pose(v) for k, v in poses.items()},
                    digits={k: np.asarray(v).tolist() for k, v in fingers.items()},
                    preview_status="not_assessed",
                    source="AgentHand",
                    start=c.get("evidence", {}).get("start"),
                )
                results.append(doc)
                self.motion_candidates[c["id"]] = dict(
                    side=side,
                    object_id="chair_upper",
                    frame=self.frame,
                    poses=poses,
                    digits=fingers,
                    identity=digest(doc),
                    public=doc,
                )
        return dict(candidates=results, queries=queries, frame_id=self.frame, motion_authorized=False)

    def generate_grasps(self, args: dict) -> dict:
        replay_list = self.archived_grasp_replay.get("generate_grasps")
        if replay_list:
            row = replay_list.pop(0)
            for c in row.get("candidates", []):
                cid = c["id"]
                self.motion_registered.add(cid)
                self.motion_candidates[cid] = dict(
                    side=c["side"],
                    object_id=row.get("object_id", args.get("object_id")),
                    frame=self.frame,
                    poses={k: _pose_from_dict(c["pose"]) for k in ("pregrasp", "grasp", "squeeze")},
                    digits={
                        k: np.asarray(c.get(k + "_rad", c["grasp_rad"]), dtype=float)
                        for k in ("pregrasp", "grasp", "squeeze")
                    },
                    identity=digest(c),
                    public=c,
                )
            return dict(row, frame_id=self.frame)
        if args.get("source") == "D01":
            return self._generate_field_d01_cup_grasps(args)
        return self._generate_field_generic_grasps(args)

    def _generate_field_d01_cup_grasps(self, args: dict) -> dict:
        """Run package-bundled D01 cup template recipe directly (<1 ms, zero GPU/GIL)."""
        import importlib
        from .config import sha256_file

        obj_id = args["object_id"]
        side = args["side"]
        reg = self.registrations.get(obj_id)
        ensure(reg is not None and reg.get("frame_id") == self.frame, "current_cup_registration_required")
        cand_mod = importlib.import_module(f"{self.x.namespace}.candidates")
        regs_mod = importlib.import_module(f"{self.x.namespace}.registrations")
        dual_mod = importlib.import_module(f"{self.x.namespace}.dual")
        grasp_mod = importlib.import_module(f"{self.x.namespace}.grasp")

        cup_obj = self.base / "vision" / "cup.obj"
        if not cup_obj.is_file():
            from .config import SITE_VISION_DIR
            cup_obj = SITE_VISION_DIR / "door_assets" / "vision" / "cup.obj"
        ensure(cup_obj.is_file(), "missing_cup_cad_mesh")

        reg_copy = deepcopy(reg)
        if not reg_copy.get("profile") and "cup" in self.specs:
            reg_copy["profile"] = deepcopy(self.specs["cup"])
        b = cand_mod.binding(reg_copy, self.planes.get(obj_id), sha256_file(cup_obj), self.frame)
        seen = self.records()
        tpl_path = Path(cand_mod.__file__).with_name("forehand_030.json")
        ensure(tpl_path.is_file(), "missing_d01_forehand_template")
        raw_tpl = tpl_path.read_bytes()
        import json as _json
        from .config import WS_ROOT

        hand_prof_path = WS_ROOT / "data" / "validation" / "compact-grip-20261224" / "deploy" / "allowlist" / "hands" / side / "profile.json"
        if hand_prof_path.is_file():
            hand_spec = _json.loads(hand_prof_path.read_bytes())
            hand_spec.setdefault("profile_sha256", sha256_file(hand_prof_path))
        else:
            hand_spec = dict(side=side, active_joints=list(self.hands[side].profile.active))
        yaw_delta = float(args.get("yaw_delta_deg", 0.0))
        self.heading_offset = yaw_delta
        c, g = cand_mod.make_template(raw_tpl, b, seen["base"], hand_spec, height_delta=0.0, yaw_delta_deg=yaw_delta)
        self.grasps[c["id"]] = c
        target = dual_mod.pose_entry(grasp_mod.pose(g.hand))
        fit = self.arm_advice(side, target, seen)
        prov = regs_mod.provenance(reg)
        entry = dict(
            id=c["id"],
            side=side,
            pose=target,
            arm_fit=fit,
            rank=0,
            contacts=[z["digit"] for z in c.get("contacts", [])],
            registration=prov,
            issues=list(fit.get("flags", [])),
            feasible=not fit.get("flags"),
            pre_rad=list(g.pre),
            grasp_rad=list(g.first),
            squeeze_rad=list(g.squeeze),
            pre_count=4,
        )
        hand_tf = grasp_mod.pose(g.hand)
        poses = {ph: hand_tf.copy() for ph in ("pregrasp", "grasp", "squeeze")}
        fingers = dict(
            pregrasp=np.asarray(g.pre, dtype=float),
            grasp=np.asarray(g.first, dtype=float),
            squeeze=np.asarray(g.squeeze, dtype=float),
        )
        self.motion_registered.add(c["id"])
        self.motion_candidates[c["id"]] = dict(
            side=side,
            object_id=obj_id,
            frame=self.frame,
            poses=poses,
            digits=fingers,
            identity=digest(entry),
            public=entry,
        )
        method = args.get("path", "harness")
        routes = []
        try:
            routes = cand_mod.entry_rows(g, c, method, None, seen["base"])
        except Exception:
            routes = []
        return dict(
            prov,
            found=True,
            candidates=[entry],
            selected=c["id"],
            provider=cand_mod.SOURCE,
            source="D01",
            path=method,
            routes=routes,
            frame_id=self.frame,
            grasp_geometry_digest=g.digest,
            finger_recipe=dict(pre=list(g.pre), grasp=list(g.first), squeeze=list(g.squeeze)),
        )

    def _generate_field_generic_grasps(self, args: dict) -> dict:
        """Universal CAD grasp synthesis via isolated AgentHand subprocess (door, cup, or any `<cad>.obj`)."""
        obj_id = args["object_id"]
        side = args["side"]
        reg = self.registrations.get(obj_id)
        ensure(reg is not None and reg.get("frame_id") == self.frame, f"current_registration_required_{obj_id}")
        obj_pose = np.asarray(reg["world_T_object"], dtype=float)
        cad = str(reg.get("cad") or obj_id)
        from rsi_agent_hand.common import frame as ah_frame
        import importlib

        b74 = importlib.import_module(f"{self.x.namespace}.b74")
        regs_mod = importlib.import_module(f"{self.x.namespace}.registrations")
        palm_geom = importlib.import_module(f"{self.x.namespace}.palm_geometry")

        # Resolve CAD mesh name, regions, and support planes dynamically from registration + specs.
        is_door_bar = cad == "door" and args.get("object_region") == "vertical_handle"
        cad_mesh = "handle" if is_door_bar else cad
        if is_door_bar:
            regions = {
                "vertical_handle": {
                    "name": "vertical_handle",
                    "part": "handle",
                    "region": "vertical",
                    "bounds_object_m": [[-0.0075, -0.0105, -0.011], [0.0075, 0.0105, 0.073]],
                    "axis_object": [0.0, 0.0, 1.0],
                    "approach_object": [1.0, 0.0, 0.0],
                    "opening_m": 0.009,
                    "radius_m": 0.0075,
                    "grip_point_object_m": [0.0, 0.0, 0.031],
                }
            }
            support_planes = [dict(id="panel", normal_object=[-1.0, 0.0, 0.0], offset_m=-0.0165)]
            intent = "pull"
            budget = dict(starts=32, iterations=42, max_candidates=5, timeout_ms=10000)
        else:
            spec = reg.get("profile") or self.specs.get(cad) or dict(cad=cad, bounds=[[-0.04, -0.04, -0.05], [0.04, 0.04, 0.05]])
            regions = deepcopy(reg.get("regions")) if reg.get("regions") else b74.profile_regions(spec)
            support_planes = [self.planes[obj_id]] if obj_id in self.planes else []
            intent = "grasp"
            budget = dict(starts=12, iterations=42, max_candidates=5, timeout_ms=10000)

        if args.get("pull_direction_object") is not None and args.get("object_region") in regions:
            patch = regions[args["object_region"]]
            if "axis_object" in patch:
                axis = palm_geom.unit(patch["axis_object"])
                pull = palm_geom.unit(args["pull_direction_object"])
                patch["approach_object"] = (-palm_geom.unit(pull - axis * (axis @ pull))).tolist()

        seen = self.records()
        prov = regs_mod.provenance(reg)
        asset_dirs = [str(self.base)]
        payload = dict(
            mode="generic",
            cad_mesh=cad_mesh,
            asset_dirs=asset_dirs,
            regions=regions,
            support_planes=support_planes,
            intent=intent,
            budget=budget,
            candidates_dir=str(self.out / "candidates"),
            side=side,
            object_id=obj_id,
            instance_id=reg.get("instance_id", obj_id),
            frame_id=self.frame,
            object_pose=obj_pose.tolist(),
            prov=prov,
            args=args,
            pelvis_yaw=math.atan2(seen["base"][1, 0], seen["base"][0, 0]),
            frame_time_s=float(reg["frame_time_s"]),
            seen=dict(
                shoulders={s: np.asarray(seen["shoulders"][s], dtype=float).tolist() for s in SIDES},
                palms={s: np.asarray(seen["palms"][s], dtype=float).tolist() for s in SIDES},
                commands={s: np.asarray(seen["commands"][s], dtype=float).tolist() for s in SIDES},
            ),
        )
        solved = self._run_agenthand_subprocess(payload)
        req = solved["req"]
        response = solved["response"]
        view = b74.grasp_summary(self, response, req)
        view.update(prov)
        by_id = {c["id"]: c for c in response.get("candidates", [])}
        for doc in view.get("candidates", []):
            advice = self.arm_advice(side, doc["pose"], seen)
            arm_issues = list(advice.get("flags", []))
            doc.update(registration=prov, arm_fit=advice, feasible=not arm_issues, issues=arm_issues)
            raw_c = by_id[doc["id"]]
            poses = {ph: obj_pose @ ah_frame(raw_c[ph][-1]) for ph in ("pregrasp", "grasp", "squeeze")}
            fingers = {ph: self.hands[side].profile.vector(raw_c[ph][-1]["joints_rad"]) for ph in poses}
            self.motion_registered.add(doc["id"])
            self.motion_candidates[doc["id"]] = dict(
                side=side,
                object_id=obj_id,
                frame=self.frame,
                poses=poses,
                digits=fingers,
                identity=digest(doc),
                public=doc,
            )
        view["frame_id"] = self.frame
        return view

    def rigid_hand_path(self, args: dict) -> dict:
        import importlib

        grasp_frame = importlib.import_module(f"{self.x.namespace}.grasp_frame")
        regs_mod = importlib.import_module(f"{self.x.namespace}.registrations")
        data = dict(args)
        obj_id = data.pop("object_id")
        obs_id = data.pop("observation_id", self.frame)
        reg = regs_mod.registration(self, obj_id, obs_id)
        ans = grasp_frame.make_segments(reg["world_T_object"], **data)
        prov = regs_mod.provenance(reg)
        ans.update(prov, measurement_age_s=float(self.d.time) - float(reg["frame_time_s"]))
        for row in ans.get("segments", []):
            row["registration"] = prov
        return ans

    def palm_contact_pose(self, args: dict) -> dict:
        import importlib

        palm_geom = importlib.import_module(f"{self.x.namespace}.palm_geometry")
        request = dict(args)
        side = request.pop("side")
        ensure(side in SIDES, "hand_side")
        measured = self.sense()["hands"][side]
        command = dict(self.f[side])
        j_side = SIDES.index(side)
        upper = float(self._arm_upper[j_side])
        fore = float(self._arm_fore[j_side])
        rec = self.records()
        shoulder = rec["shoulders"][side]
        mount = self.controller.mount[side].copy()
        hand_obj = self.solver.hands[side] if self.solver is not None else NS(profile=self.hands[side].profile)
        patch = palm_geom.locate(hand_obj, command, measured["fk"], **request)
        patch["arm_fit"] = palm_geom.wrist_options(patch, shoulder, mount, upper, fore)
        for item in [patch["arm_fit"]["requested"], *patch["arm_fit"]["alternatives"]]:
            item["posture"] = self.arm_advice(side, item["pose"], rec)
        return patch

    def register_support_surface(self, args: dict) -> dict:
        replay_list = self.archived_grasp_replay.get("register_support_surface")
        if replay_list:
            row = replay_list.pop(0)
            obj_id = args.get("object_id")
            if obj_id and isinstance(row.get("patch"), dict):
                self.planes[obj_id] = deepcopy(row["patch"])
            return dict(row, frame_id=self.frame)
        obj_id = args.get("object_id")
        reg = self.registrations.get(obj_id) if obj_id else None
        if reg is None:
            return dict(found=False, object_id=obj_id, frame_id=self.frame, issue="object_not_registered")
        T = np.asarray(reg["world_T_object"], dtype=float)
        bounds = (reg.get("profile") or self.specs.get(reg.get("cad", ""), {})).get("bounds")
        base_z_local = float(bounds[0][2]) if bounds else -0.05
        patch = dict(
            id=f"visible_surface_{self.frame}",
            normal_object=[0.0, 0.0, 1.0],
            offset_m=base_z_local,
            bounds_object_m=[[-0.25, -0.25, base_z_local - 0.01], [0.25, 0.25, base_z_local + 0.01]],
            root_world_m=(T @ np.array([0.0, 0.0, base_z_local, 1.0]))[:3].tolist(),
        )
        self.planes[obj_id] = patch
        return dict(
            object_id=obj_id,
            instance_id=reg.get("instance_id", obj_id),
            observation_id=self.frame,
            frame_id=self.frame,
            frame_time_s=float(reg.get("frame_time_s", self.d.time)),
            depth_time_s=float(reg.get("depth_time_s", self.d.time)),
            pose_source=reg.get("pose_source", "current"),
            source=reg.get("source", "sam3_wapr_rgbd"),
            calibration=reg.get("calibration", "unknown"),
            found=True,
            patch=patch,
            issue=None,
        )

    def locate_or_select_object(self, skill: str, args: dict) -> dict:
        replay_list = self.archived_grasp_replay.get(skill)
        if replay_list:
            row = replay_list.pop(0)
            obs_reg = ((row.get("observation") or {}).get("vision") or {}).get("registered")
            if isinstance(obs_reg, dict):
                for k, v in obs_reg.items():
                    if isinstance(v, dict):
                        self.registrations[k] = deepcopy(v)
            return dict(row, frame_id=self.frame)
        obj_id = args.get("object_id")
        reg = self.registrations.get(obj_id) if obj_id else None
        found = reg is not None and reg.get("frame_id") == self.frame
        if skill == "select_visible_instance":
            return dict(
                observation_id=self.frame,
                frame_id=self.frame,
                new_exposures=0,
                instance_index=int(args.get("instance_index", 0)),
                object_id=obj_id,
                localized=found,
                selection=dict(
                    registered=obj_id if found else None,
                    source=reg.get("source") if found else None,
                    calibration=reg.get("calibration") if found else "unknown",
                ),
            )
        proposals = []
        if found:
            proposals.append(
                dict(
                    key=f"{obj_id}_0",
                    index=0,
                    score=float(reg.get("fit_score") or 1.0),
                    semantic_found=True,
                    fit_valid=True,
                    eligible=True,
                    motion_authorized=False,
                )
            )
        return dict(
            object_id=obj_id,
            observation_id=self.frame,
            frame_id=self.frame,
            localized=found,
            registered=list(self.registrations.keys()),
            proposals=proposals,
            mask_count=len(proposals),
            too_many=False,
        )

    def _build_purefive_state(self) -> dict:
        """Build the exact README.zh-CN.md §3 trusted binding dict for `purefive.compile_move`."""
        ensure(self.engine.live is not None, "uninitialized_native_anchor")
        five, mounts, _ = self.walker.measured()
        self.walker.mounts = mounts
        palms = {s: self._body_tf(self.palms[s]) for s in SIDES}
        # Strictly verify policy marker != palm base and palm_T_marker == inv(world_T_palm) @ world_T_marker.
        verify_palm_marker_frames(self.walker, palms, mounts, five)

        objs = self.x.motion_binding.objects(self)
        snap = dict(
            anchor=self.engine.live.last.copy(),
            measured=five.copy(),
            mounts={s: np.asarray(mounts[s], dtype=float).copy() for s in SIDES},
            base=self._body_tf(self.walker.base),
            palms={s: palms[s].copy() for s in SIDES},
            fingers={s: self.hands[s].profile.vector(self.f[s]) for s in SIDES},
            limits={
                s: [
                    np.asarray(self.hands[s].profile.lower, dtype=float).copy(),
                    np.asarray(self.hands[s].profile.upper, dtype=float).copy(),
                ]
                for s in SIDES
            },
            objects={k: np.asarray(v, dtype=float).copy() for k, v in objs.items()},
        )
        if self.engine.last_committed_prompt_hands:
            snap["prior_prompt"] = deepcopy(self.engine.last_committed_prompt_hands)

        cands = {}
        for cid, entry in self.motion_candidates.items():
            cands[cid] = dict(
                side=entry["side"],
                object_id=entry["object_id"],
                frame=entry["frame"],
                poses={k: np.asarray(v, dtype=float).copy() for k, v in entry["poses"].items()},
                digits={k: np.asarray(v, dtype=float).copy() for k, v in entry["digits"].items()},
            )

        return dict(
            state_id=self.x.motion_binding.state_id(self),
            frame_id=self.frame,
            floor_m=float(self.engine.live.floor),
            stale=bool((self.latest or {}).get("stale", False)),
            snapshot=snap,
            candidates=cands,
            pairs=deepcopy(self.motion_pairs),
            holds=deepcopy(self.motion_holds),
        )

    def _prepare_purefive_args(self, args: dict) -> tuple[dict, list[str]]:
        """Keep `onecode-pure-five/1` requests untouched; strip deprecated feedback keys on legacy OneCodes."""
        out = deepcopy(args)
        stripped: list[str] = []
        if self.strict_purefive:
            return out, stripped
        hands = out.get("hands")
        if isinstance(hands, dict):
            for side in SIDES:
                role = hands.get(side)
                if not isinstance(role, dict):
                    continue
                if role.get("tracking") == "fk":
                    role["tracking"] = "native"
                    stripped.append(f"hands.{side}.tracking=fk->native")
                if "fk_start_s" in role:
                    role.pop("fk_start_s")
                    stripped.append(f"hands.{side}.fk_start_s")
        feet = out.get("feet")
        if isinstance(feet, dict) and "landing_blend_s" in feet:
            feet.pop("landing_blend_s")
            stripped.append("feet.landing_blend_s")
        if stripped:
            print(
                f"sim2real purefive legacy-compat ({out.get('id')}): stripped {', '.join(stripped)}",
                file=sys.stderr,
                flush=True,
            )
        return out, stripped

    def _sample_palms_fk(self, sample: dict) -> np.ndarray:
        """Compute measured left/right palm FK (2, 4, 4) from one readback sample on private MjData."""
        import mujoco as mj

        d = self._metric_data
        w = self.walker
        d.qpos[:3] = sample["root"]
        q_wxyz = np.asarray(sample["imu"][:4], dtype=float)
        d.qpos[3:7] = q_wxyz / max(float(np.linalg.norm(q_wxyz)), 1e-8)
        d.qpos[w.q] = sample["q"]
        mj.mj_kinematics(self.m, d)
        out = np.zeros((2, 4, 4), dtype=float)
        for j, side in enumerate(SIDES):
            bid = self.palms[side]
            out[j, :3, :3] = d.xmat[bid].reshape(3, 3)
            out[j, :3, 3] = d.xpos[bid]
            out[j, 3, 3] = 1.0
        return out

    def _measured_segments(self, line, readbacks: list[dict]) -> list[dict]:
        """Compute per-segment arrival errors vs physical goals (source/support51/motion_direct.py)."""
        if not readbacks:
            return []
        palms_trace = np.stack([self._sample_palms_fk(rb["sample"]) for rb in readbacks], axis=0)
        actual = len(readbacks)
        arrivals: list[dict] = []
        for number, (offset, ticks, extra, row, *_) in enumerate(line.knots, 1):
            end_i = offset + ticks + extra
            if actual < end_i:
                break
            seg_palms = palms_trace[offset:end_i]
            last_rb = readbacks[end_i - 1]
            seg_out: dict = dict(segment=number, label=row["label"])
            for j, side in enumerate(SIDES):
                goal = np.asarray(line.goals[number][side], dtype=float)
                actual_s = seg_palms[:, j]
                xyz = goal[:3, 3] - actual_s[:, :3, 3]
                turns = Rotation.from_matrix(goal[:3, :3] @ actual_s[:, :3, :3].transpose(0, 2, 1))
                angles = turns.magnitude()
                tail = min(len(angles), 5)
                prof = self.hands[side].profile
                sl = slice(6 * j, 6 * j + 6)
                enc_rad = revo_to_rad(prof, last_rb["sample"]["fingers"][sl])
                gap = line.digits[end_i, j] - enc_rad
                seg_out[side] = dict(
                    target_minus_fk_mm=(xyz[-1] * 1000.0).round(2).tolist(),
                    final_mm=round(float(np.linalg.norm(xyz[-1])) * 1000.0, 2),
                    final_deg=round(float(np.degrees(angles[-1])), 2),
                    target_minus_fk_rotvec=turns[-1].as_rotvec().round(5).tolist(),
                    closing_window=dict(
                        ticks=tail,
                        max_mm=round(float(1000.0 * np.linalg.norm(xyz[-tail:], axis=1).max()), 2),
                        max_deg=round(float(np.degrees(angles[-tail:].max())), 2),
                    ),
                    finger_residual_rad=gap.round(4).tolist(),
                    contact="unverified",
                )
            arrivals.append(seg_out)
        return arrivals

    def inspect_motion(self, args: dict) -> dict:
        """Read-only geometric preview compiled directly through `purefive.compile_move`."""
        live_sample = self.owner.query_current()
        with self.owner.lock:
            self.sync_from_sample(live_sample, commands_norm=self.engine.last_committed_digits if self.actions else None)
            pf_state = self._build_purefive_state()
            pf_args, _ = self._prepare_purefive_args(args)
            plan = compile_move(pf_args, pf_state)
            line = plan._line
            self.motion_optional_calls += 1
            delta = np.linalg.norm(np.diff(line.arr[:, :, :3, 3], axis=0), axis=2)
            inclination = np.degrees(np.arccos(np.clip(line.arr[:, 0, 2, 2], -1.0, 1.0)))
            stance = None
            if line.options:
                estimate = pf_support.read_policy_input(self.walker)
                com = estimate["com"][None, :2]
                base = pf_support.reserve(estimate["soles"], com)
                if base is not None:
                    proposals = []
                    for q, delta_xy in enumerate(line.landing_changes(estimate["feet"])):
                        feet = [x + np.r_[dx, 0.0] for x, dx in zip(estimate["soles"], delta_xy)]
                        out = pf_support.reserve(feet, com)
                        if out is not None:
                            proposals.append(
                                dict(
                                    index=q,
                                    order=line.orders[q],
                                    margin_mm=out[0] * 1000.0,
                                    from_measured_xy_m=delta_xy.tolist(),
                                    gain_mm=(out[0] - base[0]) * 1000.0,
                                )
                            )
                    stance = dict(
                        source="static_robot_fk_at_request",
                        margin_mm=base[0] * 1000.0,
                        nearest_edge_base=(estimate["basis"].T @ base[1]).tolist(),
                        inclination_deg=estimate["tilt"],
                        options=proposals,
                        note="constant COM projection only, no dynamic or contact assessment",
                    )
        return dict(
            preview=dict(
                kind="cartesian_geometry",
                ticks=line.N,
                marker_max_delta_m=delta.max(0).tolist(),
                end_targets=line.arr[-1].tolist(),
                limits="not_assessed",
                contact="not_assessed",
                nominal_chest_peak_deg=float(inclination.max()),
                nominal_chest_end_deg=float(inclination[-1]),
                stance_geometry=stance,
                support="not_assessed",
                joint_path="not_assessed",
                motion_authorized=False,
            )
        )

    def move_bimanual(self, args: dict) -> dict:
        """Compile via vendored `purefive.compile_move` and stream through `sim2real-owner`."""
        live_sample = self.owner.query_current()
        with self.owner.lock:
            self.sync_from_sample(live_sample, commands_norm=self.engine.last_committed_digits if self.actions else None)
            pf_state = self._build_purefive_state()
            pf_args, stripped_legacy = self._prepare_purefive_args(args)
            plan = compile_move(pf_args, pf_state)
            line = plan._line

            before = self.sense()
            start_committed = int(self.owner.committed_ticks)
            has_steps = bool(line.feet.get("mode") != "fixed" or line.swinging or line.options)
            token = self.owner.next_token()
            self.engine.begin_pure_move(token, plan)
        try:
            readbacks = self.owner.execute_motion(
                token=token,
                max_ticks=plan.frames,
                has_steps=has_steps,
                has_fingers=True,
                engine=self.engine,
                on_tick=self._on_committed_tick,
            )
        finally:
            with self.owner.lock:
                final_plan = self.engine.active_plan or plan
                options = list(self.engine.active_options)
                steps = list(self.engine.active_steps)
                goal_digests = [d.hex() for d in self.engine.active_goal_digests]
                self.engine.end_motion()

        line = final_plan._line
        with self.owner.lock:
            if readbacks:
                self.sync_from_sample(readbacks[-1]["sample"], commands_norm=readbacks[-1]["commands"])

        actual = len(readbacks)
        self.actions += actual
        self.command_count += actual
        if steps:
            self.step_count += 1
        self.invalidate()
        self.frame_lock = None
        after = self.sense()
        self.controller.solved = self.body()
        self.controller.goal = {s: np.array(h["fk"]) for s, h in after["hands"].items()}

        arrivals = self._measured_segments(line, readbacks)
        done_segments = 0
        for number, (offset, ticks, extra, row, *_) in enumerate(line.knots, 1):
            if actual >= offset + ticks + extra:
                done_segments = number
                selected = {}
                for s in SIDES:
                    g = row.get(s) or {}
                    role = line.strategy[s]
                    if g and role.get("object_id") and role["mode"] == "move":
                        self.motion_watch[s] = role["object_id"]
                    if "candidate" in g and g["candidate"] in line.candidates:
                        c = line.candidates[g["candidate"]]
                        selected[s] = g["candidate"]
                        if g.get("stage") in ("grasp", "squeeze") and (g.get("finger_stage") or "joints_rad" in g):
                            self.motion_watch[s] = c["object_id"]
                            self.executed.add((s, c["object_id"]))
                self.events.append(
                    dict(
                        type="motion",
                        time=float(self.d.time),
                        candidates=selected,
                        phase=row["label"],
                        hand_goals=deepcopy(line.goals[number]),
                        reference=dict(label=row["label"], seconds=row["seconds"], source=PUREFIVE_MOTION_VERSION),
                    )
                )

        if actual > 0:
            self.x.motion_binding.revoke(self)

        motion_doc = dict(
            schema=PUREFIVE_MOTION_VERSION,
            translation=PUREFIVE_PROTOCOL,
            id=args["id"],
            ticks=actual,
            planned_ticks=line.N,
            active_first=start_committed + 1 if actual else None,
            active_last=start_committed + actual if actual else None,
            simultaneous=True,
            step_mode=line.feet["mode"],
            selected=line.chosen,
            step_ticks=steps,
            pair_id=args.get("pair_id"),
            declared_hand_modes={s: line.strategy[s]["mode"] for s in SIDES},
            swing_order=list(line.swinging),
            landing_transition=None,
            support_reference=[s for s in SIDES if s not in line.swinging],
            region_relation={
                s: ("follows_support" if line.priority.index("feet") < line.priority.index(s) else "independent")
                for s in SIDES
                if line.strategy[s]["mode"] == "region"
            },
            entry_reference={
                s: dict(source="last_accepted_first_lookahead", ticks=length, marker=T.tolist())
                for s, (T, length) in getattr(line, "joins", {}).items()
            },
            decision=options[-1] if options else None,
            decisions=len(options),
            candidate_ids={k: sorted(v) for k, v in getattr(line, "involved", {}).items()},
            actual_hand_delta_m={
                s: (np.array(after["hands"][s]["fk"])[:3, 3] - np.array(before["hands"][s]["fk"])[:3, 3]).tolist()
                for s in SIDES
            },
            physical_goals_separate=hasattr(line, "reference_palms"),
            reference_revisions=int(line.feet["mode"] == "adaptive" and line.chosen is not None),
            stripped_legacy_fields=stripped_legacy,
            preflight="not_required",
            timing_authority="one_agent_timeline",
            native_hz=50,
            priority=line.priority,
            force_feedback=False,
        )
        # Persist per-motion purefive diagnostic receipt (arrival errors + prompt SHA256s).
        try:
            rec_path = self.out / f"purefive_motion_{len(self.commands) + 1:04d}.json"
            rec_path.write_text(
                json.dumps(
                    dict(
                        motion=motion_doc,
                        measured_segments=arrivals,
                        goal_digest_count=len(goal_digests),
                        first_goal_sha256=goal_digests[0] if goal_digests else None,
                        last_goal_sha256=goal_digests[-1] if goal_digests else None,
                    ),
                    default=plain,
                    ensure_ascii=False,
                    indent=2,
                )
                + "\n"
            )
        except OSError:
            pass

        return dict(
            execution_status="completed",
            obstruction=None,
            action_completed=actual == line.N,
            completed_segments=done_segments,
            tracking=dict(stalled=False),
            motion=motion_doc,
            measured_segments=arrivals,
            confirmed_ticks=actual,
            physical_acceptance=None,
        )

    def _on_committed_tick(self, step_index: int, sample: dict, commands_norm: np.ndarray):
        return None

    def interact(self, pkt: dict) -> dict:
        """Exact simulation remote.interact(s, pkt) RPC semantics on real hardware."""
        if self.chair_push is not None:
            return self._interact_chair_push(pkt)
        bridge = self.x.motion_bridge
        binding = self.x.motion_binding
        stamp = bridge.stamp(self)
        skill = pkt["command"]
        args = pkt.get("args", {})
        begin = float(self.d.time)
        before_actions = self.actions
        img = None
        try:
            if self.stopped or self.complete:
                raise ValueError("episode_end")
            if skill == "observe":
                answer = self.observe(args)
                if self.image is not None and Path(self.image).is_file():
                    img = base64.b64encode(Path(self.image).read_bytes()).decode()
            elif skill == "grasp_candidates":
                answer = self.grasp_candidates(args)
            elif skill == "generate_grasps":
                answer = self.generate_grasps(args)
            elif skill == "pair_hands":
                binding.validate(self, "pair_hands", args)
                answer = binding.pair(self, args)
            elif skill in ("inspect_motion", "preview_bimanual"):
                answer = self.inspect_motion(args)
            elif skill == "move_bimanual":
                answer = self.move_bimanual(args)
            elif skill == "rigid_hand_path":
                answer = self.rigid_hand_path(args)
            elif skill == "palm_contact_pose":
                answer = self.palm_contact_pose(args)
            elif skill == "register_support_surface":
                answer = self.register_support_surface(args)
            elif skill in ("locate_visible_object", "select_visible_instance"):
                answer = self.locate_or_select_object(skill, args)
            elif skill == "evaluate_grip":
                binding.validate(self, "evaluate_grip", args)
                # Real hardware has no independent contact judge — stay strictly honest!
                answer = dict(
                    assessment_complete=True,
                    task_reached=False,
                    evaluated=True,
                    independent_contact_proven=False,
                    physical_acceptance=None,
                    note="Real hardware holds final grip; independent physical acceptance is unknown.",
                )
            elif skill == "observe_free_leaf":
                # Passive hold observation without moving motors; honest unknown acceptance.
                seconds = float(args.get("seconds", 1.1))
                self.owner.passive_hold(seconds)
                live_s = self.owner.query_current()
                self.sync_from_sample(live_s, commands_norm=self.engine.last_committed_digits)
                self.door_stage = "evaluated"
                self.complete = True
                answer = dict(
                    seconds=seconds,
                    independent_door_judge=None,
                    physical_acceptance=None,
                )
            elif skill == "hold":
                seconds = float(args.get("seconds", 0.5))
                self.owner.passive_hold(seconds)
                live_s = self.owner.query_current()
                self.sync_from_sample(live_s, commands_norm=self.engine.last_committed_digits)
                answer = dict(seconds=seconds, physical_acceptance=None)
            else:
                raise ValueError("unsupported_tool_" + skill)
            result = dict(answer, status="completed", completed=True)
        except (ValueError, KeyError, TypeError, IndexError, ArithmeticError, ValidationError) as exc:
            result = dict(
                status="declined",
                declined=True,
                completed=True,
                reason=f"{type(exc).__name__}: {str(exc)[:220]}",
            )
        except RuntimeError as exc:
            self.stopped = f"{type(exc).__name__}: {str(exc)[:180]}"
            result = dict(status="control_stop", error=self.stopped, completed=False)

        result.setdefault("completed", False)
        result.update(
            simulation_s=float(self.d.time) - begin,
            physics_advanced=float(self.d.time) > begin,
            physical_state_changed=self.actions > before_actions,
            elapsed_s=float(self.d.time) - begin,
            observation=self.public_state(),
        )
        bridge.receipt(self, skill, stamp, result)
        self.commands.append(dict(skill=skill, args=args, output=result, start_s=begin, end_s=float(self.d.time)))
        return dict(kind="reply", seq=len(self.commands), rgb=img, result=result)

    def _interact_chair_push(self, pkt: dict) -> dict:
        """Exact C0020 (`chair_push`) RPC envelope validated by 01_task.py::issue()."""
        skill = pkt["command"]
        args = pkt.get("args", {})
        begin = float(self.d.time)
        before_actions = self.actions
        img = None
        try:
            if self.stopped or self.complete:
                raise ValueError("episode_end")
            answer = self.chair_push.handle(skill, args)
            if skill == "observe" and self.image is not None and Path(self.image).is_file():
                img = base64.b64encode(Path(self.image).read_bytes()).decode()
            result = dict(answer, status="completed", completed=True)
        except (ValueError, KeyError, TypeError, IndexError, ArithmeticError, ValidationError) as exc:
            result = dict(
                status="declined",
                declined=True,
                completed=True,
                reason=f"{type(exc).__name__}: {str(exc)[:220]}",
                dispatch="none",
                execution_status="not_started",
                tracking=dict(stalled=False),
                obstruction=None,
                outcome={},
            )
        except RuntimeError as exc:
            self.stopped = f"{type(exc).__name__}: {str(exc)[:180]}"
            result = dict(status="control_stop", error=self.stopped, completed=False)

        result.setdefault("completed", False)
        result.update(
            simulation_s=float(self.d.time) - begin,
            physics_advanced=float(self.d.time) > begin,
            physical_state_changed=self.actions > before_actions,
            elapsed_s=float(self.d.time) - begin,
            observation=self.public_state(),
        )
        self.commands.append(dict(skill=skill, args=args, output=result, start_s=begin, end_s=float(self.d.time)))
        return dict(kind="reply", seq=len(self.commands), rgb=img, result=result)


def _pose_from_dict(row: dict) -> np.ndarray:
    tf = np.eye(4)
    tf[:3, :3] = Rotation.from_quat(row["xyzw"]).as_matrix()
    tf[:3, 3] = row["xyz"]
    return tf


def _dump_pose(tf: np.ndarray) -> dict:
    return dict(xyz=tf[:3, 3].tolist(), xyzw=Rotation.from_matrix(tf[:3, :3]).as_quat().tolist())
