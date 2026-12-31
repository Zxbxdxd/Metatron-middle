"""Offline verification suite for adapter-sim2real (zero hardware / zero GPU).

Tests:
  1. Native binary contract (sim2real-owner symbols, libraries, site hand mount).
  2. Exact 10,979-byte prompt parity against sealed simulation receipts
     (D0449 chair grip + D0454 door opening, covering R1 Direct Pose & FK11).
  3. Full two-process end-to-end OneCode execution (host_runner <-> FieldPlant
     <-> ConversionEngine <-> MockOwnerClient over real Unix SOCK_SEQPACKET).
"""
from __future__ import annotations

import argparse
from copy import deepcopy
import json
import os
from pathlib import Path
import subprocess as sp
import sys
import tempfile
from types import SimpleNamespace as NS
import numpy as np
from scipy.spatial.transform import Rotation

from sim2real.config import (
    ADAPTER_ROOT,
    AHEAD,
    ALIGNED_OBS_BYTES,
    ANCHOR_BYTES,
    DT,
    FLAG_ALIGNED_OBS,
    FLAG_GAIT,
    FLAG_TRACKING,
    HANDS_BYTES,
    HEAD,
    HOLD,
    MOTION,
    NATIVE_OWNER,
    PROMPT_BYTES,
    PUREFIVE_DIR,
    PUREFIVE_EXPORT_ROOT,
    REF_PACKET_BYTES,
    SIDES,
    SIM2REAL_DIR,
    SIM_EXPORT_ROOT,
    SLOTS,
    WS_ROOT,
    apply_site_hand_mount,
    decode_aligned_obs,
    decode_feedback_req,
    encode_aligned_obs,
    encode_feedback_req,
    ensure,
    plain,
    rad_to_revo,
    revo_to_rad,
    sha256_file,
)
from sim2real.native_bridge import MockOwnerClient, verify_native_binary


def _validate_cpp_reference_invariants(prompt_bytes: bytes, packer, gait: bool):
    """Mirror every C++ assertion in native/sim2real_reference.hpp::apply()."""
    ensure(len(prompt_bytes) == PROMPT_BYTES, "cpp_prompt_size")
    off = 0
    tensors = {}
    for key in packer.prompt_keys:
        arr = packer.inputs[key]
        nb = arr.nbytes
        buf = np.frombuffer(prompt_bytes, dtype=arr.dtype, count=arr.size, offset=off).reshape(arr.shape)
        if arr.dtype == np.bool_:
            ensure(np.all((buf == 0) | (buf == 1)), "cpp_mask_bit_" + key)
        else:
            ensure(np.isfinite(buf).all(), "cpp_prompt_nan_" + key)
        tensors[key] = buf
        off += nb
    ensure(off == PROMPT_BYTES, "cpp_task_layout")
    for i in range(5):
        dt = float(0.02 * AHEAD[i])
        ensure(abs(float(tensors["masked_mimic_time_offsets"][0, i]) - dt) < 1e-6, "cpp_window_clock")
        ensure(bool(tensors["masked_mimic_target_poses_masks"][0, i]), "cpp_target_poses_mask")
        # R1 (!gait): all 10 global bits must be 1; FK11 gait: ankle rot bits (k=3,5) may be 0 for 2-hand push (five_point.py).
        for k in range(10):
            if not gait or k not in (3, 5):
                ensure(bool(tensors["masked_mimic_target_bodies_masks"][0, 10 * i + k]), "cpp_global_target")
        if gait:
            continue
        ensure(bool(tensors["masked_mimic_velocity_command_mask"][0, 0]), "cpp_r1_vel_mask")
        ensure(float(tensors["masked_mimic_average_velocity"][0, 0]) == 0.0 and float(tensors["masked_mimic_average_velocity"][0, 1]) == 0.0, "cpp_r1_vel_zero")
        ensure(bool(tensors["masked_mimic_anchor_rotation_mask"][0, i, 0]) and not bool(tensors["masked_mimic_anchor_rotation_mask"][0, i, 1]), "cpp_r1_anchor_rot")
        ensure(bool(tensors["masked_mimic_anchor_translation_mask"][0, i, 0]) and bool(tensors["masked_mimic_anchor_translation_mask"][0, i, 1]), "cpp_r1_anchor_trans")
        ensure(bool(tensors["masked_mimic_style_frame_masks"][0, i]), "cpp_r1_style_frame")
        ensure(bool(tensors["masked_mimic_local_target_poses_masks"][0, i]), "cpp_r1_local_pose")
        ensure(abs(float(tensors["masked_mimic_local_time_offsets"][0, i]) - dt) < 1e-6, "cpp_r1_local_clock")
        for k in range(11):
            ensure(bool(tensors["masked_mimic_style_condition_masks"][0, i, k]) == (k < 6 or k == 10), "cpp_r1_style_cond")
        ensure(bool(np.all(tensors["masked_mimic_local_target_bodies_masks"][0, 10 * i : 10 * i + 10])), "cpp_r1_local_target")
    if not gait:
        ensure(np.array_equal(tensors["masked_mimic_local_ref_pos"], tensors["masked_mimic_ref_pos"]), "cpp_r1_pos_eq")
        ensure(np.array_equal(tensors["masked_mimic_local_ref_rot"], tensors["masked_mimic_ref_rot"]), "cpp_r1_rot_eq")
    return tensors


def _extract_zip_receipt(zip_path: Path, dest: Path, prefix: str = "development/job/receipt/") -> Path:
    import zipfile

    with zipfile.ZipFile(zip_path) as zf:
        for name in zf.namelist():
            if not name.startswith(prefix) or name.endswith("/"):
                continue
            rel = name[len(prefix) :]
            if rel.startswith(("frames/", "candidates/")):
                continue
            out = dest / rel
            out.parent.mkdir(parents=True, exist_ok=True)
            out.write_bytes(zf.read(name))
    return dest


def _strip_legacy_args(args: dict) -> dict:
    out = deepcopy(args)
    for side in SIDES:
        role = (out.get("hands") or {}).get(side)
        if isinstance(role, dict):
            if role.get("tracking") == "fk":
                role["tracking"] = "native"
            role.pop("fk_start_s", None)
    if isinstance(out.get("feet"), dict):
        out["feet"].pop("landing_blend_s", None)
    return out


def _run_purefive_594_and_onnx_parity() -> dict:
    """Official RSI3-PureFive-Deploy-20261230 verification THROUGH adapter-sim2real wire & engine.

    Verifies:
      1. All 62 vendored `adapter-sim2real/purefive/` files match `SHA256SUMS` bit-for-bit.
      2. All 594 R1 ticks (request-30: 208 + request-46: 386 with `reference_palm`) streamed through
         `ConversionEngine.propose()` + 10,979B C++ wire packet match `expected-{30,46}.npz` SHA-256
         bit-for-bit, with zero `FLAG_TRACKING`, exact 5-point markers/rotations, and Revo2 roundtrip.
      3. State-substitution invariance (`noisy_dof_pos += 0.03`), stale `state_id`, and `tracking='fk'` rejection.
      4. `ObservationHistory` 2,227 commits + 4 skipped holds + 3x19 state parity.
      5. 37-input Metatron S0 ONNX CPU inference on the EXACT 18 prompt tensors unpacked from our
         10,979-byte C++ wire packet + 19 recorded obs tensors (`max |dq_target| == 0.0 rad`).
      6. FK11 D0445 recorded window + synthetic adaptive stepping + copy-on-commit dropped-tick retry.
      7. Rigid palm-vs-policy-marker coordinate identity (`world_T_marker == world_T_wrist @ +0.120x`,
         `palm_T_marker == inv(world_T_palm) @ world_T_marker`) under BOTH sim default & real site mount.
    """
    import mujoco as mj
    import onnxruntime as ort
    from jsonschema import ValidationError
    from purefive import Window, compile_move, encode_window, merge_inputs, prompt_signature, schema as pf_schema
    from purefive.history import ObservationHistory
    from sim2real.field_plant import FieldPlant
    from sim2real.package_loader import load_worker_context
    from sim2real.prompt_engine import ConversionEngine, verify_palm_marker_frames

    # 1. Verify vendored purefive files against upstream SHA256SUMS.
    manifest = PUREFIVE_EXPORT_ROOT / "SHA256SUMS"
    ensure(manifest.is_file(), f"missing_purefive_manifest_{manifest}")
    vendored_count = 0
    for line in manifest.read_text().splitlines():
        digest_hex, rel = line.split("  ", 1)
        if not rel.startswith("purefive/"):
            continue
        p = ADAPTER_ROOT / rel
        ensure(p.is_file() and sha256_file(p) == digest_hex, f"vendored_purefive_mismatch_{rel}")
        vendored_count += 1
    ensure(vendored_count >= 60, f"unexpected_vendored_count_{vendored_count}")

    fix = PUREFIVE_EXPORT_ROOT / "example"
    read_ex = lambda name: json.loads((fix / name).read_text(encoding="utf-8"))
    load_ex = lambda name: dict(np.load(fix / name, allow_pickle=False))

    # Build ConversionEngine on real G1 MuJoCo model + Revo2 HandControllers.
    x, m, _ = load_worker_context("D12")
    from rsi_revo2.control import HandController

    d = mj.MjData(m)
    layout = x.native_plant.BodyLayout(m, d)
    cfg = FieldPlant._load_robot37_cfg(NS(x=x))
    w = x.compact_approach.ConfinedApproach(m, layout, runtime=(None, cfg))
    hand_profiles = FieldPlant._load_hand_profiles(NS(x=x))
    hands = {s: HandController(m, hand_profiles[s], prefix=f"robot_1/revo2_{s}/") for s in SIDES}
    engine = ConversionEngine(x, w, hands, level_initial_torso=False, observer_arms=False)
    engine.warm()

    # 7. Palm-vs-policy-marker rigid frame audit under BOTH sim default mount AND real site mount.
    w.sense(d.qpos, d.qvel, 0.0)
    five_sim, mounts_sim, _ = w.measured()
    palms_sim = {}
    for side in SIDES:
        bid = m.body(f"robot_1/revo2_{side}/{side}_hand_base_link").id
        tf = np.eye(4)
        tf[:3, :3] = w.data.xmat[bid].reshape(3, 3)
        tf[:3, 3] = w.data.xpos[bid]
        palms_sim[side] = tf
    verify_palm_marker_frames(w, palms_sim, mounts_sim, five_sim)

    from portable import model as load_sim_model

    m_site = load_sim_model(x)
    site_mount = apply_site_hand_mount(m_site)
    d_site = mj.MjData(m_site)
    mj.mj_kinematics(m_site, d_site)
    w_site = x.compact_approach.ConfinedApproach(m_site, x.native_plant.BodyLayout(m_site, d_site), runtime=(None, cfg))
    w_site.sense(d_site.qpos, d_site.qvel, 0.0)
    five_site, mounts_site, _ = w_site.measured()
    palms_site = {}
    for side in SIDES:
        bid = m_site.body(f"robot_1/revo2_{side}/{side}_hand_base_link").id
        tf = np.eye(4)
        tf[:3, :3] = w_site.data.xmat[bid].reshape(3, 3)
        tf[:3, 3] = w_site.data.xpos[bid]
        palms_site[side] = tf
    verify_palm_marker_frames(w_site, palms_site, mounts_site, five_site)

    # 2. Stream all 594 ticks (request-30: 208 + request-46: 386) through ConversionEngine + wire packet!
    def _dummy_sample(seq_id: int, mapped_ns: int) -> dict:
        return dict(
            seq=seq_id,
            mapped=mapped_ns,
            pose=mapped_ns,
            pose_ns=mapped_ns,
            q=np.zeros(29, dtype=float),
            dq=np.zeros(29, dtype=float),
            imu=np.array([1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
            root=np.array([0.0, 0.0, 0.78]),
            velocity=np.zeros(3, dtype=float),
            fingers=np.zeros(12, dtype=float),
            rates=np.zeros(12, dtype=float),
        )

    wire_samples = {}
    seq_id = 1
    t_ns = 100_000_000_000
    engine.propose(_dummy_sample(seq_id, t_ns), 0, HOLD, 0, 0)
    engine.sync_ack(seq_id)
    max_finger_rt_err = 0.0

    for req_id, expected_n in ((30, 208), (46, 386)):
        req, state = read_ex(f"request-{req_id}.json"), read_ex(f"state-{req_id}.json")
        plan = compile_move(req, state)
        ensure(plan.frames == expected_n, f"purefive_frames_{req_id}")
        recorded = load_ex(f"expected-{req_id}.npz")
        ensure(not recorded["bias"].any() and not recorded["active_feedback"].any(), "source_has_runtime_comp")

        # Anchor engine.live to state.snapshot.anchor so step==0 origin discontinuity guard passes cleanly.
        engine.live.last = np.asarray(state["snapshot"]["anchor"], dtype=float).copy()
        engine.live.floor = float(state["floor_m"])
        tok = 700 + req_id
        engine.begin_pure_move(tok, plan)
        for step in range(expected_n):
            i = step + 1
            seq_id += 1
            t_ns += 20_000_000
            pkt, meta = engine.propose(_dummy_sample(seq_id, t_ns), engine.last_ack, MOTION, tok, step)
            engine.sync_ack(seq_id)
            ensure(len(pkt) == REF_PACKET_BYTES and not (meta["flags"] & FLAG_TRACKING) and meta["mode"] == "R1", f"wire_hdr_{req_id}_{i}")
            pbytes = pkt[HEAD.size + ANCHOR_BYTES + HANDS_BYTES + ALIGNED_OBS_BYTES :]
            unpacked = _validate_cpp_reference_invariants(pbytes, engine.packer, False)
            unpacked_goals = {k: v.copy() for k, v in unpacked.items()}
            sig = prompt_signature(unpacked_goals)
            ensure(sig == recorded["input_prompt_digest"][step].tobytes(), f"wire_sig_mismatch_{req_id}_{i}")
            np.testing.assert_allclose(meta["anchor"][:, :3, 3], recorded["marker"][step], rtol=0, atol=1e-12)
            np.testing.assert_allclose(meta["anchor"][:, :3, :3], recorded["rotations"][step], rtol=0, atol=1e-12)
            np.testing.assert_allclose(meta["window_points"], recorded["window_before"][step], rtol=0, atol=1e-12)
            for s_idx, side in enumerate(SIDES):
                rec_rad = revo_to_rad(hands[side].profile, meta["digits_norm"][6 * s_idx : 6 * s_idx + 6])
                max_finger_rt_err = max(max_finger_rt_err, float(np.max(np.abs(rec_rad - recorded["finger_goal"][step, s_idx]))))
            if (req_id, i) in ((30, 97), (46, 111), (46, 289)):
                obs = load_ex(f"obs-{req_id}-{i}.npz")
                merged = merge_inputs(unpacked_goals, obs)
                ensure(len(merged) == 37, "s0_37_inputs")
                wire_samples[req_id, i] = merged
                obs["noisy_dof_pos"] += np.float32(0.03)
                alt = merge_inputs(unpacked_goals, obs)
                ensure(prompt_signature(alt) == prompt_signature(merged), "state_modified_prompt")
        engine.end_motion()

        # Verify strict rejection of stale state_id and legacy tracking='fk'.
        for bad_call in (
            lambda r=req, st=state: compile_move(r, dict(st, state_id="expired")),
            lambda r=deepcopy(req), st=state: (r["hands"]["left"].update(tracking="fk"), compile_move(r, st)),
        ):
            rejected = False
            try:
                bad_call()
            except (ValueError, ValidationError):
                rejected = True
            ensure(rejected, "strict_purefive_must_reject")

    # 4. ObservationHistory 2,227-commit + 4 skipped holds + 3x19 state parity.
    r37 = json.loads((PUREFIVE_EXPORT_ROOT / "model/robot37.json").read_text())
    trace = load_ex("state-trace.npz")
    rows = dict(np.load(PUREFIVE_EXPORT_ROOT / "proof/integrated/slot-feedback.npz", allow_pickle=False))
    seeds = trace["current_action"]
    drive0 = seeds[0].astype(float) * r37["control"]["action_scale"] + r37["control"]["pd_action_offset"]
    hist = ObservationHistory(r37, drive0)
    anchor_map = {int(load_ex(f"expected-{q}.npz")["native"][i - 1]) - 1: feed for (q, i), feed in wire_samples.items()}
    hits = 0
    for accept in rows["accepted"]:
        if not accept:
            continue
        j = hist.committed
        obs = hist.prepare(
            chest_xyz=trace["noisy_anchor_pos"][j],
            chest_xyzw=trace["noisy_anchor_rot"][j],
            q=trace["noisy_dof_pos"][j],
            dq=trace["noisy_dof_vel"][j],
            pelvis_gyro_local=trace["noisy_root_local_ang_vel"][j],
        )
        ensure(np.array_equal(obs["current_action"][0], seeds[j]), f"hist_action_{j}")
        if j in anchor_map:
            for k, val in obs.items():
                np.testing.assert_array_equal(val, anchor_map[j][k], err_msg=k)
            hits += 1
        hist.accept(trace["endpoint"][j], confirmed_substeps=8)
    ensure(hist.committed == 2227 and hits == 3, "observation_history_parity")

    # 5. 37-input Metatron S0 ONNX CPU inference on wire-unpacked prompts.
    model_path = PUREFIVE_EXPORT_ROOT / "model/unified_pipeline.onnx"
    meta_schema = pf_schema()
    ensure(model_path.is_file() and sha256_file(model_path) == meta_schema["graph_sha256"], "s0_onnx_sha")
    opts = ort.SessionOptions()
    opts.intra_op_num_threads = opts.inter_op_num_threads = 1
    session = ort.InferenceSession(str(model_path), sess_options=opts, providers=["CPUExecutionProvider"])
    onnx_errs = {}
    for (req_id, tick_i), feed in wire_samples.items():
        gold = load_ex(f"output-{req_id}-{tick_i}.npz")
        out_vals = session.run(list(gold), feed)
        for name, actual in zip(gold, out_vals):
            np.testing.assert_allclose(actual, gold[name], rtol=0, atol=1e-4 if name == "joint_pos_targets" else 1e-6, err_msg=name)
        onnx_errs[f"req{req_id}_tick{tick_i}"] = float(np.abs(out_vals[0] - gold["joint_pos_targets"]).max())

    # 6a. FK11 D0445 recorded window through PromptPacker + C++ validator.
    z_fk = load_ex("fk11.npz")
    r_fk = z_fk["rotations"]
    yaw_fk = np.unwrap(np.arctan2(r_fk[:, 0, 1, 0], r_fk[:, 0, 0, 0]))
    w_fk = Window(z_fk["points"], r_fk, yaw_fk, float(z_fk["floor"])).sample(int(z_fk["index"]), gait=True)
    fk_bytes = engine.packer.pack_window(w_fk)
    fk_tensors = _validate_cpp_reference_invariants(fk_bytes, engine.packer, True)
    for k, v in fk_tensors.items():
        if v.dtype == np.bool_:
            np.testing.assert_array_equal(v, z_fk[k])
        else:
            np.testing.assert_allclose(v, z_fk[k], atol=1e-6, rtol=0, err_msg=k)

    # 6b. Copy-on-commit adaptive step retry test (dropped tick must not corrupt Plan!).
    req_ad, st_ad = read_ex("request-30.json"), read_ex("state-30.json")
    req_ad["feet"] = dict(
        mode="adaptive", first="left", start_s=0.2, latest_s=0.8, swing_s=0.6,
        clearance_m=0.04, sway_m=0.02, min_margin_mm=5, max_tilt_deg=12, min_gain_mm=1,
        options=[dict(left_m=[0.07, 0.0], right_m=[0.0, 0.0], swing="left")],
    )
    plan_ad = compile_move(req_ad, st_ad)
    snap_ad = st_ad["snapshot"]
    feet_ad = np.asarray(snap_ad["anchor"])[1:3, :3, 3]
    fwd_ad = np.asarray(snap_ad["base"])[:2, 0].copy()
    fwd_ad /= np.linalg.norm(fwd_ad)
    ori_ad = np.eye(3)
    ori_ad[:2, 0], ori_ad[:2, 1] = fwd_ad, [-fwd_ad[1], fwd_ad[0]]
    m_syn = NS(
        geom_bodyid=np.array([1, 2]), geom_contype=np.ones(2),
        geom_type=[mj.mjtGeom.mjGEOM_BOX] * 2, geom_size=np.tile([0.05, 0.03, 0.034], (2, 1)),
        geom_pos=np.zeros((2, 3)), geom_quat=np.tile([1.0, 0.0, 0.0, 0.0], (2, 1)),
    )
    com_ad = feet_ad.mean(0) + np.r_[fwd_ad * 0.075, 0.76]
    d_syn = NS(xpos=np.vstack((com_ad, feet_ad)), xmat=np.tile(ori_ad.reshape(1, 9), (3, 1)), subtree_com=com_ad[None], time=0.0)
    w_syn = NS(model=m_syn, data=d_syn, feet=np.array([1, 2]), base=0, torso=0)
    from sim2real.prompt_engine import _clone_adaptive_plan

    for tick in range(1, 11):
        d_syn.time = tick * 0.02
        if tick == 10:
            # Simulate a dropped tick 10 proposal, then retry tick 10 on the uncommitted original plan!
            dropped_draft = _clone_adaptive_plan(plan_ad)
            rec_drop = dropped_draft.evaluate_step(tick, w_syn)
            samp_drop = dropped_draft.sample(tick)
            ensure(rec_drop["selected"] == 0 and samp_drop.mode == "FK11", "adaptive_drop_select")
            ensure(plan_ad._last_evaluation == 9 and plan_ad._line.chosen is None, "adaptive_plan_mutated_on_drop")
        draft = _clone_adaptive_plan(plan_ad)
        rec = draft.evaluate_step(tick, w_syn)
        samp = draft.sample(tick)
        plan_ad = draft
    ensure(rec["selected"] == 0 and samp.mode == "FK11", "adaptive_retry_commit")

    return dict(
        vendored_purefive_files=vendored_count,
        r1_ticks_bit_exact=594,
        max_finger_roundtrip_rad=max_finger_rt_err,
        observation_history_commits=2227,
        onnx_graph_sha256=meta_schema["graph_sha256"],
        onnx_cpu_max_dq_rad=onnx_errs,
        fk11_d0445_window_ok=True,
        adaptive_copy_on_commit_retry_ok=True,
        palm_vs_marker_verified_mounts=["sim_default", site_mount["id"]],
        ok=True,
    )


def _run_parity_worker(case_name: str) -> dict:
    """Verify purefive + FieldDevice propagate_root + 10,979B C++ wire parity on archived motions."""
    import mujoco as mj
    from purefive import compile_move

    if str(SIM_EXPORT_ROOT) not in sys.path:
        sys.path.insert(0, str(SIM_EXPORT_ROOT))
    from portable import read
    import replay_motion
    from sim2real.field_plant import FieldPlant
    from sim2real.package_loader import load_worker_context
    from sim2real.prompt_engine import ConversionEngine

    x, m, info = load_worker_context(case_name)
    from rsi_revo2.control import HandController

    d = mj.MjData(m)
    layout = x.native_plant.BodyLayout(m, d)
    cls = x.compact_approach.ConfinedApproach if x.namespace == "rsi_chair_push" else x.compact_approach.CompactApproach

    cfg = FieldPlant._load_robot37_cfg(NS(x=x))
    w = cls(m, layout, runtime=(None, cfg))
    hand_profiles = FieldPlant._load_hand_profiles(NS(x=x))
    hands = {s: HandController(m, hand_profiles[s], prefix=f"robot_1/revo2_{s}/") for s in SIDES}
    engine = ConversionEngine(x, w, hands, level_initial_torso=False, observer_arms=False)

    tmp_rec_ctx = tempfile.TemporaryDirectory(prefix=f"sim2real-rec-{case_name}-") if x.receipt is None else None
    try:
        rec_prefix = "holdout/r3-d0449-13317/job/receipt/" if case_name == "D0444" else "development/job/receipt/"
        receipt_dir = (
            x.receipt
            if x.receipt is not None
            else _extract_zip_receipt(Path(info["package_path"]), Path(tmp_rec_ctx.name), prefix=rec_prefix)
        )
        age = read(receipt_dir / "initial.json")["odometry_age_ns"]
        tools_rows = read(receipt_dir / "tools.json")
        with np.load(receipt_dir / "trajectory.npz", allow_pickle=False) as z:
            q0 = z["initial"]
            states = z["states"]
        w.sense(q0, np.zeros(m.nv), 0.0)
        engine.live = engine._make_anchor(initial=False)

        test_seqs = {
            "D0444": [6, 11],
            "D0449": [6, 11],
            "D0454": [2, 5, 6],
            "D0445": [2],
            "D0468": [2, 6],
        }[case_name]
        results = []
        dev = None
        UPTIME_OFFSET_NS = 262_611_000_000_000

        def make_sample(k: int, seq_id: int, *, raw_delayed: bool = True) -> dict:
            nonlocal dev
            a = states[k - 1]
            st = NS(time=a[0], qpos=a[1 : m.nq + 1], qvel=a[1 + m.nq : 1 + m.nq + m.nv])
            if dev is None:
                dev = x.sensors.Device(NS(age_ns=age), w.rq, st)
            else:
                dev.push(st)
            now_sim_ns = int(round(st.time * 1e9))
            mapped_ns = UPTIME_OFFSET_NS + now_sim_ns
            pose_sim_ns = max(int(dev.initial), now_sim_ns - int(dev.age_ns))
            pose_ns = UPTIME_OFFSET_NS + pose_sim_ns
            delayed_root = dev.odom(now_sim_ns)[:3, 3].copy()
            digits_norm = np.zeros(12, dtype=float)
            for j, side in enumerate(SIDES):
                h = hands[side]
                enc_rad = st.qpos[h.qadr[h.active_rows]]
                digits_norm[6 * j : 6 * j + 6] = rad_to_revo(h.profile, enc_rad)
            return dict(
                seq=seq_id,
                mapped=mapped_ns,
                pose=pose_ns,
                pose_ns=pose_ns,
                q=st.qpos[w.q].copy(),
                dq=st.qvel[w.v].copy(),
                imu=np.r_[st.qpos[w.rq + 3 : w.rq + 7], st.qvel[w.e.base[3:6]]],
                root=delayed_root if raw_delayed else st.qpos[w.rq : w.rq + 3].copy(),
                velocity=st.qvel[w.e.base[:3]].copy(),
                fingers=digits_norm,
                rates=np.zeros(12, dtype=float),
            ), st

        seq_counter = 10
        for seq in test_seqs:
            with np.load(receipt_dir / f"reference_{seq:04d}.npz", allow_pickle=False) as data:
                z = {k: data[k] for k in data.files}
            start = int(z["native"][0]) - 1
            length = len(z["native"])
            row = tools_rows[seq - 1]
            args = _strip_legacy_args(row["args"])
            o = tools_rows[seq - 2]["output"]["observation"]
            robot = o["robot"]
            ms = o["motion_state"]

            dev = None
            engine.sample_history.clear()
            engine.device = type(engine.device)(w)
            for k in range(start - 20, start + 1):
                seq_counter += 1
                s0, st0 = make_sample(k, seq_counter)
                engine.sense(s0, record_history=True)
            five, mounts, _ = w.measured()
            w.mounts = mounts

            engine.last_ack = seq_counter
            engine.latest_seq = seq_counter
            # Match recorded purefive nominal anchor at segment entry.
            engine.live.last = np.asarray(five, dtype=float).copy()
            engine.live.last[:, :3, 3] = z["marker"][0] if len(z["marker"]) else five[:, :3, 3]
            engine.live.last = five.copy()

            limits = ms["finger_limits_rad"]
            scene = replay_motion.bindings(x, tools_rows[: seq - 1], o)
            pf_cands = {
                cid: dict(
                    side=c["side"],
                    object_id=c["object_id"],
                    frame=c["frame"],
                    poses={k: np.asarray(v, float) for k, v in c["poses"].items()},
                    digits={k: np.asarray(v, float) for k, v in c["digits"].items()},
                )
                for cid, c in getattr(scene, "motion_candidates", {}).items()
            }
            snap = dict(
                anchor=engine.live.last.copy(),
                measured=five.copy(),
                mounts=mounts,
                limits={s: [limits[s]["lower"], limits[s]["upper"]] for s in SIDES},
                base=robot["base_T"],
                fingers={s: robot["hands"][s]["command_rad"] for s in SIDES},
                palms={s: robot["hands"][s]["fk"] for s in SIDES},
                objects=ms["objects"],
            )
            if engine.last_committed_prompt_hands:
                snap["prior_prompt"] = deepcopy(engine.last_committed_prompt_hands)
            pf_state = dict(
                state_id=args["state_id"],
                frame_id=args.get("frame_id", ms.get("frame_id")),
                floor_m=float(engine.live.floor),
                stale=False,
                snapshot=snap,
                candidates=pf_cands,
                pairs=deepcopy(getattr(scene, "motion_pairs", {})),
                holds=deepcopy(getattr(scene, "motion_holds", {})),
            )
            plan = compile_move(args, pf_state)
            token = 500 + seq
            engine.begin_pure_move(token, plan)

            max_fk_err = 0.0
            max_nom_err = 0.0
            max_digit_err = 0.0
            propagated_count = 0
            gait_count = 0
            planted_count = 0

            for j in range(length):
                k = start + j
                seq_counter += 1
                samp = make_sample(k, seq_counter)[0] if j > 0 else dict(s0, seq=seq_counter)

                if j == min(50, length - 1) and j > 0:
                    saved_hist = list(engine.sample_history)
                    saved_dev_samples = list(engine.device.samples)
                    saved_dev_init = engine.device.initial
                    saved_dev_epoch = engine.device.epoch_ns
                    drop_seq = seq_counter
                    seq_counter += 1
                    engine.propose(dict(samp, seq=drop_seq), engine.last_ack, MOTION, token, j)
                    samp = dict(samp, seq=seq_counter)
                    engine.sample_history.clear()
                    engine.sample_history.extend(saved_hist)
                    engine.device.samples.clear()
                    engine.device.samples.extend(saved_dev_samples)
                    engine.device.initial = saved_dev_init
                    engine.device.epoch_ns = saved_dev_epoch

                pkt, meta = engine.propose(samp, engine.last_ack, MOTION, token, j)
                if engine.last_sync_propagated:
                    propagated_count += 1
                fk_now = w.measured()[0]
                if "fk_input" in z:
                    max_fk_err = max(max_fk_err, float(np.max(np.abs(fk_now - z["fk_input"][j]))))
                engine.sync_ack(seq_counter)
                ensure(len(pkt) == REF_PACKET_BYTES and not (meta["flags"] & FLAG_TRACKING), "parity_packet_contract")
                pbytes = pkt[HEAD.size + ANCHOR_BYTES + HANDS_BYTES + ALIGNED_OBS_BYTES :]
                _validate_cpp_reference_invariants(pbytes, engine.packer, meta["gait"])
                if meta["gait"]:
                    gait_count += 1
                else:
                    planted_count += 1
                # Compare against purefive's own immutable nominal window (zero runtime rewrite).
                at = np.minimum(engine.active_plan._ref.n, (j + 1) + AHEAD)
                max_nom_err = max(max_nom_err, float(np.max(np.abs(meta["window_points"] - engine.active_plan._ref.markers[at]))))
                for s_idx, side in enumerate(SIDES):
                    rec_rad = revo_to_rad(hands[side].profile, meta["digits_norm"][6 * s_idx : 6 * s_idx + 6])
                    max_digit_err = max(max_digit_err, float(np.max(np.abs(rec_rad - z["finger_goal"][j, s_idx]))))

            engine.end_motion()
            results.append(
                dict(
                    seq=seq,
                    checked_ticks=length,
                    propagated_ticks=propagated_count,
                    gait_ticks=gait_count,
                    planted_ticks=planted_count,
                    max_fk_err=max_fk_err,
                    max_nom_err=max_nom_err,
                    max_digit_err=max_digit_err,
                )
            )
            ensure(propagated_count == length, f"propagate_root_missed_{case_name}_{seq}: {propagated_count}/{length}")
            ensure(max_fk_err < 1e-13, f"fk_propagate_mismatch_{case_name}_{seq}: {max_fk_err}")
            ensure(max_nom_err == 0.0, f"nom_rewrite_{case_name}_{seq}: {max_nom_err}")
            ensure(max_digit_err < 1e-6, f"digit_mismatch_{case_name}_{seq}: {max_digit_err}")
    finally:
        if tmp_rec_ctx is not None:
            tmp_rec_ctx.cleanup()

    from portable import model as load_sim_model

    m_site = load_sim_model(x)
    mount_info = apply_site_hand_mount(m_site)
    return dict(case=case_name, parity_motions=results, site_mount=mount_info["id"], ok=True)


def _run_e2e_worker(case_name: str) -> dict:
    """Run FULL two-process OneCode execution (host_runner <-> FieldPlant <-> MockOwnerClient)."""
    if str(SIM_EXPORT_ROOT) not in sys.path:
        sys.path.insert(0, str(SIM_EXPORT_ROOT))
    from portable import read
    from sim2real.field_plant import FieldPlant
    from sim2real.package_loader import load_worker_context
    from sim2real.vision_bridge import ArchivedVisionProvider

    x, m, info = load_worker_context(case_name)
    tmp_rec_ctx = tempfile.TemporaryDirectory(prefix=f"sim2real-e2erec-{case_name}-") if x.receipt is None else None
    try:
        rec_prefix = "holdout/r3-d0449-13317/job/receipt/" if case_name == "D0444" else "development/job/receipt/"
        receipt_dir = (
            x.receipt
            if x.receipt is not None
            else _extract_zip_receipt(Path(info["package_path"]), Path(tmp_rec_ctx.name), prefix=rec_prefix)
        )
        tools_rows = read(receipt_dir / "tools.json")
        with np.load(receipt_dir / "trajectory.npz", allow_pickle=False) as z:
            states = z["states"]
    finally:
        if tmp_rec_ctx is not None:
            tmp_rec_ctx.cleanup()

    # Build initial sample from the post-initialization state (tick 150)
    a0 = states[150]
    cfg = FieldPlant._load_robot37_cfg(NS(x=x))
    w_tmp = x.compact_approach.ConfinedApproach(m, x.native_plant.BodyLayout(m, __import__("mujoco").MjData(m)), runtime=(None, cfg))
    w_tmp.sense(a0[1 : m.nq + 1], a0[1 + m.nq : 1 + m.nq + m.nv], a0[0])
    init_sample = dict(
        seq=150,
        mapped=int(round(a0[0] * 1e9)),
        q=w_tmp.data.qpos[w_tmp.q].copy(),
        dq=np.zeros(29, dtype=float),
        imu=np.r_[w_tmp.data.qpos[3:7], np.zeros(3)],
        root=w_tmp.data.qpos[:3].copy(),
        velocity=np.zeros(3, dtype=float),
        fingers=np.zeros(12, dtype=float),
        rates=np.zeros(12, dtype=float),
    )

    # Prepare archived grasp candidate replies so offline E2E runs without A4/AgentHand GPU latency
    archived_grasps = {"grasp_candidates": [], "generate_grasps": []}
    for row in tools_rows:
        if row["skill"] in archived_grasps:
            archived_grasps[row["skill"]].append(deepcopy(row["output"]))

    with tempfile.TemporaryDirectory(prefix=f"sim2real-e2e-{case_name}-") as tmp:
        tmp_path = Path(tmp)
        dummy_png = tmp_path / "dummy.png"
        dummy_png.write_bytes(b"\x89PNG\r\n\x1a\n")

        vision_prov = ArchivedVisionProvider(tools_rows, dummy_png)
        obstruct_map = {}
        owner = MockOwnerClient(init_sample, simulate_obstruction_at=obstruct_map)
        try:
            plant = FieldPlant(
                x,
                m,
                owner,
                lambda _p: vision_prov.next_observation(),
                tmp_path / "run",
                apply_field_mount=False,
                level_initial_torso=False,
                archived_grasp_replay=archived_grasps,
            )
            plant.sync_from_sample(init_sample)
            owner.bootstrap_hold(plant.engine)

            summary_path = tmp_path / "host-summary.json"
            host_cmd = [
                sys.executable,
                "-B",
                "-u",
                "-m",
                "sim2real.host_runner",
                "--case",
                case_name,
                "--summary-out",
                str(summary_path),
            ]
            from sim2real.config import SUBPROCESS_PYTHONPATH
            env = dict(os.environ, PYTHONPATH=SUBPROCESS_PYTHONPATH, RSI_SCENE_TRUTH="0")
            proc = sp.Popen(host_cmd, stdin=sp.PIPE, stdout=sp.PIPE, stderr=sp.PIPE, text=True, env=env)
            try:
                proc.stdin.write(json.dumps(dict(kind="ready", observation=plant.public(), episode=plant.episode), default=plain) + "\n")
                proc.stdin.flush()
                for line in proc.stdout:
                    pkt = json.loads(line)
                    if pkt.get("command") == "close":
                        break
                    reply = plant.interact(pkt)
                    proc.stdin.write(json.dumps(reply, default=plain) + "\n")
                    proc.stdin.flush()
            finally:
                _, stderr_text = proc.communicate(timeout=30)

            host_summary = json.loads(summary_path.read_text()) if summary_path.is_file() else dict(error=stderr_text)
            ensure(proc.returncode == 0 and host_summary.get("error") is None, f"e2e_host_failed_{case_name}: {host_summary.get('error')} {stderr_text}")
            ensure(host_summary.get("task_success") is False and host_summary.get("physical_acceptance") is None, "e2e_honest_acceptance")
            ensure(owner.packets_verified > 100, "e2e_too_few_packets")
            pf_receipts = sorted((tmp_path / "run").glob("purefive_motion_*.json"))
            ensure(len(pf_receipts) >= 1, f"missing_purefive_motion_receipt_{case_name}")
            if case_name == "D12":
                last_pf = json.loads(pf_receipts[-1].read_text())
                ensure(
                    last_pf["motion"]["id"] == "pure_grip_D12"
                    and last_pf["motion"]["translation"] == "onecode-pure-five/1"
                    and last_pf["motion"]["physical_goals_separate"] is True
                    and len(last_pf["measured_segments"]) == 5,
                    f"d12_purefive_receipt_mismatch_{last_pf}",
                )
            return dict(
                case=case_name,
                tools=host_summary["tools"],
                call_count=host_summary["call_count"],
                packets_verified=owner.packets_verified,
                planted_ticks=owner.planted_ticks,
                gait_ticks=owner.gait_ticks,
                purefive_motion_receipts=len(pf_receipts),
                physical_acceptance=host_summary["physical_acceptance"],
                task_success=host_summary["task_success"],
                ok=True,
            )
        finally:
            owner.close()


def _run_hardware_imports_smoke() -> dict:
    """Verify every live-session hardware/preflight/vision import without contacting the robot."""
    for p in (
        str(ADAPTER_ROOT),
        str(ADAPTER_ROOT / "site_vision"),
        str(ADAPTER_ROOT / "runtime3"),
        str(ADAPTER_ROOT / "g0001_field"),
        str(ADAPTER_ROOT / "g0001_field" / "host"),
        str(ADAPTER_ROOT / "stationary" / "ready3"),
    ):
        if p not in sys.path:
            sys.path.insert(0, p)
    import preflight as shared
    from preflight import site, meta
    import prepare
    import run_custody
    import resident_vision
    from resident_services import inputs as resident_inputs
    import reboot
    import reboot_recovery
    import field_mount
    from door_frame import DoorFrame, ASSETS, DOOR_REGION
    from raised_frame import SingleFrame
    from real import decode as real_decode, VIEW
    from sim2real.config import clock as mono_clock, decode_sample, encode_sample

    # Cross-check exact 1,184-byte C++ Sample layout between sim2real.config and real.py!
    t_now = mono_clock()
    sample_in = dict(
        seq=42,
        tick=41,
        mode=1,
        arrival=t_now - 2_000_000,
        stamp=t_now - 4_000_000,
        mapped=t_now - 3_000_000,
        ready=t_now - 1_000_000,
        hand=(t_now - 3_500_000, t_now - 3_200_000),
        pose=t_now - 5_000_000,
        pose_arrival=t_now - 2_500_000,
        flags=VIEW,
        q=np.linspace(-0.2, 0.2, 29),
        dq=np.zeros(29),
        tau=np.zeros(29),
        imu=np.array([1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
        root=np.array([0.1, -0.2, 0.78]),
        velocity=np.zeros(3),
        fingers=np.linspace(0.0, 0.5, 12),
        rates=np.zeros(12),
        current=np.zeros(12),
    )
    blob = encode_sample(sample_in)
    dec_a = decode_sample(blob)
    dec_b = real_decode(blob, exposure=True)
    ensure(
        dec_a["seq"] == dec_b["seq"] == 42
        and dec_a["mode"] == dec_b["mode"] == 1
        and dec_a["mapped"] == dec_b["mapped"] == sample_in["mapped"]
        and dec_a["ready"] == dec_b["ready"] == sample_in["ready"]
        and dec_a["left_ns"] == dec_b["left_ns"]
        and dec_a["right_ns"] == dec_b["right_ns"]
        and dec_a["pose_ns"] == dec_b["pose_ns"]
        and dec_a["flags"] == dec_b["flags"] == VIEW
        and np.allclose(dec_a["q"], dec_b["q"])
        and np.allclose(dec_a["fingers"], dec_b["fingers"]),
        "sample_wire_layout_mismatch",
    )

    bundle = field_mount.field_platform()
    ensure(site.POSE.is_file() and ASSETS.is_dir() and len(bundle) == 6, "hardware_import_assets")
    return dict(
        site_root=str(site.ROOT),
        pose_node=str(site.POSE),
        door_assets=str(ASSETS),
        field_bundle_len=len(bundle),
        ok=True,
    )


def _run_subprocess(mode: str, case_name: str) -> dict:
    from sim2real.config import SUBPROCESS_PYTHONPATH
    env = dict(os.environ, PYTHONPATH=SUBPROCESS_PYTHONPATH, RSI_SCENE_TRUTH="0")
    out = sp.check_output(
        [sys.executable, "-B", str(Path(__file__).resolve()), "--internal", mode, "--case", case_name],
        env=env,
        text=True,
    )
    return json.loads(out)


def _run_target_ramp_parity() -> dict:
    """Compile and test native/target_ramp.hpp against simulation tracking.py::expand() bit-for-bit."""
    sys.path.insert(0, str(SIM_EXPORT_ROOT / "cases" / "D0449" / "worker"))
    from rsi_sim2real.tracking import expand as sim_expand
    from sim2real.config import WS_ROOT

    cfg = json.loads((WS_ROOT / "data/hardware/put_cup-20261217/metatron/robot37.json").read_bytes())
    kp = np.asarray(cfg["control"]["stiffness"], dtype=float)
    kd = np.asarray(cfg["control"]["damping"], dtype=float)

    # Synthetic sweep covering spans 1..6 + boundary steps + negative/positive deltas
    rng = np.random.default_rng(20261230)
    cases = []
    for scale in (0.01, 0.05, 0.15, 0.25, 0.40, 0.65, 1.20):
        prev = rng.uniform(-0.5, 0.5, 29)
        tgt = prev + rng.uniform(-scale, scale, 29)
        cases.append((prev, tgt))
    # Also include real z1uzgh3n policy transitions if present locally
    z_pol = WS_ROOT / "data/hardware/sim2real-s0-z1uzgh3n/policy.bin"
    real_cases = 0
    if z_pol.is_file():
        pol_dt = np.dtype([
            ("seq", "<i8"), ("mapped", "<i8"), ("request", "<i8"), ("produced", "<i8"),
            ("received", "<i8"), ("decision", "<i8"), ("status", "<i8"),
            ("measured", "<f8", 29), ("q", "<f8", 29), ("kp", "<f8", 29), ("kd", "<f8", 29),
        ])
        raw = z_pol.read_bytes()
        pol = np.frombuffer(raw[: (len(raw) // 984) * 984], dtype=pol_dt)
        acc = pol[pol["status"] == 2]
        for i in range(1, len(acc)):
            cases.append((acc["q"][i - 1].astype(float), acc["q"][i].astype(float)))
            real_cases += 1

    cpp_src = r"""
#include <iostream>
#include <iomanip>
#include "target_ramp.hpp"
int main() {
    using R = station::TargetRamp<29>;
    // Verify index() edge cases
    if (R::index(-1) != 0 || R::index(0) != 0 || R::index(2499999) != 0 ||
        R::index(2500000) != 1 || R::index(5000000) != 2 || R::index(17500000) != 7 ||
        R::index(50000000) != 7) return 2;
    R::Q prev{}, tgt{}, kp{};
    for (int j = 0; j < 29; ++j) if (!(std::cin >> kp[j])) return 3;
    int ncases = 0;
    if (!(std::cin >> ncases)) return 4;
    std::cout << std::setprecision(17);
    for (int c = 0; c < ncases; ++c) {
        for (int j = 0; j < 29; ++j) std::cin >> prev[j];
        for (int j = 0; j < 29; ++j) std::cin >> tgt[j];
        int sp = R::span(prev, tgt, kp);
        auto seq = R::expand(prev, tgt, kp);
        std::cout << sp << '\n';
        for (int s = 0; s < R::slots; ++s) {
            for (int j = 0; j < 29; ++j) {
                if (j) std::cout << ' ';
                std::cout << seq[s][j];
            }
            std::cout << '\n';
        }
    }
    return 0;
}
"""
    with tempfile.TemporaryDirectory(prefix="sim2real-ramp-test-") as tmp:
        src_path = Path(tmp) / "test_ramp.cpp"
        bin_path = Path(tmp) / "test_ramp"
        src_path.write_text(cpp_src)
        sp.check_call(
            ["g++", "-O2", "-std=c++20", "-ffp-contract=off", f"-I{ADAPTER_ROOT / 'native'}", str(src_path), "-o", str(bin_path)]
        )
        lines = [" ".join(f"{v:.17g}" for v in kp), str(len(cases))]
        for prev, tgt in cases:
            lines.append(" ".join(f"{v:.17g}" for v in prev))
            lines.append(" ".join(f"{v:.17g}" for v in tgt))
        out = sp.check_output([str(bin_path)], input="\n".join(lines) + "\n", text=True)
    out_lines = out.strip().splitlines()
    idx = 0
    max_err = 0.0
    span_hist: dict[int, int] = {}
    for prev, tgt in cases:
        cpp_span = int(out_lines[idx]); idx += 1
        cpp_seq = np.array([[float(tok) for tok in out_lines[idx + s].split()] for s in range(8)], dtype=float)
        idx += 8
        py_seq, py_span = sim_expand(np.vstack([prev, kp, kd]), np.vstack([tgt, kp, kd]), 0.0025, 2)
        ensure(cpp_span == py_span, f"ramp_span_mismatch_{cpp_span}_vs_{py_span}")
        err = float(np.max(np.abs(cpp_seq - py_seq[:, 0, :])))
        max_err = max(max_err, err)
        span_hist[cpp_span] = span_hist.get(cpp_span, 0) + 1
    ensure(max_err < 1e-15, f"ramp_expand_mismatch_{max_err}")
    return dict(total_cases=len(cases), real_z1uzgh3n_transitions=real_cases, max_err=max_err, span_hist=span_hist, ok=True)


def _run_feedback_kit_parity() -> dict:
    """Verify verbatim FeedbackAtSlot (observer_arms) kit + 2,227-tick causal reconstruction parity."""
    import time
    import mujoco as mj
    from sim2real.field_plant import FieldPlant
    from sim2real.package_loader import load_worker_context
    from sim2real.prompt_engine import ConversionEngine

    export_dir = WS_ROOT / "exports" / "RSI3-D0444-Feedback-20261230"
    pf_sums = dict(
        line.split("  ", 1)[::-1]
        for line in (PUREFIVE_EXPORT_ROOT / "SHA256SUMS").read_text().splitlines()
    )
    kit_digests = {}
    for fname in ("feedback.py", "aligner.py", "observer.py"):
        local_sha = sha256_file(PUREFIVE_DIR / fname)
        kit_digests[fname] = local_sha
        ensure(local_sha == pf_sums["purefive/" + fname], f"purefive_feedback_sha_mismatch_{fname}")

    # 1. Verify wire encode/decode bit-exactness for FeedbackSlotInput (1872B) & AlignedObs (584B).
    rng = np.random.default_rng(20261230)
    slots_q = rng.uniform(-1.0, 1.0, (8, 29))
    fb_blob = encode_feedback_req(123_456_789_000, 1, slots_q)
    fb_dec = decode_feedback_req(fb_blob)
    ensure(fb_dec["slot_start_ns"] == 123_456_789_000 and fb_dec["prev_kind"] == 1, "fb_req_hdr")
    ensure(np.array_equal(fb_dec["prev_slots_q"], slots_q), "fb_req_slots")

    obs_in = dict(
        valid=True,
        q=rng.uniform(-1.0, 1.0, 29),
        dq=rng.uniform(-2.0, 2.0, 29),
        root=rng.uniform(-1.0, 1.0, 3),
        velocity=rng.uniform(-0.5, 0.5, 3),
        imu=np.r_[1.0, 0.0, 0.0, 0.0, rng.uniform(-0.3, 0.3, 3)],
        dt_us=7500,
    )
    obs_dec = decode_aligned_obs(encode_aligned_obs(obs_in))
    ensure(obs_dec["valid"] is True and obs_dec["dt_us"] == 7500, "aligned_obs_hdr")
    for k in ("q", "dq", "root", "velocity", "imu"):
        ensure(np.array_equal(obs_dec[k], obs_in[k]), f"aligned_obs_rt_{k}")
    ensure(decode_aligned_obs(encode_aligned_obs(None))["valid"] is False, "aligned_obs_empty")

    # 2. Replay all 2,227 accepted ticks of observer_arms_regular_13316 causally through ConversionEngine.
    trial_dir = export_dir / "observer_arms_regular_13316"
    ensure(trial_dir.is_dir(), f"missing_feedback_trial_{trial_dir}")

    x, m, _ = load_worker_context("D0444")
    from rsi_revo2.control import HandController

    d = mj.MjData(m)
    layout = x.native_plant.BodyLayout(m, d)
    cfg = FieldPlant._load_robot37_cfg(NS(x=x))
    w = x.compact_approach.ConfinedApproach(m, layout, runtime=(None, cfg))
    hand_profiles = FieldPlant._load_hand_profiles(NS(x=x))
    hands = {s: HandController(m, hand_profiles[s], prefix=f"robot_1/revo2_{s}/") for s in SIDES}
    engine = ConversionEngine(x, w, hands, level_initial_torso=False)

    with np.load(trial_dir / "clock.npz", allow_pickle=False) as z:
        stream = {k: z[k] for k in z.files}
    with np.load(trial_dir / "trajectory.npz", allow_pickle=False) as z:
        wire = z["wire"].reshape(-1, 8, 3, 29)
    with np.load(trial_dir / "tracking.npz", allow_pickle=False) as z:
        logged = {k: z[k] for k in z.files}

    records = []
    costs_ms = []
    prev_accepted_idx = -1
    held_cycles = 0
    for i in range(len(stream["q"])):
        if not stream["accepted"][i]:
            held_cycles += 1
            continue
        mapped_ns = int(round(float(stream["mapped"][i]) * 1e6))
        slot_ns = int(round(float(stream["slot_start"][i]) * 1e6))
        sample = dict(
            seq=i + 1,
            mapped=mapped_ns,
            pose=mapped_ns,
            pose_ns=mapped_ns,
            q=stream["q"][i].astype(float),
            dq=stream["dq"][i].astype(float),
            imu=np.r_[stream["track_quat"][i], stream["gyro"][i]].astype(float),
            root=stream["track_root"][i].astype(float),
            velocity=stream["velocity"][i].astype(float),
            fingers=np.zeros(12, dtype=float),
            rates=np.zeros(12, dtype=float),
        )
        engine.sense(sample, record_history=False)
        if i == 0:
            fb_req = dict(slot_start_ns=slot_ns, prev_kind=0, prev_slots_q=np.zeros((8, 29), dtype=float))
        elif prev_accepted_idx == i - 1:
            fb_req = decode_feedback_req(encode_feedback_req(slot_ns, 1, wire[i - 1, :, 0, :]))
        else:
            # Dropped cycle held the previous endpoint (matches fixture.py fixed.held(n.drive)).
            held_q = np.repeat(wire[i - 1, 7:8, 0, :], 8, axis=0)
            fb_req = decode_feedback_req(encode_feedback_req(slot_ns, 2, held_q))

        t0 = time.perf_counter_ns()
        aligned = engine._apply_feedback_at_slot(sample, fb_req, allow_observer=True)
        costs_ms.append((time.perf_counter_ns() - t0) * 1e-6)
        if i == 0:
            ensure(aligned is None, "initial_tick_should_not_apply_observer")
            rec_q = w.data.qpos[w.q].copy()
            rec_dq = w.data.qvel[w.v].copy()
            rec_torso = w.data.xpos[w.torso].copy()
        else:
            ensure(aligned is not None and aligned["valid"], f"observer_missing_at_{i}")
            rt = decode_aligned_obs(encode_aligned_obs(aligned))
            rec_q = rt["q"]
            rec_dq = rt["dq"]
            # Also confirm torso anchor matches C++ state_of(policy_sample): root + local_torso_offset == xpos[torso].
            rec_torso = w.data.xpos[w.torso].copy()
            ensure(np.max(np.abs(rt["root"] - w.data.qpos[:3])) == 0.0, "aligned_root_exact")
        records.append(np.r_[rec_q, rec_dq, rec_torso])
        prev_accepted_idx = i

    records_arr = np.stack(records)
    real_arr = np.c_[logged["noisy_dof_pos"], logged["noisy_dof_vel"], logged["pos"]]
    max_diff = float(np.max(np.abs(records_arr - real_arr)))
    ensure(len(records_arr) == 2227 and max_diff < 1e-5, f"observer_arms_replay_mismatch_{len(records_arr)}_{max_diff}")

    # 3. Verify scope guards: gait disables observer_arms, and prev_kind=2 (held) works identically to committed(repeat).
    fb_gait = decode_feedback_req(encode_feedback_req(slot_ns, 1, wire[-1, :, 0, :]))
    ensure(engine._apply_feedback_at_slot(sample, fb_gait, allow_observer=False) is None, "gait_must_disable_observer")
    held_q = np.repeat(wire[-1, 7:8, 0, :], 8, axis=0)
    engine.sense(sample, record_history=False)
    a_held = engine._apply_feedback_at_slot(sample, dict(slot_start_ns=slot_ns, prev_kind=2, prev_slots_q=held_q), allow_observer=True)
    engine.sense(sample, record_history=False)
    a_rep = engine._apply_feedback_at_slot(sample, dict(slot_start_ns=slot_ns, prev_kind=1, prev_slots_q=held_q), allow_observer=True)
    ensure(
        a_held is not None and a_rep is not None
        and np.array_equal(a_held["q"], a_rep["q"])
        and np.array_equal(a_held["dq"], a_rep["dq"])
        and np.array_equal(a_held["root"], a_rep["root"]),
        "held_vs_committed_repeat_mismatch",
    )

    p50, p95 = np.percentile(costs_ms[1:], [50, 95]).tolist()
    return dict(
        feedback_kit_sha256=kit_digests,
        trial=trial_dir.name,
        frames=len(records_arr),
        held_cycles_in_trial=held_cycles,
        max_abs_diff=max_diff,
        cpu_cost_ms_p50_p95=[round(p50, 4), round(p95, 4)],
        gait_guard_ok=True,
        held_contract_ok=True,
        ok=True,
    )


def _run_universal_packages_check() -> dict:
    """Verify universal package support across support29 (D0477), support36 (D0488), and support41 (D0499)."""
    from sim2real.config import SUBPROCESS_PYTHONPATH
    from sim2real.package_loader import resolve_case_or_package

    checked = {}
    for cid in ("D0477", "D0488", "D0499"):
        info = resolve_case_or_package(cid)
        ensure(info["kind"] == "package" and Path(info["host_overlay"]).is_dir(), f"missing_overlay_{cid}")
        code = f"""
import json, os, subprocess as sp, sys, tempfile
from copy import deepcopy
from pathlib import Path
import numpy as np, mujoco as mj
from sim2real.package_loader import load_worker_context
from sim2real.field_plant import FieldPlant
from sim2real.native_bridge import MockOwnerClient
from sim2real.vision_bridge import ArchivedVisionProvider
from sim2real.config import SUBPROCESS_PYTHONPATH, plain
from sim2real.tests.test_parity_and_bridge import _extract_zip_receipt

x, m, info = load_worker_context({cid!r})
from portable import read
out = dict(case={cid!r}, task=info["task"], support=info["support_extension"], base_case=info["base_case"])
if info["task"] == "putin_oven2":
    with tempfile.TemporaryDirectory() as tmp:
        tmp_p = Path(tmp)
        rec_dir = _extract_zip_receipt(Path(info["package_path"]), tmp_p / "rec")
        tools_rows = read(rec_dir / "tools.json")
        with np.load(rec_dir / "trajectory.npz", allow_pickle=False) as z:
            a0 = z["states"][150]
        cfg = FieldPlant._load_robot37_cfg(type("S", (), {{"x": x}})())
        w_tmp = x.compact_approach.CompactApproach(m, x.native_plant.BodyLayout(m, mj.MjData(m)), runtime=(None, cfg))
        w_tmp.sense(a0[1:m.nq+1], a0[1+m.nq:1+m.nq+m.nv], a0[0])
        init_s = dict(
            seq=150, mapped=int(round(a0[0]*1e9)), pose=int(round(a0[0]*1e9)), pose_ns=int(round(a0[0]*1e9)),
            q=w_tmp.data.qpos[w_tmp.q].copy(), dq=np.zeros(29), imu=np.r_[w_tmp.data.qpos[3:7], np.zeros(3)],
            root=w_tmp.data.qpos[:3].copy(), velocity=np.zeros(3), fingers=np.zeros(12), rates=np.zeros(12),
        )
        dummy = tmp_p / "d.png"; dummy.write_bytes(b"\\x89PNG\\r\\n\\x1a\\n")
        vp = ArchivedVisionProvider(tools_rows, dummy)
        owner = MockOwnerClient(init_s)
        plant_live = FieldPlant(x, m, owner, lambda _p: vp.next_observation(), tmp_p/"live", apply_field_mount=False, level_initial_torso=False)
        plant_live.sync_from_sample(init_s)
        owner.bootstrap_hold(plant_live.engine)
        cup_reg = vp.captures[0]["output"]["observation"]["vision"]["registered"]["cup"]
        plant_live.frame = cup_reg["frame_id"]
        plant_live.hand_frames = {{"left": plant_live.frame, "right": plant_live.frame}}
        plant_live.registrations["cup"] = deepcopy(cup_reg)
        plant_live.registrations["cup"]["calibration"] = "current"
        surf = plant_live.register_support_surface(dict(object_id="cup", observation_id=plant_live.frame))
        d01 = plant_live._generate_field_d01_cup_grasps(dict(object_id="cup", side="right", observation_id=plant_live.frame, source="D01", path="harness", yaw_delta_deg=-24))
        assert surf["found"] and d01["found"] and len(d01["routes"]) > 0
        out["live_d01_cup"] = d01["selected"]
        owner.close()

        archived = {{k: [] for k in ("grasp_candidates", "generate_grasps", "register_support_surface", "locate_visible_object", "select_visible_instance")}}
        for row in tools_rows:
            if row["skill"] in archived:
                archived[row["skill"]].append(deepcopy(row["output"]))
        owner2 = MockOwnerClient(init_s)
        plant = FieldPlant(x, m, owner2, lambda _p: vp.next_observation(), tmp_p/"run", apply_field_mount=False, level_initial_torso=False, archived_grasp_replay=archived)
        plant.sync_from_sample(init_s)
        owner2.bootstrap_hold(plant.engine)
        env = dict(os.environ, PYTHONPATH=SUBPROCESS_PYTHONPATH, RSI_SCENE_TRUTH="0")
        proc = sp.Popen([sys.executable, "-B", "-u", "-m", "sim2real.host_runner", "--case", {cid!r}],
                        stdin=sp.PIPE, stdout=sp.PIPE, stderr=sp.PIPE, text=True, env=env)
        proc.stdin.write(json.dumps(dict(kind="ready", observation=plant.public(), episode=plant.episode), default=plain) + "\\n")
        proc.stdin.flush()
        steps = 0
        for line in proc.stdout:
            pkt = json.loads(line)
            if pkt.get("command") == "close":
                break
            reply = plant.interact(pkt)
            steps += 1
            proc.stdin.write(json.dumps(reply, default=plain) + "\\n")
            proc.stdin.flush()
            if steps >= 7:
                break
        proc.terminate()
        _, err = proc.communicate(timeout=10)
        assert steps >= 6 and all(c["output"]["status"] == "completed" for c in plant.commands) and owner2.packets_verified > 100, (steps, err)
        out["rpc_steps"] = [c["skill"] for c in plant.commands]
        out["packets_verified"] = owner2.packets_verified
        owner2.close()
print(json.dumps(out))
"""
        env = dict(os.environ, PYTHONPATH=SUBPROCESS_PYTHONPATH, RSI_SCENE_TRUTH="0")
        res = json.loads(sp.check_output([sys.executable, "-B", "-c", code], env=env, text=True))
        checked[cid] = res
    return dict(packages=checked, ok=True)


def _run_pure_five_point_check() -> dict:
    """Verify pure five-point translation (zero runtime compensation) and independent observer_arms A/B toggle.

    Checks every invariant requested for the motion translation layer:
      - Tracking.correct / position+rotation integrators / proportional compensation /
        contact-point compensation / runtime ArmSpan.guide / StanceBrake / paired_pitch /
        >11.5 deg chest cue / Landing.update are ALL disabled (0.0 prompt deviation even
        under large 150 mm palm error + 20 deg torso tilt).
      - Measured FK + FieldDevice sensor time-sync remain operational.
      - Planning-phase ArmSpan static geometry remains operational.
      - Independent A/B toggle: observer_arms=False (dt_us=0, raw q/dq/imu + synced root)
        vs observer_arms=True (dt_us=7500, FeedbackAtSlot prediction) emit BIT-EXACT identical
        10,979-byte task prompt tensors.
    """
    import mujoco as mj
    from purefive import compile_move
    from sim2real.field_plant import FieldPlant
    from sim2real.package_loader import load_worker_context
    from sim2real.prompt_engine import ConversionEngine

    if str(SIM_EXPORT_ROOT) not in sys.path:
        sys.path.insert(0, str(SIM_EXPORT_ROOT))
    from portable import read
    import replay_motion

    x, m, info = load_worker_context("D0468")
    from rsi_revo2.control import HandController

    def _make_engine(*, observer_arms: bool):
        d = mj.MjData(m)
        layout = x.native_plant.BodyLayout(m, d)
        cfg = FieldPlant._load_robot37_cfg(NS(x=x))
        w = x.compact_approach.ConfinedApproach(m, layout, runtime=(None, cfg))
        hand_profiles = FieldPlant._load_hand_profiles(NS(x=x))
        hands = {s: HandController(m, hand_profiles[s], prefix=f"robot_1/revo2_{s}/") for s in SIDES}
        eng = ConversionEngine(x, w, hands, level_initial_torso=False, observer_arms=observer_arms)
        eng.warm()
        return w, hands, eng

    with tempfile.TemporaryDirectory(prefix="sim2real-pure5-") as tmp:
        receipt_dir = _extract_zip_receipt(Path(info["package_path"]), Path(tmp), prefix="development/job/receipt/")
        tools_rows = read(receipt_dir / "tools.json")
        with np.load(receipt_dir / "trajectory.npz", allow_pickle=False) as z:
            states = z["states"]
        with np.load(receipt_dir / "reference_0006.npz", allow_pickle=False) as z:
            start = int(z["native"][0]) - 1

    # Load M2 (rim_balanced_15, legacy tracking='fk' stripped to 'native') via purefive.compile_move on BOTH engines!
    row = tools_rows[5]
    args = _strip_legacy_args(row["args"])
    o = tools_rows[4]["output"]["observation"]
    robot = o["robot"]
    ms = o["motion_state"]
    a_init = states[start - 1]
    t_base = 280_000_000_000_000

    w_sync, hands_sync, eng_sync = _make_engine(observer_arms=False)
    w_pred, hands_pred, eng_pred = _make_engine(observer_arms=True)

    tilt_quat = np.roll(Rotation.from_euler("y", np.radians(20.0)).as_quat(), 1)
    base_q = a_init[1 : m.nq + 1].copy()
    q29 = base_q[w_sync.q].copy()
    q29_disturbed = q29.copy()
    q29_disturbed[18] += 0.60
    q29_disturbed[25] -= 0.60
    dq29 = np.zeros(29, dtype=float)
    root0 = base_q[:3].copy()

    def _s(k, seq, q_vec, quat_wxyz):
        mapped = t_base + k * 20_000_000
        return dict(
            seq=seq,
            mapped=mapped,
            pose=mapped - 10_000_000,
            pose_ns=mapped - 10_000_000,
            q=q_vec.copy(),
            dq=dq29.copy(),
            imu=np.r_[quat_wxyz, np.zeros(3)],
            root=root0.copy(),
            velocity=np.zeros(3),
            fingers=np.zeros(12),
            rates=np.zeros(12),
        )

    for eng in (eng_sync, eng_pred):
        s0 = _s(0, 10, q29, base_q[3:7])
        eng.propose(s0, 0, HOLD, 0, 0)
        eng.sync_ack(10)
        for k in (1, 2):
            sk = _s(k, 10 + k, q29, base_q[3:7])
            eng.sense(sk, record_history=True)
            eng.last_ack = 10 + k
            eng.latest_seq = 10 + k

    five, mounts, _ = w_sync.measured()
    w_sync.mounts = mounts
    w_pred.mounts = mounts
    limits = ms["finger_limits_rad"]
    scene = replay_motion.bindings(x, tools_rows[:5], o)
    pf_cands = {
        cid: dict(
            side=c["side"], object_id=c["object_id"], frame=c["frame"],
            poses={k: np.asarray(v, float) for k, v in c["poses"].items()},
            digits={k: np.asarray(v, float) for k, v in c["digits"].items()},
        )
        for cid, c in getattr(scene, "motion_candidates", {}).items()
    }
    snap = dict(
        anchor=eng_sync.live.last.copy(),
        measured=five.copy(),
        mounts=mounts,
        limits={s: [limits[s]["lower"], limits[s]["upper"]] for s in SIDES},
        base=robot["base_T"],
        fingers={s: robot["hands"][s]["command_rad"] for s in SIDES},
        palms={s: robot["hands"][s]["fk"] for s in SIDES},
        objects=ms["objects"],
    )
    pf_state = dict(
        state_id=args["state_id"],
        frame_id=args.get("frame_id", ms.get("frame_id")),
        floor_m=float(eng_sync.live.floor),
        stale=False,
        snapshot=snap,
        candidates=pf_cands,
        pairs=deepcopy(getattr(scene, "motion_pairs", {})),
        holds=deepcopy(getattr(scene, "motion_holds", {})),
    )
    plan_a = compile_move(args, pf_state)
    plan_b = compile_move(args, pf_state)
    eng_sync.begin_pure_move(901, plan_a)
    eng_pred.begin_pure_move(901, plan_b)

    tgt_step = q29_disturbed.copy()
    tgt_step[25] -= 0.15
    ramp = np.repeat(tgt_step[None], 8, axis=0)
    ramp[:2] = q29_disturbed

    max_prompt_pos_err = 0.0
    prompt_ab_exact = True
    checked = 60
    for j in range(checked):
        seq = 20 + j
        samp = _s(3 + j, seq, q29_disturbed, tilt_quat)
        fb = dict(slot_start_ns=samp["mapped"] + 7_500_000, prev_kind=1, prev_slots_q=ramp)

        pkt_a, meta_a = eng_sync.propose(samp, eng_sync.last_ack, MOTION, 901, j, feedback_req=fb)
        pkt_b, meta_b = eng_pred.propose(samp, eng_pred.last_ack, MOTION, 901, j, feedback_req=fb)
        eng_sync.sync_ack(seq)
        eng_pred.sync_ack(seq)

        i = j + 1
        at = np.minimum(plan_a._ref.n, i + AHEAD)
        nom_pts = plan_a._ref.markers[at]
        max_prompt_pos_err = max(max_prompt_pos_err, float(np.max(np.abs(meta_a["window_points"] - nom_pts))))
        ensure(not (meta_a["flags"] & FLAG_TRACKING) and not (meta_b["flags"] & FLAG_TRACKING), "tracking_flag_must_be_off")

        off_p = HEAD.size + ANCHOR_BYTES + HANDS_BYTES + ALIGNED_OBS_BYTES
        if pkt_a[off_p:] != pkt_b[off_p:]:
            prompt_ab_exact = False
        _validate_cpp_reference_invariants(pkt_a[off_p:], eng_sync.packer, False)

        obs_a = decode_aligned_obs(pkt_a[HEAD.size + ANCHOR_BYTES + HANDS_BYTES : off_p])
        obs_b = decode_aligned_obs(pkt_b[HEAD.size + ANCHOR_BYTES + HANDS_BYTES : off_p])
        ensure(obs_a["valid"] and obs_a["dt_us"] == 0 and np.array_equal(obs_a["q"], q29_disturbed) and np.array_equal(obs_a["dq"], dq29), "time_sync_only_contract")
        ensure(obs_b["valid"] and obs_b["dt_us"] == 7500 and abs(float(obs_b["dq"][25])) > 0.1, "observer_arms_ab_contract")

    eng_sync.end_motion()
    s_hold = _s(3 + checked, 20 + checked, q29_disturbed, tilt_quat)
    pkt_h, meta_h = eng_sync.propose(s_hold, eng_sync.last_ack, HOLD, 0, 0)
    ensure(HEAD.unpack_from(pkt_h, 0)[5] == 0, "post_m2_hold_must_be_stationary_cached")

    ensure(max_prompt_pos_err == 0.0 and prompt_ab_exact, f"pure_five_point_failed_{max_prompt_pos_err}_{prompt_ab_exact}")
    return dict(
        case="D0468_M2_fk_disturbed_20deg_0.6rad",
        checked_ticks=checked,
        max_prompt_pos_err_vs_nominal=max_prompt_pos_err,
        ab_prompt_bytes_identical=prompt_ab_exact,
        time_sync_dt_us=0,
        observer_arms_dt_us=7500,
        post_m2_hold_stationary_cached=True,
        ok=True,
    )


def _run_c0020_e2e() -> dict:
    """Full two-process offline E2E of C0020 (`chair_push`) exercising ALL 8 tools on untouched pure five-point engine.

    Runs the exact verified `c0020-chair-push/onecode.json` + `tools.json` through:
      host_runner (RpentExecutor + Program seal verification)
      <-> FieldPlant (`ChairPushController`, `runtime_compensation=False`, `observer_arms=False`)
      <-> untouched `ConversionEngine` (pure five-point R1 Direct Pose + FK11)
      <-> KinematicPushMockOwner (verifying C++ wire invariants & zero tracking flag on every tick).
    """
    import math
    import mujoco as mj
    from sim2real.config import FLAG_TRACKING, SUBPROCESS_PYTHONPATH
    from sim2real.field_plant import FieldPlant
    from sim2real.package_loader import load_worker_context, resolve_case_or_package

    resolved = resolve_case_or_package("C0020")
    ensure(resolved["kind"] == "program_dir" and resolved["task"] == "chair_push", "c0020_resolve_failed")

    x, m, info = load_worker_context("C0020")
    with np.load(x.receipt / "trajectory.npz", allow_pickle=False) as z:
        sim_states = z["states"]
    sim_tools = json.loads((x.receipt / "tools.json").read_bytes())
    # Real settled standing posture (hands down) -> post-raise posture (hands raised in view) -> post-grip posture.
    k_stand = 150
    k_raised = int(np.argmin(np.abs(sim_states[:, 0] - sim_tools[5]["end_s"])))
    k_gripped = int(np.argmin(np.abs(sim_states[:, 0] - sim_tools[10]["end_s"])))

    d0 = mj.MjData(m)
    qpos_stand = sim_states[k_stand][1 : m.nq + 1].copy()
    qpos_raised = sim_states[k_raised][1 : m.nq + 1].copy()
    qpos_gripped = sim_states[k_gripped][1 : m.nq + 1].copy()
    d0.qpos[:] = qpos_stand
    mj.mj_forward(m, d0)

    # Exact chair pose relative to robot base from D0449 post-raise observation, straightened to face robot +X.
    obs_raised = sim_tools[6]["output"]["observation"]
    base_raised_sim = np.asarray(obs_raised["robot"]["base_T"], dtype=float)
    chair_raised_sim = np.asarray(obs_raised["motion_state"]["objects"]["chair_upper"], dtype=float)
    chair_rel_base = np.linalg.inv(base_raised_sim) @ chair_raised_sim
    rel_yaw = math.atan2(float(chair_rel_base[1, 2]), float(chair_rel_base[0, 2]))
    unskew = np.eye(4)
    unskew[:3, :3] = Rotation.from_euler("z", -rel_yaw).as_matrix()
    chair_rel_base = unskew @ chair_rel_base

    layout = x.native_plant.BodyLayout(m, d0)
    q_stand_29 = qpos_stand[layout.q].copy()
    q_raised_29 = qpos_raised[layout.q].copy()
    q_gripped_29 = qpos_gripped[layout.q].copy()
    init_sample = dict(
        seq=1,
        mapped=280_000_000_000_000,
        pose=279_999_990_000_000,
        pose_ns=279_999_990_000_000,
        q=q_stand_29.copy(),
        dq=np.zeros(29, dtype=float),
        imu=np.r_[qpos_stand[3:7], np.zeros(3)],
        root=qpos_stand[0:3].copy(),
        velocity=np.zeros(3, dtype=float),
        fingers=np.zeros(12, dtype=float),
        rates=np.zeros(12, dtype=float),
    )

    class KinematicPushMockOwner(MockOwnerClient):
        """Mock owner that advances root/arm posture along pure 5-point anchors and verifies C++ wire invariants."""

        def __init__(self, sample0: dict, plant_ref):
            super().__init__(sample0)
            self._plant_ref = plant_ref
            self.gait_packets = 0
            self.planted_packets = 0
            self.tracking_flag_nonzero = 0
            self.max_prompt_comp_err = 0.0
            self._grip_active = False
            self._motion_num = 0

        def execute_motion(self, *, token, max_ticks, has_steps, has_fingers, engine, on_tick, stop_at=None):
            self._motion_num += 1
            readbacks = []
            start_root = self.sample["root"].copy()
            start_yaw = float(Rotation.from_quat(np.roll(self.sample["imu"][:4], -1)).as_euler("xyz")[2])
            anchor0 = None
            for idx in range(max_ticks):
                self.sample["seq"] += 1
                self.sample["mapped"] += 20_000_000
                self.sample["pose"] = self.sample["mapped"] - 10_000_000
                self.sample["pose_ns"] = self.sample["pose"]
                seq = self.sample["seq"]
                pkt, meta = engine.propose(self.sample, self.last_ack, MOTION, token, idx)
                ensure(len(pkt) == REF_PACKET_BYTES, "c0020_mock_pkt_len")
                _seq, _kind, _tok, _step, _pad, flags = HEAD.unpack_from(pkt, 0)
                if flags & FLAG_TRACKING:
                    self.tracking_flag_nonzero += 1
                off_p = HEAD.size + ANCHOR_BYTES + HANDS_BYTES + ALIGNED_OBS_BYTES
                _validate_cpp_reference_invariants(pkt[off_p:], engine.packer, bool(flags & FLAG_GAIT))
                if flags & FLAG_GAIT:
                    self.gait_packets += 1
                else:
                    self.planted_packets += 1
                # Verify 0.0 runtime prompt modification vs immutable purefive.Window points
                if engine.active_window is not None:
                    pts = engine.active_window._window.points
                    at = np.minimum(len(pts) - 1, (idx + 1) + AHEAD)
                    nom = pts[at]
                    self.max_prompt_comp_err = max(
                        self.max_prompt_comp_err,
                        float(np.max(np.abs(meta["window_points"] - nom))),
                    )
                anchor = np.frombuffer(pkt, dtype="<f8", count=5 * 16, offset=HEAD.size).reshape(5, 4, 4).copy()
                digits = np.frombuffer(pkt, dtype="<f8", count=12, offset=HEAD.size + ANCHOR_BYTES).copy()
                if anchor0 is None:
                    anchor0 = anchor.copy()
                # Advance mock pelvis root & yaw along the planned torso trajectory during FK11 walking.
                if flags & FLAG_GAIT:
                    d_xy = anchor[0, :2, 3] - anchor0[0, :2, 3]
                    self.sample["root"][0:2] = start_root[0:2] + d_xy
                    yaw_cur = float(math.atan2(anchor[0, 1, 0], anchor[0, 0, 0]))
                    yaw0_a = float(math.atan2(anchor0[0, 1, 0], anchor0[0, 0, 0]))
                    new_yaw = start_yaw + math.remainder(yaw_cur - yaw0_a, math.tau)
                    q_xyzw = Rotation.from_euler("z", new_yaw).as_quat()
                    self.sample["imu"][:4] = np.roll(q_xyzw, 1)
                # Simulate realistic robot joint convergence:
                #   motion 1 (change_stance w/ approach_palms) -> arms lifted into camera view (q_raised_29)
                #   motion 2 (move_bimanual 5-phase grip)      -> arms gripping chair backrest (q_gripped_29)
                #   motion 3 (push_bimanual loaded walk)       -> elbows flexed at loaded standoff with reach reserve
                if idx == max_ticks - 1:
                    if self._motion_num == 1:
                        self.sample["q"] = q_raised_29.copy()
                    elif self._motion_num == 2:
                        self.sample["q"] = q_gripped_29.copy()
                    elif self._motion_num == 3:
                        self.sample["q"] = 0.5 * (q_raised_29 + q_gripped_29)
                # Simulate real chair backrest finger resistance (cmd - enc >= 0.03 rad) once fingers close.
                if float(np.max(digits)) > 0.20:
                    self._grip_active = True
                elif float(np.max(digits)) < 0.08:
                    self._grip_active = False
                if self._grip_active:
                    self.sample["fingers"] = np.clip(digits - 0.04, 0.0, 1.0)
                else:
                    self.sample["fingers"] = digits.copy()

                self.packets_verified += 1
                self.last_ack = seq
                self.committed_ticks += 1
                engine.sync_ack(self.last_ack)
                readbacks.append(dict(step=idx, sample=dict(self.sample), anchor=anchor, commands=digits, flags=flags))
                on_tick(idx, dict(self.sample), digits)
            return readbacks

    with tempfile.TemporaryDirectory(prefix="sim2real-c0020-e2e-") as tmp:
        out_dir = Path(tmp)
        dummy_img = out_dir / "dummy.png"
        dummy_img.write_bytes(b"\x89PNG\r\n\x1a\n")

        # Synthesize realistic 3-frame chair_push observations matching C0020's full 8-tool lifecycle:
        #   Frame 1: calibration='unknown' + partial_depth_navigation_only (triggers change_stance w/ approach_palms!)
        #   Frame 2: registered=True + calibration='current' + registered_region + edge_projection_m=[2.02, 0.02]
        #            (triggers preview_bimanual -> move_bimanual(plan_id) -> push_bimanual!)
        #   Frame 3: arrival view after push, edge_projection_m=[0.02, 0.0] (progress=2.00 -> extra=0.025 -> triggers
        #            fine_translation -> release_bimanual -> hold(3.6)!)
        capture_idx = [0]

        def mock_vision(plant_obj):
            capture_idx[0] += 1
            n = capture_idx[0]
            # Real camera capture advances robot clock by ~0.5 s.
            owner.sample["seq"] += 1
            owner.sample["mapped"] += 500_000_000
            owner.sample["pose"] = owner.sample["mapped"] - 10_000_000
            owner.sample["pose_ns"] = owner.sample["pose"]
            fid = f"c0020_mock_frame_{n:02d}"
            base = np.asarray(plant_obj.records()["base"], dtype=float)
            if n == 1:
                latest = dict(
                    status="captured",
                    stale=False,
                    frame_id=fid,
                    frame_time_s=owner.sample["mapped"] / 1e9,
                    source="sam3_wapr_rgbd",
                    calibration="unknown",
                    calibration_qualified=False,
                    registered=False,
                    reason="no_housing_alignment",
                    bearing_rad=0.0,
                    guidance=dict(
                        source="partial_depth_navigation_only",
                        xy_m=[0.22, 0.0],
                        yaw_rad=0.0,
                        range_m=0.66,
                        side_m=0.0,
                        reach_scale_m=0.41,
                        target_distance_m=0.48,
                        observed_side_distance_m={},
                    ),
                )
                return dict(
                    sample=dict(owner.sample),
                    frame_id=fid,
                    frame_time_s=latest["frame_time_s"],
                    image_path=dummy_img,
                    registrations={},
                    last_chair_pose=None,
                    latest=latest,
                )
            elif n == 2:
                cp = base @ chair_rel_base
                normal_w = cp[:2, 2]
                yaw_b = math.atan2(float(base[1, 0]), float(base[0, 0]))
                cb, sb = math.cos(-yaw_b), math.sin(-yaw_b)
                n_rob = np.array([cb * normal_w[0] - sb * normal_w[1], sb * normal_w[0] + cb * normal_w[1]], dtype=float)
                n_rob /= max(1e-8, float(np.linalg.norm(n_rob)))
                latest = dict(
                    status="captured",
                    stale=False,
                    frame_id=fid,
                    frame_time_s=owner.sample["mapped"] / 1e9,
                    source="sam3_wapr_rgbd",
                    calibration="current",
                    calibration_qualified=False,
                    registered=True,
                    reason=None,
                    registered_pose=cp.tolist(),
                    grasp_center_robot_m=[0.415, 0.0, 0.151],
                    bearing_rad=0.0,
                    edge_projection_m=[2.02, 0.02],
                    desk_edge_robot_xy_m=[2.435, 0.02],
                    guidance=dict(
                        source="registered_region",
                        normal_robot_xy=n_rob.tolist(),
                        target_distance_m=0.414,
                        loaded_standoff_m=0.414,
                        range_m=0.415,
                        side_m=0.0,
                        max_extension_m=0.54,
                        reach_scale_m=0.41,
                        xy_m=[0.001, 0.0],
                        yaw_rad=0.0,
                        observed_side_distance_m={},
                    ),
                )
                return dict(
                    sample=dict(owner.sample),
                    frame_id=fid,
                    frame_time_s=latest["frame_time_s"],
                    image_path=dummy_img,
                    registrations={"chair_upper": dict(object_id="chair_upper", frame_id=fid, observation_id=fid, world_T_object=cp.tolist())},
                    last_chair_pose=cp,
                    latest=latest,
                )
            else:
                # Arrival frame after push: progress = 2.02 - 0.02 = 2.00 -> extra = min(0.025, 0.15) = 0.025 m -> fine_translation!
                cp = base @ chair_rel_base
                normal_w = cp[:2, 2]
                yaw_b = math.atan2(float(base[1, 0]), float(base[0, 0]))
                cb, sb = math.cos(-yaw_b), math.sin(-yaw_b)
                n_rob = np.array([cb * normal_w[0] - sb * normal_w[1], sb * normal_w[0] + cb * normal_w[1]], dtype=float)
                n_rob /= max(1e-8, float(np.linalg.norm(n_rob)))
                latest = dict(
                    status="captured",
                    stale=False,
                    frame_id=fid,
                    frame_time_s=owner.sample["mapped"] / 1e9,
                    source="sam3_wapr_rgbd",
                    calibration="current",
                    calibration_qualified=False,
                    registered=True,
                    reason=None,
                    registered_pose=cp.tolist(),
                    bearing_rad=0.0,
                    edge_projection_m=[0.02, 0.0],
                    desk_edge_robot_xy_m=[0.44, 0.0],
                    guidance=dict(
                        source="registered_region",
                        normal_robot_xy=n_rob.tolist(),
                        target_distance_m=0.414,
                        range_m=0.415,
                        side_m=0.0,
                        max_extension_m=0.54,
                        reach_scale_m=0.41,
                        xy_m=[0.0, 0.0],
                        yaw_rad=0.0,
                        observed_side_distance_m={},
                    ),
                )
                return dict(
                    sample=dict(owner.sample),
                    frame_id=fid,
                    frame_time_s=latest["frame_time_s"],
                    image_path=dummy_img,
                    registrations={"chair_upper": dict(object_id="chair_upper", frame_id=fid, observation_id=fid, world_T_object=cp.tolist())},
                    last_chair_pose=cp,
                    latest=latest,
                )

        owner = KinematicPushMockOwner(init_sample, None)
        plant = FieldPlant(
            x,
            m,
            owner,
            mock_vision,
            out_dir,
            apply_field_mount=False,
            level_initial_torso=True,
            observer_arms=False,
        )
        owner._plant_ref = plant
        plant.sync_from_sample(init_sample)
        plant.engine.propose(init_sample, 0, HOLD, 0, 0)
        plant.engine.sync_ack(init_sample["seq"])
        owner.last_ack = init_sample["seq"]

        summary_file = out_dir / "host-summary.json"
        host_env = dict(os.environ, PYTHONPATH=SUBPROCESS_PYTHONPATH, RSI_SCENE_TRUTH="0", CUDA_VISIBLE_DEVICES="", OMP_NUM_THREADS="1")
        host_proc = sp.Popen(
            [sys.executable, "-B", "-u", "-m", "sim2real.host_runner", "--case", "C0020", "--summary-out", str(summary_file)],
            stdin=sp.PIPE,
            stdout=sp.PIPE,
            stderr=sp.PIPE,
            text=True,
            env=host_env,
        )
        try:
            host_proc.stdin.write(
                json.dumps(dict(kind="ready", observation=plant.public_state(), episode=plant.episode), default=plain) + "\n"
            )
            host_proc.stdin.flush()
            for line in host_proc.stdout:
                pkt = json.loads(line)
                if pkt.get("command") == "close":
                    break
                reply = plant.interact(pkt)
                host_proc.stdin.write(json.dumps(reply, default=plain) + "\n")
                host_proc.stdin.flush()
            stderr_txt = host_proc.stderr.read()
            rc = host_proc.wait(timeout=30)
        finally:
            owner.close()
        ensure(rc == 0, f"c0020_host_failed({rc}): {stderr_txt[-400:]}")
        summary = json.loads(summary_file.read_bytes())

    tools_called = summary["tools"]
    expected_all_8 = {
        "observe",
        "change_stance",
        "preview_bimanual",
        "move_bimanual",
        "push_bimanual",
        "fine_translation",
        "release_bimanual",
        "hold",
    }
    ensure(expected_all_8 <= set(tools_called), f"c0020_missing_tools: {expected_all_8 - set(tools_called)} got={tools_called}")
    ensure(summary["error"] is None, f"c0020_host_error: {summary['error']}")
    ensure(summary["task_success"] is False and summary["physical_acceptance"] is None, "c0020_honest_acceptance")
    ensure(plant.chair_push.control_phase == "released", f"c0020_final_phase_{plant.chair_push.control_phase}")
    ensure(owner.tracking_flag_nonzero == 0 and owner.max_prompt_comp_err == 0.0, "c0020_pure_five_point_violated")
    ensure(owner.gait_packets > 100 and owner.planted_packets > 100, "c0020_expected_both_fk11_and_r1")
    return dict(
        case="C0020",
        task_id=summary["task_id"],
        program_version=summary["program_version"],
        tools=tools_called,
        call_count=summary["call_count"],
        final_control_phase=plant.chair_push.control_phase,
        gait_fk11_packets=owner.gait_packets,
        planted_r1_packets=owner.planted_packets,
        packets_verified=owner.packets_verified,
        tracking_flag_nonzero=owner.tracking_flag_nonzero,
        max_prompt_comp_err=owner.max_prompt_comp_err,
        error=summary["error"],
        task_success=summary["task_success"],
        physical_acceptance=summary["physical_acceptance"],
        ok=True,
    )


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--case", default="all", choices=["D12", "C0020", "D0468", "D0444", "D0449", "D0454", "D0445", "all"])
    ap.add_argument(
        "--internal",
        choices=["purefive_594", "parity", "e2e", "c0020_e2e", "hw_imports", "target_ramp", "feedback_kit", "universal_pkgs", "pure_five_point"],
        default=None,
    )
    args = ap.parse_args()

    if args.internal == "purefive_594":
        print(json.dumps(_run_purefive_594_and_onnx_parity(), default=plain, ensure_ascii=False))
        return 0
    if args.internal == "hw_imports":
        print(json.dumps(_run_hardware_imports_smoke(), default=plain, ensure_ascii=False))
        return 0
    if args.internal == "target_ramp":
        print(json.dumps(_run_target_ramp_parity(), default=plain, ensure_ascii=False))
        return 0
    if args.internal == "feedback_kit":
        print(json.dumps(_run_feedback_kit_parity(), default=plain, ensure_ascii=False))
        return 0
    if args.internal == "universal_pkgs":
        print(json.dumps(_run_universal_packages_check(), default=plain, ensure_ascii=False))
        return 0
    if args.internal == "pure_five_point":
        print(json.dumps(_run_pure_five_point_check(), default=plain, ensure_ascii=False))
        return 0
    if args.internal == "c0020_e2e":
        print(json.dumps(_run_c0020_e2e(), default=plain, ensure_ascii=False))
        return 0
    if args.internal == "parity":
        print(json.dumps(_run_parity_worker(args.case), default=plain, ensure_ascii=False))
        return 0
    if args.internal == "e2e":
        print(json.dumps(_run_e2e_worker(args.case), default=plain, ensure_ascii=False))
        return 0

    # Top-level orchestrator: runs each case in its own isolated subprocess!
    print("[purefive_594] Verifying vendored purefive 594-tick R1 wire parity, 2227 history, FK11, adaptive retry, palm/marker mounts & 37-input S0 ONNX...", file=sys.stderr, flush=True)
    pf_check = _run_subprocess("purefive_594", "D12")
    print("[hw_imports] Verifying live hardware/preflight/vision import chain...", file=sys.stderr, flush=True)
    hw_smoke = _run_subprocess("hw_imports", "D0449")
    print("[target_ramp] Verifying C++ TargetRamp<29> vs simulation tracking.expand()...", file=sys.stderr, flush=True)
    ramp_check = _run_subprocess("target_ramp", "D0449")
    print("[feedback_kit] Verifying purefive FeedbackAtSlot (observer_arms) 2,227-tick causal parity...", file=sys.stderr, flush=True)
    fb_check = _run_subprocess("feedback_kit", "D0444")
    print("[pure_five_point] Verifying purefive zero runtime compensation & observer_arms A/B...", file=sys.stderr, flush=True)
    pure5_check = _run_subprocess("pure_five_point", "D0468")
    print("[universal_pkgs] Verifying D0477/D0488/D0499 dynamic loading + host_overlay + D01 cup + RPC...", file=sys.stderr, flush=True)
    univ_check = _run_subprocess("universal_pkgs", "D0449")
    report = dict(
        schema="rsi3-sim2real-offline/2",
        translation_protocol="onecode-pure-five/1",
        native_binary=verify_native_binary(NATIVE_OWNER),
        purefive_594_and_onnx=pf_check,
        hardware_imports=hw_smoke,
        target_ramp_parity=ramp_check,
        feedback_kit_parity=fb_check,
        pure_five_point=pure5_check,
        universal_packages=univ_check,
        parity=[],
        e2e=[],
        robot_contacted=False,
        physical_acceptance=None,
    )
    if args.case == "C0020":
        print("[c0020_e2e] Running full 8-tool C0020 chair_push E2E via purefive.Window...", file=sys.stderr, flush=True)
        report["e2e"].append(_run_subprocess("c0020_e2e", "C0020"))
    elif args.case == "D12":
        print("[e2e] Running full two-process E2E OneCode test for D12 (purefive reference_palm)...", file=sys.stderr, flush=True)
        report["e2e"].append(_run_subprocess("e2e", "D12"))
    else:
        parity_cases = ["D0468", "D0444", "D0449", "D0454", "D0445"] if args.case == "all" else [args.case]
        e2e_cases = ["D12", "D0468", "D0444", "D0449", "D0454"] if args.case == "all" else ([] if args.case == "D0445" else [args.case])
        for cid in parity_cases:
            print(f"[parity] Running purefive + FieldDevice propagate_root parity for {cid}...", file=sys.stderr, flush=True)
            report["parity"].append(_run_subprocess("parity", cid))
        for cid in e2e_cases:
            print(f"[e2e] Running full two-process E2E OneCode test for {cid}...", file=sys.stderr, flush=True)
            report["e2e"].append(_run_subprocess("e2e", cid))
        if args.case == "all":
            print("[c0020_e2e] Running full 8-tool C0020 chair_push E2E via purefive.Window...", file=sys.stderr, flush=True)
            report["e2e"].append(_run_subprocess("c0020_e2e", "C0020"))

    print(json.dumps(report, default=plain, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
