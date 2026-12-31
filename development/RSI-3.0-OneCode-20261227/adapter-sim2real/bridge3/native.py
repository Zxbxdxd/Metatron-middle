"""Read-only joins of archived Metatron packets, control arrays and feedback.

No policy import, control loop, plant, command emission or trajectory generation.
Indexing is zero-based. Native archive data stays outside the public Toolkit.
"""
from __future__ import annotations

from collections import Counter
from hashlib import sha256

import numpy as np

from .contracts import CHAIR, GRAPH, ROOT, SPECS, read, require, sha


ALLOW = ROOT / "data/validation/onecode-a4-chair-20261224/deploy/allowlist"
STRUCTURE = (ROOT / "development/RSI-2.0-Metatron-20261226/adapter/"
             "v6-band-axis-audit-20261226/evidence/actual-model-structure.json")
JOINT_Q = np.r_[7:29, 40:47]
JOINT_V = JOINT_Q - 1
POINT_IDS = (16, 7, 13, 24, 32)
BODY_IDS = (16, 13, 7, 24, 32)
LABELS = ("torso_link", "left_ankle_roll_link", "right_ankle_roll_link",
          "left_rubber_hand", "right_rubber_hand")
AHEAD = (3, 8, 15, 24, 35)
OWNERS = ("Metatron",)*29 + ("Revo2.right",)*6 + ("Revo2.left",)*6


def profile():
    manifest = ALLOW / "inventory.json"
    cfg = ALLOW / "cup/robot/robot37.json"
    require(sha(manifest) == "452fa70a5ee0ad50d9d0bbf38ac226c50bb0cb827becfc09e78183d114ff4518"
            and sha(cfg) == read(manifest)["cup/robot/robot37.json"], "native profile drift")
    config = read(cfg)
    require(config["graph_sha256"] == GRAPH and tuple(config["body_names"][k] for k in POINT_IDS) == LABELS,
            "five-point identity")
    require(sha(STRUCTURE) == "243f497472812b7f483c5663f80562db7270344a47e4e7d7c3af2137460ee0f0",
            "model structure changed")
    layout = read(STRUCTURE)
    joints = [a.split("/")[-1] for a in layout["actuator_names"]]
    require(joints[:29] == config["joint_names"] and len(set(joints)) == len(joints) == 41
            and all(x.startswith("right_") for x in joints[29:35])
            and all(x.startswith("left_") for x in joints[35:])
            and np.array_equal(layout["qposadr_by_aid"][:29], JOINT_Q)
            and np.array_equal(layout["dofadr_by_aid"][:29], JOINT_V)
            and layout["sha256"] == read(SPECS[CHAIR].release/"release.json")["models"][CHAIR],
            "model mapping")
    return config, layout


def arrays(folder):
    with np.load(folder / "native-control.npz", allow_pickle=False) as native:
        result = {k: native[k] for k in ("packets", "raw", "span", "previous_actions",
                                         "last_submitted", "feedback")}
    with np.load(folder / "trajectory.npz", allow_pickle=False) as path:
        result.update({k: path[k] for k in ("states", "initial", "phases", "refs", "controls")})
    terminal = read(folder / "minimal.json").get("terminal_motor_step")
    if terminal and terminal["committed"] is False:
        result.update(terminal_q=np.array(terminal["q_rad"]), terminal_dq=np.array(terminal["dq_rad_s"]))
        result["phases"] = np.append(result["phases"], terminal["phase"])
    return result


def tick_view(data, index):
    """Read a source-backed row. No interpolation, no invented masks or receipts."""
    require(0 <= index < len(data["packets"]), "no such packet")
    p = data["packets"][index]
    f = data["feedback"]
    committed = index < len(data["states"])
    pos = data["states"][index,JOINT_Q+1] if committed else data["terminal_q"]
    vel = data["states"][index,len(data["initial"])+JOINT_Q] if committed else data["terminal_dq"]
    return dict(index=index, phase=str(data["phases"][index]), time_s=float(p[0]), committed=committed,
                q_rad=p[88:117].tolist(), dq_rad_s=p[117:146].tolist(),
                marker_reference_world_m=p[146:].reshape(5,3).tolist(),
                recorded_feedback=f[f[:,0] == p[0]].tolist() if len(f) else [],
                previous_action=data["previous_actions"][index].tolist(),
                raw_target_rad=data["raw"][index].tolist(), target_rad=p[1:30].tolist(),
                kp=p[30:59].tolist(), kd=p[59:88].tolist(), span=int(data["span"][index]),
                controls=data["controls"][index*8:index*8+8].tolist(),
                post_q_rad=pos.tolist(), post_dq_rad_s=vel.tolist(),
                per_write_owner=None, per_axis_count=None, physical_ack=None, actual_input_masks=None)


def inspect(folder, release, model):
    config, layout = profile()
    same_model = layout["sha256"] == model
    spec = read(folder / "minimal.json")
    gains = read(folder / "gains.json")
    require(release["runtime"] == sha(ALLOW/"inventory.json") and
            release["graph"] == spec["graph"] == GRAPH and gains["controller"] == release["control"]
            and release["control"].items() <= spec.items() and spec["owner"] == "Metatron"
            and spec["body_dofs"] == 29 and spec["fingers"] == "Revo2" and spec["simulation_only"] is True
            and spec["history_samples"] == 8 and spec["history"] == "submitted"
            and spec["ik"] == "preview_only" and spec["feedback"] == "five_point_only"
            and spec["pd"] == "graph_native" and not spec["arm_servo"] and not spec["auxiliary_torque"],
            "native binding")
    require(spec["actor_hz"] == 50 and gains["step"] == .0025
            and spec["plant_step_ms"] == 2.5 and spec["actuation_ms"] == 5., "simulation clock")
    data = arrays(folder)
    p, raw, history = (data[k] for k in ("packets", "raw", "previous_actions"))
    initial, states, controls, refs, phases = (data[k] for k in ("initial", "states", "controls", "refs", "phases"))
    n = len(p)
    require(n > 0 and p.shape == (n,161) and raw.shape == history.shape == (n,29)
            and all(np.isfinite(v).all() for k,v in data.items() if k != "phases"), "packet arrays")
    committed = spec["committed"]
    terminal = spec.get("terminal_motor_step")
    extra = spec["substeps"] - committed*8
    require(not spec.get("fault") and spec["inferences"] == len(phases) == n and
            spec["phase_counts"] == dict(Counter(phases)) and committed == len(states) == len(refs)
            and controls.shape == (spec["substeps"],41) and refs.shape == (committed,41),
            "inconsistent A4 control log")
    if terminal:
        require(terminal["committed"] is False and spec["incomplete"] is True and n == committed+1
                and terminal["index"] == extra and 0 < extra < 8 and terminal.get("reason")
                and terminal["reason"] == read(folder/"result.json")["stopped"]
                and abs(terminal["time_s"] - p[-1,0] - extra*gains["step"]) < 1.e-9
                and data["terminal_q"].shape == data["terminal_dq"].shape == (29,), "terminal prefix")
    else:
        require(not spec.get("incomplete") and committed == n and extra == 0, "unexplained partial packet")
    cmd, kp, kd, q, dq = (p[:,i:i+29] for i in range(1,146,29))
    period_error = np.abs(np.diff(p[:,0])-.020)
    require(p[0,0] == 0. and period_error.max() < 1.e-9 and
            np.max(np.abs(states[:,0] - p[:committed,0] - .020)) < 1.e-9, "nonuniform packet clock")
    # The 29 body joints are not a contiguous slice of qpos. The left
    # finger coordinates occur before the right arm in the generalized state.
    require(np.array_equal(q[0], initial[JOINT_Q]) and not np.any(dq[0]) and
            np.array_equal(q[1:], states[:n-1, JOINT_Q+1]) and
            np.array_equal(dq[1:], states[:n-1, len(initial)+JOINT_Q]), "sensor/packet alignment")
    require(np.array_equal(cmd[:committed], refs[:,:29]), "committed endpoint")
    if not terminal or extra >= 2+data["span"][-1]:
        require(np.array_equal(data["last_submitted"].ravel(), p[-1,1:88]), "submitted endpoint")
    elif extra <= 2:
        require(np.array_equal(data["last_submitted"].ravel(), p[-2,1:88]), "latency prefix")
    else:
        # Check only the last available readback against the bound linear
        # ramp fraction. Never emit or extrapolate the unexecuted suffix.
        progress = (extra-2)/data["span"][-1]
        require(np.allclose(data["last_submitted"][0]-cmd[-2], progress*(cmd[-1]-cmd[-2]),
                            atol=1e-12,rtol=0) and
                np.array_equal(data["last_submitted"][1:].ravel(), p[-1,30:88]), "partial ramp")
    ctrl = config["control"]
    for key, parameter, measured in (("kp", "stiffness", kp), ("kd", "damping", kd)):
        require(gains[key] == ctrl[parameter] and np.all(measured.astype("f") == np.array(gains[key],"f")),
                "gain differs from native " + key)
    previous = np.vstack((q[:1], cmd[:-1]))
    actual_history = ((previous - ctrl["pd_action_offset"]) / ctrl["action_scale"]).astype("f")
    require(np.array_equal(history, actual_history), "history from predicted instead of submitted")
    delta = np.abs(cmd - previous)
    span = np.ceil(np.maximum(np.max(delta * kp, axis=1)/12., np.max(delta, axis=1)/.22))
    require(np.array_equal(data["span"], np.clip(span,1,6)), "native resampling span")
    # An equality audit of already recorded efforts. The first substep is
    # still under the prior submission because the native latency is 5 ms.
    first = (kp*(previous-q) - kd*dq) / gains["gear"]
    error = np.abs(controls[::8,:29] - first)
    require(not np.any(error), "first recorded effort mismatch")
    clipped = raw != cmd
    hits = np.any(clipped, axis=1)
    require(int(hits.sum()) == spec["limited"], "limit accounting")
    saturation = None
    if same_model:
        limits = np.array(layout["jnt_range_by_aid"][:29])
        band = np.array(layout["actuator_ctrlrange"][:29])
        require(gains["gear"] == layout["actuator_gear"][:29]
                and np.array_equal(cmd, np.clip(raw, *limits.T))
                and np.all(controls[:,:29] >= band[:,0]) and np.all(controls[:,:29] <= band[:,1]),
                "model limits differ")
        saturation = int(np.sum((controls[:,:29] == band[:,0]) | (controls[:,:29] == band[:,1])))
    feedback = data["feedback"]
    idx = np.rint(feedback[:,0] * 50.).astype(int) if len(feedback) else np.array([], int)
    if len(feedback):
        require(feedback.shape[1] == 20 and idx.min() >= 0 and idx.max() < n
                and np.array_equal(feedback[:,0], p[idx,0]) and np.isin(feedback[:,1], (0,1)).all()
                and len(set(zip(idx,feedback[:,1]))) == len(feedback), "unpaired hand feedback")
    boundaries = np.flatnonzero(phases[1:] != phases[:-1]) + 1
    # Store a source index for every row. The original numeric values are
    # available through tick_view without copying the entire physical trace.
    ticks = dict(index=np.arange(n), time_s=p[:,0], phase=phases, substeps_start=np.arange(n)*8,
                 substeps_recorded=np.minimum(8, len(controls)-np.arange(n)*8), committed=np.arange(n)<committed,
                 hand_feedback_rows=np.bincount(idx,minlength=n), changed_by_limits=clipped,
                 max_command_delta_rad=delta.max(axis=1), first_effort_error=error.max(axis=1),
                 native_span=data["span"], marker_delta_m=np.linalg.norm(
                     np.diff(p[:,146:].reshape(n,5,3), axis=0, prepend=p[:1,146:].reshape(1,5,3)),axis=2))
    tags = ["sub_writes", "sub_owner", "sub_external", "sub_advanced", "sub_q", "sub_dq",
            "packet_times", "packet_masks", "ack_time_ns"]
    with np.load(folder / "native-control.npz", allow_pickle=False) as source:
        absent = [k for k in tags if k not in source.files]
    samples = sorted(set([0, n-1, int(delta.max(axis=1).argmax()), *boundaries[:1].tolist()]))
    summary = dict(ticks=n, substeps=len(controls), changes=len(boundaries), committed=committed,
                   terminal_substeps=extra, terminal=terminal, clock_max_error_s=float(period_error.max()),
                   first_substep_count=n, first_effort_max_error=float(error.max()),
                   history_matched=n, history_vector_size=29, full_history_tensor_observed=False,
                   per_side_feedback_rows=len(idx), feedback_ticks=len(set(idx)),
                   max_command_delta_rad=float(delta.max()), max_marker_delta_m=float(ticks["marker_delta_m"].max()),
                   limited_packets=int(hits.sum()), limited_axes=int(clipped.sum()), actuator_band_hits=saturation,
                   actual_model_limits_verified=same_model, model_sha256=model, controller=release["control"],
                   submitted_digest=sha256(np.ascontiguousarray(cmd).tobytes()).hexdigest(),
                   unavailable_fields=absent, single_writer_proven=False, hardware_time_proven=False,
                   phase_changes=boundaries.tolist(), examples=[tick_view(data,i) for i in samples])
    return summary, ticks
