"""Passive audit of a five-point/owner trace. This module cannot drive a plant.

All timestamps and vetoes are inputs supplied by the test owner. The returned
residuals are diagnostics only. No new target, gain, torque or motion is made.
"""
from __future__ import annotations

import numpy as np
from scipy.spatial.transform import Rotation

from rsi_code.contracts import digest
from .contracts import require
from .native import AHEAD, BODY_IDS, POINT_IDS

STEP_NS = 2_500_000
PERIOD_NS = 8 * STEP_NS
OWNER_CODES = (1,)*29 + (3,)*6 + (2,)*6  # Metatron, Revo2 right, Revo2 left


def validate_ownership(writes, owners, external, advanced):
    shape = np.asarray(writes).shape
    require(len(shape) == 2 and shape[1] == 41 and len(writes) > 0, "write_shape")
    require(np.asarray(writes).dtype.kind in "iu" and np.all(np.asarray(writes) == 1), "write_count")
    require(np.asarray(owners).dtype.kind in "iu" and np.array_equal(owners, np.broadcast_to(OWNER_CODES, shape)),
            "wrong_axis_owner")
    for value, expected, reason in ((external, False, "external_writer"), (advanced, True, "not_advanced")):
        a = np.asarray(value)
        require(a.dtype.kind == "b" and a.shape == (shape[0],) and np.all(a == expected), reason)


def numeric(v, shape, reason):
    a = np.asarray(v)
    require(a.shape == shape and a.dtype.kind in "iuf" and np.isfinite(a).all(), reason)
    return a


def bools(v, shape):
    a = np.asarray(v)
    require(a.shape == shape and a.dtype.kind == "b", "mask_type")
    return a


def rotations(values, count):
    a = numeric(values, (count,4), "invalid_xyzw")
    require(np.allclose(np.linalg.norm(a,axis=1), 1., rtol=0, atol=1e-6), "non_unit_xyzw")
    return Rotation.from_quat(a)


def check_reference(frame, phase):
    """Bind marker identity, units, current measured pose and both prompt channels."""
    seq = frame["tick"]
    fk, due, window = frame["fk"], frame["due"], frame["window"]
    require(frame["sample_tick"] == frame["imu_tick"] == fk["tick"] == seq, "stale_feedback")
    require(frame["sample_ns"] == fk["time_ns"] == frame["imu_ns"], "sensor_desynchronization")
    require(due["tick"] == seq, "future_reference_as_present")
    require(frame["units"] == ["m","rad","s"] and fk["frame"] == due["frame"] == "world"
            and frame["quaternion"] == "xyzw", "frame_or_unit_mismatch")
    require(all(tuple(v["ids"]) == POINT_IDS for v in (fk, due, window))
            and tuple(window["mask_ids"]) == BODY_IDS, "marker_or_mask_order")
    require(tuple(window["offset_ticks"]) == AHEAD
            and np.array_equal(window["offset_s"], np.array(AHEAD) * .02)
            and window["base_tick"] == seq, "reference_window")
    numeric(frame["imu_gyro_rad_s"], (3,), "imu_gyro")
    rotations([frame["imu_xyzw"]], 1)
    actual = numeric(fk["xyz"], (5,3), "measured_fk")
    goal = numeric(due["xyz"], (5,3), "current_reference")
    actual_r, goal_r = rotations(fk["xyzw"],5), rotations(due["xyzw"],5)
    # Model-specific marker mount is defined in the measured wrist frame.
    # Do not use palm FK or centre-of-object coordinates as policy markers.
    wrists = numeric(fk["wrist_xyz"], (2,3), "missing_wrist")
    wrist_r = rotations(fk["wrist_xyzw"],2)
    require(np.allclose(actual[3:], wrists + wrist_r.apply([.120,0,0]), atol=1e-9, rtol=0)
            and np.allclose(actual_r.as_matrix()[3:], wrist_r.as_matrix(), atol=1e-9, rtol=0),
            "wrist_marker_mismatch")
    numeric(fk["palm_xyz"], (2,3), "missing_palm")
    future = numeric(window["xyz"], (5,5,3), "invalid_future")
    future_rot = numeric(window["xyzw"], (5,5,4), "invalid_future_rotation")
    rotations(future_rot.reshape(-1,4),25)
    require(window["true_means_enabled"] is True, "mask_polarity")
    # A carried hand can have a world target with its local mask disabled.
    # Each body/component mask is gated by its own channel's pose mask.
    visible = []
    for channel in ("world", "local"):
        part = window[channel]
        poses = bools(part["pose_mask"], (5,))
        body = bools(part["body_mask"], (5,5,2))
        require(np.array_equal(poses, phase[channel]["pose_mask"])
                and np.array_equal(body, phase[channel]["body_mask"]), "mask_mismatch")
        visible.append((poses[:,None,None] & body)[:,[BODY_IDS.index(k) for k in POINT_IDS]])
    opened = bools(phase["open_components"], (5,2))
    changed = bools(frame["changed_components"], (5,2))
    require(not np.any(changed & ~opened), "closed_component")
    if phase["hold"]:
        require(np.array_equal(future, np.broadcast_to(goal, future.shape))
                and np.array_equal(future_rot, np.broadcast_to(due["xyzw"], future_rot.shape)),
                "hold_replayed_tail")
    delta = (goal_r * actual_r.inv()).as_rotvec()
    return dict(position_error_m=(goal-actual).tolist(), rotation_error_rad=delta.tolist(),
                world_visible=int(visible[0].sum()), local_visible=int(visible[1].sum()),
                current_tick=seq, first_future_tick=seq+AHEAD[0])


class TraceAudit:
    """A fail-stop observer for packets and acknowledgements, scoped to one run."""
    def __init__(self, config, tick, start_ns, history, owner_epoch):
        self.config = config
        self.next_tick = tick
        self.next_ns = start_ns
        self.history = list(history)
        require(len(self.history) == 8, "missing_history")
        self.owner_epoch = owner_epoch
        self.stopped = None
        self.verified = 0
        self.rows = []

    def review(self, frame, phase):
        row = dict(tick=frame.get("tick"), phase=phase.get("name"), ack_prefix=0,
                   disposition="locked", before_history=digest(self.history), previous_stop=self.stopped,
                   written_values_verified=0, physical_commands=0)
        if not self.stopped:
            try:
                self._review(frame, phase, row)
            except (ValueError, KeyError, IndexError, TypeError, OverflowError) as exc:
                self.stopped = str(exc)
        row.update(stop=self.stopped, after_history=digest(self.history), complete_packets=self.verified)
        self.rows.append(row)
        return row

    def _review(self, f, phase, row):
        tick = f["tick"]
        require(type(tick) is int and tick == self.next_tick, "out_of_sequence")
        require(f["phase"] == phase["name"] and phase["tick"] == tick, "phase_mismatch")
        require(f["owner_epoch"] == self.owner_epoch and f["exclusive"] is True, "owner_conflict")
        require(f["synchronized"] is True and f["fresh"] is True, "stale_or_unsynced")
        times = [f[k] for k in ("sample_ns", "sync_ns", "inference_ns")]
        require(all(type(v) is int for v in times) and times == sorted(times)
                and times[0] == self.next_ns and times[-1] < self.next_ns+PERIOD_NS, "clock_mismatch")
        row["diagnostics"] = check_reference(f, phase)
        numeric(f["q"], (29,), "joint_sample")
        numeric(f["dq"], (29,), "velocity_sample")
        require(f["joints"] == self.config["joint_names"], "joint_order")
        require(f["history"] == self.history, "unsubmitted_history")
        packet = f["native"]
        require(packet["tick"] == tick and packet["origin"] == "Metatron", "wrong_native_owner")
        ctrl = self.config["control"]
        require(np.array_equal(np.array(packet["kp"], "f"), np.array(ctrl["stiffness"], "f")) and
                np.array_equal(np.array(packet["kd"], "f"), np.array(ctrl["damping"], "f")),
                "non_native_gains")
        target = numeric(packet["q"], (29,), "body_target")
        raw = numeric(packet["raw"], (29,), "raw_target")
        row["limited_indices"] = np.flatnonzero(target != raw).tolist()
        row["native_before_guard"] = digest(packet)
        guard = f["guard"]
        require(guard["tick"] == tick and guard["independent"] is True, "unpaired_guard")
        if guard["allow"] is not True:
            require(guard["allow"] is False and guard["reason"] and f["submitted"] is None
                    and not f["acks"], "write_after_veto")
            row.update(disposition="veto", after_guard=None, exit=guard["exit"])
            self.stopped = guard["reason"]
            return
        require(type(f["submit_ns"]) is int and f["submit_ns"] >= times[-1]
                and f["submit_ns"] < self.next_ns+PERIOD_NS,
                "late_or_early_submission")
        require(digest(f["submitted"]) == digest(packet), "packet_rewritten")
        row["after_guard"] = digest(f["submitted"])
        last = f["submit_ns"]
        require(len(f["acks"]) <= 8, "duplicate_ack")
        for i, ack in enumerate(f["acks"]):
            require(ack["tick"] == tick and ack["substep"] == i, "ack_sequence")
            require(ack["owner_epoch"] == self.owner_epoch, "owner_changed")
            require(type(ack["time_ns"]) is int and ack["time_ns"] > last
                    and ack["time_ns"] <= self.next_ns+PERIOD_NS,
                    "late_or_reordered_ack")
            require(type(ack["substep_ns"]) is int and ack["substep_ns"] == self.next_ns+i*STEP_NS,
                    "substep_clock")
            require(ack["time_ns"] >= ack["substep_ns"], "ack_before_substep")
            last = ack["time_ns"]
            validate_ownership([ack["writes"]], [ack["owners"]], [ack["external"]], [ack["advanced"]])
            actual = numeric(ack["applied"], (41,), "applied_control")
            require(np.array_equal(actual, ack["issued"]), "write_value_mismatch")
            row["ack_prefix"] += 1
            row["written_values_verified"] += 41
            if ack.get("stop"):
                require(i+1 == len(f["acks"]), "write_after_stop")
                row.update(disposition="partial_stop", exit=ack["exit"])
                self.stopped = ack["stop"]
                return
        require(row["ack_prefix"] == 8, "missing_ack")
        require(f["final_feedback_tick"] == tick and type(f["feedback_ns"]) is int
                and last <= f["feedback_ns"] <= self.next_ns+PERIOD_NS,
                "feedback_sequence")
        require(f["last_submitted"] == packet["q"], "endpoint_mismatch")
        accepted = ((target - ctrl["pd_action_offset"])/ctrl["action_scale"]).astype("f")
        self.history = [accepted.tolist()] + self.history[:7]
        self.verified += 1
        self.next_tick += 1
        self.next_ns += PERIOD_NS
        row.update(disposition="verified", ack_ns=last)
