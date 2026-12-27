"""Admission checks only. The published cell chooses its geometry and branch."""
import math

from bridge3.contracts import require
from bridge3.routes import measured_hands, number, vector
from rsi_code.contracts import digest
from .binding import TASK, STEPS


def transform(matrix):
    return type(matrix) is list and len(matrix) == 4 and all(vector(v, 4) for v in matrix)


def state_ok(obs, previous, tool, advanced):
    robot = obs["robot"]
    time = obs["time_s"]
    require(number(time) and time >= previous["time_s"]
            and advanced is (time > previous["time_s"]) and robot["time_s"] == time, "clock_mismatch")
    phase = "grip" if tool == "move_bimanual" else "free"
    require(robot["control_phase"] == phase and not robot.get("held"), "phase_mismatch")
    require(obs["task"]["id"] == TASK and type(obs["task"]["success"]) is bool
            and (phase == "grip" or obs["task"]["success"] is False), "task_mismatch")
    require(vector(robot["q_rad"], 29) and vector(robot["dq_rad_s"], 29)
            and transform(robot["base_T"]), "body_feedback_missing")
    measured_hands(obs)
    require(all(transform(robot["hands"][s]["wrist_fk"]) for s in ("left", "right")), "wrist_feedback_missing")


def supported(robot):
    return (robot.get("stationary_ready") is True and vector(robot.get("dq_rad_s"), 29)
            and max(map(abs, robot["dq_rad_s"])) <= .20 and transform(robot.get("base_T"))
            and robot["base_T"][2][2] > math.cos(math.radians(20.)))


def registered(view):
    frame = view.get("frame_id")
    return (type(frame) is str and 0 < len(frame) <= 120 and view.get("status") == "captured"
            and view.get("stale") is False and view.get("registered") is True
            and view.get("calibration") == "current" and view.get("calibration_qualified") is False
            and view.get("source") == "sam3_wapr_rgbd" and transform(view.get("registered_pose"))
            and view.get("registration_frames") == dict.fromkeys(("chair", "left", "right"), frame)
            and (view.get("guidance") or {}).get("source") == "registered_region")


def frame_key(view):
    # The A4 host decorates a capture with a camera field, absent later.
    return digest({k:v for k,v in view.items() if k != "camera"})


def assessment_ok(a):
    return (a.get("feasible") is True and a.get("issues") == [] and number(a.get("max_tilt_deg"))
            and 0 <= a["max_tilt_deg"] < 20
            and all(number(a.get(k)) and a[k] > 0 for k in ("com_margin_mm", "capture_margin_mm")))


def endpoint(reply):
    require(reply.get("preview") is False and assessment_ok(reply["assessment"]), "execution_assessment")
    segments = reply["segments"]
    require([s["label"] for s in segments] == STEPS
            and all(type(s["sample_count"]) is int and s["sample_count"] > 0 for s in segments),
            "incomplete_grip_sequence")
    tracking = reply["tracking"]
    require(tracking.get("available") is True and tracking["source"] == "command_vs_encoder_fk"
            and all(number(tracking[side][k]) and tracking[side][k] >= 0
                    for side in ("left", "right") for k in ("mm", "deg")), "tracking_missing")


def resistance(robot):
    """A supplementary readback, never a contact judge."""
    hands = robot["hands"]
    for side in ("left", "right"):
        h = hands[side]
        residual = [c-e for c,e in zip(h["command_rad"], h["encoder_rad"], strict=True)]
        if min(max(residual[:2]),max(residual[2:])) < .01:
            return False
    return .18 < math.dist(*[[hands[side]["fk"][i][3] for i in range(3)]
                              for side in ("left", "right")]) < .80
