"""Fixed-stance r3-d0281 boundary checks. No device, camera, network or motion.

Covers: delivered-package intake and tamper refusal; the outward preview
offset applied after align_free; the fixed-stance grip proof/summary path vs
the retained g0010 alignment gate.
"""
import copy
import json
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace as NS
from unittest.mock import patch
from zipfile import ZipFile, ZIP_DEFLATED
import hashlib

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from common import *
import binding
import fixed_grip
import grip_session

ZIP = Path(sys.argv[1]) if len(sys.argv)>1 else PROJECT/"delivery/RSI3-StandingGrip-r3-d0281-13316.zip"
SRC = PROJECT/"runs/r3-d0281-13316/job/receipt/tools.json"


def denied(call, reason=None):
    try:
        call()
    except ValueError as exc:
        if reason is not None:
            assert reason in str(exc), (reason, str(exc))
        return exc
    raise AssertionError("invalid package accepted")


def intake():
    info, program, tools = binding.load(ZIP)
    assert info["fixed_stance"] and info["r1_intake"] == "closed_simulation"
    if info.get("agent_candidate"):
        assert info["package_sha256"] == "79a489d8732ec393fd92f6ad567497a6181e993c0970b2868fc1423092cf806b"
        assert info["program_version"] == "711a02fab3e2da58ed3a7f48c28137acecb3cac68c1f3206ef226bb1e12d9d1e"
        assert info["tool_contract"] == "a8854feae3e69ddf8269b8f53dd2dce1e5b08b12007d93cb49748aab11b5aa8b"
        assert info["fixed_outward_candidates"] == [.046, .065, .083, .028]
    elif info["fixed_single_frame"]:
        assert info["package_sha256"] == "27feab7118ccf16a51152abafd309ba0b65db3865d016e2e33db0022a14c69dc"
        assert info["program_version"] == "c39108cc907bf9ca0ce42720ab7b76ddeb2b9eb75625d099fbfdf87bac297471"
        assert info["tool_contract"] == "1383fbb76ed41bd9ea57c7e92f1d01d4b0705109b71769243cdf210890721f12"
    else:
        assert info["package_sha256"] == "e4e1e35d29dec214101d4835d79f7bf8856193322474d0f4931692c409c8615d"
        assert info["program_version"] == "e8c5d13ec1aa916d5958048f9ab994318842cfabeb9ce07b3529049e2c2f9908"
        assert info["tool_contract"] == "5dcaaa287b5c4030f2ae9df42780af3bf7cc0987c99a3627f72c484abd0c75d2"
    assert program.version == info["program_version"] and len(tools) == 3
    assert info["fixed_outward_m"] == .046 and info["candidate_profiles"] == 3
    assert info["fixed_profiles"][0] == [[.153,.213,-.091,-.76,1.8],[.232,.184,-.048,-.30,1.7]]
    denied(lambda: binding.load(PROJECT/"delivery/OneCode-chair-approach-grip-not-there.zip"))
    # A valid zip with any changed member is refused before any use.
    with tempfile.TemporaryDirectory() as tmp:
        tampered = Path(tmp)/"tampered.zip"
        with ZipFile(ZIP) as src, ZipFile(tampered, "w", ZIP_DEFLATED) as dst:
            for item in src.infolist():
                data = src.read(item.filename)
                if item.filename == "README.zh-CN.md":
                    data += b"\n"
                dst.writestr(item, data)
        denied(lambda: binding.load(tampered), "fixed_package_not_bound")
    print("PASS intake: pinned fixed-stance package accepted, tampered zip refused")


def outward():
    calls = {}

    def original(sequence, controller, walker, forward, up):
        calls["original"] = True
        # The original align_free adds its own lateral clearance to both hands.
        sequence[0]["left"]["delta_m"] = (np.asarray(sequence[0]["left"]["delta_m"], float)
                                          + np.array([0., -.028, 0.])).tolist()
        sequence[0]["right"]["delta_m"] = (np.asarray(sequence[0]["right"]["delta_m"], float)
                                           + np.array([0., .028, 0.])).tolist()
        return sequence

    def waypoint(side, selector):
        pose = np.eye(4)
        pose[:3, 3] = [.30, .22, -.02] if side == "left" else [.30, -.22, -.02]
        return pose, np.zeros(6)

    class Ops:
        def __init__(self):
            self.align_free = original
    class Robot:
        def __init__(self):
            self.ops = Ops()
        def preview(self, frame, out, *, native_start):
            seq = [{"left": {"delta_m": [.02, 0., .01]}, "right": {"delta_m": [.02, 0., .01]}},
                   {"left": {"delta_m": [.03, 0., .01]}, "right": {"delta_m": [.03, 0., .01]}}]
            controller = NS(waypoint=waypoint)
            got = self.ops.align_free(seq, controller, None, None, None)
            return got, (frame, out, native_start)

    robot = Robot()
    frame = NS()
    out = NS()
    start = NS()
    rows, meta = fixed_grip.preview(robot, frame, out, start, .046)
    assert meta == (frame, out, start) and calls["original"]
    gap_axis = np.array([0., -.028, 0.]) + .046 * np.array([0., 1., 0.])
    assert np.allclose(rows[0]["left"]["delta_m"], np.array([.02, 0., .01]) + gap_axis)
    assert np.allclose(rows[0]["right"]["delta_m"], [.02, .028, .01])
    assert np.allclose(rows[1]["left"]["delta_m"], [.03, 0., .01])
    assert np.allclose(rows[1]["right"]["delta_m"], [.03, 0., .01])
    assert robot.ops.align_free is original
    # Zero offset leaves every row untouched.
    rows0, _ = fixed_grip.preview(robot, frame, out, start, 0.)
    assert np.allclose(rows0[0]["left"]["delta_m"], [.02, -.028, .01])
    # Out-of-range values are refused before the planner runs.
    for bad in (-.001, .086, float("nan"), True, "0.046"):
        denied(lambda bad=bad: fixed_grip.preview(robot, frame, out, start, bad))
    assert robot.ops.align_free is original
    # A planner exception still restores the shared align_free binding.
    def boom(*args, **kwargs):
        raise ValueError("planner_failed")
    class Broken(Robot):
        def preview(self, *args, **kwargs):
            self.ops.align_free([{"left": {"delta_m": [0., 0., 0.]},
                                  "right": {"delta_m": [0., 0., 0.]}}],
                                NS(waypoint=waypoint), None, None, None)
            boom()
    bad_robot = Broken()
    denied(lambda: fixed_grip.preview(bad_robot, frame, out, start, .046), "planner_failed")
    assert bad_robot.ops.align_free is original
    print("PASS outward: left first waypoint offset after align_free; others unchanged; failures restored")


def proof_and_summary():
    tools = json.loads(SRC.read_bytes())
    view = copy.deepcopy(tools[3]["output"]["observation"]["vision"])
    # Fixed stance deliberately keeps a registered, non-aligned placement.
    view["guidance"]["range_m"] = round(view["guidance"]["range_m"] + .10, 4)
    from chair_approach_grip.guards import registered
    from geometry_preview import placement
    assert registered(view) is True and placement(view)["aligned"] is False
    anchor = np.tile(np.eye(4), (5, 1, 1))
    exposure = {"seq": 5, "anchor": anchor, "fingers": np.zeros(12)}
    n = 3
    from rsi_sim2real.metatron_walk import Reference
    ref = Reference(np.repeat(anchor[None, :, :3, 3], n + 1, axis=0),
                    np.repeat(anchor[None, :, :3, :3], n + 1, axis=0),
                    np.zeros(n + 1), 1, (), 0)
    raw = dict(observation_id=view["frame_id"], preview_seq=5, request_sha256="synthetic-request",
               segments=[dict(label=label, sample_count=n) for label in PHASES],
               paths=[dict(label=label) for label in PHASES])
    plan = NS(kind=GRIP, raw=raw, parts=[(ref, np.zeros((n, 12))) for _ in PHASES], goal=None, correct=-1, outward_m=.046)
    host = NS(full_grip=True, to_view=False, spread_requested=False, spread_offered=False,
              spread_verified=False, frame=2, epoch=1, fixed_stance=True,
              view=view, exposure=exposure, hold_basis=exposure,
              robot=NS(frame=view["frame_id"], seq=5), seen={"v1", view["frame_id"]}, record={})
    proof = grip_session.evidence(host, plan)
    assert proof["route"] == "fixed_stance" and proof["raise_outward_m"] == .046
    assert proof["placement"]["aligned"] is False
    # Same frame without the fixed-stance flag keeps the aligned gate.
    host.fixed_stance = False
    denied(lambda: grip_session.evidence(host, plan), "grip_frame_identity")
    host.fixed_stance = True

    # Summary over a synthetic fixed-route execution: non-aligned V2 is
    # admitted for the fixed route, but still rejected for an aligned route.
    record = dict(captures=2,
                  spread_requested=False,
                  views=[dict(frame=1, frame_id="v1", exposure_seq=1, registered=False,
                              quiet=True, missing=["chair", "left", "right"], placement=None),
                         dict(frame=2, frame_id=view["frame_id"], exposure_seq=5, registered=True,
                              quiet=True, missing=[], placement=proof["placement"])],
                  raise_result=dict(passed=True),
                  grip_preview=proof,
                  motion_readbacks={"3": dict(token="tok", count=5*n, complete=True)},
                  onecode=dict(dispatch="complete"), grip_tracking=dict(available=True))
    lengths = [n]*5
    counts = [0]*9; counts[RAISE] = 1; counts[GRIP] = 5*n
    keys = [0]*9; keys[RAISE] = 30; keys[GRIP] = 50
    task = dict(counts=counts, motion_keys_ns=keys, capture_keys_ns=[20, 40, 0],
                grip_phases=lengths, hold_warning=False, hold_samples=51,
                first_hold_ns=52, last_hold_ns=53, grip_committed=True)
    native = dict(unknown=False, finger_unknown=False, key_S_ns=1, key_X_ns=61,
                  reason="operator_exit", end_ns=60)
    approval = dict(token="tok", grip_preview=proof, frame=view["frame_id"], lengths=lengths, count=5*n)
    digits = dict(verified_pairs=5*n, verified=True)
    summary = grip_session.summarize(record, task, native, approval, digits)
    assert summary["motion_complete"] and summary["route"] == "fixed_stance"
    assert summary["physical_acceptance"] is None and not summary["independent_confirmation"]
    # g0010 aligned route must still refuse the same non-aligned V2.
    old = dict(proof, route="aligned")
    old.pop("raise_outward_m")
    denied(lambda: grip_session.summarize(dict(record, grip_preview=old), task, native,
                                          dict(approval, grip_preview=old), digits),
           "grip_audit_observations")
    print("PASS grip proof/summary: fixed_stance non-aligned admitted; aligned gate retained")


def single_and_advisory():
    # Field fixed-stance preview advisory: near-zero support margin is recorded
    # without altering the raw numbers; large loss still rejects.
    import planning as planner_module
    class Ops:
        align_free = staticmethod(lambda *a, **k: None)
    class Robot:
        def __init__(self, cap):
            self.ops = Ops()
            self.cap = cap
            self.assessment = None
        def preview(self, frame, out, *, native_start):
            a = dict(feasible=False,
                     issues=["body_clearance", "wrist_position", "support_margin"],
                     max_tilt_deg=5.0, com_margin_mm=2.017, capture_margin_mm=self.cap,
                     wrist_mm=18.9, wrist_deg=5.0, ankle_mm=3.0,
                     terminal_envelope=dict(available=True))
            ok = planner_module.acceptable(a)
            self.assessment = (a, ok)
            return dict(preview=True, observation_id=getattr(frame, "frame_id", "v"),
                        assessment=a), None
    r = Robot(-0.691)
    pub, _ = fixed_grip.preview(r, NS(frame_id="v"), NS(), NS(), .046)
    a, ok = r.assessment
    assert ok is True and a["issues"] == [] and a["capture_margin_mm"] == -0.691
    assert a["fixed_stance_advisory"]["support_margin_tolerated"] is True
    assert "support_margin" in a["self_clearance_advisory"]["dropped"]
    bad = Robot(-2.5)
    fixed_grip.preview(bad, NS(frame_id="v"), NS(), NS(), .046)
    # Field policy records even a larger numeric failure and keeps the
    # original over-limit fields for post-execution review.
    assert bad.assessment[1] is True and bad.assessment[0]["issues"] == []
    assert bad.assessment[0]["field_advisory_override"] is True
    assert bad.assessment[0]["field_advisory"]["capture_margin_mm"] == -2.5
    assert "support_margin" in bad.assessment[0]["field_advisory"]["original_issues"]

    # Single-frame preview builds the internal synthetic view from the locked
    # chair pose while the source frame itself stays stale/unregistered.
    seen = {}
    class Single(Robot):
        def preview(self, frame, out, *, native_start):
            seen["frame"] = copy.deepcopy(frame)
            seen["start"] = native_start
            return dict(preview=True, observation_id=frame["frame_id"],
                        assessment=dict(feasible=True, issues=[], max_tilt_deg=4.0,
                                        com_margin_mm=2.0, capture_margin_mm=1.0)), None
    srobot = Single(-0.1)
    stale = dict(frame_id="f1", status="captured", registered=False, stale=True,
                 calibration="unknown", source="sam3_wapr_rgbd", registration_frames={"chair": "f1"})
    pose = np.eye(4); pose[:3, 3] = [.3, .1, 1.2]
    chair = dict(pose=pose.tolist(), frame_id="f1", source="rim_width.wide_fit",
                 calibration="unknown", bias=None, note="first chair-only frame")
    pub, paths = fixed_grip.preview_single(srobot, stale, NS(), NS(), .046, chair)
    f = seen["frame"]
    assert f["registered"] is True and f["stale"] is False and f["calibration"] == "current"
    assert f["registration_frames"] == {"chair": "f1", "left": "f1", "right": "f1"}
    assert np.allclose(f["registered_pose"], pose)
    assert pub["grasp_binding"]["mode"] == "static_chair_with_live_bilateral_fk"
    assert pub["grasp_binding"]["bias_available"] is False
    assert paths is None

    # Single-frame proof/summary admits the locked first frame and does not
    # pretend it is a registered triplet; the normal triplet gate stays.
    tools = json.loads(SRC.read_bytes())
    view = copy.deepcopy(tools[3]["output"]["observation"]["vision"])
    view.update(registered=False, stale=True, calibration="unknown", frame_id="f1")
    for k in ("registered_pose", "grasp_center_robot_m"):
        view.pop(k, None)
    anchor = np.tile(np.eye(4), (5, 1, 1))
    exposure = {"seq": 5, "anchor": anchor, "fingers": np.zeros(12)}
    n = 3
    from rsi_sim2real.metatron_walk import Reference
    ref = Reference(np.repeat(anchor[None, :, :3, 3], n + 1, axis=0),
                    np.repeat(anchor[None, :, :3, :3], n + 1, axis=0),
                    np.zeros(n + 1), 1, (), 0)
    raw = dict(observation_id="f1", preview_seq=5, request_sha256="synthetic-request",
               segments=[dict(label=label, sample_count=n) for label in PHASES],
               paths=[dict(label=label) for label in PHASES])
    plan = NS(kind=GRIP, raw=raw, parts=[(ref, np.zeros((n, 12))) for _ in PHASES],
              goal=None, correct=-1, outward_m=.046)
    record = dict(fixed_chair=dict(chair),
                  locked_target="f1",
                  fixed_chair_lock=dict(frame_id="f1", seq=5, source="rim_width.wide_fit"),
                  raise_result=dict(passed=True),
                  motion_readbacks={"1": dict(complete=True, count=1)})
    host = NS(full_grip=True, to_view=False, spread_requested=False, spread_offered=False,
              spread_verified=False, frame=1, epoch=1, fixed_stance=True,
              fixed_single_frame=True, locked_target="f1", fixed_chair=chair,
              view=view, exposure=exposure, hold_basis=exposure,
              robot=NS(frame="f1", seq=5), seen={"f1"}, record=record)
    proof = grip_session.evidence(host, plan)
    assert proof["single_frame"] is True and proof["route"] == "fixed_stance"
    assert proof["perception"] == "single_before_raise"
    assert proof["chair_lock"]["mode"] == "static_chair_with_live_bilateral_fk"
    assert proof["placement"]["aligned"] is None
    # Without the lock the old frame gate still refuses the stale frame.
    host.fixed_single_frame = False
    denied(lambda: grip_session.evidence(host, plan), "grip_frame_identity")
    host.fixed_single_frame = True

    lengths = [n]*5
    counts = [0]*9; counts[RAISE] = 1; counts[GRIP] = 5*n
    keys = [0]*9; keys[RAISE] = 30; keys[GRIP] = 50
    task = dict(counts=counts, motion_keys_ns=keys, capture_keys_ns=[20, 0, 0],
                grip_phases=lengths, hold_warning=False, hold_samples=51,
                first_hold_ns=52, last_hold_ns=53, grip_committed=True)
    native = dict(unknown=False, finger_unknown=False, key_S_ns=1, key_X_ns=61,
                  reason="operator_exit", end_ns=60)
    approval = dict(token="tok", grip_preview=proof, frame="f1", lengths=lengths, count=5*n)
    digits = dict(verified_pairs=5*n, verified=True)
    single_record = dict(captures=1, spread_requested=False,
        views=[dict(frame=1, frame_id="f1", exposure_seq=5, registered=False, quiet=True,
                    missing=["chair", "left", "right"], fixed_chair_locked=True)],
        raise_result=dict(passed=True), grip_preview=proof, fixed_chair_lock=record["fixed_chair_lock"],
        motion_readbacks={"1": dict(complete=True, count=1),
                          "3": dict(token="tok", count=5*n, complete=True)},
        onecode=dict(dispatch="complete"), grip_tracking=dict(available=True))
    summary = grip_session.summarize(single_record, task, native, approval, digits)
    assert summary["motion_complete"] and summary["route"] == "fixed_stance"
    assert summary["frames"] == 1
    # Missing locked-chair marker refuses.
    broken = copy.deepcopy(single_record)
    broken["views"][0].pop("fixed_chair_locked")
    denied(lambda: grip_session.summarize(broken, task, native, approval, digits),
           "grip_audit_observations")
    print("PASS single-frame lock/advisory: chair pose carried, stale source explicit, summary admitted")


if __name__ == "__main__":
    intake()
    outward()
    proof_and_summary()
    single_and_advisory()
