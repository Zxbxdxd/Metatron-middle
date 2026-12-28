"""Check installed geometry against saved encoder rows. No device or dispatch code."""
from pathlib import Path
import sys
import copy
import json
import socket
import subprocess

sys.path.insert(0, str(Path(__file__).resolve().parent))
import chain
import binding
import field_mount
import field_view
import posture
from common import ROOT, PROJECT, HERE, Measured, bindings, np, platform, signature, site, stream_recv
from reference import Lane,startup_binding


def check_worker():
    # Only the private Unix sockets. Do not start the owner or send a proposal.
    channel, actor = socket.socketpair(type=socket.SOCK_SEQPACKET)
    ctrl, loader = socket.socketpair()
    with channel, actor, ctrl, loader:
        with subprocess.Popen([sys.executable, "-IBu", HERE/"reference.py", str(actor.fileno()),
                               str(loader.fileno())], pass_fds=(actor.fileno(), loader.fileno()),
                              stdin=subprocess.DEVNULL, env=dict(site.ENV, CUDA_VISIBLE_DEVICES="")) as proc:
            actor.close()
            loader.close()
            try:
                ctrl.settimeout(35)
                assert stream_recv(ctrl) == startup_binding(field_mount.installed())
            finally:
                ctrl.close()
                channel.close()
                if proc.wait(timeout=8) != 0:
                    raise ValueError("geometry worker failed")


def recorded_pose(bundle, lanes):
    record = posture.from_lanes(bundle, lanes)
    assert record["ready"]
    np.testing.assert_allclose([record["sides"][s]["inward_deg"] for s in ("left", "right")],
                               [16.175, 9.601], atol=.001)
    assert record["initial_body_gaps"]["right"]["links"] == ["right_wrist_yaw_link","right_hip_pitch_link"]
    return record


def check():
    saved = ROOT/"data/hardware/chair3-hand-pose-4c9fj8ib"
    capture = ROOT/"data/hardware/chair3-preflight-s0-c4aiqyof"
    assert signature(saved/"states.txt") == "01502eeb66594a78f4ab3407954ab79b110f2b67584ff307eb04c57dd6bb3b4d"
    assert signature(capture/"field.jsonl") == "c019296bb235d41468b879bb8876e5d149933273fc43dd0b5c57941d294a0404"
    lanes = site.diagnose.parse((saved/"states.txt").read_bytes(),0,10**19)
    previous = json.loads((saved/"posture.json").read_bytes())
    assert all(side["issues"] == ["掌心向内"] for side in previous["sides"].values())
    obs = json.loads((capture/"field.jsonl").read_bytes().splitlines()[1])["reply"]["observation"]
    sensor = json.loads((capture/"frame-1/approach/sensor.json").read_bytes())
    assert obs["vision"]["frame_id"] == sensor["registered_frame"]
    nominal = platform()
    raw = chain.sample(nominal,obs,sensor["exposure_seq"])
    old = Measured(nominal,raw)
    before = old.sense()
    five = old.walker.measured()[0]
    try:
        field_view.check_empty(before, five[0])
    except ValueError as exc:
        assert str(exc) == "empty inward natural hands required"
    else:
        raise AssertionError("historical stop not reproduced")

    invalid = field_mount.profile()
    quats = invalid["wrist_T_hand_wxyz"]
    quats["left"], quats["right"] = quats["right"], quats["left"]
    try:
        field_mount._configure(nominal[1], bindings(), invalid)
    except Exception as exc:
        assert "wrong_site_axes" in str(exc)
    else:
        raise AssertionError("swapped mount accepted")

    bundle = binding.verify_local()
    assert bundle is field_mount.field_platform()
    assert bundle[3] == nominal[3] and bundle[1] is not nominal[1]
    assert np.array_equal(bundle[1].body_pos, nominal[1].body_pos)
    changed = np.flatnonzero((bundle[1].body_quat != nominal[1].body_quat).any(axis=1))
    assert changed.tolist() == list(old.walker.palms)
    result = recorded_pose(bundle,lanes)
    actual = Measured(bundle,raw)
    current = actual.sense()
    for key in ("q_rad","dq_rad_s","base_T"):
        np.testing.assert_array_equal(before[key], current[key])
    lane = Lane(bundle)
    lane.sense(raw)
    np.testing.assert_allclose(lane.anchor().last,five,rtol=0,atol=1e-10)
    for i, side in enumerate(("left","right")):
        hand = current["hands"][side]
        for key in ("wrist_fk","encoder_rad","command_rad"):
            np.testing.assert_allclose(hand[key], obs["robot"]["hands"][side][key], rtol=0, atol=1e-9)
        np.testing.assert_allclose(hand["fk"] @ lane.w.mounts[side],five[i+3],rtol=0,atol=1e-9)
        np.testing.assert_allclose(hand["fk"][:3,2],before["hands"][side]["fk"][:3,2],atol=1e-9)
    post = posture.checks(actual)
    assert post["ready"] and not previous["ready"]
    assert post["initial_body_gaps"]["left"]["links"] == ["left_thumb_touch_link","left_hip_roll_link"]
    # Geometry only, without reconstructing a command anchor, replay or motion.
    _, pg, _ = binding.load(PROJECT/"delivery/OneCode-chair-approach-grip-g0010.zip")
    profiles = binding.normalize(pg.document["stages"][1]["cells"][0]["code"])[1]
    snap = dict(current, finger_origin=copy.deepcopy(actual.f))
    checks = []
    for profile in profiles:
        rows = field_view.local_view_rows(five[0],profile)
        parts = actual.controller.plan(rows, snap, actual.body(), None)
        stats = actual.ops.inspect([part[-1] for part in parts])
        first = parts[0][-1]["start_gap_under_5mm"]
        assert first == post["initial_body_gaps"]["left"]["gap_mm"] == stats["robot_gap_under_5mm"]
        assert "body_clearance" in stats["issues"] and not stats["feasible"]
        checks.append(dict(start_gap_mm=first, issues=stats["issues"], feasible=stats["feasible"]))
    check_worker()
    return dict(scope="saved_encoder_FK_and_kinematic_preview_only",old_readout=previous["sides"],
                corrected_4c9fj8ib=result, corrected_c4aiqyof_at_V=post, view_geometry=checks,
                wrist_markers_unchanged=True, worker_agreed=True, swapped_mount_rejected=True,
                new_exposures=0, hardware_connected=False, physical_acceptance=None)


if __name__ == "__main__":
    print(json.dumps(check(),ensure_ascii=False,indent=2,allow_nan=False))

