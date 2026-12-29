"""Saved G1 measurements to the OneCode move request. No owner, device or motion transport."""
from pathlib import Path
import copy
import json
import sys
import tempfile

sys.path.insert(0, str(Path(__file__).resolve().parent))
import chain
import binding
import field_view
from common import ROOT, PROJECT, RAISE, Measured, acceptable, digest, np, signature
from port import Port
from ready_service import Service, attach_environment, public


def adverse(opening):
    # Each pair is independent. A small aggregate gap cannot mask a new
    # collision or one link moving in while a different one pulls out.
    good = [{1:-.003,2:-.001}, {1:-.002,2:.001}, {1:.001}, {}]
    ok = lambda x: True
    assert opening(good,3,ok)[1] is None
    cases = {
        "closing": [{1:-.003},{1:-.0031},{}],
        "other_link_closing": [{1:-.004,2:-.001},{1:-.003,2:-.002},{}],
        "returning": [*good,{1:.0004}],
        "new": [{1:-.003},{1:-.002,2:.0003},{}],
        "not_clear": [{1:-.003},{1:-.002},{1:-.001},{}],
        "unresolved": [{1:-.003},{1:0.0},{}],
    }
    reasons = {k:opening(v,3,ok)[1] for k,v in cases.items()}
    reasons["other_body_pair"] = opening(good,3,lambda x: x!=2)[1]
    assert all(reasons.values())
    return reasons


class Boundary:
    # The harness cannot construct a native message, write a command or
    # approve an action. The original preview method runs unchanged.
    motion = False
    commissioned = False
    issued = False
    epoch = 0
    frame = 1
    lease = "measurement-test-only"
    preview = Service.preview

    def __init__(self, folder, robot):
        self.out, self.robot, self.view = folder, robot, robot.latest
        self.observations = self.requests = 0
        self.key = None

    def capture(self):
        self.observations += 1
        assert self.observations == 1
        return public(self.robot,self.view)

    def offer(self,plan,binding):
        assert plan.kind == RAISE and self.key is None
        field_view.check_view_start(self.robot,plan.raw)
        self.key = plan.key = digest(binding)
        return self.key

    def dispatch(self,plan):
        assert plan.key == self.key and plan.kind == RAISE
        self.requests += 1
        raise RuntimeError("end_at_operator_boundary_no_owner")


def check(run="11dcwzhu"):
    sources={
        "11dcwzhu": ("d75d31a8841d5a1f3248523860dffce5b495eb5ad3d79c6f80948276153136cd",
                     "0267820c1241d7931b48e2626f9a8216b196d4333f6520647f2e4ffbcf55df2c"),
        "kli4qvxx": ("3aeb267fc322e30863a7679d00de3b3aa480c211c6ddc42344abd425080927d5",
                     "e874263ab3ff189c6bfda7bf4588d1024f85a56327e146acfecdb6296017c52b")}
    pins=sources[run]
    root = ROOT/("data/hardware/chair3-preflight-s0-"+run)
    path = root/"field.jsonl"
    folder = root/"frame-1/approach"
    assert signature(path)==pins[0] and signature(folder/"sensor.json")==pins[1]
    bundle = binding.verify_local()
    from view_clearance import opening
    _, program, api = binding.load(PROJECT/"delivery/OneCode-chair-approach-grip-g0010.zip")
    profiles = binding.normalize(program.document["stages"][1]["cells"][0]["code"])[1]
    log = list(map(json.loads,path.read_bytes().splitlines()))
    obs = log[1]["reply"]["observation"]
    sensor = json.loads((folder/"sensor.json").read_bytes())
    state = chain.sample(bundle,obs,sensor["exposure_seq"])
    state["mapped"] = json.loads((folder/"camera.json").read_bytes())["feedback_ns"]
    robot = Measured(bundle,state)
    measured = robot.sense()
    for side in ("left","right"):
        for name in ("wrist_fk","fk","encoder_rad","command_rad"):
            np.testing.assert_allclose(measured["hands"][side][name],obs["robot"]["hands"][side][name],
                                       atol=1.e-9,rtol=0)
    # No committed five-slot anchor is persisted in this receipt. Use the
    # measured five FK poses only for this isolated geometry comparison.
    state["anchor"] = robot.walker.measured()[0]
    attach_environment(robot,state,folder,obs["vision"],0)
    robot.ready = obs["robot"]["kinematic_ready"]
    old = [r["reply"]["assessment"] for r in log if r.get("tool")=="preview_bimanual" and r["event"]=="result"]
    assert len(old)==len(profiles)==3
    checks = []
    tracked = []
    for profile, prior in zip(profiles,old):
        rows = field_view.local_view_rows(state["anchor"][0],profile)
        snap = dict(measured,finger_origin=copy.deepcopy(robot.f))
        original = robot.controller.plan(rows,snap,robot.body(),None)
        unchanged = field_view.join_view(state["anchor"],robot.walker.mounts,original)
        assert robot.ops.inspect([o[-1] for o in original])["issues"] == prior["issues"] == ["body_clearance"]
        new = field_view.preview_view(robot,profile)
        assess = new["assessment"]
        assert new["sha256"] == field_view.view_fingerprint(unchanged)
        if run=="11dcwzhu" or len(checks)<2:
            assert acceptable(assess)
        else:
            assert not acceptable(assess) and assess["issues"]==["body_clearance"]
        assert assess["natural_departure"]["raw_min_mm"] == prior["robot_gap_under_5mm"]
        for key in ("max_tilt_deg","com_margin_mm","capture_margin_mm","observed_hand_gap_mm",
                    "wrist_mm","wrist_deg","ankle_mm","depth_evidence"):
            assert assess[key]==prior[key],(key,assess[key],prior[key])
        checks.append(assess)
        robot.track_palms=True
        try:
            arm=field_view.preview_view(robot,profile)
            second=arm["assessment"]
            assert arm["sha256"]==new["sha256"]
            assert second["observed_hand_gap_mm"]==assess["observed_hand_gap_mm"]
            assert abs(second["required_observed_hand_gap_mm"]-32.)<1e-6
            if acceptable(second):
                assert acceptable(assess) and second["terminal_envelope"]["available"]
                assert second["observed_hand_gap_mm"]>=32.
            tracked.append(dict(feasible=acceptable(second),issues=second["issues"],
                observed_hand_gap_mm=second["observed_hand_gap_mm"],
                required_observed_hand_gap_mm=second["required_observed_hand_gap_mm"],
                terminal_envelope=second.get("terminal_envelope")))
        finally:robot.track_palms=False
    assert any(item["feasible"] for item in tracked)
    # Exercise diagnosis of the new planning-input format in a throw-away
    # directory. This pre-change archive has no committed anchor, so the
    # test supplies a measured FK anchor and labels it explicitly.
    from local_diagnosis import check_frame
    from common import inside
    import shutil
    with tempfile.TemporaryDirectory() as temp:
        base=Path(temp)
        view=base/"frame-1"
        view.mkdir()
        image=view/"approach"
        image.mkdir()
        for name in ("sensor.json",*sensor["hashes"].keys()):
            source=folder/name
            assert source.resolve()==source and source.parent==folder
            shutil.copyfile(source,image/name)
        (view/"planning-input.json").write_text(json.dumps(inside(state),allow_nan=False))
        reread=check_frame(base,bundle,program,tracked=True)
        assert reread["id"]==robot.frame and [item["feasible"] for item in reread["candidates"]]==[
            item["feasible"] for item in tracked]
    with tempfile.TemporaryDirectory() as tmp:
        boundary = Boundary(Path(tmp),robot)
        result = Port(Path(tmp),boundary,program,api).run()
        assert boundary.requests == boundary.observations == 1, result
        assert result["tools"] == ["observe","preview_bimanual","move_bimanual"]
        assert result["physical_success"] is False and not result["program_verified"]
        assert "end_at_operator_boundary_no_owner" in str(result["blocked"])
    return dict(scope="saved_V_onecode_request_only",record=root.name,frame=robot.frame,
                anchor="diagnostic_measured_FK_not_original_submitted_anchor",
                plans=checks,tracked=tracked,unchanged_reference_for_same_anchor=True,negative_cases=adverse(opening),
                program=program.version,tools=result["tools"],stopped_at="before_native_offer",
                owner_started=False,hardware_connected=False,new_captures=0,physical_acceptance=None)


if __name__ == "__main__":
    print(json.dumps(check(*sys.argv[1:]),ensure_ascii=False,allow_nan=False,indent=2))

