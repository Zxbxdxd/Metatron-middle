"""Interface-only fixed-stance protocol test from the closed r3-d0281 receipt.

Uses archived simulation observations and previews in a local non-actuating
fake. No device, camera, network, model or motion reference is created.
"""
import json
from pathlib import Path
import sys
import tempfile

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from common import *
import binding
from port import Port

SRC = PROJECT/"runs/r3-d0281-13316/job/receipt/tools.json"  # shared fixed-stance fixture


def clean(sample):
    state = clone(sample)
    state["task"] = dict(id=TASK, success=False)
    state["robot"]["kinematic_ready"] = bool(state["robot"]["kinematic_ready"])
    return state


class FixedFixture:
    motion = False
    commissioned = False
    lease = "non-actuating"
    issued = False
    fixed_stance = True

    def __init__(self, to_view=False, single=False):
        self.to_view = to_view
        self.fixed_single_frame = single
        self.frame = 0
        self.locked_target = None
        self.fixed_chair = None
        self.epoch = 0
        self.n = 0
        self.tokens = []
        self.frames = []
        self.commands = []
        self.previews = []
        self.view = dict(status="unobserved")
        self.state = None
        self.inputs = json.loads(SRC.read_bytes())

    def capture(self):
        assert self.n == self.epoch
        assert self.n in ((0,) if self.fixed_single_frame else (0, 1))
        state = clean(self.inputs[0 if self.n == 0 else 3]["output"]["observation"])
        self.n += 1
        assert state["vision"]["frame_id"] not in self.frames
        self.frames.append(state["vision"]["frame_id"])
        self.state = state
        self.view = state["vision"]
        if self.fixed_single_frame:
            self.frame = 1
            self.view["static_target_available"] = True
            self.fixed_chair = dict(frame_id=self.view["frame_id"],
                                    source="rim_width.wide_fit",
                                    calibration="unknown", bias=None)
        return state

    def preview(self, args, index):
        self.previews.append(clone(args))
        if "motion" in args:
            assert self.step_ok_raise(args)
            src = self.inputs[1]["output"]
            pub = {k: clone(src[k]) for k in ("preview", "motion", "observation_id", "assessment",
                                              "reference_sha256", "prefix_ticks", "reference_ticks",
                                              "reference_version")}
            pub["observation_id"] = self.view["frame_id"]
            return pub, NS(kind=RAISE, raw=None)
        assert set(args) == {"observation_id", "raise_outward_m"}
        assert args["observation_id"] == self.view["frame_id"]
        src = self.inputs[4]["output"]
        pub = {k: clone(src[k]) for k in ("preview", "observation_id", "assessment",
                                          "duration_s", "approach_xyzw")}
        pub["observation_id"] = self.view["frame_id"]
        return pub, NS(kind=GRIP, outward_m=float(args["raise_outward_m"]))

    def step_ok_raise(self, args):
        assert args["motion"] == "view_ready"
        assert args["observation_id"] == self.view["frame_id"]
        assert 1 <= len(args["profile"]) <= 3
        return True

    def offer(self, plan, binding):
        key = digest(binding)
        assert key not in self.tokens
        self.tokens.append(key)
        plan.key = key
        return key

    def dispatch(self, plan):
        assert plan.key == self.tokens[-1]
        self.commands.append(plan.kind)
        if plan.kind == RAISE:
            src = self.inputs[2]["output"]
            data = {k: clone(src[k]) for k in ("motion", "view_ready", "assessment", "plan_id",
                                               "reference_sha256", "vision_stale")}
            stale = clean(src["observation"])
            if self.fixed_single_frame:
                self.locked_target = self.frames[0]
                data["locked_target"] = self.locked_target
                # The single-frame flow keeps the first source frame stale.
                stale["vision"] = dict(stale["vision"], frame_id=self.frames[0], stale=True)
        else:
            assert plan.kind == GRIP and plan.outward_m == .046
            src = self.inputs[5]["output"]
            data = {k: clone(src[k]) for k in ("preview", "segments", "assessment", "tracking")}
            stale = clean(src["observation"])
            stale["robot"]["control_phase"] = "grip"
        stale["vision"] = clone(stale["vision"])
        stale["vision"]["stale"] = True
        stale["time_s"] = max(float(stale["time_s"]), float(self.state["time_s"]) + 1.)
        self.epoch += 1
        self.state = stale
        self.view = stale["vision"]
        return data, stale


def rejected(call, reason):
    reply = call()
    assert reply["status"] == "declined" and reply["reason"] == reason, reply
    return reply


def run(path):
    info, program, api = binding.load(path)
    assert info["fixed_stance"] and info["r1_binding"] == "fixed-stance-grip/1"
    assert info["bound_simulation_run"] in ("r3-d0281-13316", "r3-d0280-13316", "r3-d0334-13316")
    assert info["tool_count"] == 3
    assert set(api) == {"observe", "preview_bimanual", "move_bimanual"}
    assert info["fixed_outward_m"] == .046 and info["candidate_profiles"] == 3
    if info.get("agent_candidate"):
        assert info["bound_simulation_run"] == "r3-d0334-13316"
        assert info["program_version"] == "711a02fab3e2da58ed3a7f48c28137acecb3cac68c1f3206ef226bb1e12d9d1e"
        assert info["tool_contract"] == "a8854feae3e69ddf8269b8f53dd2dce1e5b08b12007d93cb49748aab11b5aa8b"
        assert info["fixed_outward_candidates"] == [.046, .065, .083, .028]
    elif info["fixed_single_frame"]:
        assert info["program_version"] == "c39108cc907bf9ca0ce42720ab7b76ddeb2b9eb75625d099fbfdf87bac297471"
        assert info["tool_contract"] == "1383fbb76ed41bd9ea57c7e92f1d01d4b0705109b71769243cdf210890721f12"
    else:
        assert info["program_version"] == "e8c5d13ec1aa916d5958048f9ab994318842cfabeb9ce07b3529049e2c2f9908"

    if not info.get("agent_candidate"):
      with tempfile.TemporaryDirectory() as folder:
        s = FixedFixture()
        port = Port(Path(folder), s, program, api)
        result = port.run()
        print("fixed full", result["status"], result.get("blocked"), result["outcome"],
              s.commands, s.previews, flush=True)
        assert result["dispatch"] == "complete" and result["outcome"] == dict(
            status="blocked", phase="secure", reason="grip_not_verified")
        assert not result["physical_success"] and not result["program_verified"]
        assert s.commands == [RAISE, GRIP] and result["exposures"] == 2
        assert s.previews[0]["motion"] == "view_ready" and s.previews[0]["profile"] == \
            info["fixed_profiles"][0]
        assert s.previews[1] == {"observation_id": s.frames[1], "raise_outward_m": .046}
        assert s.epoch == 2 and len(s.tokens) == 2
        assert port.call("move_bimanual", plan_id=s.tokens[-1])["dispatch"] == "none"
        assert port.call("observe", mode="capture")["status"] == "declined"

    if info["fixed_single_frame"]:
        with tempfile.TemporaryDirectory() as folder:
            s = FixedFixture(single=True)
            port = Port(Path(folder), s, program, api)
            result = port.run()
            print("fixed single", result["status"], result.get("blocked"), result["outcome"],
                  s.commands, s.previews, flush=True)
            if info.get("agent_candidate"):
                assert result["dispatch"] == "complete"
                assert result["outcome"] in (None, dict(status="blocked", phase="secure",
                                                         reason="grip_not_verified"))
            else:
                assert result["dispatch"] == "complete" and result["outcome"] == dict(
                    status="blocked", phase="secure", reason="grip_not_verified")
            assert not result["physical_success"] and not result["program_verified"]
            assert s.commands == [RAISE, GRIP] and result["exposures"] == 1
            assert s.previews[0]["motion"] == "view_ready"
            assert s.previews[1] == {"observation_id": s.frames[0], "raise_outward_m": .046}
            assert s.epoch == 2 and len(s.tokens) == 2

    if not info.get("agent_candidate"):
      with tempfile.TemporaryDirectory() as folder:
        s = FixedFixture(to_view=True)
        port = Port(Path(folder), s, program, api)
        result = port.run()
        print("fixed view-only", result, s.commands, flush=True)
        assert result["blocked"] == "operator_scope_ends_at_second_view"
        assert not result["physical_success"] and not result["program_verified"]
        assert s.commands == [RAISE] and result["exposures"] == 2
        assert len(s.tokens) == 1 and s.epoch == 1
        assert port.call("move_bimanual", plan_id="any")["dispatch"] == "none"

    # The delivered contract has no change_stance; a call is refused.
    with tempfile.TemporaryDirectory() as folder:
        s = FixedFixture()
        port = Port(Path(folder), s, program, api)
        rejected(lambda: port.call("change_stance", xy_m=[.1, 0], yaw_rad=0.,
                                   approach_palms=[.15, .22, -.02, -.3, 1.7], entry="raised"),
                 "invalid_tool_parameters")
        assert not s.commands and not s.tokens

    # After V1 only the view_ready form is accepted; a grip preview cannot
    # bind before the post-raise observation.
    for args, reason in (
            ({"observation_id": "v1", "raise_outward_m": .046}, "view_only"),
            ({"observation_id": "v1", "motion": "view_ready",
              "profile": info["fixed_profiles"][0], "raise_outward_m": .046}, "fixed_view_arguments"),
            ({"observation_id": "v1", "motion": "view_ready",
              "profile": info["fixed_profiles"][0], "raise_outward_m": .09}, "invalid_tool_parameters")):
        with tempfile.TemporaryDirectory() as folder:
            s = FixedFixture()
            port = Port(Path(folder), s, program, api)
            assert port.call("observe", mode="capture")["status"] == "completed"
            args = dict(args)
            args["observation_id"] = port.observe()["vision"]["frame_id"]
            rejected(lambda: port.call("preview_bimanual", **args), reason)
            assert not s.commands and not s.tokens and not s.previews
    print("PASS fixed-stance protocol: observe, raise, second frame, outward grip preview; no change_stance")


if __name__ == "__main__":
    run(Path(sys.argv[1]) if len(sys.argv) > 1 else
        PROJECT/"delivery/RSI3-StandingGrip-r3-d0281-13316.zip")
