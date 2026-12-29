"""Offline Toolkit contract fixtures only. No physics or worker startup."""
import copy
import math
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
PROGRAM = ROOT / "programs" / "chair_push.py"


def view(frame, gap=1.87, offset=.04):
    return dict(frame_id=frame, status="captured", registered=True, stale=False,
                guidance=dict(source="registered_region", range_m=.42, side_m=.01,
                              yaw_rad=0., xy_m=[.01, .01], max_extension_m=.53,
                              target_distance_m=.415, normal_robot_xy=[1., 0.]),
                edge_projection_m=[gap, offset],
                registered_pose=[[0., 0., 1., 0.], [1., 0., 0., 0.],
                                 [0., 1., 0., 0.], [0., 0., 0., 1.]])


class Toolkit:
    """Fake the documented observations, never motor commands or a judge."""
    def __init__(self):
        hands = {}
        for side, y in (("left", .20), ("right", -.20)):
            hands[side] = dict(command_rad=[.5]*6, encoder_rad=[.45]*6,
                               fk=[[1, 0, 0, .4], [0, 1, 0, y], [0, 0, 1, 1], [0, 0, 0, 1]])
        self.robot = dict(control_phase="free", hands=hands, dq_rad_s=[.04]*29,
                          base_T=[[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]])
        self.scene = view("initial")
        self.calls = []
        self.arrival = view("arrival", -.12)
        self.results = {}
        self.accepted = False
        self.success = False
        self.weak = [False, False]

    def observe(self):
        return copy.deepcopy(dict(task=dict(id="chair_push", success=self.success),
                                  vision=self.scene, robot=self.robot))

    def call(self, name, **args):
        self.calls.append((name, args))
        if self.results.get(name):
            return self.results[name].pop(0)
        changed = name not in ("preview_bimanual", "observe", "hold")
        data = dict(completed=True, status="completed", physical_state_changed=changed,
                    physics_advanced=True)
        if name == "preview_bimanual":
            data.update(preview=True, observation_id=self.scene["frame_id"], plan_id="bound",
                        assessment=dict(feasible=True, issues=[], com_margin_mm=52.,
                                        max_tilt_deg=14., capture_margin_mm=64.))
        elif name == "change_stance":
            data.update(actual_xy_m=args["xy_m"], actual_yaw_rad=args["yaw_rad"])
        elif name == "observe":
            if not self.scene["stale"]:
                raise AssertionError("duplicate capture")
            self.scene = self.arrival if self.robot["control_phase"] == "push" else view(str(len(self.calls)))
        elif name == "move_bimanual":
            self.robot["control_phase"] = "grip"
        elif name == "push_bimanual":
            self.robot["control_phase"] = "push"
            data.update(palm_mean_xy_m=[2.18, .05], estimated_weak=self.weak)
        elif name == "fine_translation":
            data.update(actual_xy_m=args["xy_m"])
        elif name == "release_bimanual":
            self.robot["control_phase"] = "released"
            data["released"] = True
        elif name == "hold":
            self.success = self.accepted and self.robot["control_phase"] == "released"
        else:
            raise AssertionError(name)
        if changed:
            self.scene["stale"] = True
        return dict(data, observation=self.observe())


class ChairTests(unittest.TestCase):
    def setUp(self):
        self.robo = Toolkit()

    def execute(self, initial=None):
        state = dict(initial_rgb=initial if initial is not None else self.robo.observe()["vision"])
        exec(compile(PROGRAM.read_text(), str(PROGRAM), "exec"),
             dict(ctx=state, robo=self.robo, math=math, obs=self.robo.observe()))
        self.calls = [name for name, args in self.robo.calls]
        self.assertEqual(state["success"], state["outcome"]["status"] == "verified")
        return state["outcome"]

    def test_fresh_frame_once_and_forward_trim_only_from_desk(self):
        self.robo.accepted = True
        self.assertEqual(self.execute()["status"], "verified")
        self.assertEqual(self.calls, ["preview_bimanual", "move_bimanual", "push_bimanual",
                                      "observe", "fine_translation", "release_bimanual", "hold"])
        args = dict(self.robo.calls)
        self.assertEqual(args["preview_bimanual"], dict(observation_id="initial"))
        self.assertEqual(args["move_bimanual"], dict(plan_id="bound"))
        self.assertAlmostEqual(args["fine_translation"]["xy_m"][0], .01)
        self.assertGreaterEqual(args["hold"]["seconds"], 2.)

    def test_no_success_from_proxy_or_complete_call(self):
        self.robo.arrival = view("end", -.19)
        self.assertEqual(self.execute()["reason"], "parking_not_accepted")
        self.assertNotIn("fine_translation", self.calls)

    def test_exposure_rejected_on_no_progress(self):
        self.robo.scene["guidance"].update(range_m=.70, xy_m=[.28, 0.])
        self.robo.results["change_stance"] = [
            dict(completed=True, status="completed", physical_state_changed=True, physics_advanced=True,
                 actual_xy_m=[.001, 0.], actual_yaw_rad=0.)]
        self.assertEqual(self.execute()["reason"], "no_measured_progress")
        self.assertEqual(self.calls, ["change_stance"])

    def test_navigation_only_data_cannot_drive_grasp(self):
        self.robo.scene.update(registered=False, guidance=dict(
            source="partial_depth_navigation_only", xy_m=[.1, .14], yaw_rad=.2))
        self.execute()
        self.assertEqual(self.calls[:3], ["change_stance", "observe", "preview_bimanual"])
        self.assertNotEqual(self.robo.calls[2][1]["observation_id"], "initial")

    def test_unsettled_stance_does_not_authorize_exposure(self):
        self.robo.scene["guidance"].update(range_m=.70, xy_m=[.28, 0.])
        self.robo.robot["dq_rad_s"][4] = .36
        self.assertEqual(self.execute()["reason"], "stance_unsettled")
        self.assertEqual(self.calls, ["change_stance", "hold", "hold"])

    def test_declined_preview_repositions_and_binds_new_plan(self):
        self.robo.results["preview_bimanual"] = [dict(status="declined", completed=True,
            declined=True, physical_state_changed=False, physics_advanced=True, reason="no_candidate")]
        self.execute()
        self.assertEqual(self.calls[:5], ["preview_bimanual", "change_stance", "observe",
                                        "preview_bimanual", "move_bimanual"])

    def test_mismatched_plan_never_consumed(self):
        self.robo.results["preview_bimanual"] = [dict(status="completed", completed=True,
            physical_state_changed=False, physics_advanced=True, preview=True, observation_id="expired", plan_id="old")]
        self.assertEqual(self.execute()["status"], "locked")
        self.assertEqual(self.calls, ["preview_bimanual"])

    def test_stop_mid_push_never_retries_or_opens(self):
        self.robo.results["push_bimanual"] = [dict(status="attitude_protection",
            completed=False, physical_state_changed=True, error="predicted_angle_protection")]
        self.assertEqual(self.execute()["status"], "locked")
        self.assertEqual(self.calls[-1], "push_bimanual")

    def test_partial_decline_or_lost_reply_is_locked(self):
        for reply in (None, dict(status="declined", declined=True, completed=True,
                                  physical_state_changed=True, reason="partial")):
            with self.subTest(reply=reply):
                self.robo = Toolkit()
                self.robo.results["move_bimanual"] = [reply]
                self.assertEqual(self.execute()["status"], "locked")
                self.assertEqual(self.calls, ["preview_bimanual", "move_bimanual"])

    def test_unregistered_arrival_never_converted_into_zero_gap(self):
        self.robo.arrival.update(registered=False, edge_projection_m=None)
        self.assertEqual(self.execute()["status"], "blocked")
        self.assertNotIn("fine_translation", self.calls)
        self.assertEqual(self.calls.count("observe"), 1)

    def test_rejected_angles_exhaust_stance_budget_without_gripping(self):
        self.robo.results["preview_bimanual"] = [
            dict(status="completed", completed=True, physical_state_changed=False, physics_advanced=True,
                 preview=True, observation_id=frame, plan_id="blocked",
                 assessment=dict(feasible=True, issues=[], com_margin_mm=50.,
                                 max_tilt_deg=20., capture_margin_mm=60.))
            for frame in ["initial"] + [str(i*3) for i in range(1, 9)]]
        result = self.execute()
        self.assertEqual(result["status"], "blocked")
        self.assertEqual(self.calls.count("change_stance"), 8)
        self.assertNotIn("move_bimanual", self.calls)

    def test_one_weak_hand_prevents_added_translation(self):
        self.robo.weak = [True, False]
        self.execute()
        self.assertNotIn("fine_translation", self.calls)

    def test_zero_resistance_does_not_authorize_push(self):
        self.robo.robot["hands"]["left"]["encoder_rad"] = [.5] * 6
        self.assertEqual(self.execute()["reason"], "grasp_unconfirmed")
        self.assertNotIn("push_bimanual", self.calls)

    def test_initial_capture_cannot_be_silently_replaced(self):
        self.assertEqual(self.execute(initial=view("other"))["reason"], "initial_frame_mismatch")
        self.assertEqual(self.calls, [])

    def test_conflicting_or_locked_decline_cannot_trigger_reposition(self):
        for signal in (dict(physical_state_unknown=True), dict(stop_run=True),
                       dict(physical_lock=True), dict(outcome=dict(stop_run=True)),
                       dict(outcome=dict(physical_lock=True)), dict(observation=dict(stopped_reason="stop")),
                       dict(outcome=dict(dispatch="partial")), dict(dispatch="unknown"),
                       dict(execution_status="completed"), dict(tracking=dict(stalled=True)),
                       dict(physical_state_changed=True), dict(plan_id="old"),
                       dict(status="completed"), dict(reason="transport_lost"),
                       dict(completed=False), dict(recoverable=False), dict(outcome=None)):
            with self.subTest(signal=signal):
                self.robo = Toolkit()
                decline = dict(status="declined", completed=True, declined=True, physics_advanced=True,
                               physical_state_changed=False, reason="no_candidate")
                decline.update(signal)
                self.robo.results["preview_bimanual"] = [decline]
                self.assertEqual(self.execute()["status"], "locked")
                self.assertEqual(self.calls, ["preview_bimanual"])

    def test_advanced_clock_required_for_motion_but_not_cached_preview(self):
        self.robo.results["preview_bimanual"] = [dict(status="completed", completed=True,
            physics_advanced=False, physical_state_changed=False, preview=True,
            observation_id="initial", plan_id="cached",
            assessment=dict(feasible=True, issues=[], com_margin_mm=44.,
                            max_tilt_deg=12., capture_margin_mm=58.))]
        self.robo.results["move_bimanual"] = [dict(status="completed", completed=True,
            physics_advanced=False, physical_state_changed=True)]
        self.assertEqual(self.execute()["reason"], "unconfirmed_clock")
        self.assertEqual(self.calls, ["preview_bimanual", "move_bimanual"])

    def test_turn_is_relative_to_measured_base_at_handoff(self):
        c, s = math.cos(.14), math.sin(.14)
        self.robo.robot["base_T"][:2] = [[c, -s, 0, 0], [s, c, 0, 0]]
        self.execute()
        x, y = dict(self.robo.calls)["push_bimanual"]["xy_m"]
        self.assertAlmostEqual(c*x-s*y, 2.065)
        self.assertAlmostEqual(s*x+c*y, .04)
        self.assertAlmostEqual(dict(self.robo.calls)["push_bimanual"]["yaw_rad"],
                               .45*math.atan2(.04, 2.065))

    def test_gap_changes_length_and_negative_offset_changes_heading(self):
        self.robo.scene["edge_projection_m"] = [2.01, -.17]
        self.execute()
        args = dict(self.robo.calls)["push_bimanual"]
        self.assertAlmostEqual(args["xy_m"][0], 2.19)
        self.assertAlmostEqual(args["xy_m"][1], -.17)
        self.assertAlmostEqual(args["yaw_rad"], .45*math.atan2(-.17, 2.19))


if __name__ == "__main__":
    unittest.main()
