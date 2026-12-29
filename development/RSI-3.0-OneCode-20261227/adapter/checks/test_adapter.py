"""Small independent assertions, in addition to the full evidence matrices."""
import unittest

from rsi_code.contracts import clone, digest
from bridge3.contracts import Contract, CHAIR, OVEN, SPECS
from bridge3.control import validate_ownership, OWNER_CODES
from bridge3.ports import Recording, Request
from bridge3.routes import check_held
from bridge3.session import RouteExposureGuard, Session
from checks.probes import (APPROACH, DIRECT, GRASP, PUSH, capture, counts, denial, inject, prepared)
from checks.runner import fixture_session


class ContractTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.chair, cls.oven = Contract(CHAIR), Contract(OVEN)

    def test_strict_tool_surfaces(self):
        for c, size in ((self.chair,8), (self.oven,9)):
            s = fixture_session(c)
            self.assertEqual(len(s.api()), size)
            self.assertEqual(digest(s.api()), c.program.dependencies["tool_contract"])
            self.assertEqual(s.scenario["id"], c.program.document["task_id"])
            self.assertIs(s.scenario["robot_output"], False)
            self.assertFalse(s.snapshot()["restorable"])
            s.api().clear()
            self.assertEqual(len(s.api()), size)

    def test_offline_only(self):
        with self.assertRaisesRegex(ValueError, "offline_only"):
            Session(self.chair, object())
        with self.assertRaisesRegex(ValueError, "archive_route_mismatch"):
            Session(self.chair, Recording(SPECS[OVEN], []))

    def test_native_argument_order(self):
        args = dict(raise_m=.1, withdraw_m=.2)
        request = Request.translate(CHAIR, "release_bimanual", args, {})
        self.assertEqual(request.positional, (.2,.1))
        self.assertEqual(request.arguments, args)
        oven = Request.translate(OVEN, "move_bimanual", dict(segments=DIRECT), {})
        self.assertEqual(oven.positional, ())
        self.assertEqual(oven.keywords, dict(segments=DIRECT))

    def test_no_invalid_number(self):
        s = fixture_session(self.chair)
        capture(s)
        for value in (float("nan"), float("inf"), True, None, "1.2"):
            with self.subTest(value=value):
                before = counts(s)
                self.assertTrue(s.call("hold", seconds=value)["declined"])
                self.assertEqual(counts(s), before)

    def test_unsupported_actions_are_local(self):
        s = fixture_session(self.oven)
        capture(s)
        for tool in ("reset", "restore", "push_bimanual", "new_grasp", "wait"):
            denial(tool,s,tool,{},"unknown_tool")

    def test_read_cache_cannot_grant_or_replace_a_plan(self):
        s, args = prepared(self.chair)
        approved = s.plan
        sample = s.observe()
        sample["vision"]["frame_id"] = "other"
        sample["robot"]["hands"].clear()
        self.assertEqual(s.plan, approved)
        self.assertEqual(s.observe()["vision"]["frame_id"], "initial")
        self.assertEqual(s.call("move_bimanual", **args)["status"], "completed")
        self.assertIsNone(s.plan)

    def test_default_denies_without_an_operator(self):
        s = fixture_session(self.chair,confirm=None)
        capture(s)
        pid = s.call("preview_bimanual", observation_id=s.frame)["plan_id"]
        denial("no approval", s, "move_bimanual", dict(plan_id=pid), "confirmation_missing_or_expired")
        self.assertEqual(counts(s)["actuator_services"], 0)

    def test_mutated_confirmation_cannot_change_submitted_arguments(self):
        s, args = prepared(self.oven)
        def change(scope):
            scope["plan"]["argument"] = "edited"
            return digest(scope)
        s.confirm = change
        denial("approval changed", s, "move_bimanual", args, "confirmation_missing_or_expired")

    def test_registration_can_age_but_pose_cannot_be_replaced(self):
        s = fixture_session(self.oven)
        capture(s)
        inject(s, lambda r: r["observation"]["vision"]["registered"]["cup"].update(measurement_age_s=3.))
        self.assertTrue(s.call("generate_grasps", **GRASP)["found"])
        self.assertFalse(s.stopped)
        def shift(reply):
            reply["observation"]["vision"]["registered"]["cup"]["world_T_object"][0][3] += .001
        inject(s, shift)
        s.call("preview_bimanual", segments=APPROACH, clearance_mode="approach")
        self.assertIn("registration_changed", s.stopped)
        self.assertIsNone(s.plan)

    def test_same_frame_two_objects(self):
        s = fixture_session(self.oven)
        capture(s)
        left = dict(GRASP, object_id="door", side="left")
        for obj in (GRASP,left):
            self.assertTrue(s.call("generate_grasps", **obj)["found"])
        self.assertEqual(len(s.route.candidates), 2)
        self.assertEqual(counts(s)["capture_requests"], 1)

    def test_direct_does_not_switch_to_backend_expansion(self):
        s = fixture_session(self.oven)
        capture(s)
        inject(s, lambda r: r.update(clear_segments=[dict(seconds=1.)]))
        s.call("preview_bimanual", segments=DIRECT, clearance_mode="direct")
        self.assertEqual(s.plan.argument, digest(DIRECT))
        self.assertEqual(s.call("move_bimanual",segments=DIRECT)["execution_status"], "completed")

    def test_retract_binds_returned_segments(self):
        s = fixture_session(self.oven)
        capture(s)
        inject(s, lambda r: r["clear_segments"][0].update(seconds=.95))
        s.call("preview_bimanual", segments=DIRECT, clearance_mode="retract")
        self.assertEqual(s.plan.source,"clear_segments")
        denial("old",s,"move_bimanual",dict(segments=DIRECT),"plan_mismatch")

    def test_malformed_expansion_has_no_plan(self):
        s = fixture_session(self.oven)
        capture(s)
        inject(s, lambda r: r["clear_segments"][0].update(seconds=0.))
        s.call("preview_bimanual",segments=DIRECT,clearance_mode="retract")
        self.assertIsNone(s.plan)
        self.assertIn("invalid_arguments",s.stopped)

    def test_frame_navigation_cannot_grant_contact(self):
        s = fixture_session(self.oven)
        inject(s, lambda r: r["observation"]["vision"].update(navigation_only={"cup":True}))
        capture(s)
        denial("nav",s,"generate_grasps",GRASP,"navigation_only")

    def test_admission_while_stale_never_uses_port(self):
        s, args = prepared(self.chair)
        s.ready.fresh = False
        denial("stale",s,"move_bimanual",args,"stale_feedback")
        s.ready.fresh = True
        denial("stale latch",s,"hold",dict(seconds=.1),"stale_feedback")

    def test_invalid_requests_retire_previous_plan(self):
        s, args = prepared(self.oven)
        denial("bad",s,"move_bimanual",dict(**args,plan_id="chair"),"invalid_arguments")
        denial("old",s,"move_bimanual",args,"request_current_preview")

    def test_unconfirmed_measured_endpoint(self):
        s = fixture_session(self.chair)
        capture(s)
        inject(s, lambda r: r.pop("actual_yaw_rad"))
        r = s.call("change_stance", **PUSH)
        self.assertTrue(r["physical_state_unknown"])
        self.assertTrue(r["physical_state_changed"])
        self.assertTrue(s.stopped)
        self.assertNotIn("actual_yaw_rad",s.journal[-1]["raw"])

    def test_unfinished_host_has_no_recovery(self):
        s, args = prepared(self.chair)
        s.finish()
        denial("done",s,"move_bimanual",args,"host_finished")
        denial("done",s,"hold",dict(seconds=.04),"host_finished")

    def test_stopped_service_no_new_shutter(self):
        s, args = prepared(self.oven,case="protection")
        r = s.call("move_bimanual",**args)
        self.assertTrue(r["physical_state_unknown"])
        self.assertNotIn("physical_state_changed",r)
        self.assertEqual(r["error"],"predicted_angle_protection")
        denial("locked",s,"observe",dict(mode="capture"),"attitude_protection")

    def test_obstruction_does_not_consume_unsent_tail(self):
        s, args = prepared(self.oven,case="stalled")
        r = s.call("move_bimanual",**args)
        self.assertEqual(r["execution_status"],"obstructed")
        self.assertIsNone(s.journal[-1]["prefix"]["confirmed_segments"])
        self.assertIsNone(s.plan)
        self.assertFalse(s.stopped)
        capture(s)
        denial("old",s,"move_bimanual",args,"request_current_preview")

    def test_obstruction_cannot_resubmit_whole_path_after_recapture(self):
        s, args = prepared(self.oven, "direct", case="stalled")
        s.call("move_bimanual", **args)
        capture(s)
        s.call("preview_bimanual", clearance_mode="direct", **args)
        self.assertIsNotNone(s.plan)
        denial("resubmit", s, "move_bimanual", args, "obstructed_path_replay")
        self.assertEqual(counts(s)["mock_motion_entries"], 1)

    def test_hand_readback_is_not_a_grasp_judgment(self):
        s, args = prepared(self.oven)
        s.call("move_bimanual", **args)
        evidence = s.journal[-1]["held_evidence"]
        self.assertEqual(evidence["segment_reads"], len(args["segments"]))
        self.assertTrue(evidence["hands_sha256"])
        self.assertIsNone(evidence["independent_grasp_verified"])
        self.assertIsNone(evidence["robot_report"])
        self.assertIsNone(evidence["echo"])

    def test_held_sides_can_be_canonicalized_without_changing_public_order(self):
        args = dict(held=["right","left"])
        result = dict(held=["left","right"], vision_stale=True, held_clearance="unverified",
                      held_unverified_sides=["right"])
        check_held("change_stance", args, result)
        self.assertEqual(args["held"], ["right","left"])
        with self.assertRaisesRegex(ValueError,"held_clearance_conflict"):
            check_held("change_stance", args, dict(result, held_clearance="checked"))
        with self.assertRaisesRegex(ValueError,"stance_feedback_mismatch"):
            check_held("change_stance", args, dict(result, held=["left"]))

    def test_contradictory_held_readback_freezes_motion(self):
        s = fixture_session(self.oven, "search")
        capture(s)
        inject(s, lambda r: r["observation"]["robot"].update(held=["right"]))
        result = s.call("change_stance", xy_m=[0.,0.], yaw_rad=.3141592653589793, held=[])
        self.assertTrue(result["physical_state_unknown"])
        self.assertIn("held_readback_conflict", s.stopped)
        denial("held",s,"observe",dict(mode="capture"),s.stopped)

    def test_nested_partial_dispatch_without_outer_proof_is_unknown(self):
        for c in (self.chair,self.oven):
            s, args = prepared(c)
            inject(s, lambda r: r["observation"].update(outcome=dict(dispatch="partial")))
            self.assertTrue(s.call("move_bimanual", **args)["physical_state_unknown"])
            self.assertIn("incomplete_motion",s.stopped)
            denial("nested",s,"move_bimanual",args,s.stopped)

    def test_chair_budget_full_chain(self):
        s = fixture_session(self.chair)
        capture(s)
        for _ in range(8):
            s.call("change_stance",**PUSH)
            capture(s)
        denial("stance cap",s,"change_stance",PUSH,"budget_change_stance")
        pid = s.call("preview_bimanual",observation_id=s.frame)["plan_id"]
        s.call("move_bimanual",plan_id=pid)
        capture(s)
        for _ in range(4):
            self.assertEqual(s.call("push_bimanual",**PUSH)["status"],"completed")
        denial("push cap",s,"push_bimanual",PUSH,"budget_push_bimanual")
        denial("frame cap",s,"observe",dict(mode="capture"),"budget_observe")
        self.assertEqual(sum(s.remaining.values()),0)

    def test_oven_planning_budget_full_chain(self):
        s = fixture_session(self.oven)
        capture(s)
        for _ in range(64):
            self.assertTrue(s.call("generate_grasps", **GRASP)["found"])
        for _ in range(80):
            self.assertTrue(s.call("preview_bimanual",segments=DIRECT,
                                   clearance_mode="direct")["assessment"]["feasible"])
        denial("grasp cap",s,"generate_grasps",GRASP,"budget_generate_grasps")
        denial("plan cap",s,"preview_bimanual",dict(segments=DIRECT),"budget_preview_bimanual")
        self.assertEqual(counts(s)["actuator_services"],0)


class BoundaryTests(unittest.TestCase):
    def test_only_confirmed_motion_consumes_state(self):
        positive = dict(status="completed",completed=True,physical_state_changed=True,physics_advanced=True)
        for name in ("move_bimanual","change_stance","push_bimanual","fine_translation","release_bimanual"):
            for edit in ({}, {"physical_state_changed": False}, {"physics_advanced":False},
                         {"physical_state_unknown":True},{"status":"declined"},{"completed":False}):
                guard = RouteExposureGuard()
                guard.before("observe",dict(mode="capture"))
                guard.after(name,{**positive,**edit},None)
                self.assertEqual(guard.used,bool(edit))
                self.assertEqual(guard.captures,1)

    def test_write_count_and_owner_are_independent(self):
        good = [1]*41
        validate_ownership([good],[OWNER_CODES],[False],[True])
        for axis in range(41):
            for count in (0,2):
                wrong = clone(good)
                wrong[axis] = count
                with self.assertRaisesRegex(ValueError,"write_count"):
                    validate_ownership([wrong],[OWNER_CODES],[False],[True])
            owner = list(OWNER_CODES)
            owner[axis] = 4
            with self.assertRaisesRegex(ValueError,"wrong_axis_owner"):
                validate_ownership([good],[owner],[False],[True])


if __name__ == "__main__":
    unittest.main()
