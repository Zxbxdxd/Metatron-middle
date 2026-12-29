"""Faults at service-return boundaries, independent of the reference examples."""
from unittest import TestCase
from rsi_code.contracts import clone
from chair_approach_grip.binding import Binding
from chair_approach_grip.replay import fixture_rows
from chair_approach_grip.session import Session
from chair_approach_grip.ports import Fixture
from rsi_code.contracts import digest


def replace_field(row, path, value):
    keys = path.split(".")
    for k in keys[:-1]:
        row = row[int(k)] if isinstance(row,list) else row[k]
    if isinstance(row,list):
        row[int(keys[-1])] = value
    else:
        row[keys[-1]] = value


class ReceiptTests(TestCase):
    @classmethod
    def setUpClass(cls):
        cls.trial = Binding().trials[0]
        cls.rows = fixture_rows(cls.trial,"nominal")

    def inject(self,index,changes):
        incoming = clone(self.rows)
        for path, value in changes.items():
            replace_field(incoming[index]["output"], path, clone(value))
        port = Fixture(self.trial.program,incoming)
        s = Session(self.trial,port,confirm=digest)
        for row in incoming[:index+1]:
            s.call(row["skill"],**row["args"])
        self.assertFalse(s.task_success())
        self.assertTrue(s.stopped)
        self.assertIsNone(s.plan)
        self.assertEqual(len(port.requests),index+1)
        terminal = s.custody()
        for row in incoming:
            self.assertEqual(s.call(row["skill"],**row["args"])["dispatch"],"none")
        self.assertEqual(len(port.requests),index+1)
        self.assertFalse(s.finish()["release_requested"])
        return terminal,s.journal[index]

    def vary(self,i,changes):
        for key,value in changes:
            with self.subTest(at=i+1,field=key,value=value):
                self.inject(i,{key:value})

    def test_frame_provenance(self):
        for i in (0,2):
            self.vary(i,[("observation.vision."+k,v) for k,v in (
                ("source","sim_truth"),("calibration","stale"),("calibration_qualified",True),
                ("status","no_frame"),("stale",True),("registered",False),("registered_pose",[]),
                ("registration_frames.chair","old"),("registration_frames.left","old"),
                ("registration_frames.right","old"),("registration_frames",{}),
                ("guidance.source","partial_depth_navigation_only"), ("frame_time_s",1.),
                ("frame_time_s",999.))])

    def test_cached_frame_reused_after_motion(self):
        old = self.rows[0]["output"]["observation"]["vision"]
        self.inject(2,{"view.frame_id":old["frame_id"],"observation.vision":old,
                       "observation.vision.frame_time_s":12.04})

    def test_support_and_measurements(self):
        for i in (0,1,2,3,4):
            self.vary(i,[("observation.robot."+k,v) for k,v in (
                ("stationary_ready",False),("stationary_ready",1),("dq_rad_s.1",.200001),
                ("dq_rad_s",[]),("q_rad",[0]*28),("base_T.2.2",.93),("base_T.0.0",False),
                ("hands.left.command_rad",[0]*7),("hands.right.encoder_rad",[]),
                ("hands.left.fk",[]),("hands.right.wrist_fk",[]),("time_s",0.))])

    def test_change_stance_evidence(self):
        self.vary(1,[("actual_xy_m",[.01999,0.]),("actual_xy_m",[]),("actual_yaw_rad",False),
                     ("vision_stale",False),("observation.vision.stale",False),("held",["left"]),
                     ("observation.robot.control_phase","grip"),("observation.vision.frame_id","other")])

    def test_nonmotion_cannot_pass_as_motion(self):
        for i in (0,2,3):
            self.vary(i,[("dispatch","partial"),("physical_state_changed",True),("completed",False),
                         ("observation.task.success",True),("observation.task.id","chair_push"),
                         ("observation.robot.control_phase","grip"),("physics_advanced",False)])

    def test_unusable_preview(self):
        self.vary(3,[("preview",False),("plan_id",""),("plan_id",None),("plan_id","p"*121),
                     ("assessment.issues",["collision"]),("assessment.feasible",False),
                     ("assessment.max_tilt_deg",20),("assessment.max_tilt_deg",-1),
                     ("assessment.capture_margin_mm",0),("assessment.com_margin_mm",-.001),
                     ("assessment.feasible",1),("observation_id","other"),
                     ("observation.vision.frame_id","other"),
                     ("observation.vision.registration_frames.left","other"),
                     ("observation.vision.registered_pose.1.3",99.)])

    def test_obstruction_and_protection(self):
        for i in (1,4):
            end,event = self.inject(i,dict(execution_status="obstructed",dispatch="partial",
                                tracking=dict(stalled=True,obstruction=dict(reason="object"))))
            self.assertEqual(event["kind"],"obstructed")
            self.assertEqual(event["dispatch"],"partial")
            self.assertTrue(end["uncertain"])
            for flag in ("attitude_protection","hardware_angle_protection","predicted_angle_protection",
                         "emergency_stop","simulation_angle_protection","control_stop"):
                with self.subTest(tool=i,signal=flag):
                    end,event = self.inject(i,{"observation.outcome":dict(code=flag)})
                    self.assertEqual(event["kind"],"protection")
                    self.assertTrue(end["uncertain"])
                    self.assertIsNone(end["phase"])

    def test_ambiguous_motion_replies(self):
        for i in (1,4):
            self.vary(i,[("status","declined"),("declined",True),("dispatch","unknown"),("dispatch","none"),
                         ("physics_advanced",False),("completed",False),("physical_state_changed",False),
                         ("outcome",dict(physical_state_changed=False)),("observation.stop_run",True),
                         ("observation.physical_lock",True),("physical_state_unknown",True),
                         ("outcome",dict(status="disconnected")),("error","transport_lost"),
                         ("tracking.stalled",True)] if i==4 else [
                         ("status","declined"),("dispatch","none"),("completed",False),
                         ("physics_advanced",False),("physical_state_changed",False),
                         ("outcome",dict(status="timeout")),("observation.stop_run",True)])

    def test_refusal_after_entry_cannot_establish_no_dispatch(self):
        end,event = self.inject(4,dict(status="declined",declined=True,reason="cancelled",dispatch="none",
                                      physical_state_changed=False,physics_advanced=False,
                                      assessment=None,observation=self.rows[3]["output"]["observation"]))
        self.assertTrue(end["uncertain"])
        self.assertEqual(event["dispatch"],"unknown")
        self.assertEqual(event["raw"]["dispatch"],"none")

    def test_incomplete_sequence(self):
        self.vary(4,[("segments",[]),("segments.4.sample_count",0),("segments.1.label","hold"),
                     ("segments.4.label","release"),("preview",True),("tracking.available",False),
                     ("tracking.right.deg",None),("tracking.left.mm",-1),
                     ("observation.robot.control_phase","free"),("observation.task.id","chair_push"),
                     ("observation.task.success",1),("assessment.feasible",False)])

    def test_closure_and_independent_result(self):
        for side in ("left","right"):
            hand = self.rows[4]["output"]["observation"]["robot"]["hands"][side]
            for group in (slice(0,2),slice(2,6)):
                enc = clone(hand["encoder_rad"])
                enc[group] = hand["command_rad"][group]
                end,_ = self.inject(4,{"observation.robot.hands."+side+".encoder_rad":enc})
                self.assertEqual(end["phase"],"grip")
                self.assertFalse(end["verified"])
                self.assertTrue(end["original_owner_required"])
        end,_ = self.inject(4,{"observation.task.success":False})
        self.assertEqual(end["phase"],"grip")
        self.assertFalse(end["independent_result"])
        self.assertIsNone(end["slip_observed"])
        self.assertIsNone(end["exit_ack"])

    def test_palm_span(self):
        lhs = self.rows[4]["output"]["observation"]["robot"]["hands"]["left"]["fk"]
        end,_ = self.inject(4,{"observation.robot.hands.right.fk":lhs})
        self.assertFalse(end["verified"])
        self.assertEqual(end["phase"],"grip")
