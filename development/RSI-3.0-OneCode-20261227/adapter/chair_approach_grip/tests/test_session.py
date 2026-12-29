"""Independent guard tests. They never construct a hardware endpoint."""
from concurrent.futures import ThreadPoolExecutor
from dataclasses import replace
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Barrier
from unittest import TestCase
from unittest.mock import patch

from rsi_code.contracts import clone, digest
from bridge3.contracts import PROJECT, read
from bridge3.ports import Divergence
from chair_approach_grip.binding import Binding, TASK, PROGRAM, PACKAGE, check_program
from chair_approach_grip.ports import Fixture, METHODS, Recording, Request
from chair_approach_grip.replay import fixture_rows, ORDER
from chair_approach_grip.session import Session


def call(session, row):
    return session.call(row["skill"], **row["args"])


class GuardTests(TestCase):
    @classmethod
    def setUpClass(cls):
        cls.binding = Binding()
        cls.trial, cls.other = cls.binding.trials
        cls.rows = fixture_rows(cls.trial,"nominal")

    def session(self, n=0, *, rows=None, confirm=digest, **kwargs):
        data = self.rows if rows is None else rows
        s = Session(self.trial,Fixture(self.trial.program,data),confirm=confirm,**kwargs)
        for i in range(n):
            call(s,data[i])
        return s

    def blocked(self, s, row):
        before = len(s.port.requests)
        reply = call(s, row)
        self.assertEqual(len(s.port.requests), before)
        self.assertEqual(reply["dispatch"], "none")
        self.assertIsNone(s.plan)
        self.assertTrue(s.stopped or s.finished or s.step == "terminal")

    def test_foreign_program(self):
        previous = PROJECT / "candidates/chair_push"
        with self.assertRaises(ValueError):
            check_program(read(previous/"onecode.json"),read(previous/"tools.json"),PROGRAM)

    def test_foreign_package(self):
        with self.assertRaises(ValueError):
            Binding(PROJECT/"candidates/chair_push/onecode.json")

    def test_package_byte_change(self):
        with TemporaryDirectory() as d:
            p = Path(d)/"modified.zip"
            data = bytearray(PACKAGE.read_bytes())
            data[len(data)//2] ^= 1
            p.write_bytes(data)
            with self.assertRaisesRegex(ValueError,"unapproved"):
                Binding(p)

    def test_bound_document_drift(self):
        doc = self.binding.program.document
        modified = clone(doc)
        modified["stages"][1]["cells"][0]["code"] += "\n"
        with self.assertRaises(ValueError):
            check_program(modified,self.binding.api,PROGRAM)

    def test_closed_port_types(self):
        with self.assertRaises(ValueError):
            Session(self.trial, object())
        with self.assertRaises(ValueError):
            Session(self.trial, Recording(self.other))
        port = Recording(self.trial)
        Session(self.trial,port)
        with self.assertRaises(ValueError):
            Session(self.trial,port)
        with self.assertRaises(ValueError):
            Session(replace(self.trial,api={}), Recording(self.trial))

    def test_no_physical_settings(self):
        s = self.session()
        s.scenario["robot_output"] = True
        self.blocked(s,self.rows[0])
        self.assertFalse(s.snapshot()["restorable"])

    def test_mapping(self):
        expected = ["vision.capture","owner.change_stance","vision.capture","chair.grip.preview","chair.grip.move"]
        self.assertEqual(set(METHODS),set(ORDER))
        s = self.session()
        for row, service in zip(self.rows,expected,strict=True):
            state = s.observe()
            req = Request.translate(row["skill"],row["args"],state)
            self.assertEqual(req.route,TASK)
            self.assertEqual(req.service,service)
            self.assertEqual(req.arguments,row["args"])
            if req.tool == "preview_bimanual":
                self.assertEqual(req.keywords,dict(view=state["vision"],robot_state=state["robot"]))
            call(s,row)
        self.assertTrue(s.task_success())

    def test_cache_cannot_acquire_or_mutate_state(self):
        s = self.session(1)
        before = s.observe()
        for _ in range(20):
            s.observe()["vision"]["frame_id"] = "other"
            s.api().clear()
            s.snapshot()
            s.quiesce()
        self.assertEqual(s.observe(),before)
        self.assertEqual(len(s.port.requests),1)
        self.assertEqual(set(s.api()),set(ORDER))
        self.blocked(s,self.rows[0])

    def test_unchanged_alias_and_scope(self):
        s = Session(self.trial,Recording(self.trial),confirm=digest)
        old = digest(self.trial.rows)
        for row in self.rows:
            call(s,row)
        self.assertEqual(digest(self.trial.rows),old)
        self.assertIs(s.journal[0]["raw"]["view"]["stale"],True)
        self.assertIs(s.journal[0]["reply"]["view"]["stale"],False)
        a,b = [r["approval_scope"] for r in s.journal if r["confirmed"]]
        self.assertNotEqual(a["frame"],b["frame"])
        self.assertNotEqual(a["state"],b["state"])
        self.assertEqual(b["plan"]["preview"],s.journal[3]["response_digest"])
        self.assertIsNone(a["plan"])
        self.assertEqual([a["action_epoch"],b["action_epoch"]],[0,1])

    def test_recording_divergence_is_not_execution(self):
        s = Session(self.trial,Recording(self.trial),confirm=digest)
        call(s,self.rows[0])
        with self.assertRaises(Divergence):
            s.call("change_stance",xy_m=[.12,.13],yaw_rad=0.)
        self.assertEqual(len(s.port.requests),1)
        self.assertEqual(s.stopped,"archive_divergence")
        self.assertFalse(s.journal[-1]["called"])
        self.assertEqual(s.journal[-1]["difference"]["index"],1)
        self.blocked(s,self.rows[1])

    def test_wrong_order(self):
        for n,i in ((0,1),(0,3),(0,4),(1,2),(1,4),(2,1),(2,3),(3,1),(3,4),(4,1),(4,3)):
            with self.subTest(prefix=n,attempt=i):
                self.blocked(self.session(n),self.rows[i])

    def test_out_of_contract(self):
        for name in ("push_bimanual","fine_translation","release_bimanual","hold","exit","withdraw",
                     "restore","retry","power_off","change_mode","observe_scene","register_support_surface"):
            with self.subTest(name=name):
                self.blocked(self.session(1),dict(skill=name,args={}))

    def test_only_current_frame_or_plan(self):
        s = self.session(3)
        self.blocked(s,dict(skill="preview_bimanual",args=dict(observation_id=s.frames[0])))
        for plan in ("","other","a"*121,None,{},42):
            with self.subTest(plan=plan):
                s = self.session(4)
                self.blocked(s,dict(skill="move_bimanual",args=dict(plan_id=plan)))
                self.blocked(s,self.rows[4])

    def test_extra_fields(self):
        for i,row in enumerate(self.rows):
            with self.subTest(position=i):
                self.blocked(self.session(i),dict(skill=row["skill"],args=dict(row["args"],confirm=True)))

    def test_invalid_forward(self):
        for xy,yaw in (([.019,.08],0),([-.1,0],0),([.04999,0],0),([.56,.01],0),([.1,0],.3501),
                       ([.1,0],-.3501),([True,0],0),([.1],0),([.1,0,0],0),([.1,0],float("nan")),
                       ([.1,float("inf")],0),([.1,0],None),([.1,0],True)):
            with self.subTest(xy=xy,yaw=yaw):
                self.blocked(self.session(1),dict(skill="change_stance",args=dict(xy_m=xy,yaw_rad=yaw)))

    def test_forward_boundaries(self):
        for dx,yaw in ((.05,-.35),(.56,.35)):
            rows = clone(self.rows)
            rows[1]["args"] = dict(xy_m=[dx,0.],yaw_rad=yaw)
            s = self.session(2,rows=rows)
            self.assertEqual(len(s.port.requests),2)
            self.assertIsNone(s.stopped)

    def test_no_approval_by_default(self):
        for n in (1,4):
            s = self.session(n,confirm=None if n==1 else lambda scope: digest(scope) if scope["sequence"]==2 else None)
            self.blocked(s,self.rows[n])
            self.assertFalse(s.journal[-1]["confirmed"])

    def test_approval_is_not_transferable(self):
        grants = []
        def once(scope):
            if not grants:
                grants.append(digest(scope))
            return grants[0]
        s = self.session(4,confirm=once)
        self.blocked(s,self.rows[4])
        s2 = self.session(1,confirm=once)
        self.blocked(s2,self.rows[1])

    def test_approval_edit(self):
        for key in ("session","state","program","tool_contract","tool","frame","request","binding",
                    "phase","sequence","action_epoch","expires_ns","plan"):
            def altered(scope):
                if scope["sequence"]==5:
                    scope[key]="substitute"
                return digest(scope)
            with self.subTest(scope=key):
                s = self.session(4,confirm=altered)
                self.blocked(s,self.rows[4])

    def test_plan_expiry(self):
        t = [0]
        s = self.session(4,now=lambda:t[0],ttl_ns=10)
        t[0] = 10
        self.blocked(s,self.rows[4])
        self.blocked(s,self.rows[4])

    def test_expiry_during_confirmation(self):
        for dt in (-1,10,100):
            t = [10]
            def late(scope):
                t[0] += dt
                return digest(scope)
            s = self.session(1,confirm=late,now=lambda:t[0],ttl_ns=10)
            self.blocked(s,self.rows[1])

    def test_changed_admission(self):
        mutations = {"expired_owner":lambda s:setattr(s.ready,"lease","other"),
                     "conflict":lambda s:setattr(s.ready,"exclusive",False),
                     "pending":lambda s:setattr(s.ready,"pending",True),
                     "clock":lambda s:setattr(s.ready,"synchronized",False),
                     "stale":lambda s:setattr(s.ready,"fresh",False),
                     "body":lambda s:s._cache["robot"]["q_rad"].__setitem__(5,1.32),
                     "replaced_state":lambda s:setattr(s,"_observed","other"),
                     "plan_epoch":lambda s:setattr(s,"epoch",3),
                     "session":lambda s:setattr(s,"session","other")}
        for key,mutate in mutations.items():
            for when in ("before","during"):
                with self.subTest(key=key,when=when):
                    def confirm(scope):
                        if when=="during" and scope["tool"]=="move_bimanual":
                            mutate(s)
                        return digest(scope)
                    s = self.session(4,confirm=confirm)
                    if when=="before":
                        mutate(s)
                    self.blocked(s,self.rows[4])

    def test_reentry(self):
        def confirm(scope):
            if scope["tool"]=="move_bimanual":
                call(s,self.rows[4])
            return digest(scope)
        s = self.session(4,confirm=confirm)
        self.blocked(s,self.rows[4])

    def test_concurrent_double_submission(self):
        s = self.session(4)
        start = Barrier(4)
        def request(_):
            start.wait(timeout=4)
            return call(s,self.rows[4])["status"]
        with ThreadPoolExecutor(max_workers=4) as pool:
            results = list(pool.map(request,range(4)))
        self.assertEqual(results.count("completed"),1)
        self.assertEqual(results.count("declined"),3)
        self.assertEqual(len(s.port.requests),5)
        self.assertTrue(s.task_success())

    def test_terminal_fence(self):
        s = self.session(5)
        before = s.finish()
        for name in (*METHODS,"release_bimanual","push_bimanual","fine_translation","hold","exit"):
            self.blocked(s,dict(skill=name,args={}))
        self.assertEqual(s.finish(),before)
        self.assertIsNone(before["hold_ack"])
        self.assertIsNone(before["exit_ack"])
        self.assertIsNone(before["handback_ack"])
        self.assertTrue(before["original_owner_required"])

    def test_early_host_return(self):
        s = self.session(4)
        self.assertTrue(s.finish()["closed_to_calls"])
        self.blocked(s,self.rows[-1])

    def test_fault_after_submission(self):
        for n in (1,4):
            for exc in (KeyboardInterrupt, TimeoutError, ConnectionResetError):
                with self.subTest(position=n,exception=exc.__name__):
                    s = self.session(n)
                    with patch.object(s.port,"exchange",side_effect=exc):
                        if exc == KeyboardInterrupt:
                            with self.assertRaises(KeyboardInterrupt):
                                call(s,self.rows[n])
                        else:
                            call(s,self.rows[n])
                    self.assertEqual(s.journal[-1]["dispatch"],"unknown")
                    self.assertTrue(s.uncertain)
                    self.assertIsNone(s.phase)
                    self.blocked(s,self.rows[n])

    def test_ready_lost_after_submission(self):
        s = self.session(4)
        original = s.port.exchange
        def interrupt(req):
            reply = original(req)
            s.ready.fresh = False
            return reply
        with patch.object(s.port,"exchange",interrupt):
            call(s,self.rows[4])
        self.assertTrue(s.uncertain)
        self.assertIs(s.journal[-1]["raw"]["observation"]["task"]["success"],True)
        self.assertFalse(s.task_success())
        self.blocked(s,self.rows[4])

    def followup(self):
        s = self.session(5)
        s.finish()
        last = s.journal[-1]
        scope = dict(session=s.session,lease=s.ready.lease,terminal=last["response_digest"])
        owner = dict(**scope,body_owner="Metatron",hand_owner="Revo2",fresh=True,paired=True,
                     exclusive=True,protection=False,acknowledged=True)
        t = last["end_ns"]
        hold = dict(**owner,time_ns=t+1,operation="holding",both_hands=True,
                    body_stream=True,finger_stream=True)
        handback = dict(**owner,time_ns=t+3,operation="handback",
                        authorization=dict(**scope,operation="handback",independent=True,
                                           issued_ns=t+2,expires_ns=t+4))
        return s,hold,handback

    def test_owner_followup_is_passive(self):
        from chair_approach_grip.custody import reconcile
        s,hold,exit_record = self.followup()
        self.assertFalse(reconcile(s)["matched_hold"])
        self.assertTrue(reconcile(s,[hold])["matched_hold"])
        for name in ("handback","damping_exit"):
            exit_record["operation"] = exit_record["authorization"]["operation"] = name
            proof = reconcile(s,[hold,exit_record])
            self.assertEqual(proof["matched_exit"],name)
            self.assertFalse(proof["dispatch_enabled"] or proof["robot_evidence"])
        self.assertEqual(len(s.port.requests),5)
        self.assertIsNone(s.custody()["exit_ack"])

    def test_bad_owner_or_stale_feedback(self):
        from chair_approach_grip.custody import reconcile
        s,hold,_ = self.followup()
        for key in ("fresh","paired","exclusive","acknowledged","both_hands","body_stream","finger_stream"):
            with self.assertRaises(ValueError):
                reconcile(s,[dict(hold,**{key:False})])
        for key in ("terminal","lease","body_owner","hand_owner","session"):
            with self.assertRaises(ValueError):
                reconcile(s,[dict(hold,**{key:"other"})])
        with self.assertRaises(ValueError):
            reconcile(s,[dict(hold,protection=True)])
        with self.assertRaises(ValueError):
            reconcile(s,[hold,hold])

    def test_exit_needs_fresh_independent_authority(self):
        from chair_approach_grip.custody import reconcile
        s,hold,exit_record = self.followup()
        for key,value in (("independent",False),("operation","move_bimanual"),("session","other"),
                          ("lease","other"),("terminal","other"),("expires_ns",exit_record["time_ns"])):
            invalid = dict(exit_record,authorization=dict(exit_record["authorization"],**{key:value}))
            with self.assertRaises(ValueError):
                reconcile(s,[hold,invalid])
        with self.assertRaises(ValueError):
            reconcile(s,[hold,exit_record,exit_record])
        with self.assertRaises(ValueError):
            reconcile(s,[dict(exit_record,operation="release")])
        self.assertEqual(len(s.port.requests),5)

    def test_followup_cannot_clear_unknown(self):
        from chair_approach_grip.custody import reconcile
        _,hold,_ = self.followup()
        s = self.session(5,rows=fixture_rows(self.trial,"ack_unknown"))
        before = s.finish()
        with self.assertRaises(ValueError):
            reconcile(s,[hold])
        self.assertEqual(s.finish(),before)
        self.assertTrue(before["uncertain"])
