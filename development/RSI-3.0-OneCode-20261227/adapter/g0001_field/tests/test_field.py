"""No robot, DDS, network or accelerator access. Test synthetic receipts only."""
from pathlib import Path
import io
import os
import tarfile
import sys
import tempfile
import unittest
from types import SimpleNamespace
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parent))
from cases import (assets,bindings,taskport,grip_lane,real,provision,permit,robot_case,input_case,
                   synthetic_receipt,Bench,lens_input,pack,np,dump,deepcopy,read,digest,site,
                   HERE,CASE,rad_to_revo,revo_to_rad,SIDES)
import capture
import vision
import slot_audit

REPORT={}

class Field(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp=tempfile.TemporaryDirectory(prefix="g0001-field-unit-")
        cls.addClassCleanup(cls.tmp.cleanup)
        cls.bundle=assets.resolve()
        cls.ops=bindings()
        cls.robot,cls.view,cls.sample,geo=robot_case(cls.bundle)
        cls.public,cls.plan=cls.robot.preview(cls.view,Path(cls.tmp.name)/"preview",
                                 native_start=cls.robot.walker.measured()[0])
        REPORT["geometry"]=dict(geo,assessment=cls.public["assessment"],
           segments=[dict(label=x["label"],count=x["sample_count"]) for x in cls.plan["segments"]],
           mode="public records for FK and planning only",plan_digest=digest(cls.plan))

    def setUp(self):
        self.bench=Bench(self.robot,self.view,self.public,self.plan)
        self.path=Path(tempfile.mkdtemp(dir=self.tmp.name))

    def port(self):
        return taskport.FieldPort(self.path,self.bench)

    def observe(self):
        p=self.port()
        self.assertEqual(p.call("observe",mode="capture")["status"],"completed")
        return p

    def preview(self):
        p=self.observe()
        reply=p.call("preview_bimanual",observation_id=self.view["frame_id"])
        self.assertEqual(reply["status"],"completed")
        return p,reply["plan_id"]

    def cursor(self):
        return provision(self.plan,self.public)

    def test_delivery(self):
        import delivery
        version,drift=delivery.verify()
        self.assertEqual(version["program"],taskport.load()[0].version)
        self.assertFalse(version["calibration_qualified"])
        REPORT["unloaded_simulation_differences"]=drift

    def test_no_simulation_import(self):
        import delivery
        with patch.dict(sys.modules,onecode=SimpleNamespace()):
            self.assertRaisesRegex(ValueError,"simulator_in_field_process",delivery.isolated)

    def test_slot_receipt(self):
        x=slot_audit.analyze()
        self.assertEqual((x["usable"],x["late"],x["no_usable_by_deadline"]),(2305,65,30))
        self.assertEqual(x["min_missing_even_with_immediate_wakeup"],31)
        self.assertEqual(x["metatron_commits"],0)
        self.assertIsNone(x["physical_acceptance"])

    def test_inputs_decode(self):
        a=input_case()
        self.assertEqual(a["flags"],real.DRY)
        self.assertEqual((len(a["q"]),len(a["fingers"])),(29,12))
        self.assertRaisesRegex(ValueError,"incomplete_sensor_frame",real.decode,b"")
        raw=(CASE/"cold.bin").read_bytes()[16:1200]
        self.assertRaisesRegex(ValueError,"invalid_field_frame",real.decode,raw,exposure=True)
        with patch.object(real,"clock",return_value=a["ready"]-1):
            self.assertRaisesRegex(ValueError,"invalid_field_frame",real.decode,raw)

    def test_revo_order(self):
        for side in SIDES:
            p=self.robot.hands[side].profile
            vector=np.array([.01,.27,.39,.47,.65,.92])
            actual=revo_to_rad(p,vector)
            np.testing.assert_allclose((actual-p.lower)/(p.upper-p.lower),vector[[1,0,2,3,4,5]])
            np.testing.assert_allclose(rad_to_revo(p,actual),vector,atol=1e-12)
            vector[0]=1.0005
            self.assertRaises(ValueError,revo_to_rad,p,vector)
            vector[0]=np.nan
            self.assertRaises(ValueError,revo_to_rad,p,vector)

    def test_static_clock_and_body(self):
        self.assertLess(REPORT["geometry"]["fk_max_abs_error"],1e-8)
        self.assertTrue(taskport.supported(self.bench.state["robot"]))
        self.assertRaises(ValueError,taskport.packet,self.robot,self.view,support="FEET")
        row=self.bench.state["robot"]
        row["dq_rad_s"][17]=.2001
        self.assertFalse(taskport.supported(row))

    def test_view_binding(self):
        v=self.view
        self.assertTrue(taskport.registered(v))
        self.assertEqual(v["registration_frames"],dict.fromkeys(("chair","left","right"),v["frame_id"]))
        self.assertIs(v["calibration_qualified"],False)
        self.assertIsNone(v["field_extrinsics_qualified"])
        self.assertRaisesRegex(ValueError,"one_exposure_per_station",self.robot.register,self.path)

    def test_rgbd_decode_and_no_default_mount(self):
        m,r,d=lens_input()
        parsed=capture.parse(pack(m,r,d))
        self.assertEqual(parsed,(m,r,d))
        rgb,z,cal=capture.calibrated(*parsed,self.robot,self.robot.ns)
        self.assertEqual(rgb.shape,(1920,1088,3))
        self.assertEqual(z.shape,(1920,1088))
        self.assertTrue(0<z.max()<2. and z.min()==0.)
        self.assertIs(cal["field_extrinsics_qualified"],None)
        self.assertFalse(cal["calibration_qualified"])
        self.assertFalse(cal["single_exposure_alignment"]["static_mount"])
        self.assertFalse(cal["single_exposure_alignment"]["calibrated"])

    def test_wrong_origin_and_extrinsics(self):
        m,r,d=lens_input()
        m["tf"][capture.RGB][1][0]+=.01
        self.assertRaisesRegex(ValueError,"changed_camera_extrinsics",capture.calibrated,m,r,d,self.robot,self.robot.ns)
        m["publishers"]["/tf_static"]=["b0"*16]
        self.assertRaisesRegex(ValueError,"multiple_RGBD_origins",capture.calibrated,m,r,d,self.robot,self.robot.ns)

    def test_rgbd_timestamps_duplicates_and_truncation(self):
        m,r,d=lens_input()
        self.assertRaises(ValueError,capture.parse,pack(m,r,d)[:-8])
        for row in (dict(domain=84),dict(depth_ns=m["rgb_ns"]+5000001),dict(opened_ns=m["rgb_ns"]+1),
                    dict(count={"rgb":2,"depth":1})):
            self.assertRaises(ValueError,capture.parse,pack(dict(m,**row),r,d))

    def test_shutter_retry_forbidden(self):
        shutter=capture.Capture(self.path)
        shutter.attempted=True
        self.assertRaisesRegex(ValueError,"single_exposure_already_used",shutter.once,self.bundle,None)

    def test_gpu3_isolation(self):
        signatures,blob=vision.payload()
        self.assertEqual(len(signatures),7)
        with tarfile.open(fileobj=io.BytesIO(blob),mode="r:") as z:
            self.assertEqual(set(z.getnames()),set(signatures)|{"payload.json"})
            self.assertTrue(all(k.isfile() and k.mode==0o600 and ".." not in k.name for k in z.getmembers()))
        worker=vision.Once(self.path)
        self.assertEqual(worker.index,3)
        self.assertEqual(worker.gpu,"GPU-00000000-0000-0000-0000-000000000002")
        worker.used=True
        self.assertRaisesRegex(ValueError,"one exposure",worker.request,self.path/"approach",["chair","desk"])

    def test_uncertified_load_in_original_program(self):
        self.bench.motion=False
        self.bench.state["robot"]["stationary_ready"]=False
        p=self.port()
        r=p.run()
        self.assertEqual(r["tools"],["observe"])
        self.assertEqual(r["outcome"]["reason"],"support_or_settle_unconfirmed")
        self.assertFalse(r["physical_success"])
        REPORT["no_load"]=r

    def test_unsupported_forward_branch(self):
        p=self.observe()
        reply=p.call("change_stance",xy_m=[.12,0.],yaw_rad=0.)
        self.assertEqual(reply["reason"],"change_stance_outside_aligned_scope")
        self.assertEqual(self.bench.executions,0)
        self.assertIsNone(p.plan)

    def test_single_observation(self):
        p=self.observe()
        for _ in range(3):
            self.assertEqual(p.observe()["vision"]["frame_id"],self.view["frame_id"])
        self.assertEqual(p.call("observe",mode="capture")["dispatch"],"none")
        self.assertEqual(self.bench.captures,1)

    def test_reject_mixed_frames(self):
        self.bench.state["vision"]["registration_frames"]["right"]="other"
        p=self.observe()
        reply=p.call("preview_bimanual",observation_id=self.view["frame_id"])
        self.assertEqual(reply["reason"],"unqualified_current_registration")
        self.assertIsNone(p.plan)

    def test_cannot_promote_alignment_to_certification(self):
        self.bench.state["vision"]["field_extrinsics_qualified"]=None
        p=self.observe()
        self.assertEqual(p.call("preview_bimanual",observation_id=self.view["frame_id"])["reason"],
                          "unqualified_current_registration")

    def test_unsupported_preview_without_id(self):
        self.bench.public["assessment"]["com_margin_mm"]=0.
        p=self.observe()
        self.assertNotIn("plan_id",p.call("preview_bimanual",observation_id=self.view["frame_id"]))
        self.assertIsNone(p.plan)

    def test_changed_lease(self):
        p,k=self.preview()
        self.bench.lease="no-longer-same-owner"
        self.assertEqual(p.call("move_bimanual",plan_id=k)["reason"],"session_or_state_changed")
        self.assertEqual(self.bench.confirmations,0)

    def test_tampered_plan(self):
        p,k=self.preview()
        self.bench.plan["paths"][0]["digits"][0][5]+=.01
        self.assertEqual(p.call("move_bimanual",plan_id=k)["reason"],"expired_or_foreign_plan")
        self.assertEqual(self.bench.executions,0)

    def test_changed_during_confirmation(self):
        p,k=self.preview()
        def altered(request):
            self.bench.plan["paths"][1]["digits"][0][3]+=.01
            return digest(request)
        self.bench.confirm=altered
        self.assertEqual(p.call("move_bimanual",plan_id=k)["reason"],"plan_changed_before_intent")
        self.assertEqual(self.bench.executions,0)

    def test_expired_plan(self):
        p,k=self.preview()
        with patch.object(taskport,"clock",return_value=p.plan[1]["expires_ns"]):
            self.assertEqual(p.call("move_bimanual",plan_id=k)["reason"],"expired_or_foreign_plan")
        self.assertIsNone(p.plan)
        self.assertEqual(self.bench.executions,0)

    def test_revoke_permission(self):
        self.bench.allow=False
        p,k=self.preview()
        self.assertEqual(p.call("move_bimanual",plan_id=k)["reason"],"confirmation_revoked")
        self.assertEqual(p.call("move_bimanual",plan_id=k)["dispatch"],"none")
        self.assertEqual(self.bench.executions,0)
        self.assertEqual(self.bench.confirmations,1)

    def test_motion_without_authority(self):
        self.bench.motion=False
        p,k=self.preview()
        self.assertEqual(p.call("move_bimanual",plan_id=k)["reason"],"motion_not_admitted")
        self.assertEqual(self.bench.executions,0)

    def test_lost_dispatch_in_original_program(self):
        p=self.port()
        r=p.run()
        self.assertEqual(r["tools"],["observe","preview_bimanual","move_bimanual"])
        self.assertEqual(r["dispatch"],"unknown")
        self.assertEqual(p.call("move_bimanual",plan_id="unrelated")["dispatch"],"unknown")
        self.assertFalse(r["physical_success"])
        self.assertEqual(self.bench.executions,1)
        REPORT["lost_synthetic_return"]=r

    def test_no_success_from_encoder(self):
        self.bench.failure=False
        p=self.port()
        r=p.run()
        self.assertEqual(r["dispatch"],"complete")
        self.assertEqual(r["outcome"]["reason"],"grasp_unconfirmed")
        self.assertFalse(r["physical_success"])
        self.assertFalse(p.task_success())
        self.assertEqual(self.bench.executions,1)
        REPORT["missing_independent_acceptance"]=r

    def run_secure_fixture(self,case):
        # Exercise the reply consumer only. The sealed final observation is
        # never a policy input, never sent to the robot or used as a grant.
        self.bench.failure=False
        original=self.bench.execute
        def returned(request,path):
            result,_,_=original(request,path)
            archived=read(assets.RUN/"job"/"receipt"/"tools.json")[-1]["output"]["observation"]
            judge=dict(accepted=case!="denied",independent=True,plan_id=request["arguments"]["plan_id"],
                       session="not-this-session" if case=="foreign" else request["session"])
            return result,archived,judge
        self.bench.execute=returned
        result=self.port().run()
        self.assertFalse(result["physical_success"])
        self.assertEqual(result["dispatch"],"complete")
        return result

    def test_secure_unverified(self):
        r=self.run_secure_fixture("denied")
        self.assertEqual(r["outcome"]["reason"],"independent_grip_not_verified")
        self.assertFalse(r["program_verified"])
        REPORT["proof_denied"]=r

    def test_foreign_judge(self):
        r=self.run_secure_fixture("foreign")
        self.assertEqual(r["outcome"]["reason"],"independent_grip_not_verified")

    def test_frozen_program_accepts_correct_reply_format(self):
        r=self.run_secure_fixture("valid_format")
        self.assertEqual(r["outcome"]["reason"],"independent_grip_verified")
        self.assertTrue(r["program_verified"])
        self.assertEqual(r["status"],"passed")
        REPORT["simulated_reply_consumer_only"]=r


    def test_cursor_all_steps_no_replay(self):
        c=self.cursor()
        count=0
        ack_seq=c.last_seq
        for phase,(r,d,goals) in enumerate(c.paths,1):
            self.assertFalse(r.markers.flags.writeable or d.flags.writeable)
            self.assertFalse(r.transfers)
            for k in range(1,r.n+1):
                ack_seq+=1
                step=c.issue(dict(self.sample,seq=ack_seq))
                self.assertEqual((step.phase,step.index),(phase,k))
                self.assertIs(step.ref,r)
                self.assertTrue(np.array_equal(step.digits,d[k-1]))
                self.assertEqual(sum(c.counts),count)
                c.returned(ack_seq,8,3,0)
                count+=1
        self.assertEqual(c.state,"holding")
        self.assertEqual(c.counts,[seg["sample_count"] for seg in self.plan["segments"]])
        confirmed=deepcopy(self.sample)
        confirmed["seq"]=ack_seq+1
        robot=type(self.robot)(self.bundle,confirmed,commands=c.last_digits)
        res=c.result(robot)
        self.assertTrue(res["tracking"]["available"])
        self.assertNotIn("success",res)
        self.assertRaises(ValueError,c.issue,dict(self.sample,seq=ack_seq+2))
        self.assertRaises(ValueError,c.returned,ack_seq,8,3,0)
        REPORT["sample_counts"]=c.counts

    def test_nonce_or_plan_forgery(self):
        permit0=permit(self.plan,self.public)
        altered=deepcopy(permit0)
        altered["arguments"]["plan_id"]="1234"
        self.assertRaises(ValueError,grip_lane.Cursor,altered,self.plan,self.public,"no-device")
        self.assertRaises(ValueError,grip_lane.Cursor,permit0,self.plan,self.public,"another-lease")
        c=grip_lane.Cursor(permit0,self.plan,self.public,"no-device")
        self.assertRaises(ValueError,c.activate,"wrong",supported=True,settled=True,unchanged=True)
        self.assertRaises(ValueError,c.activate,c.ticket,supported=True,settled=True,unchanged=True)

    def test_refuse_injected_body_or_release(self):
        for choice in range(7):
            plan=deepcopy(self.plan)
            row=plan["paths"][1]
            if choice==0:row["kp"]=[1]*29
            if choice==1:row["markers"][0][1][1]+=.1
            if choice==2:row["rotations"][2][3][1][0]+=1.
            if choice==3:row["digits"][14][4]=-.01
            if choice==4:row["correct"]=[4,3]
            if choice==5:row["label"]="release"
            if choice==6:plan["paths"][-1]["digits"][-1][3]-=.001
            with self.subTest(choice=choice):
                self.assertRaises(ValueError,grip_lane.compile_plan,plan)

    def test_receipt_latches(self):
        for count,hands,fault in ((8,1,0),(8,2,0),(6,3,1),(8,3,1),(0,0,1)):
            c=self.cursor()
            seq=c.last_seq+1
            c.issue(dict(self.sample,seq=seq))
            self.assertRaises(ValueError,c.returned,seq,count,hands,fault)
            self.assertEqual(c.state,"unknown")
            self.assertRaises(ValueError,c.issue,dict(self.sample,seq=seq+1))
            self.assertRaises(ValueError,c.returned,seq,8,3,0)
            self.assertFalse(sum(c.counts))

    def test_H_when_pending(self):
        c=self.cursor()
        seq=c.last_seq+1
        c.issue(dict(self.sample,seq=seq))
        self.assertIsNotNone(c.following())
        c.stop()
        self.assertIsNone(c.following())
        c.returned(seq,8,3,0)
        self.assertEqual(c.state,"stopped")
        self.assertEqual(c.counts,[1,0,0,0,0])
        self.assertRaises(ValueError,c.issue,dict(self.sample,seq=seq+1))

    def test_actual_wire_prefix_only(self):
        from policy import Owner
        rows=np.arange(8*3*29,dtype=np.float64).reshape(8,3,29)*1e-5
        data=real.proposal(self.sample,rows)
        returned=[]
        # Exercise the actual Owner.accept and Lane.receive without a GPU.
        owner=Owner.__new__(Owner)
        owner.native=SimpleNamespace(submitted=lambda k,row:returned.append(k))
        owner.cold=False
        owner.partial=owner.cursor=0
        owner.last_seq=self.sample["seq"]
        owner.pending=rows
        lane=grip_lane.NativeLane(owner)
        lane.inflight=(owner.last_seq,None)
        self.assertTrue(lane.receive(synthetic_receipt(data,count=4)))
        self.assertEqual(returned,[0,1,2,3])
        self.assertEqual(owner.cursor,0)
        self.assertTrue(lane.receive(synthetic_receipt(data)))
        self.assertEqual(returned,list(range(8)))
        self.assertEqual(owner.cursor,1)
        self.assertRaises(ValueError,lane.receive,synthetic_receipt(data))

    def test_unconfirmed_wire_and_late_eighth(self):
        from policy import Owner
        rows=np.zeros((8,3,29))
        data=real.proposal(self.sample,rows)
        for case in ("changed","late","incomplete"):
            returned=[]
            owner=Owner.__new__(Owner)
            owner.native=SimpleNamespace(submitted=lambda k,row:returned.append(k))
            owner.cold=False
            owner.partial=owner.cursor=0
            owner.last_seq=self.sample["seq"]
            owner.pending=rows
            lane=grip_lane.NativeLane(owner)
            lane.inflight=(owner.last_seq,None)
            if case=="changed":
                x=bytearray(synthetic_receipt(data))
                x[-1]=1
                self.assertRaisesRegex(ValueError,"wire_mismatch",lane.receive,x)
                self.assertEqual(returned,[])
            else:
                n=8 if case=="late" else 5
                self.assertFalse(lane.receive(synthetic_receipt(data,count=n,fault=1)))
                self.assertEqual(returned,list(range(n)))
                self.assertEqual(owner.cursor,int(n==8))
            self.assertTrue(lane.invalid)
            self.assertRaises(ValueError,lane.receive,synthetic_receipt(data))

    def test_no_unreconciled_restart(self):
        out=self.path
        pending=out/"test-only"
        with patch.object(real,"PENDING",pending):
            inode=real.interlock(out)
            self.assertRaises(FileExistsError,real.interlock,out)
            result=dict(finger_attempts=0,grip_authorized=False,left_returned=0,right_returned=0,
                body_attempts=10,body_returned=10,unknown=True,operator_X=False,reason="unconfirmed",
                damping_attempts=0,damping_returned=0)
            self.assertFalse(real.reconcile(out,inode,result))
            self.assertTrue(pending.exists())
            self.assertRaises(ValueError,real.reconcile,out,inode,dict(result,left_returned=1))
            self.assertTrue(real.reconcile(out,inode,dict(result,unknown=False,reason="operator_exit",
                      operator_X=True,damping_attempts=20,damping_returned=20)))
            self.assertTrue((out/"intent.closed").is_file())

    def test_rig_does_not_depend_on_a4(self):
        import a4_gpu3,dependencies
        path=site.ROOT/"data/hardware/chair3-preflight-u1nwtuh9/after_vio/summary.json"
        self.assertEqual(site.fingerprint(path),"cdbf2f5c06d501137a1b00af9e72b97f4938b9a5623cbe63cdd96c4fdfcacfa0")
        snap=read(path)
        self.assertEqual(a4_gpu3.decision(snap),snap["decision"])
        for k in ("camera","optics","gpu"):
            snap.pop(k)
        full=a4_gpu3.decision(snap)
        self.assertIn("A4_GPU3_unavailable",full["blockers"])
        snap.update(scope="rig_body_only",vision_scope="not_requested")
        snap["decision"]=a4_gpu3.decision(snap)
        self.assertTrue(snap["decision"]["dependencies_ok"])
        self.assertIsNone(snap["decision"]["vision_readiness"])
        self.assertEqual(dependencies.readiness(snap),())
        self.assertFalse(snap["decision"]["field_submission_allowed"])
        snap["mode"]="occupied"
        self.assertIn("mode_occupied",a4_gpu3.decision(snap)["blockers"])
        self.assertRaises(ValueError,dependencies.readiness,snap)

    def test_zero_automatic_action_on_decline(self):
        self.bench.fresh=False
        p,k=self.preview()
        x=p.call("move_bimanual",plan_id=k)
        self.assertEqual((x["status"],x["dispatch"]),("declined","none"))
        self.assertEqual((self.bench.executions,self.bench.confirmations),(0,1))

    def test_foreground_required(self):
        with patch.object(real.prepare,"foreground",return_value=False):
            self.assertRaisesRegex(ValueError,"foreground_terminal_required",real.run,"rig",True)


if __name__=="__main__":
    import contextlib
    from test_returns import Returns
    groups=[Field,Returns]
    suite=unittest.TestSuite(unittest.defaultTestLoader.loadTestsFromTestCase(c) for c in groups)
    stream=io.StringIO()
    results=io.StringIO()
    with contextlib.redirect_stdout(stream):
        unit=unittest.TextTestRunner(stream=results,verbosity=2).run(suite)
    if not unit.wasSuccessful():
        print(results.getvalue(),file=sys.stderr)
        sys.exit(1)
    REPORT.update(schema="g0001-field-adapter-tests/1",no_hardware=True,robot_commands=0,camera_frames=0,
                  real_grip_authorizations=0,physical_acceptance=None,tests=unit.testsRun,
                  skipped=len(unit.skipped),failures=0,errors=0,
                  source_sha256=site.fingerprint(HERE/"SOURCE.sha256"),
                  case_names=[name for c in groups for name in unittest.defaultTestLoader.getTestCaseNames(c)])
    print(dump(REPORT).decode())

