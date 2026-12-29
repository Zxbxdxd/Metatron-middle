"""No robot, shell, network, real waits, or CUDA in these dependency fault tests."""
from copy import deepcopy
from contextlib import ExitStack, redirect_stderr, redirect_stdout
import io
import json
import os
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch
sys.path.insert(0, str(Path(__file__).resolve().parent))

import decision as d
import siteprobe as site
import prepare
import traffic


def good():
    return dict(mode="idle", wire={}, gpu=dict(available=True), errors={}, streams={
        s: dict(rows=100, issues=[]) for s in ("body","left","right")},
        onboard=dict(service=dict(LoadState="loaded", MainPID="21", StateChangeTimestampMonotonic="123",
                                  ActiveState="active", SubState="running"),
                     stable=True, usb=["ttyUSB1","ttyUSB2"], bound=dict(left="ttyUSB2", right="ttyUSB1"),
                     workers=["left","right"], logs_accessible=True, vio_status=None,
                     hand_adapter=dict(ttyUSB1="1-2.1",ttyUSB2="1-2.1"),
                     vio_launcher_sha256=d.VIO_LAUNCHER, vio_launcher_present=True),
        vio=dict(frames=100, issues=[]), pairing=dict(full=True), coverage=dict(issues=[]),
        activity={s:dict(samples=0,matches=0,matched_at_end=0,first_match_us=-1,
                         lost=0,rejected=0,incompatible=0) for s in ("body","left","right")},
        endpoints=d.endpoints([k+" 1 0 1 0" for k in d.STATES]+[k+" 0 1 0 1" for k in d.COMMANDS]))


def missing(side="left"):
    s = good()
    index = 1 if side == "left" else 2
    s["streams"][side] = dict(rows=0, issues=["no_samples"])
    s["pairing"]["full"] = False
    s["onboard"]["bound"].pop(side)
    s["onboard"]["workers"].remove(side)
    for k in (d.STATES[index],d.COMMANDS[index]):
        s["endpoints"][k] = dict.fromkeys(s["endpoints"][k], 0)
    return s


def no_vio(row):
    row["vio"]=d.poses([],"no_publisher")[0]
    row["pairing"]["full"]=False
    return row


def verdict(row):
    row["decision"]=d.decide(row)
    return row


class Checks(unittest.TestCase):
    def setUp(self):
        stack=ExitStack()
        self.addCleanup(stack.close)
        stack.enter_context(redirect_stdout(io.StringIO()))
        stack.enter_context(redirect_stderr(io.StringIO()))

    def test_ok_is_not_permission(self):
        result = d.decide(good())
        self.assertTrue(result["dependencies_ok"])
        for field in ("hardware_ready","owner_bound","field_submission_allowed","eligible_repairs"):
            self.assertFalse(result[field])

    def test_missing_left_and_right(self):
        for k in ("left","right"):
            self.assertEqual(d.decide(missing(k))["eligible_repairs"],["hands"])

    def test_no_blind_restart(self):
        for edit in (lambda s:s.update(mode="occupied"),lambda s:s.update(mode="unknown"),
                     lambda s:s.update(gpu=None),lambda s:s.update(endpoints={}),
                     lambda s:s["onboard"].update(usb=[]),lambda s:s["onboard"].update(logs_accessible=False),
                     lambda s:s["onboard"].update(stable=False),
                     lambda s:s["onboard"]["workers"].append("left"),
                     lambda s:s["endpoints"][d.COMMANDS[1]].update(writers_seen=1),
                     lambda s:s["endpoints"][d.STATES[1]].update(writers_seen=1),
                     lambda s:s["streams"]["body"].update(rows=0),
                     lambda s:s["streams"]["body"].update(issues=["crc"]),
                     lambda s:s["errors"].update(wire="changed")):
            row=missing()
            edit(row)
            result=d.decide(row)
            self.assertFalse(result["dependencies_ok"])
            self.assertFalse(result["eligible_repairs"])

    def test_no_restart_on_subscriber_fault(self):
        snapshot = good()
        snapshot["streams"]["left"]["rows"] = 0
        self.assertFalse(d.decide(snapshot)["eligible_repairs"])

    def test_vio_does_not_trust_only_status(self):
        s = good()
        s["vio"] = dict(frames=0,issues=["no_publisher","short_stream","no_frames"])
        s["pairing"]["full"] = False
        self.assertEqual(d.decide(s)["eligible_repairs"], ["vio"])
        s["onboard"]["vio_status"] = dict(ready=True, age_s=.4)
        self.assertEqual(d.decide(s)["eligible_repairs"], ["vio"])
        self.assertFalse(d.decide(s)["dependencies_ok"])
        # Published but degraded pose stream is also restartable from the stream, not the status file.
        s["vio"] = dict(frames=488, issues=["gap"])
        self.assertEqual(d.decide(s)["eligible_repairs"], ["vio"])

    def test_unknown_vio_is_not_absent(self):
        for why in ("VIO_channel_ended","gap","stale","pose_reader_error"):
            row=good()
            row["vio"]=dict(frames=0,issues=[why])
            self.assertFalse(d.decide(row)["eligible_repairs"])
        row=good()
        row["vio"]=dict(frames=10,issues=["pose_reader_error"])
        self.assertFalse(d.decide(row)["eligible_repairs"])

    def test_registered_does_not_mean_sending_or_owning(self):
        row = good()
        row["endpoints"][d.COMMANDS[0]].update(publishers=1,writers_seen=1)
        self.assertFalse(d.decide(row)["dependencies_ok"])
        row["activity"]["body"].update(matches=1,matched_at_end=1,first_match_us=36000)
        verdict = d.decide(row)
        self.assertTrue(verdict["dependencies_ok"])
        self.assertFalse(verdict["ownership_acquired"])
        self.assertFalse(verdict["field_submission_allowed"])
        row["activity"]["body"].update(samples=1)
        self.assertIn("external_command_body",d.decide(row)["blockers"])

    def test_incomplete_coverage(self):
        for prop in ("lost","rejected","incompatible","matched_at_end","matches","samples"):
            row=missing()
            row["activity"]["right"][prop]=1
            self.assertFalse(d.decide(row)["eligible_repairs"])
        for prop in ("left","right","body"):
            row=good()
            del row["activity"][prop]
            self.assertFalse(d.decide(row)["dependencies_ok"])

    def test_tick_skip_is_never_timing_qualification(self):
        row=good()
        row["streams"]["body"]["issues"]=["tick_gap"]
        result=d.decide(row)
        self.assertTrue(result["timing_gaps_observed"])
        self.assertIn("body_tick_gap_unresolved",result["diagnostic"])
        self.assertFalse(result["timing_qualified"])
        self.assertFalse(result["field_submission_allowed"])

    def test_query(self):
        self.assertEqual(d.mode(0,"CHECK 0 idle"),"idle")
        self.assertEqual(d.mode(0,"CHECK 0 occupied"),"occupied")
        for rc, line in [(0,""),(1,"CHECK 0 idle"),(0,"CHECK 3 idle"),(0,"CHECK 0 idle\nCHECK 0 occupied")]:
            self.assertEqual(d.mode(rc,line),"unknown")

    def test_gpu_busy(self):
        self.assertTrue(d.gpu(d.GPU4+",14336,10")["available"])
        for rest in (",14335,10", ",15000,11", ",15000,1\n10"):
            self.assertFalse(d.gpu(d.GPU4+rest)["available"])
        with self.assertRaises(ValueError):
            d.gpu("other,20000,0")

    def test_inventory(self):
        with self.assertRaises(ValueError):
            d.endpoints(["rt/lowcmd 0 1 0 1"])
        with self.assertRaises(ValueError):
            d.endpoints(["rt/lowcmd 0 1 0 1"]*2)
        with self.assertRaises(ValueError):
            d.endpoints(["rt/lowcmd 1 1 0 1"])

    def test_network(self):
        profile = "enp130s0\n192.168.123.98/24\nyes\nyes\nno\n1800\nmanual"
        prepare.validate_profile(profile)
        for val in ("enp130s0","98","yes","1800","manual"):
            with self.assertRaises(ValueError):
                prepare.validate_profile(profile.replace(val,"x"))
        with patch.object(site,"command",side_effect=[(0,"--"),(0,profile),(0,"")]) as query:
            prepare.dedicated_profile()
            self.assertTrue(all("show" in row.args[0] for row in query.call_args_list))
        for values in ([(0,"another-profile")], [(0,"--"),(0,profile),(0,"1.1.1.1")],
                       [(0,"--"),(0,profile),(1,"")]):
            with patch.object(site,"command",side_effect=values):
                with self.assertRaises(ValueError):
                    prepare.dedicated_profile()

    def test_paired(self):
        start=20_000_000_000
        tm=[start+i*10_000_000 for i in range(201)]
        lanes={"B":[["B",str(t),"1","0","29",str(i),"5","0","1","1"] for i,t in enumerate(tm)]}
        for k in ("L","R"):
            lanes[k]=[[k,str(t),str(t+20000)] for t in tm]
        poses=[(t,t-200) for t in tm[::4]]
        self.assertTrue(d.pairing(lanes,poses)["full"])
        del lanes["L"][50:55]
        r = d.pairing(lanes,poses)
        self.assertFalse(r["full"])
        self.assertEqual(r["stale"]["left"],1)
        self.assertFalse(d.pairing(lanes,[])["full"])

    def test_pose_clock(self):
        t = 10**11
        frames = [(x,f"V1 {x} {x+200} {x-1000} 0 0 0 0 0 0 1") for x in range(t,t+1_500_000_000,40_000_000)]
        self.assertEqual(d.poses(frames,None)[0]["issues"],[])
        self.assertIn("gap", d.poses(frames[:10]+frames[15:],None)[0]["issues"])
        with self.assertRaises(ValueError):
            d.poses(frames[::-1],None)

    def test_generations(self):
        a = good()["onboard"]
        b = deepcopy(a)
        b["service"]["MainPID"]="22"
        with self.assertRaises(ValueError):
            prepare.same_generation(a,b)
        b["service"]["MainPID"]="22 || command"
        with self.assertRaises(ValueError):
            prepare.hand_command(b)
        self.assertEqual(prepare.hand_command(a).count("systemctl restart brainco_hand.service"),1)

    def test_recheck_once_even_if_hand_still_missing(self):
        row = missing()
        row["decision"]=d.decide(row)
        with tempfile.TemporaryDirectory() as path, patch.object(prepare,"foreground",return_value=True), \
             patch("traffic.read",return_value=row["activity"]), \
             patch.object(site,"query",return_value="idle"), patch.object(site,"topics",return_value=row["endpoints"]), \
             patch.object(site,"onboard",return_value=row["onboard"]), patch.object(prepare,"repair_hands") as repair, \
             patch.object(site,"collect",return_value=row) as check, patch.object(site.field_read,"wire",return_value={}):
            after = prepare.recover(row,17,Path(path),[])
            self.assertEqual(repair.call_count,1)
            self.assertEqual(check.call_count,1)
            self.assertFalse(after["decision"]["dependencies_ok"])

    def test_no_repair_or_motion_when_healthy(self):
        row=good()
        row["decision"]=d.decide(row)
        self.assertIs(prepare.recover(row,-1,None,[]),row)

    def test_readonly_cannot_repair(self):
        with tempfile.TemporaryDirectory() as folder, patch.object(site,"folder",return_value=Path(folder)), \
             patch.object(site,"verify",side_effect=ValueError("drift")), \
             patch.object(prepare,"recover",side_effect=AssertionError) as recovery:
            self.assertNotEqual(site.run_read_only(),0)
            recovery.assert_not_called()

    def test_reject_counter_errors(self):
        lines=["body 0 1 1 35000 0 0 0", "left 0 0 0 -1 0 0 0", "right 0 0 0 -1 0 0 0"]
        self.assertEqual(traffic.parse(lines)["body"]["matches"],1)
        for broken in (lines[:2],lines+[lines[0]],["body 0 1 2 35000 0 0 0"]+lines[1:],
                       ["body -1 1 1 35000 0 0 0"]+lines[1:]):
            with self.assertRaises(ValueError):
                traffic.parse(broken)
        for n,first in [(2,10),(1,4000001),(1,-1),(0,1)]:
            s=missing()
            s["endpoints"][d.COMMANDS[0]].update(publishers=n,writers_seen=n)
            s["activity"]["body"].update(matches=n,matched_at_end=n,first_match_us=first)
            self.assertFalse(d.decide(s)["eligible_repairs"])

    def test_bad_adapter_or_generation(self):
        for update in (dict(hand_adapter={}),dict(hand_adapter={"ttyUSB1":"a","ttyUSB2":"b"}),
                       dict(hand_adapter={"ttyUSB0":"a","ttyUSB1":"a"}),dict(bound={"right":"ttyUSB9"}),
                       dict(usb=["ttyUSB1","ttyUSB2","ttyUSB9"]),
                       dict(workers=[]),dict(stable=False)):
            row=missing()
            row["onboard"].update(update)
            self.assertFalse(d.decide(row)["eligible_repairs"])
        row=missing()
        row["onboard"]["service"]["MainPID"]="0"
        self.assertFalse(d.decide(row)["eligible_repairs"])

    def test_both_hands_down(self):
        row=missing()
        row["streams"]["right"]=dict(rows=0,issues=["no_samples"])
        row["onboard"].update(workers=[], bound={},logs_accessible=False)
        row["onboard"]["service"].update(ActiveState="inactive",SubState="dead",MainPID="0")
        for key in (d.STATES[2],d.COMMANDS[2]):
            row["endpoints"][key]=dict.fromkeys(row["endpoints"][key],0)
        self.assertEqual(d.decide(row)["eligible_repairs"],["hands"])
        row["endpoints"][d.COMMANDS[2]]["readers_seen"]=1
        self.assertFalse(d.decide(row)["eligible_repairs"])

    def test_unverified_hands_do_not_permit_vio_restart(self):
        row=no_vio(missing())
        self.assertEqual(d.decide(row)["eligible_repairs"],["hands","vio"])
        row["onboard"].update(logs_accessible=False)
        self.assertEqual(d.decide(row)["eligible_repairs"],[])

    def test_changed_vio_launcher_or_clock(self):
        for update in (dict(vio_launcher_sha256="changed"),dict(vio_launcher_present=False)):
            row=no_vio(good())
            row["onboard"].update(update)
            self.assertFalse(d.decide(row)["eligible_repairs"])
        # A status file is diagnostic only; the actual stream and launcher identity decide.
        for update in (dict(vio_status=dict(ready=True,age_s=-4)),dict(vio_status=dict(ready=True,age_s=.01))):
            row=no_vio(good())
            row["onboard"].update(update)
            self.assertEqual(d.decide(row)["eligible_repairs"],["vio"])
        row=no_vio(good())
        row["vio"]["issues"].append("pose_reader_error")
        self.assertFalse(d.decide(row)["eligible_repairs"])

    def test_sequential_repairs(self):
        for failure in (True, False):
            row=verdict(no_vio(missing()))
            checks=[row] if failure else [verdict(no_vio(good())),verdict(good())]
            with ExitStack() as stack:
                path=Path(stack.enter_context(tempfile.TemporaryDirectory()))
                stack.enter_context(patch.object(prepare,"foreground",return_value=True))
                stack.enter_context(patch.object(prepare,"recheck",return_value=row["onboard"]))
                stack.enter_context(patch.object(site.field_read,"wire",return_value={}))
                stack.enter_context(patch.object(site,"vio",return_value=(row["vio"],[])))
                hands=stack.enter_context(patch.object(prepare,"repair_hands"))
                vio=stack.enter_context(patch.object(prepare,"repair_vio"))
                check=stack.enter_context(patch.object(site,"collect",side_effect=checks))
                events=[]
                after=prepare.recover(row,17,path,events)
                self.assertEqual(after["decision"]["dependencies_ok"],not failure)
                hands.assert_called_once()
                self.assertEqual(vio.call_count,int(not failure))
                self.assertEqual(check.call_count,len(checks))
                self.assertEqual(events.count("hands_restart_requested"),1)
                self.assertTrue((path/"after_hands/summary.json").is_file())

    def test_new_writer_mode_or_generation_before_repair(self):
        for fault in ("command","mode","PID","endpoints","wire"):
            r=verdict(missing())
            f=deepcopy(r)
            if fault=="command":
                f["activity"]["body"]["samples"]=1
            elif fault=="PID":
                f["onboard"]["service"]["MainPID"]="81"
            elif fault=="endpoints":
                f["endpoints"][d.STATES[1]]["writers_seen"]=1
            with ExitStack() as stack:
                path=Path(stack.enter_context(tempfile.TemporaryDirectory()))
                stack.enter_context(patch.object(prepare,"foreground",return_value=True))
                stack.enter_context(patch.object(site,"query",side_effect=["idle","unknown" if fault=="mode" else "idle"]))
                stack.enter_context(patch.object(site,"topics",return_value=f["endpoints"]))
                stack.enter_context(patch.object(traffic,"read",return_value=f["activity"]))
                stack.enter_context(patch.object(site,"onboard",return_value=f["onboard"]))
                stack.enter_context(patch.object(site.field_read,"wire",return_value={"other":1} if fault=="wire" else {}))
                restart=stack.enter_context(patch.object(prepare,"repair_hands"))
                with self.assertRaises(ValueError):
                    prepare.recover(r,17,path,[])
                restart.assert_not_called()

    def test_no_retry_on_uncertain_service_result(self):
        row=verdict(missing())
        with patch.object(prepare,"foreground",return_value=True), \
             patch.object(prepare,"recheck",return_value=row["onboard"]), \
             patch.object(prepare,"repair_hands",side_effect=TimeoutError) as restart, \
             patch.object(site,"collect",side_effect=AssertionError) as more:
            events=[]
            with self.assertRaises(TimeoutError):
                prepare.recover(row,17,None,events)
            restart.assert_called_once()
            more.assert_not_called()
            self.assertEqual(events,["hands_restart_requested"])

    def test_no_terminal(self):
        with patch.object(prepare,"foreground",return_value=False),patch.object(site,"folder") as out:
            self.assertEqual(prepare.run(True),2)
            out.assert_not_called()

    def test_overlap_and_tail(self):
        def rows(start,stop):
            return [["L",start],["L",stop]]
        data={k:rows(10_000_000,6_100_000_000) for k in "BLR"}
        counter=dict(start_ns=0,end_ns=5_000_000_000,duration_s=5)
        self.assertEqual(d.coverage(data,True,counter)["issues"],[])
        partial=deepcopy(data)
        partial.pop("L")
        self.assertEqual(d.coverage(partial,False,counter)["issues"],[])
        for window in (None,dict(start_ns=10**10,end_ns=15*10**9,duration_s=5),
                       dict(start_ns=0,end_ns=4_999_999_999,duration_s=5)):
            risk=missing()
            risk["coverage"]=d.coverage(partial,False,window)
            self.assertFalse(d.decide(risk)["eligible_repairs"])
            self.assertTrue(risk["coverage"]["issues"])
        for tag in "BLR":
            case=deepcopy(data)
            case[tag][-1][1]-=40_000_001
            self.assertIn("truncated_"+tag,d.coverage(case,True,counter)["issues"])
        early={k:rows(10_000_000,2_100_000_000) for k in "BLR"}
        self.assertTrue(d.coverage(early, True,counter)["issues"])

    def test_absent_window_is_not_pass(self):
        for r in (good(),missing(),no_vio(good())):
            del r["coverage"]
            result=d.decide(r)
            self.assertFalse(result["dependencies_ok"])
            self.assertFalse(result["eligible_repairs"])

    def test_collect_all_checks_synthetic_only(self):
        import threading
        sample=good()
        base=50_000_000_000
        start=threading.Event()
        def topics(_):
            start.set()
            return sample["endpoints"]
        def counter(_):
            self.assertTrue(start.is_set())
            return sample["activity"]
        def pose(out,event):
            event.set()
            return sample["vio"],[(a,a-100) for a in range(base-40_000_000,base+6_200_000_000,10_000_000)]
        body=[["B",t,t-50,0,29,n,5,0,5,5,1,0,0,0,0,0,0]+[0]*116
              for n,t in enumerate(range(base,base+6_100_000_000,1_000_000))]
        streams={"B":body}
        for k in ("L","R"):
            streams[k]=[[k,t,t-100,0,6]+[0]*24 for t in range(base,base+6_100_000_000,10_000_000)]
        for mode,expect in (("idle",True),("unknown",False)):
            with ExitStack() as stack:
                path=Path(stack.enter_context(tempfile.TemporaryDirectory()))
                stack.enter_context(patch.object(site,"query",side_effect=["idle",mode]))
                stack.enter_context(patch.object(site,"topics",side_effect=topics))
                stack.enter_context(patch.object(traffic,"read",side_effect=counter))
                stack.enter_context(patch.object(site,"onboard",return_value=sample["onboard"]))
                stack.enter_context(patch.object(site,"a4",return_value=sample["gpu"]))
                stack.enter_context(patch.object(site,"vio",side_effect=pose))
                stack.enter_context(patch.object(site,"states",return_value=(streams,dict(complete=True))))
                stack.enter_context(patch.object(site.time,"monotonic_ns",side_effect=[base,base+5_000_000_000]))
                stack.enter_context(patch.object(site.field_read,"wire",return_value={}))
                stack.enter_context(patch.object(site,"command",side_effect=AssertionError("no external call")))
                result=site.collect(17,path,{})
                self.assertEqual(result["decision"]["dependencies_ok"],expect)
                self.assertFalse(result["decision"]["field_submission_allowed"])
                self.assertTrue(result["pairing"]["full"])
                self.assertEqual(result["coverage"]["overlap_s"],5)
                self.assertEqual(result["pairing"]["matched"],6100)
                json.loads(site.diagnose.encode(result))
                start.clear()

    def test_ssh_expiry_or_healthy(self):
        for stale,login in ((False,False),(True,True),(True,False)):
            with patch.object(site,"SOCKET") as path, patch.object(site,"ssh_check"), \
                 patch.object(site,"select_private_socket") as fallback, \
                 patch.object(site,"command",return_value=(int(stale),"")),patch.object(prepare.sp,"run") as auth:
                path.is_symlink.return_value=False
                path.is_socket.return_value=True
                path.stat.return_value.st_uid=os.getuid()
                if stale and not login:
                    with self.assertRaises(ValueError):
                        prepare.ensure_login(login,[],Path("/unused"))
                    auth.assert_not_called()
                    continue
                prepare.ensure_login(login,[],Path("/unused"))
                self.assertEqual(auth.call_count,int(stale))
                self.assertEqual(fallback.call_count,int(stale))
                if stale:
                    args=auth.call_args.args[0]
                    self.assertIn("NumberOfPasswordPrompts=1",args)
                    self.assertIn("-N",args)
                    self.assertIn("StrictHostKeyChecking=yes",args)

    def test_private_socket_is_scoped(self):
        with tempfile.TemporaryDirectory() as folder,patch.object(site,"ROOT",Path(folder)), \
             patch.object(site,"SSH",list(site.SSH)), patch.object(site,"MUX",list(site.MUX)), \
             patch.object(site,"SOCKET",site.SOCKET):
            path=Path(folder)/"data/hardware/chair3-preflight-example"
            path.mkdir(mode=0o700,parents=True)
            site.select_private_socket(path/"mux")
            self.assertIn(str(path/"mux"),site.MUX)
            with self.assertRaises(ValueError):
                site.select_private_socket(path/"other")
            path.chmod(0o755)
            with self.assertRaises(ValueError):
                site.select_private_socket(path/"mux")

    def test_integration_foreground_receipt(self):
        from contextlib import nullcontext
        for scenario in ("healthy","cancel","restart_unconfirmed","missing"):
            with ExitStack() as stack:
                path=Path(stack.enter_context(tempfile.TemporaryDirectory()))
                stack.enter_context(patch.object(prepare,"foreground",return_value=True))
                stack.enter_context(patch.object(site,"folder",return_value=path))
                stack.enter_context(patch.object(site,"verify",return_value={}))
                stack.enter_context(patch.object(site,"exclusive",return_value=nullcontext(17)))
                stack.enter_context(patch("builtins.input",return_value="NO" if scenario=="cancel" else "PREP"))
                stack.enter_context(patch.object(prepare,"ensure_network",return_value={}))
                stack.enter_context(patch.object(prepare,"ensure_login"))
                row=verdict(good() if scenario=="healthy" else missing())
                measure=stack.enter_context(patch.object(site,"collect",return_value=row))
                stack.enter_context(patch.object(site.field_read,"wire",return_value={}))
                stack.enter_context(patch.object(prepare,"recheck",return_value=row["onboard"]))
                restart=stack.enter_context(patch.object(prepare,"repair_hands",
                                   side_effect=TimeoutError if scenario=="restart_unconfirmed" else None))
                rc=prepare.run(True)
                rec=json.loads((path/"receipt.json").read_text())
                self.assertEqual(rc,{"healthy":0,"cancel":2,"restart_unconfirmed":2,"missing":3}[scenario])
                self.assertEqual(rec["exit"],rc)
                self.assertFalse(rec["hardware_ready"] or rec["control_acquired"] or rec["physical_commands_from_adapter"])
                self.assertEqual(restart.call_count,int(scenario in ("missing","restart_unconfirmed")))
                self.assertEqual(measure.call_count,{"healthy":1,"cancel":0,"restart_unconfirmed":1,"missing":2}[scenario])


if __name__ == "__main__":
    unittest.main()
