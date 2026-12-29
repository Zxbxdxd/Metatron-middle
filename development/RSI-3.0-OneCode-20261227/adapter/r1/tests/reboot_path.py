"""Archived boot metadata and mock services only. Never execute any remote command."""
from copy import deepcopy
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
import contextlib
import json
import sys
import tempfile

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import field_host
import reboot_recovery as rr
from common import ROOT,site
import a4_gpu3

DATA=ROOT/"data/hardware"
def saved(tail):
    return json.loads((DATA/("chair3-preflight-"+tail+".json")).read_bytes())


def reject(fn):
    try:fn()
    except (ValueError,RuntimeError,FileExistsError):return True
    raise AssertionError("unexpected repair permission")


def simulate(snapshot,confirmed,after_camera,after_hands,final,*,fault=None,hand_proof=None,
             confirm_hands=None,settled=None):
    operations=[]
    record={"events":[]}
    def invoke(act):
        operations.append(act)
        if fault==act:raise RuntimeError("simulated interruption")
    def collect(_,fd,out,record):
        if out.name.startswith("reboot-uncertain-"):
            assert fault in ("camera","hands") and out.name=="reboot-uncertain-"+fault
            assert fault+"_unconfirmed_no_retry" in record["events"]
            record["passive_verified"]=True
            return deepcopy(final),out
        rows={"reboot-confirm-camera":confirmed,"reboot-after-camera":after_camera,
              "reboot-confirm-hands":confirm_hands or after_camera,"reboot-after-hands":after_hands}
        if out.name=="reboot-settled-hands":
            assert settled is not None and operations.count("hands")==1 and "passive" not in operations
            assert "hands_passive_hand_recheck" in record["events"]
            invoke("passive")
            return deepcopy(settled),out
        return deepcopy(rows[out.name]),out
    def next_step(s,fd,out,record):
        assert rr.dep.readiness(s)==("vio",)
        invoke("vio")
        return deepcopy(final),out
    board=hand_proof or saved("2_za6e0r/after-left")["hands"]
    def quiet(s,fd,out,service):
        if service=="hands":rr.check_split(s,board)
        return s["onboard"],{"enabled":True}
    with tempfile.TemporaryDirectory() as tmp,contextlib.ExitStack() as stack:
        base=Path(tmp)
        def mock(obj,method,fn):
            stack.enter_context(patch.object(obj,method,fn))
        mock(rr,"local_check",lambda wire:None)
        mock(rr.dep,"collect_again",collect)
        mock(rr.dep,"recover",next_step)
        mock(rr,"verify_quiet",quiet)
        mock(rr,"onboard_topics",lambda:deepcopy(board))
        mock(rr.inspect_services,"camera_service",lambda:{"enabled":True})
        mock(rr,"authorize_camera",lambda:invoke("I"))
        mock(rr.dep,"confirm_hands",lambda *a:invoke("M"))
        mock(rr.prepare,"repair_hands",lambda *a:invoke("hands"))
        def camera_call(*args,**kw):
            assert kw["payload"]==rr.camera_service_only()
            invoke("camera")
            return 0,""
        mock(rr.site,"command",camera_call)
        try:
            result,_=rr.recover(deepcopy(snapshot),-1,base,record)
            assert fault is None and result["decision"]["dependencies_ok"]
        except RuntimeError as e:
            assert fault and str(e)=="simulated interruption"
            assert bool(record.get("passive_verified"))==(fault in ("camera","hands"))
        for svc in ("camera","hands"):
            assert operations.count(svc)<=1
            if svc in operations:
                assert (base/(svc+".intent")).is_file()
                assert reject(lambda:rr.request_once(base,svc,snapshot["onboard"],{"events":[]},lambda:invoke(svc)))
        return operations


def post_boot_timing():
    # Two distinct archived runs, linked only to test a possible clean
    # follow-up window. No claim of recovery within the interrupted run.
    import hashlib
    base="s0-_h_9a3nc/"
    before=saved(base+"before")
    confirm=saved(base+"reboot-confirm-camera/summary")
    camera=saved(base+"reboot-after-camera/summary")
    hands=saved(base+"reboot-confirm-hands/summary")
    proof=saved(base+"reboot-hand-proof")
    interrupted=saved(base+"reboot-after-hands/summary")
    clean=saved("s0-7rkxuzdp/before")
    final=saved("s0-7rkxuzdp/after_vio/summary")
    for state,rel in [(interrupted,base+"reboot-after-hands"),(clean,"s0-7rkxuzdp")]:
        for filename,pin in state["files"].items():
            path=DATA/("chair3-preflight-"+rel)/filename
            assert hashlib.sha256(path.read_bytes()).hexdigest()==pin
    assert not rr.known_faults(interrupted) and rr.dep.can_settle(interrupted)
    assert rr.hand_timing_window(interrupted) and not rr.hand_timing_window(clean)
    assert interrupted["streams"]["left"]["dequeue"]["above_limit"]==1
    assert interrupted["streams"]["left"]["source"]["above_limit"]==0
    rr.prepare.same_generation(interrupted["onboard"],clean["onboard"])
    reject(lambda:rr.dep.verify_effect("hands",interrupted,hands["onboard"]))
    def replay(window):
        return simulate(before,confirm,camera,interrupted,final,hand_proof=proof,
                        confirm_hands=hands,settled=window)
    assert replay(clean)==["I","camera","M","hands","passive","vio"]
    reject(lambda:replay(interrupted))
    changed=deepcopy(clean);changed["onboard"]["service"]["MainPID"]="99999"
    reject(lambda:replay(changed))
    for issue in ("no_samples","invalid_channel_count","publisher_changed"):
        bad=deepcopy(interrupted);bad["streams"]["left"]["issues"]=[issue]
        assert not rr.hand_timing_window(bad)
    moved=deepcopy(interrupted);moved["activity"]["body"]["samples"]=8
    moved["decision"]=a4_gpu3.decision(moved)
    assert not rr.hand_timing_window(moved)
    print("PASS _h_9a3nc then 7rkxuzdp separate windows, simulated single service request, passive check, VIO next")


def check():
    post_boot_timing()
    before=saved("s0-4enbg_56/before")
    confirmed=saved("s0-4enbg_56/rediscovery/summary")
    hand=saved("wke8eier/summary")
    usable=saved("vtmruj8b/before")
    board=saved("2_za6e0r/after-left")["hands"]
    assert rr.known_faults(before)==rr.known_faults(confirmed)==("camera","hands")
    rr.compare(before,confirmed,"camera")
    assert rr.known_faults(hand)==("hands",) and not rr.known_faults(usable)
    rr.check_split(hand,board)
    for key,alter in [
        ("mode_detail",{"idle":False,"name":"ai"}),
        ("coverage",dict(issues=["incomplete"],overlap_s=5.)),
        ("errors",{"camera_geometry":"different_lens"}),
        ("gpu",dict(available=False)),
    ]:
        assert not rr.known_faults(dict(before,**{key:alter}))
    conflict=deepcopy(before);conflict["activity"]["arm"]["samples"]=1
    assert not rr.known_faults(conflict)
    for name in rr.d.COMMANDS[1:]:
        publisher=deepcopy(before)
        publisher["endpoints"][name].update(publishers=1,writers_seen=1)
        assert not rr.known_faults(publisher)
    missing=deepcopy(before)
    missing["endpoints"][rr.d.COMMANDS[0]].update(subscribers=0,readers_seen=0)
    assert not rr.known_faults(missing)
    drift=deepcopy(confirmed);drift["onboard"]["service"]["MainPID"]="9123456"
    reject(lambda:rr.compare(before,drift,"camera"))
    mismatch=deepcopy(board);mismatch["status_topics"]["left"]["samples"]=1
    reject(lambda:rr.check_split(hand,mismatch))
    mismatch=deepcopy(board);mismatch["status_topics"]["right"]["sources"]=2
    reject(lambda:rr.check_split(hand,mismatch))
    mismatch=deepcopy(board);mismatch["service_after"]["MainPID"]="9123456"
    reject(lambda:rr.check_split(hand,mismatch))
    # Synthetic intermediate states are explicitly confined to this test.
    def missing_vio(s):
        v=deepcopy(s);v["vio"]=deepcopy(before["vio"])
        v["onboard"]["vio_status"]=deepcopy(before["onboard"]["vio_status"])
        v["pairing"]=deepcopy(before["pairing"])
        v["decision"]=a4_gpu3.decision(v)
        return v
    args=(before,confirmed,missing_vio(hand),missing_vio(usable),usable)
    assert simulate(*args)==["I","camera","M","hands","vio"]
    dual=saved("s0-czwi9_hy/before")
    again=saved("s0-czwi9_hy/rediscovery/summary")
    proof=json.loads((ROOT/"data/validation/r1-upright-20261228-7VCYSAlC/sources/report.json").read_bytes())["hands_onboard"]
    assert rr.known_faults(dual)==rr.known_faults(again)==("camera","hands")
    rr.compare(dual,again,"camera")
    rr.check_split(again,proof)
    after=deepcopy(again)
    after["camera"]=deepcopy(usable["camera"]);after["optics"]=deepcopy(usable["optics"])
    del after["errors"]["camera_geometry"]
    after["decision"]=a4_gpu3.decision(after)
    assert rr.known_faults(after)==("hands",)
    assert simulate(dual,again,after,missing_vio(usable),usable,hand_proof=proof)==["I","camera","M","hands","vio"]
    for side in ("left","right"):
        for field,num in (("samples",0),("announced",2),("sources",0),("expected_type",0)):
            bad=deepcopy(proof)
            bad["status_topics"][side][field]=num
            reject(lambda:rr.check_split(again,bad))
    restored=deepcopy(again)
    restored["endpoints"][rr.d.COMMANDS[1]].update(subscribers=1,readers_seen=1)
    restored["decision"]=a4_gpu3.decision(restored)
    assert not rr.known_faults(restored)
    # The first missing component recovered during rediscovery.
    natural=(before,missing_vio(hand),missing_vio(hand),missing_vio(usable),usable)
    assert simulate(*natural)==["M","hands","vio"]
    assert simulate(before,missing_vio(usable),missing_vio(usable),missing_vio(usable),usable)==["vio"]
    for stop,expected in [("I",["I"]),("camera",["I","camera"]),("M",["I","camera","M"]),
                         ("hands",["I","camera","M","hands"])]:
        assert simulate(*args,fault=stop)==expected
    print("PASS archived boot, quiet ownership, unchanged hand generation, independent side validation and single attempt")
    print("Simulated approvals and service calls only. No device sessions.")
if __name__=="__main__":check()

