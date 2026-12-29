"""Offline-only v2 regression. Execute the pinned public cell, never an arbitrary incoming file."""
import sys
from checks import verify as original
sys.addaudithook(original.offline)

import argparse
import math
import json
from pathlib import Path
from zipfile import BadZipFile
import numpy as np

from bridge3.contracts import CHAIR, Contract, digest, read
from bridge3.ports import Recording
from bridge3.session import Session
from checks.history import frames
from checks.runner import execute
from bundle import ARCHIVE, REFERENCE, CLOSED, PROGRAM, TOOL, bundle, compare, require, sha

RECEIPT=ARCHIVE/"job/receipt"
EXPECTED=("observe","change_stance","observe","preview_bimanual","move_bimanual")
FAULTS=("refuse_stance","unsynced_stance","refuse_grip","stale_grip","other_owner","lost_grip_ack")


def load_case():
    require(sha((RECEIPT/"closed.json").read_bytes())==CLOSED,"c0006 closure")
    closed=read(RECEIPT/"closed.json")
    for name,pin in closed["files"].items():
        f=RECEIPT/name
        require(f.resolve()==f and RECEIPT in f.parents and sha(f.read_bytes())==pin,"changed evidence "+name)
    c=Contract(CHAIR,public_run=ARCHIVE)
    require(c.program.version==PROGRAM and c.spec.tool_contract==TOOL,"version mismatch")
    rows=read(RECEIPT/"tools.json")
    images=frames(RECEIPT,c.spec.name,rows)
    require(tuple(r["skill"] for r in rows[:5])==EXPECTED and rows[5]["skill"]=="push_bimanual","archive branch")
    require(len(images)>=2 and images[0]["id"]!=images[1]["id"], "separate exposures")
    return c,rows[:5],{x["id"]:x["frame_s"] for x in images[:2]}


def replay(case, fault=None):
    c,rows,captures=case
    require(fault in (None,*FAULTS),"unknown test")
    requested=[]
    # The port has exactly five recorded replies. There is no push, release or extra image to replay.
    port=Recording(c.spec,rows,rgb_frames=captures,ack_limit=4 if fault=="lost_grip_ack" else None)
    def check(scope):
        if type(s.port) is not Recording or s.scenario["robot_output"] is not False:
            return None
        tool=scope["tool"]
        requested.append(tool)
        seq=scope["sequence"]
        if (seq,tool) not in ((2,"change_stance"),(5,"move_bimanual")):
            return None
        if (scope["session"]!=s.session or scope["program"]!=PROGRAM or scope["task"]!=c.spec.task or
                scope["contract"]!=TOOL or scope["phase"]!="free" or scope["action_epoch"]!=int(seq==5) or
                scope["request"]!=digest(rows[seq-1]["args"]) or port.index!=seq-1 or
                scope["frame"]!=rows[0 if seq==2 else 2]["output"]["observation"]["vision"]["frame_id"]):
            return None
        if seq==2:
            if requested!=["change_stance"] or scope["plan"] or fault=="refuse_stance":
                return None
            if fault=="unsynced_stance":
                s.ready.synchronized=False
        else:
            if (requested!=["change_stance","move_bimanual"] or not scope["plan"]
                    or scope["plan"]!=s.journal[3]["prepared"] or scope["plan"]["sequence"]!=4
                    or scope["plan"]["argument"]!=rows[4]["args"]["plan_id"] or fault=="refuse_grip"):
                return None
            if fault=="stale_grip":
                s.ready.fresh=False
            if fault=="other_owner":
                s.ready.exclusive=False
        return digest(scope)
    s=Session(c,port,confirm=check)
    host=execute(c,s)
    original.validate_journal(s.journal)
    require(all(not e["physical_commands"] and not e["device_connected"] for e in s.journal),"physical side effect")
    count=port.index
    require(count<=5 and [e["tool"] for e in s.journal if e["called"]]==list(EXPECTED[:count]),
            "unexpected service entry")
    require(all(digest(v)==digest(dict(skill=r["skill"],args=r["args"])) for v,r in zip(port.requests,rows)),
            "recorded requests differ")
    end=s.journal[-1]
    brief=dict(tool=end["tool"], status=end["kind"],reason=end["reason"],dispatch=end["dispatch"],
               entries=count,host=host["status"],host_failure=host["host_failure"],outcome=host["cell_outcome"],
               recorded_exposures=host["exposures"],physical_commands=0)
    if fault is not None:
        expected=1 if fault in FAULTS[:2] else 5 if fault=="lost_grip_ack" else 4
        require(count==expected and end["tool"]==("change_stance" if expected==1 else "move_bimanual")
                and end["dispatch"]==("unknown" if expected==5 else "none")
                and host["status"]=="failed" and not host["fixture_task"].get("success"),"fault outcome "+fault)
        for name,args in (("move_bimanual",rows[-1]["args"]),("observe",dict(mode="capture"))):
            s.call(name,**args)
            require(not s.journal[-1]["called"] and s.journal[-1]["kind"]=="locked"
                    and port.index==count, "scope reopened after fault")
        return brief
    require(count==5 and len(s.journal)==6 and host["exposures"]==2 and
            requested==["change_stance","move_bimanual","push_bimanual"] and not end["called"] and
            end["tool"]=="push_bimanual" and end["confirmed"] is False and end["dispatch"]=="none"
            and end["reason"]=="confirmation_missing_or_expired" and s.route.phase=="grip" and
            host["host_failure"]=="cell_postcondition" and host["cell_outcome"]["phase"]=="push"
            and host["status"]=="failed" and not host["fixture_task"].get("success"),"unexpected end")
    first,stance,second,preview,grip=s.journal[:5]
    require([e["action_epoch_after"] for e in s.journal[:5]]==[0,1,1,1,2] and
            all(e["capture"]=="recorded" for e in (first,second)) and
            stance["confirmed"] and grip["confirmed"] and grip["consumed"]==preview["prepared"] and
            grip["request"]==dict(plan_id=preview["reply"]["plan_id"]),"action binding")
    require(all(digest(e["raw"])==digest(r["output"]) for e,r in zip(s.journal[:5],rows)), "response drift")
    movement=stance["reply"]
    robot=movement["observation"]["robot"]
    speed=max(map(abs,robot["dq_rad_s"]))
    require(movement["vision_stale"] and movement["observation"]["vision"]["stale"] and
            movement["held"]==[] and movement["settled_s"]>0 and len(robot["dq_rad_s"])==29
            and speed<=.2 and robot["base_T"][2][2]>math.cos(math.radians(20.)),"recorded settle check")
    v1,v2=[e["reply"]["observation"]["vision"] for e in (first,second)]
    require(v1["frame_id"]!=v2["frame_id"]==preview["request"]["observation_id"]==
            preview["reply"]["observation_id"]==grip["binding"]["frame"] and
            v2["frame_time_s"]>v1["frame_time_s"] and not v2["stale"] and v2["registered"], "frame reuse")
    a=preview["reply"]["assessment"]
    require(a["feasible"] and not a["issues"] and min(a["com_margin_mm"],a["capture_margin_mm"])>0 and
            0<=a["max_tilt_deg"]<20, "recorded preview")
    result=grip["reply"]
    require(result["observation"]["robot"]["control_phase"]=="grip" and result["tracking"]["available"],
            "recorded grip reply")
    return dict(boundary=brief,stance=dict(request=stance["request"],actual_xy_m=movement["actual_xy_m"],
                actual_yaw_rad=movement["actual_yaw_rad"],settled_s=movement["settled_s"],max_abs_dq=speed),
                distinct_frames=[v["frame_id"] for v in (v1,v2)],calibration_qualified=v2["calibration_qualified"],
                preview={k:a[k] for k in ("max_tilt_deg","capture_margin_mm","com_margin_mm","feasible")},
                plan_consumed_once=grip["request"]["plan_id"],recorded_tracking=result["tracking"],
                entries=[dict(sequence=e["sequence"],tool=e["tool"],request=e["request_digest"],
                              recorded_reply=e["worker_digest"],after=e["action_epoch_after"],
                              confirmed_in_fixture=e["confirmed"],native_ack=e["native_ack"])
                         for e in s.journal[:5]])


def independently_review():
    """Independent archive read. Never give loads, later positions or labels to OneCode."""
    with np.load(RECEIPT/"trajectory.npz",allow_pickle=False) as z:
        phases,loads,opposed=z["phases"],z["loads"],z["opposed"]
    meta=read(RECEIPT/"minimal.json")
    require(meta["actor_hz"]==50 and meta["plant_step_ms"]==2.5 and meta["simulation_only"] is True
            and meta["fingers"]=="Revo2" and meta["owner"]=="Metatron" and
            meta["committed"]==len(phases) and loads.shape==(len(phases)*8,2) and
            opposed.shape==loads.shape and np.isfinite(loads).all(),"rate or axes")
    times=[]
    for i,label in enumerate(phases):
        if i==0 or phases[i-1]!=label:
            times.append((i,str(label)))
        if label=="push":
            break
    labels=[x[1] for x in times]
    require(labels==["initialize","compute/observe","compute/depth_clearance","change_stance","stance_settle",
            "compute/observe","compute/depth_clearance","compute/generate","compute/preview","compute/plan",
            "raise","over","lower","grip","secure","push"],"unexpected phases")
    parts=[]
    for (start,name),(stop,_) in zip(times,times[1:]):
        s=slice(8*start,8*stop)
        f=loads[s]
        parts.append(dict(phase=name,first_tick=start,stop_tick_exclusive=stop,first_s=start/50,end_s=stop/50,
                          motor_rows=len(f),both_loaded=int((f>.03).all(axis=1).sum()),
                          minimum_sum_n=float(f.sum(axis=1).min()),minimum_n=f.min(axis=0).tolist(),
                          both_opposed=int(opposed[s].all(axis=1).sum())))
    begin=times[4][0]
    end=times[-1][0]
    report=read(RECEIPT/"grip-audit.json")
    require(report["accepted"] and all(report["gates"].values()) and
            parts[-1]["both_opposed"]==parts[-1]["motor_rows"]==report["both"]==report["samples"] and
            parts[3]["minimum_sum_n"]>.03 and all(s["both_loaded"]==s["motor_rows"] for s in parts[4:]) and
            np.allclose(loads[8*begin:8*end].min(axis=0),report["minimum_foot_N"],rtol=0,atol=1e-8),
            "recorded support or opposition evidence changed")
    return dict(source="sealed simulation only",before_push_tick=end,stop_t_exclusive_s=end/50,
                motor_rows_examined=end*8,phases=parts,post_stance_both_loaded_rows=(end-begin)*8,
                independent_grip_audit=report["accepted"],real_support=None,real_grip=None)


def check_comparison():
    ref=bundle(REFERENCE)
    require(compare(bundle(REFERENCE.parent/"OneCode-chair-c0006.zip"))==compare(ref),"snapshot ZIP")
    require(compare(bundle(REFERENCE/"onecode.json"))["match_supplied_fields"], "JSON")
    require(not compare(bundle(REFERENCE/"chair_push.py"))["full_program_compared"], "partial input")
    for key in ref:
        bad=ref.copy()
        if key=="onecode.json":
            doc=json.loads(bad[key])
            doc["dependencies"]["controller"]="changed"
            bad[key]=json.dumps(doc).encode()
        elif key=="tools.json":
            bad[key]=b"{}"
        else:
            bad[key]+=b"\n"
        require(not compare(bad)["match_supplied_fields"], "missed mismatch "+key)
    return ["directory_zip_equivalent","json","source_only","controller_change","tool_change","cell_change"]


def main():
    parser=argparse.ArgumentParser(prog="prepare.sh",description="3.0 推椅前半段离线对照，不接入现场",
                                   allow_abbrev=False)
    parser.add_argument("source",nargs="?",type=Path,help="可选，待比对的 OneCode 目录、ZIP、JSON 或任务 cell")
    args=parser.parse_args()
    comparison=compare(bundle(args.source or REFERENCE))
    if not comparison["match_supplied_fields"] or not comparison["full_program_compared"]:
        print(json.dumps(dict(comparison=comparison,replay_started=False,hardware_ready=False),
                         ensure_ascii=False,indent=2,sort_keys=True))
        print("收到的程序与参考版本存在差异或缺少完整 v2 文档。已保留差异，未代用旧版。",file=sys.stderr)
        return 3
    case=load_case()
    exact=replay(case)
    faults={name:replay(case,name) for name in FAULTS}
    sim=independently_review()
    require(abs(exact["stance"]["settled_s"]-sim["phases"][4]["motor_rows"]*.0025)<1e-9 and
            abs(case[1][4]["end_s"]-sim["stop_t_exclusive_s"])<1e-8,"timeline mismatch")
    result=dict(schema="chair3-approach-grip-offline/1", reference_run=ARCHIVE.name,closed=CLOSED,
                comparison=comparison,fixture_only=True,offline_prefix_matches=True,unchanged_program=exact,
                simulation=sim,negative_replays=faults,package_checks=check_comparison(),
                hardware_ready=False,control_acquired=False,physical_commands=0,new_exposures=0,
                physical_success=None,field_handover_verified=False)
    require(not original.BLOCKED,"unexpected I/O in offline checks")
    print(json.dumps(result,ensure_ascii=False,sort_keys=True,allow_nan=False,indent=2))
    print("已核对封存仿真前五次调用。推行零派发，整程后置条件仍失败。未接入真机。",file=sys.stderr)
    return 0


if __name__=="__main__":
    try:
        sys.exit(main())
    except (ValueError,TypeError,AttributeError,KeyError,IndexError,OSError,BadZipFile) as exc:
        print("离线检查未通过",type(exc).__name__,str(exc)[:140],file=sys.stderr)
        sys.exit(2)
