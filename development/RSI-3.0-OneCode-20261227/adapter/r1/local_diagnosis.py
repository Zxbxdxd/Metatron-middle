"""Local evidence review, no session or actuator capability.
Read completed R1 folders once, evaluate nominal geometry, retain summaries
under data/validation. No reference or actuator command is exported.
"""
from __future__ import annotations

import json
from pathlib import Path
import tempfile

from common import ROOT,inside,ensure,signature,np,acceptable
import binding
import posture
import receipt_report as rr
import ready_service as service
import standing_spread
import field_view


def read_sample(folder,filename):
    data=rr.load(folder,filename,True)
    s={k:np.asarray(v,float) if isinstance(v,list) else v for k,v in data.items()}
    for key,n in (("q",29),("dq",29),("velocity",3),("root",3),("imu",7),("rates",12),("fingers",12)):
        ensure(s[key].shape==(n,) and np.isfinite(s[key]).all(),"记录的传感器形状异常 "+key)
    ensure(type(s["seq"]) is int and s["seq"]>0 and type(s["mapped"]) is int and s["mapped"]>0 and
           abs(np.linalg.norm(s["imu"][:4])-1.)<.005 and np.all((s["fingers"]>=0)&(s["fingers"]<=1)),
           "记录的传感器读数异常")
    if filename!="takeover-sample.json":
        a=s["anchor"]
        ensure(a.shape==(5,4,4) and np.isfinite(a).all() and np.allclose(a[:,3],[0.,0.,0.,1.]) and
               np.allclose(a[:,:3,:3].transpose(0,2,1)@a[:,:3,:3],np.eye(3),atol=1.e-6,rtol=0.) and
               np.min(np.linalg.det(a[:,:3,:3]))>.9999,"五点参考格式异常")
    return s


def check_spread(bundle,s,*,tracked):
    p=service.new_robot(bundle,s)
    p.prepare()
    p.track_palms=tracked
    evidence=dict(estimated_geometry=posture.relative_to_anchor(p,s["anchor"]),
                  support=standing_spread.support_sample(p,p.controller.k),tracked=tracked)
    try:
        job=standing_spread.plan(p,s,assessment_log=lambda a:evidence.update(assessment=inside(a)))
        evidence.update(feasible=True,reference_sha256=job.public["reference_sha256"],
                        predicted_outward_mm=job.public["predicted_outward_mm"])
    except (ValueError,RuntimeError) as exc:
        evidence.update(feasible=False,issue=str(exc)[:320])
    return inside(evidence)


def check_frame(folder,bundle,program,*,tracked):
    frame=folder/"frame-1"
    s=read_sample(frame,"planning-input.json")
    sub=frame/"approach"
    sensor=rr.load(sub,"sensor.json",True)
    view=sensor["vision"]
    p=service.new_robot(bundle,s)
    service.attach_environment(p,s,sub,view,0)
    p.track_palms=tracked
    profiles=binding.normalize(program.document["stages"][1]["cells"][0]["code"])[1]
    cases=[]
    for number,profile in enumerate(profiles,1):
        try:
            result=field_view.preview_view(p,profile)
            a=result["assessment"]
            cases.append(dict(profile=number,feasible=acceptable(a),issues=a["issues"],
                min_visible_gap_mm=a.get("observed_hand_gap_mm"),clearance=a.get("terminal_envelope"),
                nominal_reference=result["sha256"],ticks=result["reference"].n+1))
        except (ValueError,RuntimeError) as exc:
            cases.append(dict(profile=number,feasible=False,issue=str(exc)[:260]))
    return inside(dict(exposure=s["seq"],id=view["frame_id"],tracked=tracked,candidates=cases))


def evaluate(folder,bundle,info,program):
    result=rr.analyze(folder)
    original=rr.load(folder,"receipt.json",True)
    ensure(result["scope"]=="onecode" and not result["preparation_only"] and
           original.get("program",{}).get("task_id")==info["task_id"],"请提供正式 R1 握椅试次")
    old=original["program"]
    ensure(old["tool_contract"]==info["tool_contract"] and old["control_family"]==info["control_family"],
           "历史工具契约不同")
    row=dict(schema="rsi3-offline-geometry/1",run=folder.name,receipt_sha256=signature(folder/"receipt.json"),
             saved_program=old["program_version"],selected_program=info["program_version"],
             same_package=old["package_sha256"]==info["package_sha256"],observed=result,
             device_access=False,new_exposures=0,physical_output=0,physical_acceptance=None)
    # Old preflight records before R1 may lack measured poses. Never fill
    # a missing sensor record from joint targets or another session.
    if not result.get("verified_files"):
        row["geometry_status"]="no_native_evidence"
        return row
    pin=set(result["verified_artifacts"])
    if "takeover-sample.json" in pin:
        s=read_sample(folder,"takeover-sample.json")
        ensure(s["S_ns"]==original["native"]["key_S_ns"] and s["S_ns"]<=s["mapped"]<=s["ready"],
               "起始读数时钟不符")
        row["start"]=posture.stance_geometry(service.new_robot(bundle,s))
    if (folder/"spread-input.json").exists():
        s=read_sample(folder,"spread-input.json")
        # 07c6in6t predates the expanded manifest. It is the historical
        # regression fixture and has an independent original file digest.
        if "spread-input.json" not in pin:
            ensure(folder.name==rr.PREFIX+"07c6in6t" and signature(folder/"spread-input.json")==
               "2b714d61355d47307c6813b79450f3f223825e6522c7ae116eb2290a17578f63","旧外展起点没有独立摘要")
        row["O"]=[check_spread(bundle,s,tracked=option) for option in (False,True)]
        expected=rr.load(folder,"spread-preview.json").get("reference_sha256")
        for item in row["O"]:
            if item.get("feasible") and expected:
                item["same_nominal_reference"]=expected==item["reference_sha256"]
    if "frame-1/planning-input.json" in pin:
        ensure({"frame-1/approach/sensor.json","frame-1/approach/camera.json"}<=pin,"首帧证据不完整")
        row["A"]=[check_frame(folder,bundle,program,tracked=option) for option in (False,True)]
    row["geometry_status"]="evaluated" if any(k in row for k in ("start","O","A")) else "no_verified_start"
    ensure(signature(folder/"receipt.json")==row["receipt_sha256"] and rr.analyze(folder)==result,
           "复算中试次证据发生变化")
    return inside(row)


def run(key,bundle,info,program):
    folder=rr.locate(key)
    out=Path(tempfile.mkdtemp(dir=ROOT/"data/validation",prefix="r1-diagnosis-"))
    try:
        result=evaluate(folder,bundle,info,program)
        for line in rr.explain(result["observed"]):print(line)
        if not result["same_package"]:print("程序包与原试次不同，以下仅供新版本比较。")
        if result["geometry_status"]=="no_verified_start":
            print("该轮没有可完整复算的起始测量，保留已有回执。")
        if "O" in result:
            offset=result["O"][0]["estimated_geometry"]["estimated_ankle_xy_mm"]
            print("O 前两踝与 S 初始参考的水平差（毫米）",np.round(offset,1))
        for section in ("O","A"):
            for item in result.get(section,[]):
                option="末段跟踪" if item["tracked"] else "原始参考"
                if section=="O":
                    print("O",option,"预演可行",item["feasible"],"原始路径一致",item.get("same_nominal_reference"),
                          item.get("issue",""))
                else:
                    print("A",option,"同一帧预演",[(v["profile"],v["feasible"],
                         v.get("issues",v.get("issue"))) for v in item["candidates"]])
        print("仅复算保存的输入，没有连接设备、取帧或执行任何动作。")
    except (Exception,KeyboardInterrupt) as err:
        result=dict(run=folder.name,failed=True,fault=str(err)[:320],physical_acceptance=None)
        raise
    finally:
        path=out/"diagnosis.json"
        path.write_text(json.dumps(result,allow_nan=False,indent=2,ensure_ascii=False)+"\n")
        print("本机复算",path)
    return 0

