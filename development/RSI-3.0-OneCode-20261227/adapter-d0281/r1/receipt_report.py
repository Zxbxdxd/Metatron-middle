"""Read the local R1 evidence only. No hardware, DDS, SSH, mode or control imports."""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import re
import struct
import sys

ROOT=Path(__file__).resolve().parents[4]/"data/hardware"
PREFIX="chair3-preflight-s0-"
WIRE=struct.Struct("<13q87d87f4x7d")
STEP=struct.Struct("<6q")
ACTIONS={8:("O","外展"),1:("A","抬手"),7:("P","收臂"),2:("W","换站"),3:("G","握椅")}
CHANNELS={1:"策略",2:"保持",3:"阻尼"}


def load(folder,name,required=False):
    path=folder/name
    if not path.is_file() and not required:return {}
    if path.is_symlink() or not path.is_file() or path.stat().st_size>8*1024*1024:
        raise ValueError("回执文件不可用 "+name)
    result=json.loads(path.read_bytes())
    if not isinstance(result,dict):raise ValueError("回执格式错误 "+name)
    return result


def sessions():
    items=[]
    for path in ROOT.glob(PREFIX+"*/receipt.json"):
        if path.parent.is_symlink() or path.is_symlink():continue
        try:r=load(path.parent,path.name,True)
        except (OSError,ValueError):continue
        if r.get("scope")=="onecode" and not r.get("preparation_only") and (r.get("controller_mode")=="R1-direct-pose"
            or (r.get("program") or {}).get("control_family")=="R1 / FK11 / R1"):
            items.append((path.stat().st_mtime_ns,r.get("started_ns",0),path.parent))
    if not items:raise ValueError("没有已结束的 R1 握椅记录")
    return [item[-1] for item in sorted(items,reverse=True)]

def locate(key):
    if key=="latest":return sessions()[0]
    name=key.removeprefix(PREFIX)
    if not re.fullmatch("[a-z0-9_]{8}",name):raise ValueError("请提供终端显示的八位记录后缀")
    p=ROOT/(PREFIX+name)
    if not p.is_dir() or p.resolve()!=p:raise ValueError("找不到该次运行")
    return p


def digest(path):
    if path.is_symlink() or not path.is_file():raise ValueError("路径异常 "+path.name)
    sha=hashlib.sha256()
    with path.open("rb") as f:
        for data in iter(lambda:f.read(1<<20),b""):
            sha.update(data)
    return sha.hexdigest()


def read_rows(folder,name,fmt):
    p=folder/name
    if p.is_symlink() or not p.is_file() or p.stat().st_size%fmt.size:
        raise ValueError("回执长度异常 "+name)
    with p.open("rb") as f:
        while raw:=f.read(fmt.size):
            yield fmt.unpack(raw)


def percentiles(values):
    if not values:return None
    xs=sorted(values)
    return {p:round(xs[math.ceil(len(xs)*q)-1]*1e-6,6)
            for p,q in (("p50_ms",.50),("p99_ms",.99),("max_ms",1.))}


def delivery(folder,r):
    n=r["native"]
    audit=load(folder,"return-audit.json",True)
    if not {"writes.bin","policy.bin","native.json"}.issubset(audit["files"]):
        raise ValueError("缺少原生文件摘要")
    for fn,pin in audit["files"].items():
        if ((fn!="open-hands.intent" and not re.fullmatch(r"(?:frame-[123]/(?:approach/)?|unissued-O(?:-[0-9]+)?/|unoffered-O-[0-9]+/)?[\w-]+\.(bin|json|csv)",fn)) or
            (folder/fn).resolve()!=folder/fn or digest(folder/fn)!=pin):
            raise ValueError("摘要不一致 "+fn)
    if r.get("audit") is not None and r["audit"]!=audit:
        raise ValueError("写入审计记录不一致")
    if n!=load(folder,"native.json",True):raise ValueError("原生回执不一致")
    summary=load(folder,"submission.json")
    tail=audit.get("unknown_tail")
    delays=[]
    before_o=None
    shoulder=None
    count=0
    job=load(folder,"task.json")
    if audit.get("r1_execution") is not None and audit["r1_execution"]!=job:
        raise ValueError("任务记录与写入审计不符")
    if audit.get("finger_delivery")!=r.get("finger_delivery"):
        raise ValueError("双手记录与写入审计不符")
    if r.get("full_grip") and r.get("grip_execution") is not None:
        if ("grip-execution.json" not in audit["files"] or
                load(folder,"grip-execution.json",True)!=r["grip_execution"]):
            raise ValueError("握椅执行证据不一致")
    keys=job.get("motion_keys_ns",[])
    pressed=keys[8] if len(keys)>8 else 0
    completed=job.get("spread_done",False)
    history=list(read_rows(folder,"progress.bin",STEP)) if job else []
    by_kind={kind:[] for kind in ACTIONS}
    for kind,token,index,basis,seq,at in history:
        if (kind not in by_kind or index!=len(by_kind[kind]) or job["nonces"][kind]!=token
                or not 0<keys[kind]<at or not 0<basis<=seq):raise ValueError("任务提交顺序异常")
        by_kind[kind].append((at,basis,seq))
    if sum(job.get("counts",[]))!=len(history):raise ValueError("任务计数不一致")
    end_o=by_kind[8][-1][0] if completed and by_kind[8] else n.get("end_ns",0)
    timeline={at:(b,seq) for rows in by_kind.values() for at,b,seq in rows}
    if len(timeline)!=len(history):raise ValueError("重复的提交时间戳")
    for entry in read_rows(folder,"writes.bin",WIRE):
        kind,proposal,seq,_,_,mapped,ready,left,right,pose,t0,t1,ok=entry[:13]
        count+=1
        if kind==1 and t1 in timeline and timeline.pop(t1)!=(proposal,seq):
            raise ValueError("原生提交与动作进度不一致")
        if ok and kind in (1,2):delays.append(t1-t0)
        if pressed and kind in (1,2) and mapped<=end_o:
            angles=(entry[29],entry[36])
            if mapped<=pressed:
                before_o=angles
            elif before_o:
                delta=[math.degrees(q-h) for q,h in zip(angles,before_o)]
                if shoulder is None:shoulder={"absolute_peak_deg":[0.,0.],"observations":0}
                shoulder["observations"]+=1
                shoulder["last_delta_deg"]=delta
                shoulder["absolute_peak_deg"]=[max(v,abs(x)) for v,x in zip(shoulder["absolute_peak_deg"],delta)]
    if timeline or count!=n["body_attempts"]+n["damping_attempts"]:
        raise ValueError("写入数量或任务前缀不一致")
    if bool(tail)!=bool(n.get("unknown")):raise ValueError("末笔状态不一致")
    event=None
    if tail:
        if tail["row"]!=count or tail["feedback_seq"]!=seq or tail["kind"]!=kind or tail["committed"] or (
                tail["begin_ns"]!=t0 or tail["end_ns"]!=t1):
            raise ValueError("末笔原始记录不一致")
        event=dict(row=count,kind=kind,label=CHANNELS[kind],seq=seq,verified_prefix=audit["verified_prefix"],
                   delivery_unknown=True,returned=bool(ok),committed=False,
                   elapsed_ms=(t1-t0)/1e6 if ok else None,feedback_age_ms=(t0-mapped)/1e6)
        if kind in (1,2) and summary.get("last_submission_return")==t1 and summary.get("last_submission_begin",0)>=t0:
            beg=summary["last_submission_begin"]
            event.update(checked_to_return_ms=(t1-beg)/1e6 if ok else None,
                         initial_room_ms=summary["last_begin_slack_ns"]/1e6,
                         overrun_ms=(t1-beg-summary["last_begin_slack_ns"])/1e6 if ok else None)
        path=folder/"feedback-tail.csv"
        if path.is_file() and not path.is_symlink():
            with path.open() as f:rows=list(csv.DictReader(f))
            prev=[v for v in rows if int(v["body_rx_ns"])<=t0]
            nxt=[v for v in rows if int(v["body_rx_ns"])>t0]
            if prev and nxt:
                a,b=prev[-1],nxt[0]
                if int(b["seq"])==int(a["seq"])+1:
                    event.update(rx_gap_ms=(int(b["body_rx_ns"])-int(a["body_rx_ns"]))/1e6,
                                 source_gap_ms=(int(b["body_ns"])-int(a["body_ns"]))/1e6)
    phases=[]
    for k,(key,name) in ACTIONS.items():
        if k>=len(keys):continue
        p=load(folder,f"offer-{k}.json")
        total=len(by_kind[k])
        if total!=job["counts"][k]:raise ValueError("分段提交数量不一致")
        if not (keys[k] or p):continue
        if keys[k] and (p.get("token")!=job["nonces"][k] or total>p["count"]):
            raise ValueError("确认范围与动作记录不一致")
        state="no_key" if not keys[k] else "confirmed"
        if total:
            state="prefix" if k in (8,1,7) and total<=36 else "partial"
            if total==p["count"]:state="submitted"
        seen=(r.get("motion_readbacks") or {}).get(str(k))
        if seen and (seen["kind"]!=k or seen["token"]!=p.get("token") or
                     not 0<=seen["count"]<=total or seen["planned"]!=p.get("count") or
                     (seen["count"] and by_kind[k][seen["count"]-1][0]!=seen["last_submit_ns"])):
            raise ValueError("动作回读与提交不符")
        phases.append(dict(key=key,action=name,requested=bool(keys[k]),count=total,
                           readbacks=seen["count"] if seen else None,
                           key_after_S_s=(keys[k]-n["key_S_ns"])/1.e9 if keys[k] else None,
                           first_commit_s=(by_kind[k][0][0]-keys[k])/1.e9 if total else None,
                           planned=p.get("count"),stage=state,
                           last_commit_s=(by_kind[k][-1][0]-keys[k])/1.e9 if total else None))
    obs=load(folder,"writer-time.json")
    if obs and obs.get("calls")!=n["body_attempts"]:raise ValueError("写入计时与原生记录不一致")
    return dict(verified_files=True,delivery_unknown=event,phases=phases,
                owner_timing=(load(folder,"owner-timing.json",True)
                              if "owner-timing.json" in audit["files"] else None),
                startup_open={k:v for k,v in job.get("startup_open",{}).items() if k not in ("trace","observation")},
                prompt_times=job.get("motion_prompts_ns"),key_deadlines=job.get("motion_deadlines_ns"),
                angle_fault=job.get("angle_fault"),
                retired_spread=bool(job.get("retired_spread")),retired_delta=job.get("retired_delta"),
                raise_wait=job.get("raise_wait"),raise_load_rechecks=r.get("raise_load_rechecks",0),
                lift_start=job.get("lift_start"),view_start_version=r.get("view_start_version"),
                last_raise_recheck=r.get("last_raise_recheck"),
                retired_count=len(job.get("withdrawn_tokens",[])) or int(bool(job.get("retired_spread"))),
                before_offer_changes=len(r.get("unoffered_spreads",[])),
                rejection_delta=job.get("rejection_delta"),prestart=summary.get("prestart"),
                standby_seconds=n.get("waited_ns",0)/1e9,
                first_requested_ns=summary.get("first_request_ns"),first_produced_ns=summary.get("first_produced_ns"),
                first_received_ns=summary.get("first_received_ns"),
                write_time=percentiles(delays),timing=obs.get("last"),
                deferred=obs.get("hold_schedule"),input_schedule=obs.get("input_schedule"),spread_measured=shoulder,
                measured_peak_deg=n.get("peak_tilt_deg"),
                captures_ns=job.get("capture_keys_ns"),start_ns=n.get("key_S_ns"),finger_writes=n.get("finger_writes"),
                tracking=job.get("track_palms",False),stance_guard=job.get("fixed_support"),
                native_rejection=job.get("rejection",0),feedback_review=job.get("reviewed_terminal"),
                accepted=n.get("accepted"),history=n.get("history_commits"),holds=n.get("hold_packets"),
                damping=n.get("damping_returned"),exit_key=bool(n.get("key_X_ns")),
                start_key=bool(n.get("key_S_ns")),freeze_key=bool(n.get("key_H_ns")),
                verified_artifacts=sorted(audit["files"]),
                active_s=(n["end_ns"]-n["key_S_ns"])/1.e9 if n.get("key_S_ns") else None,
                stop_after_O_s=(n["end_ns"]-pressed)/1.e9 if pressed else None)


def analyze(folder):
    r=load(folder,"receipt.json",True)
    if r.get("scope") not in ("onecode","onecode-standby"):
        raise ValueError("请选择 R1 握椅记录")
    n=r.get("native") or {}
    decision=(r.get("onecode") or {})
    result=dict(schema="rsi3-session-report/1",run=folder.name,scope=r["scope"],exit=r.get("exit"),
        runtime_sha256=(r.get("binding") or {}).get("source"),requested_route=r.get("requested_route"),
        s_wait=r.get("waiting_for_s"),last_lift_comparison=r.get("last_lift_comparison"),
        preparation_only=r.get("preparation_only",False),preparation_completed=r.get("preparation_completed",False),
        to_view=r.get("to_view",False),view_scope_complete=r.get("view_scope_complete",False),
        full_grip=r.get("full_grip",False),fixed_stance=r.get("fixed_stance",False),
        spread_requested=r.get("spread_requested"),grip_execution=r.get("grip_execution"),
        landing=r.get("landing"),grip_preview=r.get("grip_preview"),
        standing_input=r.get("standing_input"),
        reason=n.get("reason") or r.get("fault"),tool_error=r.get("tool_error"),
        startup_ms=r.get("startup_ms"),projection=r.get("after_raise_projection"),
        after_S_geometry=r.get("after_S_geometry"),before_O_geometry=r.get("before_O_geometry"),
        views=r.get("views",[]),stance_wait=r.get("stance_wait"),
        sole_review=(r.get("lift_plans") or [{}])[-1].get("sole_review"),
        walk_result=r.get("walk_result"),walk_load=r.get("walk_load"),
        grip_tracking=r.get("grip_tracking"),finger_delivery=r.get("finger_delivery"),
        after_walk_projection=r.get("after_walk_projection"),
        dependencies_ok=r.get("dependencies_ok"),package=(r.get("program") or {}).get("program_version"),
        task=decision.get("outcome") or decision.get("blocked"),tools=decision.get("tools",[]),
        captures=r.get("captures",0),capture_attempts=r.get("capture_attempts",0),
        handover_required_at_close=r.get("handover_review_required",False),
        pending_confirmation=(folder/"next-start-review.json").is_file(),physical_acceptance=r.get("physical_acceptance"),
        spread_result=r.get("spread_result"),raise_result=load(folder,"view-audit.json").get("assessment"))
    if n:
        if n.get("mode")!="R1-FK11":raise ValueError("记录来自另一套宿主")
        result.update(delivery(folder,r))
    result["progress"]=progress(result)
    return result

def progress(data):
    """Keep program calls, native submissions, returned measurements and success distinct."""
    phases={p["key"]:p for p in data.get("phases",())}
    prompts=data.get("prompt_times") or []
    lift=phases.get("A",{})
    calls=data.get("tools") or []
    second=next((x for x in (data.get("views") or []) if x.get("frame")==2),{})
    issued=lift.get("count",0)
    planned=lift.get("planned",0)
    segment=None
    if issued and planned>216:
        if issued==planned:segment="已提交末笔"
        elif issued<=36:segment="起点保持"
        elif issued<=planned-180:segment="抬升段"
        elif issued<=planned-100:segment="末段调整"
        else:segment="终点保持"
    stop=next((m.get("reason") for m in (data.get("stance_guard") or []) if m.get("reason")),None)
    return dict(lift_segment=segment,stance_stop=stop,
                standing=bool(data.get("accepted")),first_view=data.get("captures",0)>0,
                lift_request="move_bimanual" in calls,lift_prompt=len(prompts)>1 and bool(prompts[1]),
                lift_key=bool(lift.get("requested")),lift_submitted=lift.get("count",0),
                lift_planned=lift.get("planned"),lift_readbacks=lift.get("readbacks"),
                lift_complete=bool(lift.get("planned") and lift["count"]==lift["planned"]==lift["readbacks"]),
                second_view=bool(second),registered=second.get("registered") is True,
                walk_submitted=phases.get("W",{}).get("count",0),
                grip_submitted=phases.get("G",{}).get("count",0),
                grip_verified=data.get("physical_acceptance") is True)

def headline(data):
    text=confirmed_progress(data)
    unknown=data.get("delivery_unknown")
    if unknown:
        text+=f'。第 {unknown["row"]} 笔{unknown["label"]}写入送达未知，仅计已确认前缀'
    if (data.get("finger_delivery") or {}).get("incomplete_pair"):
        text+="。双手写入不完整，未确认握稳"
    return text

def confirmed_progress(data):
    x=data["progress"]
    if not data.get("verified_files"):return "准备阶段，未取得原生提交证据"
    if data.get("reason")=="prestart_task_channel_closed" and not data.get("start_key"):
        return "S 前任务通道关闭，未接管" + ("，上层等候超时" if data.get("tool_error")=="TimeoutError" else "")
    if not x["standing"]:return "未取得站立策略提交"
    text=["已接管"]
    if x["first_view"]:
        text.append("首帧已取" if data.get("views") else "首帧已取，观测未返回")
    if x["lift_submitted"]:
        seen=x["lift_readbacks"]
        text.append(f'A 提交 {x["lift_submitted"]}/{x["lift_planned"]}，回读 {seen if seen is not None else "未知"}')
        if x["lift_segment"] and not x["lift_complete"]:text.append(x["lift_segment"])
        if x["stance_stop"]:
            text.append({"planted_ankle_shift":"脚位保护","planted_time_unpaired":"脚位缺同刻反馈",
                         "planted_shift_unconfirmed":"脚位复核未完成"}.get(x["stance_stop"],x["stance_stop"]))
    elif x["lift_key"]:text.append("A 已确认，提交 0")
    elif x["lift_prompt"]:text.append("已提示 A，提交 0")
    elif x["lift_request"]:text.append("原包已请求 A，未提示，提交 0")
    elif x["first_view"]:
        if (data.get("stance_wait") or {}).get("settled") is False:
            text.append("A 预演支撑余量不足，复核未通过")
        text.append("原包未请求 A")
    if x["second_view"]:text.append("第二帧已注册" if x["registered"] else "第二帧未完成注册")
    phases={p["key"]:p for p in data.get("phases",())}
    for key in ("P","W","G"):
        if key=="G":
            third=next((v for v in data.get("views",[]) if v.get("frame")==3),None)
            if third:text.append("第三帧已注册" if third.get("registered") else "第三帧未完成注册")
        if key not in phases:continue
        p=phases[key]
        seen=p.get("readbacks")
        text.append(f'{key} 提交 {p["count"]}/{p["planned"]}，回读 {seen if seen is not None else "未知"}')
    return " → ".join(text)

def recent(limit):
    if not 1<=limit<=100:raise ValueError("回执数量应为 1 到 100")
    rows=[]
    for folder in sessions()[:limit]:
        d=analyze(folder)
        result=d.get("task")
        failure=result.get("reason") if isinstance(result,dict) else result
        scope=("完整" if d["full_grip"] else "入镜" if d["to_view"] else
               {"full_grip":"完整申请","to_view":"入镜申请"}.get(d["requested_route"],"未标明"))
        rows.append(dict(run=folder.name,scope=scope,runtime=d["runtime_sha256"],program=d["package"],
                         progress=d["progress"],headline=headline(d),stop=d["reason"],
                         task=failure,review=d["pending_confirmation"]))
    totals={k:sum(bool(x["progress"][k]) for x in rows) for k in
            ("standing","first_view","lift_request","lift_prompt","lift_submitted","lift_complete",
             "second_view","registered","walk_submitted","grip_submitted","grip_verified")}
    groups={}
    for row in rows:
        group=groups.setdefault((row["runtime"],row["program"],row["scope"]),dict(
            runtime=row["runtime"],program=row["program"],scope=row["scope"],runs=[],totals=dict.fromkeys(totals,0)))
        group["runs"].append(row["run"])
        for key in totals:group["totals"][key]+=int(bool(row["progress"][key]))
    return dict(runs=rows,totals=totals,groups=list(groups.values()))


def explain(data):
    lines=[f'{data["run"]}   原生结果 {data["reason"] or "未启动"}   取景 {data["captures"]} 次']
    if data.get("preparation_only"):
        lines.append("仅准备依赖，已通过。" if data["preparation_completed"] else "依赖准备未完成。")
        return lines
    if data["scope"]=="onecode" and "progress" in data:
        lines.append("实机进度  "+headline(data))
        if data.get("start_key") and data.get("captures_ns"):
            keys=data["captures_ns"]
            lines.append("现场 V 有效按键  "+("、".join(f'V{i+1} 在 S 后 {(t-data["start_ns"])/1e9:.2f} 秒'
                         for i,t in enumerate(keys) if t) or "无"))
        if data.get("task") and data.get("last_lift_comparison") and "view_start_context_changed" in str(data["task"]):
            a=data["last_lift_comparison"]
            lines.append(f'首帧至预演起姿的基座位置变化 {math.hypot(*a["base_delta_mm"]):.1f} mm，'
                         f'指轴最大变化 {a["max_digit_delta"]:.3f}，同帧 {a["same_frame"]}，参考一致 {a["same_anchor"]}。')
    if data.get("to_view"):
        lines.append("范围上限为第二次 V，未授权换站或握椅。")
    if data.get("full_grip"):
        if data.get("fixed_stance"):
            lines.append("原地握椅测试 S → V → A → V → G，不换站，G 后保持。")
        else:
            start={True:"S → O → V → A",False:"S → V → A"}.get(data.get("spread_requested"),"")
            lines.append(f"完整握椅测试 {start}，最多换站一次，G 后保持。")
    if (not data["captures"] and not data.get("capture_attempts") and not any(data.get("captures_ns") or [])
            and data.get("verified_files") and data.get("scope")=="onecode"):
        lines.append("没有按 V 取景，双手和椅背尚未进入视觉识别。")
    if data.get("standing_input"):
        lines.append(f'站立目标 {data["standing_input"]}，实测填充动作历史，躯干目标归正并保持朝向。')
    if data.get("reason")=="moving_at_handoff":
        lines.append("交接检查时有关节速度超过 0.20 rad/s，未完成接管。")
    if data.get("reason")=="first_command_timed_out" and data.get("verified_files"):
        lines.append(f'待命 {data["standby_seconds"]:.3f} 秒后收到 S，首指令超时。')
    if data.get("first_requested_ns") and data.get("first_produced_ns"):
        lines.append(f'首提案请求至计算完成 {(data["first_produced_ns"]-data["first_requested_ns"])/1.e6:.3f} ms。')
    if data.get("retired_spread") or data.get("before_offer_changes"):
        lines.append(f'外展前站位改变，提示前撤回 {data["before_offer_changes"]} 个计划，宿主撤回 {data["retired_count"]} 个。撤回计划没有动作提交。')
    if data.get("raise_load_rechecks"):
        lines.append(f'A 提示前起姿复核 {data["raise_load_rechecks"]} 次。')
    wait=data.get("raise_wait") or {}
    if wait.get("pauses"):
        lines.append(f'A 提示后等待起姿恢复 {wait["pauses"]} 次，恢复 {wait["resumed"]} 次，作废按键 {wait["discarded_keys"]} 次。')
    if data.get("prestart",{}):
        info=data["prestart"]
        lines.append(f'S 前独立预热 {info["probes"]} 次，预热超时 {info["late"]} 次。')
    for key in ("retired_delta","rejection_delta"):
        delta=data.get(key)
        if delta and (key=="retired_delta" and data.get("retired_spread") or
                      key=="rejection_delta" and data.get("native_rejection") in (2,5,6,7)):
            lines.append(f'姿态复核最大关节差 {delta["joint_rad"]:.4f} rad（轴 {delta["joint_index"]}），基座 {delta["translation_mm"]:.2f} mm，姿态 {delta["imu_delta_rad"]:.4f} rad，手指 {delta["finger_norm"]:.4f}。')
    if data.get("verified_files"):
        opening=data.get("startup_open") or {}
        if opening.get("retained_channel"):
            ch=opening["retained_channel"]
            side="左" if ch==6 else "右"
            detail=(f"其余指轴复位，两手整包写入返回 {opening['returned']}/{opening['attempted']}"
                    if opening.get("passive_during_drive") else "复位写入 0 次")
            lines.append(f"S 前保留{side}小指实测弯曲量 {opening['end'][ch-1]:.3f}，{detail}，未验证小指主动跟随。")
        elif opening.get("already_open"):
            lines.append("S 前连续确认双手已张开，复位写入 0 次。")
        elif opening.get("enabled"):
            lines.append(f'S 前双手复位写入返回 {opening["returned"]}/{opening["attempted"]}，'+
                         ("两侧反馈均已确认张开。" if opening["verified"] else "未确认完成，不能自动重试。"))
            if opening.get("resyncs"):
                lines.append(f'张手阶段暂停等新反馈 {opening["resyncs"]} 次，最长已恢复等待 {opening["max_resync_ns"]/1e6:.2f} ms。')
            if not data.get("start_key"):
                lines.append("未收到 S，本体未接管。")
        angle=data.get("angle_fault")
        if angle:
            kind="目标" if angle["source"]=="target" else "实测"
            lines.append(f'原生角度保护，{kind}躯干倾角 {angle["torso_deg"]:.2f}°，骨盆 {angle["pelvis_deg"]:.2f}°。')
            if angle["source"]=="target" and data.get("measured_peak_deg") is not None:
                lines.append(f'该目标未发送，实测角度监测峰值 {data["measured_peak_deg"]:.2f}°。')
        timing=data.get("input_schedule")
        if timing:
            lines.append(f'策略请求前等待较新反馈 {timing["windows"]} 次，取得较新且及时反馈 {timing["drained"]} 次，'
                         f'额外保持让出请求时机 {timing["hold_yields"]} 次。')
        sole=data.get("sole_review")
        if sole and sole["used"]:
            lines.append(f'A 脚底几何复核 {sole["knots"]} 点，质心及捕获点余量 '
                         f'{sole["com_mm"]:.2f} / {sole["capture_mm"]:.2f} mm，未测足载。')
        lines.append(f'策略已提交 {data["accepted"]} 拍，历史 {data["history"]} 拍，额外保持 {data["holds"]} 次，任务手指写入 {data["finger_writes"]-opening.get("returned",0)-opening.get("straighten_returned",0)} 次，阻尼 {data["damping"]} 次。')
        names={"no_key":"未确认","confirmed":"已按键，尚无确认提交","prefix":"仍在起点参考段",
               "partial":"部分提交","submitted":"参考已完整提交，仍须核对实测"}
        for stage in data["phases"]:
            seen='' if stage.get('readbacks') is None else f'，回读 {stage["readbacks"]}'
            decision=names[stage["stage"]]
            if stage["stage"]=="no_key" and data.get("native_rejection")==5 and stage is data["phases"][-1]:
                decision="已按键，起姿变化，未获执行许可"
            lines.append(f'{stage["key"]} {stage["action"]}   提交 {stage["count"]}/{stage["planned"]}{seen}   {decision}')
        if data["start_key"] and not any(s["key"]=="A" and s["count"] for s in data["phases"]):
            lines.append("没有已确认的抬手、换站或握椅提交。")
        if data.get("active_s") and data.get("start_key"):
            text=f'从 S 到宿主停止 {data["active_s"]:.3f} 秒'
            if data.get("stop_after_O_s") is not None:text+=f'，从 O 起 {data["stop_after_O_s"]:.3f} 秒'
            lines.append(text+"。")
        pressed=[k for k,name in (("S","start_key"),("H","freeze_key"),("X","exit_key")) if data.get(name)]
        if pressed:lines.append("接管、锁定及退出键记录  "+" / ".join(pressed))
        if data.get("before_O_geometry"):
            a,b=data["before_O_geometry"]["estimated_ankle_xy_mm"]
            lines.append(f'接管至站定的足位调整估计，左 / 右踝水平差 {a:.1f} / {b:.1f} mm。外展以站定后实测姿态为起点。')
        if data.get("projection"):
            lines.append("抬手后预计落入两路视野的手壳点数 "+str(data["projection"])+"，仅依据编码器投影。")
        if data.get("walk_result"):
            result=data["walk_result"]
            d,e=result["actual_xy_m"],result["delta_xy_mm"]
            lines.append(f'换站前向 / 侧向实测 {d[0]*1000:.1f} / {d[1]*1000:.1f} mm，相对请求差 {e[0]:+.1f} / {e[1]:+.1f} mm。')
        if data.get("landing"):
            lines.append(f'换站后连续停稳 {data["landing"]["quiet_s"]:.3f} 秒，旧帧已作废。')
        if data.get("after_walk_projection"):
            lines.append("落地后预计落入两路视野的手壳点数 "+str(data["after_walk_projection"])+"，仅依据编码器投影。")
        grip=data.get("grip_tracking") or {}
        fingers=data.get("finger_delivery") or {}
        if fingers.get("incomplete_pair"):
            lines.append(f'仅确认 {fingers["verified_pairs"]} 对双手提交，末对不完整，未计入动作进度。')
            for row in fingers["tail"]:
                lines.append(("左手" if row["side"]=="left" else "右手")+
                             ("末笔送达未知。" if row["uncertain"] else "末笔已返回，对侧未完成。"))
        if grip.get("available"):
            lines.append("G 末段误差  "+"，".join(f'{label}掌 {grip[side]["mm"]:.2f} mm / {grip[side]["deg"]:.2f}°'
                for side,label in (("left","左"),("right","右"))))
        summary=data.get("grip_execution") or {}
        if summary.get("entered"):
            route=("换站后新帧" if summary["route"]=="after_walk" else
                   "原地固定站位" if summary["route"]=="fixed_stance" else "原地对齐")
            lines.append("G "+route+"，各段回读 / 计划  "+"，".join(
                f'{s["name"]} {s["readbacks"]}/{s["planned"]}' for s in summary["stages"]))
            lines.append(f'双手写入核对 {summary["finger_pairs"]} 对，末段持续反馈 {summary["hold_feedback_s"]:.2f} 秒。')
            lines.append("五段指令和回读均完成，握稳待独立验收。" if summary["motion_complete"]
                         else "五段动作或回读未确认完成。")
            if summary["hold_warning"]:lines.append("保持期间出现手部跟随偏差或链路警告，请核对现场。")
        elif data.get("full_grip") and data.get("grip_preview"):
            lines.append("已完成 G 预演，未取得 G 执行确认。")
        for v in data.get("views") or []:
            if v["frame"]>1:
                failures=[k for k,b in v.get("placement",{}).get("checks",{}).items() if not b]
                lines.append(f'V{v["frame"]} 同帧注册 {v["paired_ids"]}，'+(
                    f'未对齐项 {failures}。' if v["registered"] else f'注册不完整，原因 {v["reason"]}。'))
        for m in data.get("stance_guard") or []:
            if m.get("kind") and "paired_samples" in m:
                lines.append(f'同刻脚位核对 {m["paired_samples"]} 次，定位与本体最大时差 {m["max_body_minus_vio_ms"]:.1f} ms，'
                             f'配对后双踝最大水平变化 {m["aligned_peak_mm"]:.2f} mm。')
            if m.get("checks") or m.get("last_check"):
                lines.append(f'脚位核对，原始峰值 {m["raw_ankle_peak_mm"]:.2f} mm，双足共同位移峰值 {m["common_peak_mm"]:.2f} mm，'
                             f'双足相对位移峰值 {m["differential_peak_mm"]:.2f} mm，独立复核 {m["confirmed"]}/{m["checks"]}。')
            if m.get("peak_rechecks"):
                lines.append(f'同一拍踝位复核恢复 {m["peak_recovered"]}/{m["peak_rechecks"]}，'
                             f'原采样峰值 {m["recheck_peak_mm"]:.2f} mm。')
            if m.get("reason"):
                lines.append(f'固定站姿保护 {m["reason"]}，本体序号 {m["stopped_seq"]}。')
                check=m.get("last_check") or {}
                if check.get("seq")==m["stopped_seq"] and check.get("aligned_mm",-1)>=0:
                    lines.append(f'触发样本的踝位偏移 {check["aligned_mm"]:.2f} mm，'
                                 f'双踝共同变化 {check["common_mm"]:.2f} mm，相对变化 {check["difference_mm"]:.2f} mm。')
        timing=data.get("owner_timing")
        if timing and timing["queued"]:
            label,slow=max(timing["peak"].items(),key=lambda kv:kv[1]["elapsed_ns"])
            lines.append(f'控制循环最长分段 {label} {slow["elapsed_ns"]/1e6:.3f} ms，'
                         f'回执落盘 {timing["written"]}/{timing["queued"]}，队列峰值 {timing["peak_pending"]}。')
        if data.get("reason")=="no_fresh_feedback_for_control_cycle":
            lines.append("距离上一笔本体写入已达到 20 ms。该错误本身不能证明反馈断流。")
        if data.get("native_rejection"):
            labels={2:"计划生成后姿态已改变",3:"请求次序或时效不符",4:"本地按键窗口已过",
                    5:"确认时姿态已改变",6:"首拍前计划已过期或姿态改变",7:"首笔写入前条件变化",
                    8:"参考超出确认范围",9:"原地位移或倾角超过限制"}
            lines.append("宿主拒绝原因 "+labels.get(data["native_rejection"],"无效请求"))
        if data.get("spread_measured"):
            peak=data["spread_measured"]["absolute_peak_deg"]
            lines.append(f'O 后左右肩滚转相对按键前的实测最大变化 {peak[0]:.4f}° / {peak[1]:.4f}°。')
        for name,res in [("外展",data.get("spread_result")),("抬手",data.get("raise_result"))]:
            if res:
                failed=[k for k,v in res["checks"].items() if not v]
                lines.append(name+("实测检查通过。" if res["passed"] else "实测未通过 "+"、".join(failed)))
        e=data.get("delivery_unknown")
        if e:
            lines.append(f'第 {e["row"]} 笔{e["label"]}写入送达未知，只能核对前 {e["verified_prefix"]} 笔。')
            if e.get("checked_to_return_ms") is not None:
                lines.append(f'末笔复核至返回 {e["checked_to_return_ms"]:.3f} ms，开始时剩余 {e["initial_room_ms"]:.3f} ms。')
            if "rx_gap_ms" in e:
                lines.append(f'相邻本体消息的源间隔 {e["source_gap_ms"]:.3f} ms，接收间隔 {e["rx_gap_ms"]:.3f} ms。')
        t=data.get("timing")
        if t and not t["within_window"] and t["returned"]:
            lines.append(f'写接口 {1.e-6*(t["api_end_ns"]-t["api_begin_ns"]):.3f} ms，线程 CPU {1.e-6*t["thread_cpu_ns"]:.3f} ms，主动/被动切换 {t["voluntary"]}/{t["preemptions"]}。')
    if data.get("task") and not data.get("view_scope_complete"):
        lines.append("OneCode 返回 "+str(data["task"]))
    if data.get("tool_error") in ("invalid_or_closed_channel","private_stream_closed") and data.get("verified_files"):
        lines.append("任务通道已关闭，最终停止原因见原生结果。")
    elif data.get("tool_error"):lines.append("工具层记录 "+data["tool_error"])
    if data.get("pending_confirmation"):lines.append("仍需现场交还确认，禁止自动重发。")
    if data.get("physical_acceptance") is not True:lines.append("未取得独立真机握稳验收。")
    return lines


def main(argv):
    parser=argparse.ArgumentParser(prog="r1-chair.sh --report",allow_abbrev=False)
    parser.add_argument("id",nargs="?",default="latest")
    parser.add_argument("--json",action="store_true")
    parser.add_argument("--recent",type=int,metavar="N",help="按落盘时间汇总最近 N 次 R1 启动，排除准备和待命")
    args=parser.parse_args(argv)
    if args.recent is not None:
        if args.id!="latest":parser.error("单次编号与 --recent 不能同时指定")
        report=recent(args.recent)
        if args.json:print(json.dumps(report,ensure_ascii=False,indent=2,allow_nan=False))
        else:
            for row in report["runs"]:
                print(row["run"][-8:],(row["runtime"] or "清单未知")[:12],row["scope"],row["headline"],row["task"] or "",row["stop"] or "",
                      "待交还" if row["review"] else "")
            if len(report["groups"])>1:
                for g in report["groups"]:
                    t=g["totals"]
                    print((g["runtime"] or "清单未知")[:12],(g["program"] or "程序未知")[:12],g["scope"],
                          f'{len(g["runs"])} 轮，接管 {t["standing"]}，A 完整回读 {t["lift_complete"]}，V2 注册 {t["registered"]}，G 有提交 {t["grip_submitted"]}')
            t=report["totals"]
            print(f'最近 {len(report["runs"])} 次 R1 启动，按轮数统计，含入镜专测和启动失败。')
            print(f'接管 {t["standing"]}，首帧 {t["first_view"]}，请求 A {t["lift_request"]}，提示 A {t["lift_prompt"]}，'
                  f'A 有提交 {t["lift_submitted"]}，A 完整回读 {t["lift_complete"]}，第二帧同帧注册 {t["registered"]}，'
                  f'W 有提交 {t["walk_submitted"]}，G 有提交 {t["grip_submitted"]}，独立握稳 {t["grip_verified"]}。')
        return 0
    folder=locate(args.id)
    data=analyze(folder)
    if args.json:print(json.dumps(data,ensure_ascii=False,indent=2,allow_nan=False))
    else:print("\n".join(explain(data)+[str(folder/"receipt.json")]))
    return 0


if __name__=="__main__":
    try:sys.exit(main(sys.argv[1:]))
    except (OSError,ValueError,TypeError,KeyError,IndexError,struct.error) as exc:
        sys.exit("无法核对回执 "+str(exc))

