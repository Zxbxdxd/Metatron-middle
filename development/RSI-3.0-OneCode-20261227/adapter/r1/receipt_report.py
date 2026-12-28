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


def locate(key):
    if key=="latest":
        items=[]
        for path in ROOT.glob(PREFIX+"*/receipt.json"):
            if path.parent.is_symlink() or path.is_symlink():continue
            try:r=load(path.parent,path.name,True)
            except (OSError,ValueError):continue
            if r.get("scope")=="onecode" and not r.get("preparation_only") and (r.get("controller_mode")=="R1-direct-pose"
                or (r.get("program") or {}).get("control_family")=="R1 / FK11 / R1"):
                items.append((path.stat().st_mtime_ns,r.get("started_ns",0),path.parent))
        if not items:raise ValueError("没有已结束的 R1 握椅记录")
        return max(items)[2]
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
                retired_count=len(job.get("withdrawn_tokens",[])) or int(bool(job.get("retired_spread"))),
                before_offer_changes=len(r.get("unoffered_spreads",[])),
                rejection_delta=job.get("rejection_delta"),prestart=summary.get("prestart"),
                standby_seconds=n.get("waited_ns",0)/1e9,
                first_requested_ns=summary.get("first_request_ns"),first_produced_ns=summary.get("first_produced_ns"),
                first_received_ns=summary.get("first_received_ns"),
                write_time=percentiles(delays),timing=obs.get("last"),
                deferred=obs.get("hold_schedule"),spread_measured=shoulder,
                captures_ns=job.get("capture_keys_ns"),finger_writes=n.get("finger_writes"),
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
        preparation_only=r.get("preparation_only",False),preparation_completed=r.get("preparation_completed",False),
        to_view=r.get("to_view",False),view_scope_complete=r.get("view_scope_complete",False),
        full_grip=r.get("full_grip",False),grip_execution=r.get("grip_execution"),
        landing=r.get("landing"),grip_preview=r.get("grip_preview"),
        standing_input=r.get("standing_input"),
        reason=n.get("reason") or r.get("fault"),tool_error=r.get("tool_error"),
        startup_ms=r.get("startup_ms"),projection=r.get("after_raise_projection"),
        after_S_geometry=r.get("after_S_geometry"),before_O_geometry=r.get("before_O_geometry"),
        views=r.get("views",[]),walk_result=r.get("walk_result"),walk_load=r.get("walk_load"),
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
    return result


def explain(data):
    lines=[f'{data["run"]}   原生结果 {data["reason"] or "未启动"}   取景 {data["captures"]} 次']
    if data.get("preparation_only"):
        lines.append("仅准备依赖，已通过。" if data["preparation_completed"] else "依赖准备未完成。")
        return lines
    if data.get("to_view"):
        lines.append("范围上限为第二次 V，未授权换站或握椅。")
    if data.get("full_grip"):
        lines.append("完整握椅测试，最多换站一次，G 后保持。")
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
        if opening.get("already_open"):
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
        lines.append(f'策略已提交 {data["accepted"]} 拍，历史 {data["history"]} 拍，额外保持 {data["holds"]} 次，任务手指写入 {data["finger_writes"]-opening.get("returned",0)} 次，阻尼 {data["damping"]} 次。')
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
            route="换站后新帧" if summary["route"]=="after_walk" else "原地对齐"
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
            if m.get("checks") or m.get("last_check"):
                lines.append(f'脚位核对，原始峰值 {m["raw_ankle_peak_mm"]:.2f} mm，双足共同位移峰值 {m["common_peak_mm"]:.2f} mm，'
                             f'双足相对位移峰值 {m["differential_peak_mm"]:.2f} mm，独立复核 {m["confirmed"]}/{m["checks"]}。')
            if m.get("reason"):
                lines.append(f'固定站姿保护 {m["reason"]}，本体序号 {m["stopped_seq"]}。')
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
    args=parser.parse_args(argv)
    folder=locate(args.id)
    data=analyze(folder)
    if args.json:print(json.dumps(data,ensure_ascii=False,indent=2,allow_nan=False))
    else:print("\n".join(explain(data)+[str(folder/"receipt.json")]))
    return 0


if __name__=="__main__":
    try:sys.exit(main(sys.argv[1:]))
    except (OSError,ValueError,TypeError,KeyError,IndexError,struct.error) as exc:
        sys.exit("无法核对回执 "+str(exc))

