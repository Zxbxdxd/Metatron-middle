"""Operator-initiated, pre-S handover for the local full-support rig only."""
from __future__ import annotations

import os
import termios
import time

import dependencies
import mode_transfer as handover
import preflight
from preflight import site, ensure, meta
import prepare


def local_guard(wire):
    dependencies.guard(wire)
    ensure(not os.getenv("SSH_CLIENT") and not os.getenv("SSH_CONNECTION"), "local_terminal_required")


def transitional(snapshot):
    """Recognise partial discovery only for another passive window, never for release."""
    if snapshot["before"]!=handover.AI or snapshot["after"]!=handover.AI:
        return False
    topics={"body":"rt/lowcmd","arm":"rt/arm_sdk","left":"rt/brainco/left/cmd","right":"rt/brainco/right/cmd"}
    rows=snapshot["activity"]
    types=snapshot["types"]
    if set(rows)!=set(topics) or types.get("rt/lowstate",{}).get("present")!=1:
        return False
    for key,topic in topics.items():
        row=rows[key]
        typ=types.get(topic,{"seen":0,"present":0})
        maximum=2 if key=="body" else 1
        if (row["lost"] or row["incompatible"] or row["rejected"] or
                row["matches"]>maximum or typ["seen"]>maximum or
                row["matches"]!=row["matched_at_end"] or typ["seen"]!=typ["present"]):
            return False
        if key=="body":
            if row["active_writers"]>1:return False
        elif row["samples"] or row["active_writers"]:return False
    return True


def before_services(fd,out,wire,record):
    """Only the armed local rig entries call this. The RPC never auto-retries."""
    ensure(record["scope"] in ("stand","onecode") and not record["mode_changes"] and
           "mode_handover" not in record,"handover_scope")
    local_guard(wire)
    initial=meta.query_mode(fd)
    if initial==dependencies.IDLE:
        return
    ensure(initial==handover.AI,"unexpected_mode_no_release "+repr(initial))
    folder=out/"handover"
    folder.mkdir(mode=0o700)
    result=record["mode_handover"]=dict(initial=initial,release_intents=0,mode_result="not_requested")
    try:
        handover.checked()
        handover.active_session()
        for index in range(3):
            local_guard(wire)
            observed=handover.observe(fd,wire)
            site.save(folder/("discovery-"+str(index+1)+".json"),observed)
            if observed["before"]==observed["after"]==dependencies.IDLE:
                handover.validate(observed,False)
                result["mode_result"]="already_idle"
                return
            try:
                handover.validate(observed,True)
                ensure(observed["types"]["rt/lowstate"]["kind"]=="unitree_hg::msg::dds_::LowState_",
                       "unexpected_body_type")
                break
            except (KeyError,ValueError):
                if index==2 or not transitional(observed):raise
                print("重启后的 DDS 端点仍在变化。重新只读核实，尚未申请释放。",flush=True)
                time.sleep(.5)
        samples=observed["activity"]["body"]["samples"]
        print(f"MotionSwitcher 为 ai，5 秒本体命令 {samples} 条，一个实际发令端。",flush=True)
        print("释放原厂模式会撤去主动支撑。仅在现场确认独立吊架承托全重、撤去支撑不会碰撞，"
              "全范围净空、双手空载上电、监护及独立急停就位，且当前只有原厂控制器时继续。",flush=True)
        local_guard(wire)
        termios.tcflush(0,termios.TCIFLUSH)
        start=time.monotonic()
        key=input("本次只允许释放一次原厂 ai 请输入 D 并回车，其他输入取消  ").strip().upper()
        ensure(key=="D" and time.monotonic()-start<60,"handover_cancelled_or_expired")
        local_guard(wire)
        result["operator_confirmed_ns"]=time.monotonic_ns()
        record["operator_reported_full_rig"]=True
        record["events"].append("factory_handover_confirmed")
        # This pinned function takes another independent observation, validates
        # it, records the durable intent and rechecks the mode inside the RPC.
        handover.transfer(fd,folder,wire,result)
        ensure(result["after"]["after"]==dependencies.IDLE and result["release_intents"]==1 and
               result["rpc_acknowledged"] and result["mode_result"]=="idle_and_quiet_in_observation_window",
               "handover_unverified")
        local_guard(wire)
        record["mode_changes"]=1
        record["events"].append("factory_mode_idle_verified")
        print("已完成一次原厂交接，复核空闲且四路命令静默。继续检查双手、VIO 等依赖。",flush=True)
    finally:
        intent=folder/"release.intent"
        result["release_intents"]=int(intent.is_file() and intent.stat().st_size>0)
        if result["release_intents"] and not record["mode_changes"]:
            result["mode_result"]="uncertain"
            record["mode_changes"]=None
            print("交接结果未确认。保留支撑和记录，本轮不会再次释放或接管。",flush=True)
        site.save(folder/"handoff.json",result)


def incomplete_discovery(s):
    """Never turn zero samples with missing endpoint observations into a pass."""
    gaps={"command_coverage_incomplete_arm","command_coverage_incomplete_body"}
    issues=set(s["decision"]["blockers"])
    if not (issues & gaps) or s.get("mode_detail")!=dependencies.IDLE:return False
    if set(s.get("errors",{}))-gaps:return False
    if issues-gaps-{"missing_hand_left","missing_hand_right","vio_unavailable",
                    "feedback_pairing_unverified","A4_GPU3_unavailable"}:return False
    counters=s.get("activity") or {}
    if set(counters)!=set(preflight.CHANNELS):return False
    return all(not any(row[k] for k in ("samples","active_writers","lost","rejected","incompatible"))
               and row["matches"]==row["matched_at_end"]<=1 for row in counters.values())

