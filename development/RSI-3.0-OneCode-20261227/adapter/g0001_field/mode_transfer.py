"""Explicit, independently supported handoff only. Not called by check, probe or repair."""
from concurrent.futures import ThreadPoolExecutor
import os
import time
import preflight as p
from preflight import ensure, meta, site, d
from handoff import active_session

SWITCH=p.HERE/"bin/switch_once"
PIN="778b3a1f8a02f9ae253b788afcef790765cbf3cf538c990c31a956bb25e900d3"
AI=dict(form="0",name="ai",idle=False)


def checked():
    ensure(SWITCH.resolve(strict=True)==SWITCH and site.fingerprint(SWITCH)==PIN and
           site.fingerprint(p.HERE/"switch_once.cpp")=="0a1480637e41f26afd6eb1c31e9bb00b1d424e315eaf38e99c38bf87b6ece323"
           and site.command([SWITCH,"--check"])[0]==0,"mode_tool_mismatch")


def observe(fd,wire):
    ensure(site.field_read.wire()==wire,"wire_changed")
    before=meta.query_mode(fd)
    with ThreadPoolExecutor(max_workers=2) as pool:
        task=pool.submit(meta.types,fd)
        activity,interval=p.read_activity(fd)
        types=task.result()
    after=meta.query_mode(fd)
    ensure(site.field_read.wire()==wire,"wire_changed")
    return dict(before=before,after=after,types=types,activity=activity,counter_window=interval)


def validate(s,initial):
    mode=s["before"]
    ensure(mode==s["after"] and (mode==AI if initial else mode["idle"] and not mode["name"]),
           "mode_not_expected")
    ensure(s["types"]["rt/lowstate"]["seen"]==s["types"]["rt/lowstate"]["present"]==1,"body_source")
    ensure(not p.arm_issues(s["types"],s["activity"]),"arm_not_quiet")
    for side,topic in zip(("body","left","right"),d.COMMANDS):
        fact=s["types"].get(topic,dict(present=0,seen=0))
        row=s["activity"][side]
        ensure(not (row["lost"] or row["incompatible"] or row["rejected"]) and
               row["matches"]==row["matched_at_end"]==fact["present"]==fact["seen"] and
               (0<=row["first_match_us"]<=4_000_000 if row["matches"] else row["first_match_us"]==-1),
               "uncertain_coverage_"+side)
        if initial and side=="body":
            ensure(fact.get("kind")=="unitree_hg::msg::dds_::LowCmd_" and
                   row["matches"]==2 and row["active_writers"]==1 and row["samples"]>0,
                   "unexpected_pre_release_command_activity")
        else:
            ensure(row["samples"]==row["active_writers"]==0 and row["matches"]<=1,
                   "other_writer_"+side)


def transfer(fd,out,wire,record):
    """Caller must obtain operator consent for the specific site, session and support."""
    checked()
    active_session()
    pre=observe(fd,wire)
    record["before"]=pre
    validate(pre,True)
    site.save(out/"mode_before.json",pre)
    ensure(site.field_read.wire()==wire and site.fingerprint(SWITCH)==PIN,"pre_release_changed")
    event=out/"release.intent"
    record.update(switch_sha256=PIN,mode_result="uncertain")
    with event.open("xb") as sink:
        os.fchmod(sink.fileno(),0o600)
        try:
            rc,message=site.command([SWITCH,"--verified-handoff",str(fd),str(sink.fileno())],
                                    fds=(fd,sink.fileno()),timeout=12)
            record["rpc_acknowledged"]=(rc==0 and message=="rpc_result=0")
            record["process_exit"]=rc
        except Exception as e:
            record["rpc_fault"]=site.reason(e)
            record["rpc_acknowledged"]=False
    record["release_intents"]=int(event.stat().st_size>0)
    if not record["release_intents"]:
        record["mode_result"]="not_requested"
        raise ValueError("no_release_intent")
    # Read back even if the RPC timed out. Never repeat a call or select a mode.
    time.sleep(.7)
    post=observe(fd,wire)
    record["after"]=post
    site.save(out/"mode_after.json",post)
    validate(post,False)
    ensure(record.get("rpc_acknowledged"),"mode_result_uncertain")
    record["mode_result"]="idle_and_quiet_in_observation_window"

