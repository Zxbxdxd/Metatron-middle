"""Only the missing left worker on the confirmed G1 boot. No motor or camera interface."""
from pathlib import Path
import sys,os,json,hashlib,time
from concurrent.futures import ThreadPoolExecutor

HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent/"g0001_field"))
import preflight as pf
from preflight import site,meta,ensure
import dependencies as dep
import inspect_services,prepare,mode_transfer

ROOT=site.ROOT/"data/hardware"
SOURCE=ROOT/"chair3-preflight-wke8eier"
BOOT=ROOT/"chair3-preflight-s0-4enbg_56"
COMMAND='export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 LD_LIBRARY_PATH="$HOME/cyclonedds-0.10.2/build/lib:$LD_LIBRARY_PATH" PYTHONPATH="$HOME/unitree_sdk2_python:$PYTHONPATH"; exec timeout 20s /usr/bin/python3 -B - --hand-status-only'


def hand_status():
    script=(HERE/"hand_status.py").read_bytes()
    ensure(hashlib.sha256(script).hexdigest()==inspect_services.HAND_STATUS,"hand_probe_changed")
    rc,text=site.command([*site.MUX,site.PEER,COMMAND],payload=script,timeout=25)
    ensure(rc==0,"onboard_status_failed")
    data=json.loads(text)
    ensure("dds_error_type" not in data and data["schema"]=="hand-status/1","onboard_dds_unavailable")
    return {key:data[key] for key in ("status_topics","service","service_after")}


def verify(fd,wire,old,out):
    dep.guard(wire)
    ensure(not list(ROOT.glob("chair3-preflight-s0-*/next-start-review.json")),"prior_review_required")
    ensure(site.query(fd)=="idle","occupied")
    # Finish endpoint discovery before the local command-count readers start.
    endpoints=site.topics(fd)
    with ThreadPoolExecutor(max_workers=1) as pool:
        check=pool.submit(hand_status)
        counts=mode_transfer.observe(fd,wire)
        board=check.result()
    mode_transfer.validate(counts,False)
    ensure(not pf.d.command_check(endpoints,counts["activity"])[0],"command_activity")
    status=inspect_services.detail()
    fresh=site.onboard()
    prepare.same_generation(old,fresh)
    dep.service_check(status,"hands",fresh,{"left":"unbound"})
    ensure(fresh["workers"]==["right"] and fresh["bound"]=={"right":"ttyUSB1"}
           and fresh["logs_accessible"] and fresh["stable"],"hand_state_changed")
    for s in (board["service"],board["service_after"]):
        ensure(all(s[k]==old["service"][k] for k in ("ActiveState","SubState","MainPID",
               "ActiveEnterTimestampMonotonic","NRestarts")),"service_changed")
    left,right=(board["status_topics"][s] for s in ("left","right"))
    ensure(left["announced"]==left["sources"]==left["samples"]==0 and
           right["announced"]==right["expected_type"]==right["sources"]==1 and
           right["samples"]>0 and right["channel_counts"]=={"6":right["samples"]},"left_fault_not_confirmed")
    for i in [1,2]:
        state=endpoints[pf.d.STATES[i]]
        cmd=endpoints[pf.d.COMMANDS[i]]
        ensure(state["publishers"]==state["writers_seen"]==counts["types"].get(pf.d.STATES[i],{}).get("present",0)
               ==cmd["subscribers"]==cmd["readers_seen"] and state["publishers"]<=i-1
               and cmd["publishers"]==cmd["writers_seen"]==0,"unexpected_hand_endpoints")
    site.save(out/"precheck.json",dict(observed=counts,hand_status=board,bindings=fresh,endpoints=endpoints))
    dep.guard(wire)
    ensure(meta.query_mode(fd)==dep.IDLE,"mode_changed")
    return fresh


def main():
    os.umask(0o077)
    ensure(sys.argv[1:]==["--once"] and prepare.foreground() and not os.getenv("SSH_CONNECTION")
           and not os.getenv("SSH_CLIENT"),"foreground_only")
    meta.checked()
    site.verify_list(HERE.parent/"r1/runtime.sha256")
    ensure(site.fingerprint(SOURCE/"summary.json")=="b232a8a180a1f73db6f7178ffe9044f75946c3e08bd8e41ffb75d5a6a610d8ed",
           "source_changed")
    old=json.loads((SOURCE/"summary.json").read_bytes())
    ensure(old["onboard"]["service"]["MainPID"]=="2135" and old["onboard"]["service"]["StateChangeTimestampMonotonic"]=="18037583"
           and old["decision"]["blockers"]==["binding_contradiction_right","feedback_pairing_unverified","missing_hand_left","missing_hand_right"]
           and old["mode_detail"]==dep.IDLE,"not_this_generation")
    with site.exclusive() as fd:
        wire=site.field_read.wire()
        ensure(wire==old["wire"] and BOOT.resolve()==BOOT and not os.path.lexists(SOURCE/"hands-once.intent"),"already_requested_or_wrong_wire")
        out=site.folder()
        print("仅重新枚举本次启动的双手，不接管，不取景。回执目录",out,flush=True)
        record=dict(boot=BOOT.name,service_requests=0,control_writes=0,captures=0)
        try:
            prepare.ensure_login(True,record.setdefault("events",[]),out)
            prepare.same_generation(old["onboard"],site.onboard())
            dep.confirm_hands(True,False,record)
            print("正在复核机载双手、空闲模式和命令静默。密码只输入机载 sudo 提示。",flush=True)
            fresh=verify(fd,wire,old["onboard"],out)
            site.save(SOURCE/"hands-once.intent",dict(out=str(out),pid=fresh["service"]["MainPID"],at_ns=time.monotonic_ns()))
            record["service_requests"]=1
            prepare.repair_hands(fresh)
            current=site.onboard()
            record["after"]=current
            print("重启已返回，机载绑定",current["bound"],"。结束维护，不启动动作。",flush=True)
        except BaseException as exc:
            record["fault"]=site.reason(exc)
            raise
        finally:
            site.save(out/"receipt.json",record)


if __name__=="__main__":
    try:
        main()
    except (Exception,KeyboardInterrupt) as e:
        print("维护已停，未自动重试。",site.reason(e),file=sys.stderr)
        raise SystemExit(3)
