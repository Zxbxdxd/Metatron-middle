"""Post-reboot wire and ownership diagnostics. No mode switch, motor writer or service management."""
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import os
import json
import sys
import time
sys.path.insert(0,str(Path(__file__).resolve().parent))
import preflight as p
from preflight import site, meta, ensure
import prepare


def network(events):
    # Only the previously approved dedicated no-gateway profile. No kernel intervention.
    ensure(Path("/sys/class/net/enp130s0/carrier").read_text().strip()=="1","no_link")
    rc, raw=site.command(["ip","-j","-4","addr","show","dev","enp130s0"])
    ensure(rc==0,"ip_address_check_failed")
    if not any(item["addr_info"] for item in json.loads(raw)):
        ensure(sys.argv[1:] == ["--post-reboot"],"dedicated_address_missing")
        prepare.dedicated_profile()
        events.append("dedicated_profile_request")
        rc,_=site.command(["nmcli","--wait","12","connection","up","id",prepare.PROFILE,
                           "ifname","enp130s0"],timeout=16)
        ensure(rc==0,"dedicated_profile_failed")
        events.append("dedicated_profile_active")
        # nmcli can finish before IPv4 duplicate-address detection does.
        deadline=time.monotonic()+3.5
        while time.monotonic()<deadline:
            try:
                return site.field_read.wire()
            except ValueError:
                time.sleep(.15)
    return site.field_read.wire()


def active_session():
    site.ssh_check()
    rc,_=site.command([*site.MUX,site.PEER,"true"],timeout=9)
    ensure(rc==0,"ssh_control_stale")
    return True


def run():
    ensure(sys.argv[1:] in (["--post-reboot"],["--check-only"]),"single diagnostic only")
    os.umask(0o077)
    rec=dict(schema="g0001-post-reboot/1",task=p.TASK,events=[],errors={},physical_commands=0,
             service_restarts=0,captures=0,control_acquired=False,mode_changes=0,hardware_ready=False,
             command_payloads_saved=0,started=site.diagnose.taipei(time.time_ns()))
    out=site.folder()
    print(out,flush=True)
    try:
        rec["verification"]=p.verify()
        with site.exclusive() as fd:
            rec["wire"]=network(rec["events"])
            with ThreadPoolExecutor(max_workers=4) as pool:
                jobs={"mode":pool.submit(meta.query_mode,fd),"ssh":pool.submit(active_session),
                      "types":pool.submit(meta.types,fd),"activity":pool.submit(p.read_activity,fd)}
                for key,job in jobs.items():
                    try:
                        value=job.result()
                        if key=="activity":
                            value,rec["counter_window"]=value
                        rec[key]=value
                        print(key,value,flush=True)
                    except Exception as e:
                        rec["errors"][key]=site.reason(e)
                        print(key,rec["errors"][key],flush=True)
            rec["mode_after"]=meta.query_mode(fd)
            ensure(rec["mode"]==rec["mode_after"],"mode_changed")
            ensure(site.field_read.wire()==rec["wire"],"wire_changed")
    except Exception as e:
        rec["fault"]=site.reason(e)
        print(rec["fault"],flush=True)
    finally:
        rec["ended"]=site.diagnose.taipei(time.time_ns())
        site.save(out/"handoff.json",rec)
    return 2 if rec["errors"] or rec.get("fault") else 0


if __name__=="__main__":
    raise SystemExit(run())
