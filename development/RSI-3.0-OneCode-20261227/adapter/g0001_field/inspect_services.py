"""Onboard metadata through the existing authenticated channel. No device, service or mode changes."""
from pathlib import Path
import hashlib
import json
import os
import sys
import time
sys.path.insert(0,str(Path(__file__).resolve().parent))
from preflight import site,meta,ensure,HERE
HASH="95635350ff7301aadc63d515ba73e5189682c927c9296cac845b820a544d80d1"
HAND_STATUS="20607141ddced9ef4e836505186362f8923e8f26b411cac03a67d7d0b614f811"
CAMERA_SERVICE="c2d6665ed40380b51a1936641bf52a29d2830f65ea94655b44402d839d5ffa63"


def hand_topics():
    """Only needed when the current ports are still present but samples are missing locally."""
    site.ssh_check()
    payload=(site.STATION/"hand_status.py").read_bytes()
    ensure(hashlib.sha256(payload).hexdigest()==HAND_STATUS,"hand_status_source_mismatch")
    rc,line=site.command([*site.MUX,site.PEER,"exec timeout 20s /usr/bin/python3 -B - --hand-status-only"],
                         payload=payload,timeout=24)
    ensure(rc==0,"onboard_hand_inspection_failed")
    row=json.loads(line)
    ensure(row.get("schema")=="hand-status/1" and "dds_error_type" not in row,
           "onboard_hand_subscription_unverified")
    return {k:row[k] for k in ("service","service_after","status_topics")}


def camera_service(*,start=False):
    site.ssh_check()
    payload=(HERE/"insight_service.py").read_bytes()
    ensure(hashlib.sha256(payload).hexdigest()==CAMERA_SERVICE,"camera_service_source_mismatch")
    arg="--start-if-disabled" if start else "--status"
    rc,line=site.command([*site.MUX,site.PEER,"exec timeout 42s /usr/bin/python3 -IB - "+arg],
                         payload=payload,timeout=46)
    ensure(rc==0,"camera_service_unverified")
    row=json.loads(line)
    ensure(row["domain"]==3 and row["exposures"]==0 and type(row["enabled"]) is bool
           and type(row["started"]) is bool and (start or not row["started"]),"camera_service_result")
    return row


def detail():
    site.ssh_check()
    script=(HERE/"onboard_diagnosis.py").read_bytes()
    ensure(hashlib.sha256(script).hexdigest()==HASH,"diagnosis_source_mismatch")
    rc,stdout=site.command([*site.MUX,site.PEER,"exec timeout 16s /usr/bin/python3 -IB -"],payload=script,timeout=20)
    ensure(rc==0,"service_inspection_failed")
    result=json.loads(stdout)
    ensure(result["device_writes"]==result["images"]==0,"scope")
    return result


def main():
    ensure(sys.argv[1:]==["--read-service-status"],"read_only")
    os.umask(0o077)
    meta.checked()
    out=site.folder()
    print(out,flush=True)
    report=dict(started=site.diagnose.taipei(time.time_ns()),script_hash=HASH,task=meta.TASK,
                commands=0,mode_changes=0,restarts=0,captures=0)
    try:
        with site.exclusive():
            report["wire"]=site.field_read.wire()
            report["status"]=detail()
            ensure(site.field_read.wire()==report["wire"],"wire_changed")
    except Exception as e:
        report["fault"]=site.reason(e)
    finally:
        report["ended"]=site.diagnose.taipei(time.time_ns())
        site.save(out/"diagnosis.json",report)
    print(report)
    return 2 if report.get("fault") else 0

if __name__=="__main__":
    raise SystemExit(main())
