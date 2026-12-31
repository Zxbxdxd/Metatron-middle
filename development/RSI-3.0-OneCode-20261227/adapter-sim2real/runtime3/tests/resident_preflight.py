"""One fresh passive preflight. No repair, release, camera frame or native owner invocation."""
import json
import os
from pathlib import Path
import sys
import tempfile
import time

HERE=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(HERE))
import main
import station
from station import site, ensure, shared
from resident_services import inputs


def audit():
    main.toolkit_identity()
    site.verify_list(HERE/"runtime.sha256")
    shared.verify()
    from packages import inspect_package
    from aligned import bind
    package=inspect_package(HERE.parents[1]/"examples/OneCode-chair-approach-grip-g0001.zip")
    bind(package)
    with site.exclusive() as fd:
        ensure(not os.path.lexists(station.PENDING),"owner_review")
        site.ssh_check()
        wire=site.field_read.wire()
        out=Path(tempfile.mkdtemp(prefix="chair3-resident-check-",dir=site.ROOT/"data/hardware"))
        print(out,flush=True)
        report=dict(schema="onecode-resident-readonly/1",started=time.monotonic(),captures=0,
                    native_owner=False,motor_writers=0,robot_changes=0,physical_acceptance=None)
        old=site.states,site.vio,shared.collect,shared.a4_gpu3.read
        try:
            with inputs(shared,report,vision=True,release_vio=True):
                snap=shared.collect(fd,out,wire,rig=False)
                site.save(out/"before.json",snap)
            ensure(old==(site.states,site.vio,shared.collect,shared.a4_gpu3.read),"bindings_not_restored")
            report.update(gpu=snap["gpu"],mode=snap["mode_detail"],decision=snap["decision"],
                          coverage=snap["coverage"],pairing=snap["pairing"],vio=snap["vio"],
                          readings={k:v["rows"] for k,v in snap["streams"].items()},
                          command_counts={k:v["samples"] for k,v in snap["activity"].items()},
                          errors=snap["errors"],capture=snap["capture"])
            ensure(snap["decision"]["dependencies_ok"] and snap["pairing"]["full"] and
                   not any(report["command_counts"].values()) and snap["gpu"]["available"] and
                   snap["gpu"]["resident"]["workers"] and snap["capture"]["hand_subscriptions_released"],
                   "incomplete_preflight")
            report["passed"]=True
        finally:
            report.update(seconds=time.monotonic()-report["started"])
            site.save(out/"receipt.json",report)
            print(json.dumps(report,ensure_ascii=False))


if __name__=="__main__":
    os.umask(0o077)
    audit()

