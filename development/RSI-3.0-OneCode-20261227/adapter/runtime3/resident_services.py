"""OneCode process lifecycle. Never start the native owner, repair a service or take an image."""
import contextlib
import json
import os
import sys
import tempfile
import time
from pathlib import Path
from resident_ipc import check


def feedback_command(op, out):
    import resident_feedback as f
    if op=="status":
        return f.control(op)
    with f.site.exclusive() as fd:
        if op=="stop":
            return f.control(op)
        check(not os.path.lexists(f.ROOT.parent/"g0001-owner-unreconciled"), "pending_owner_review")
        wire = f.site.field_read.wire()
        f.site.ssh_check()
        report = f.probe(fd,wire)
        f.site.save(out/"feedback.json",report)
        summary = dict(f.control("status"),sample=report)
        summary["healthy"] = bool(report["complete"] and not report["pose"]["issues"] and
            report["pairing"]["full"] and not any(set(flags)-{"dequeue_gap_over_2.5ms_reference","tick_gap"}
            for flags in report["diagnostics"].values()))
        return summary


def command(args):
    from resident_feedback import site
    out = Path(tempfile.mkdtemp(prefix="chair3-services-",dir=site.ROOT/"data/hardware"))
    print("只读反馈与视觉服务",out,flush=True)
    report = dict(started_ns=time.monotonic_ns(),action=args.operation,scope=args.only,
                  motion_writers=0,captures=0,mode_changes=0,repairs=0)
    errors = {}
    for name in ("vision","feedback"):
        if args.only not in ("all",name):
            continue
        try:
            if name=="vision":
                import aligned
                import resident_vision
                from planning import check_assets
                check_assets()
                data = resident_vision.control(args.operation)
                if args.operation=="start":
                    data["healthy"] = data["running"] and data["resource"]["available"]
            else:
                data = feedback_command(args.operation,out)
            report[name] = data
            print(name,json.dumps({k:v for k,v in data.items() if k not in
                  ("roles","provider_original","provider_cache_isolated","version","reader_hash")},
                  ensure_ascii=False),flush=True)
            if data.get("healthy") is False:
                errors[name] = "not_ready"
        except Exception as e:
            errors[name] = site.reason(e)
    report.update(ended_ns=time.monotonic_ns(),errors=errors)
    site.save(out/"receipt.json",report)
    if errors:
        print("常驻服务检查未通过",errors,file=sys.stderr)
    print("回执",out/"receipt.json")
    return 3 if errors else 0


@contextlib.contextmanager
def inputs(module, record, *, vision, release_vio):
    """Scope preflight bindings to this CLI process. All decisions, original
    command counting, mode/endpoint discovery and maintenance checks stay intact.
    Neither native invoke() nor signal acquisition during control uses these hooks.
    """
    import resident_feedback as feedback
    site = module.site
    old = module.collect
    old_read = module.a4_gpu3.read
    if vision:
        import resident_vision
        module.a4_gpu3.read = resident_vision.read
    opened = None

    def collect(fd,out,wire,**options):
        nonlocal opened
        check(not options.get("timed"),"timed_reader_not_resident")
        with feedback.Window(fd,wire) as session:
            opened = (fd,wire)
            record.setdefault("feedback_windows",[]).append(dict(pid=session.ready["pid"],
                reader=session.ready["reader"],vio=session.vio_pid,reused=session.ready["reused"],
                lease=session.token))
            print("本机只读反馈","复用" if session.ready["reused"] else "启动",
                  session.ready["reader"],"正在采集本轮新数据。",flush=True)
            previous = site.states,site.vio
            site.states,site.vio = session.states,session.vio
            try:
                return old(fd,out,wire,**options)
            finally:
                site.states,site.vio = previous

    module.collect = collect
    try:
        yield
    finally:
        module.collect = old
        module.a4_gpu3.read = old_read
        if opened is not None and release_vio:
            feedback.detach(*opened)

