"""Exercise the real R1 orchestration with all hardware capabilities replaced by fail-fast fakes."""
from pathlib import Path
import argparse
import contextlib
import json
import sys
import tempfile
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import entry,field_host,receipt_report,local_verify
from common import ROOT, PROJECT, HERE, NS
import binding,session
import prepare,run_custody,reboot,resident_services,reboot_recovery,console

def forbidden(*args,**kw):raise AssertionError("unexpected access to a device path")
def empty(*args,**kw):return None

def test_prepare():
    info,program,tools=binding.load(PROJECT/"delivery/OneCode-chair-approach-grip-g0010.zip")
    entrypoint=session.Entry(None,info,program,tools)
    sample=json.loads((ROOT/"data/hardware/chair3-preflight-s0-07c6in6t/before.json").read_bytes())
    with tempfile.TemporaryDirectory() as folder,contextlib.ExitStack() as stack:
        root=Path(folder)
        h=root/"data/hardware";h.mkdir(parents=True)
        def change(module,key,data):stack.enter_context(patch.object(module,key,data))
        def mock(obj,**values):
            for key,value in values.items():change(obj,key,value)
        mock(field_host,verify=lambda *_:{},invoke=forbidden,PENDING=h/"pending")
        mock(field_host.site,ROOT=root,exclusive=lambda:contextlib.nullcontext(-1),
             field_read=NS(wire=lambda:sample["wire"]),ssh_check=empty,command=forbidden)
        mock(field_host.meta,query_mode=lambda fd:sample["mode_detail"])
        mock(field_host.shared,collect=lambda *a,**k:sample)
        mock(run_custody,collect_abandoned=empty,check_previous=empty,start=forbidden)
        mock(resident_services,inputs=lambda *a,**k:contextlib.nullcontext())
        mock(reboot,before_services=empty)
        mock(prepare,foreground=lambda:True,ensure_network=empty,ensure_login=empty)
        mock(reboot_recovery,recover=lambda s,*args:(s,h))
        mock(console,display=empty)
        mock(entrypoint,warm_reference=forbidden,serve=forbidden,prepare=forbidden)
        mock(field_host.sp,Popen=forbidden,check_output=forbidden)
        with patch.dict(field_host.os.environ,{"SSH_CLIENT":"","SSH_CONNECTION":""}):
            code=field_host.run("onecode",package=info,entry=entrypoint,prepare_only=True)
        receipts=list(h.glob("*/receipt.json"))
        assert code==0 and len(receipts)==1
        report=receipt_report.analyze(receipts[0].parent)
        assert report["preparation_completed"] and report["preparation_only"] and not report["captures"]
        assert not (receipts[0].parent/"native.json").exists()


def test_cli():
    with patch.object(field_host,"run",forbidden),patch.object(entry,"verify_local",forbidden):
        for args in (["--offline","--feet"],["--report","--feet"],["--prepare","--spread-5"],
                     ["--verify-standby","--track-palms"],["--offline","--login"],
                     ["--sim","--track-palms"],["--prepare","--to-view"],
                     ["--offline","--to-view"],["--diagnose","--to-view"],
                     ["--diagnose","--login"],["--diagnose","--feet"],
                     ["--feet","--full-grip","--to-view"],["--prepare","--full-grip"],
                     ["--offline","--full-grip"],["--verify-standby","--full-grip"],
                     *([mode,"--hands-clear"] for mode in ("--prepare","--verify-standby","--posture",
                             "--check","--offline","--diagnose","--sim","--sim-plan"))):
            with patch.object(sys,"argv",["r1-chair.sh",*args]):
                try:entry.main()
                except (ValueError,SystemExit):pass
                else:raise AssertionError("mixed authority")
    for flags in ([],["--hands-clear"]):
        with patch.object(field_host,"run",return_value=6) as official,patch.object(entry,"verify_local",return_value=None),\
                patch.object(sys,"argv",["r1-chair.sh","--feet","--login","--full-grip",*flags]):
            assert entry.main()==6
            assert official.call_args.args==("onecode",)
            selected=official.call_args.kwargs["entry"]
            assert selected.full_grip and selected.spread and selected.track_palms and not selected.to_view
            assert selected.hands_clear is bool(flags)
        with patch.object(field_host,"run",return_value=7) as run,patch.object(entry,"verify_local",return_value=None),\
                patch.object(sys,"argv",["r1-chair.sh","--feet","--login","--spread-5","--track-palms","--to-view",*flags]):
            assert entry.main()==7
            call=run.call_args
            item=call.kwargs["entry"]
            assert call.args==("onecode",) and call.kwargs["hands_clear"] is bool(flags)
            assert item.hands_clear is bool(flags) and item.to_view and item.spread and item.track_palms
            assert not item.full_grip
    for k in ("..","../hardware","/tmp","12345678/","0000000","x"*100):
        try:receipt_report.locate(k)
        except ValueError:pass
        else:raise AssertionError("invalid run selector")
    # Even a file replacement of identical length is detected by content checking.
    with tempfile.TemporaryDirectory() as folder:
        r=Path(folder)
        (r/"body").write_bytes(b"abc")
        manifest=r/"manifest"
        manifest.write_text("ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad  body\n")
        with patch.object(local_verify,"ROOT",r):
            assert local_verify.verify_list(manifest)["files"]==1
            (r/"body").write_bytes(b"def")
            try:local_verify.verify_list(manifest)
            except ValueError:pass
            else:raise AssertionError("modified asset admitted")


if __name__=="__main__":
    test_cli()
    test_prepare()
    print("PASS prepare cannot start owner, warm S0, open imaging, create a writer or alter a file pin")

