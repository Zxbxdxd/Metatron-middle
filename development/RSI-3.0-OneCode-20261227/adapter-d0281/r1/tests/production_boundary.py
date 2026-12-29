"""Exercise the real R1 orchestration with all hardware capabilities replaced by fail-fast fakes."""
from pathlib import Path
import argparse
import contextlib
import json
import sys
import socket
import tempfile
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import entry,field_host,receipt_report,local_verify
from common import ROOT, PROJECT, HERE, NS
import binding,session
import ready_service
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
            assert selected.full_grip and not selected.spread and selected.track_palms and not selected.to_view
            assert selected.hands_clear is bool(flags)
        with patch.object(field_host,"run",return_value=6) as optional,patch.object(entry,"verify_local",return_value=None),\
                patch.object(sys,"argv",["r1-chair.sh","--feet","--login","--full-grip","--spread-5",*flags]):
            assert entry.main()==6
            selected=optional.call_args.kwargs["entry"]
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


def test_frame_leases(local_pair=None):
    """Fake leases and a private message channel. No camera, DDS or SSH."""
    def pair(stack):
        if local_pair is not None:
            source,dest=local_pair()
            return stack.enter_context(source),stack.enter_context(dest)
        class Packets:
            payload=None
            def send(self,raw):
                assert self.payload is None
                self.payload=raw
            def settimeout(self,value):self.timeout=value
            def gettimeout(self):return self.timeout
            def recv(self,size,flags=0):
                assert flags in (0,socket.MSG_PEEK)
                data=self.payload[:size]
                if not flags:self.payload=None
                return data
        channel=Packets()
        return channel,channel
    info,program,tools=binding.load(PROJECT/"delivery/OneCode-chair-approach-grip-g0010.zip")
    events=[]
    class Boundary(Exception):pass
    class Lens:
        def __init__(self,folder,trace):self.trace=trace
        def once(self,bundle,peer):
            i=self.trace["session_frame"]
            assert peer.gettimeout()==180
            assert peer.recv(64)==bytes([i])*32  # the V1 peek must not consume a byte
            events.append(("at_key_boundary",i))
            raise Boundary
    def prewarm(op):
        assert op=="start";events.append(("warm",0))
        return dict(running=True,busy=False,resource=dict(available=True),version="mock",
                    pid=1,workers=dict(sam3=2,wapr=3),reused=True)
    @contextlib.contextmanager
    def lease(folder):
        i=int(folder.name[-1]);events.append(("open",i))
        model=NS(proc=NS(poll=empty),used=False,scope="mock-"+str(i),
                 boot=dict(version="mock",pid=1,workers=dict(sam3=2,wapr=3)))
        try:yield model
        finally:events.append(("close",i))
    with tempfile.TemporaryDirectory() as tmp,contextlib.ExitStack() as stack:
        def change(target,k,fn):stack.enter_context(patch.object(target,k,fn))
        app=session.Entry(None,info,program,tools,track_palms=True,full_grip=True)
        change(app,"check_reference",empty)
        change(session.resident_vision,"control",prewarm)
        change(ready_service,"Once",lease)
        change(ready_service,"SingleFrame",Lens)
        def prompt(peer,raw):
            h=ready_service.HEAD.unpack(raw)
            assert h[0]==ready_service.EXPOSE
            if h[2]==1:
                assert host.worker is first and events.count(("open",1))==1
            events.append(("prompt",h[2]))
            peer.send(bytes([h[2]])*32)
        change(ready_service,"write",prompt)
        rec=dict(capture_attempts=0,captures=0)
        app.prepare(stack,-1,Path(tmp),rec,False)
        assert app.vision_ready and events==[("warm",0),("open",1)]
        host=app.service
        first=host.worker
        assert rec["first_view_session"]["scope"]==first.scope and not first.used
        assert not host.active and not host.frame and not host.issued
        host.check_first_view()
        host.alive=empty
        host.peer,host.camera=pair(stack)
        events.append(("mock_takeover",0))
        for i in (1,2,3):
            # Isolated pre-exposure boundaries, not a resumed task.
            host.epoch=i-1
            if i==3:
                host.view=dict(frame_id="old",stale=True)
                rec.update(landing=dict(quiet_s=.5),walk_result=dict(frame_invalidated="old"))
            try:host.capture()
            except Boundary:pass
            else:raise AssertionError("mock shutter returned data")
            assert events[-3:]==[("prompt",i),("at_key_boundary",i),("close",i)]
            assert events[-4]==(("mock_takeover",0) if i==1 else ("open",i))
            try:host.capture()
            except ValueError:pass
            else:raise AssertionError("same epoch allowed twice")
        assert rec["captures"]==rec["capture_attempts"]==0
    for i in (1,2,3):assert events.count(("close",i))==events.count(("open",i))==1
    print("PASS mocked GPU prewarm and V1 open before takeover, V1 packet preserved, V2/V3 separate, no image",events)

    for case in ("cancel","expired","changed","loss_at_V","early_fail"):
        events.clear()
        with tempfile.TemporaryDirectory() as tmp,contextlib.ExitStack() as stack:
            def change(target,k,fn):stack.enter_context(patch.object(target,k,fn))
            app=session.Entry(None,info,program,tools,track_palms=True,full_grip=True)
            change(app,"check_reference",empty)
            change(session.resident_vision,"control",prewarm)
            change(ready_service,"SingleFrame",Lens)
            @contextlib.contextmanager
            def altered(folder):
                with lease(folder) as worker:
                    if case=="changed":worker.boot["pid"]=2
                    yield worker
            change(ready_service,"Once",altered)
            rec=dict(capture_attempts=0,captures=0)
            try:
                app.prepare(stack,-1,Path(tmp),rec,False)
                host=app.service
                host.alive=empty
                if case=="cancel":
                    stack.close()
                    assert events==[("warm",0),("open",1),("close",1)]
                    continue
                if case=="early_fail":
                    host.worker.proc.poll=lambda:1
                    app.reference=(NS(poll=empty),None,None)
                    rec["reference_ready"]=True
                    change(session.sp,"Popen",forbidden)
                    app.serve(["no-owner","--feet"],(),{})
                if case=="expired":host.worker.proc.poll=lambda:1
                if case=="loss_at_V":
                    host.peer,host.camera=pair(stack)
                    def lose(peer,raw):
                        host.worker.proc.poll=lambda:1
                        peer.send(b"v")
                    change(ready_service,"write",lose)
                host.capture()
            except ValueError as error:
                assert str(error)==("vision_resident_changed" if case=="changed" else
                                     "first_view_session_unavailable"),str(error)
            else:raise AssertionError("stale lease accepted")
            finally:assert rec["capture_attempts"]==rec["captures"]==0
        assert events==[("warm",0),("open",1),("close",1)],events
    print("PASS early cancellation, expired or replaced worker, lost lease at V, no second V1 lease")


if __name__=="__main__":
    test_cli()
    test_prepare()
    if sys.argv[1:]==["--local-seqpacket"]:
        test_frame_leases(lambda:socket.socketpair(socket.AF_UNIX,socket.SOCK_SEQPACKET))
    else:
        test_frame_leases()
    print("PASS prepare cannot start owner, warm S0, open imaging, create a writer or alter a file pin")

