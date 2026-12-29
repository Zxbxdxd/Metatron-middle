"""Check that the next independent passive reader sees both hands. No control topics."""
from pathlib import Path
import os
import sys
import threading
import tempfile
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import resident_feedback as rf
site = rf.site
if __name__=='__main__':
    site.verify_list(Path(__file__).resolve().parents[1]/'runtime.sha256')
    os.umask(0o077)
    with site.exclusive() as fd:
        rf.check(not os.path.lexists(rf.ROOT.parent/"g0001-owner-unreconciled"),"pending_owner_review")
        wire=site.field_read.wire()
        site.ssh_check()
        out=Path(tempfile.mkdtemp(prefix="chair3-resident-feedback-",dir=site.ROOT/"data/hardware"))
        print(out)
        event=threading.Event()
        event.set()
        status = rf.probe(fd,wire)
        rf.detach(fd,wire)
        rows,detail=site.states(fd,out,event)
        result=dict(standalone=detail,counts={k:len(v) for k,v in rows.items()},resident=status,
                    motor_writers=0,captures=0,control=False)
        site.save(out/"receipt.json",result)
        print(result)
        rf.check(detail["complete"] and status["complete"] and status["pairing"]["full"]
                 and all(v>=6 for v in status["span_s"].values()) and
                 all(len(rows[s])>0 for s in rf.NAMES),"incomplete_feedback_handoff")

