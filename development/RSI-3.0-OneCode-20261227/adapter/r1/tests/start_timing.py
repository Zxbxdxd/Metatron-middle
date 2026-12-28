"""Use an archived measured stance for local first-request timing. No owner."""
import json, hashlib, sys, pathlib, struct
import numpy as np
sys.path.insert(0,str(pathlib.Path(__file__).resolve().parent))
import closed_loop as loop
from common import HEAD,ROOT,signature
import binding

if __name__=="__main__":
    exe,folder,ms=pathlib.Path(sys.argv[1]).resolve(),pathlib.Path(sys.argv[2]).resolve(),int(sys.argv[3])
    folder.mkdir(mode=0o700)
    d=ROOT/"data/hardware/chair3-preflight-s0-bovo1qwo"
    f=d/"takeover-sample.json"
    assert signature(f)==json.loads((d/"return-audit.json").read_bytes())["files"][f.name]
    s=json.loads(f.read_bytes())
    s.update(seq=1,tau=np.zeros(29),current=np.zeros(12))
    b=binding.verify_local()
    with loop.client(exe,folder) as (proc,channel):
        proc.stdin.write(HEAD.pack(-37,ms,0,0,0,0)+loop.payload(s));proc.stdin.flush()
        wall,cost,warmed,peak,committed,ack=HEAD.unpack(loop.pipe_read(proc.stdout,HEAD.size))
        target=loop.pipe_read(proc.stdout,29*8)
        assert committed==ack==0 and np.isfinite(np.frombuffer(target,"<f8")).all()
    note=dict(sample=signature(f),engine_id=signature(loop.MT/loop.SOURCE),executable=signature(exe),
              idle_ms=ms,worker_ms=cost/1e6,first_ms=wall/1e6,warm_polls=warmed,
              peak_warm_ms=peak/1e6,proposal_digest=hashlib.sha256(target).hexdigest(),
              timely=wall<19_500_000,committed=committed,ack=ack,device_output=False)
    (folder/"result.json").write_text(json.dumps(note,indent=2)+"\n")
    print(note)
