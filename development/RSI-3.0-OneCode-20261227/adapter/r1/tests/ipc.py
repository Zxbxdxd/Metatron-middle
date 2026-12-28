"""Headless integration of packet conversion and the live prompt-only worker. No physical outputs."""
from pathlib import Path
import sys,os,subprocess as sp,hashlib,contextlib,tempfile,select
os.environ["CUDA_VISIBLE_DEVICES"]=""
sys.path.insert(0,str(Path(__file__).resolve().parent))
import chain
from common import *
from reference import path_bytes,PROMPT_BYTES,startup_binding
import field_mount
from ready_service import walk_path,new_robot

def encoded(s):
    t=clock()
    return struct.pack("<12q",s["seq"],1,1,t,t,t,t,t,t,t,t,8)+np.r_[s['q'],s['dq'],np.zeros(29),
                    s['imu'],s['root'],s['velocity'],s['fingers'],s['rates'],np.zeros(12)].astype('<f8').tobytes()

def main(exe):
    from g0010 import build,SRC
    p,s,jobs=build()
    q=np.load(SRC/'trajectory.npz')["initial"]
    s.update(q=q[p.walker.q],root=q[:3],imu=np.r_[q[3:7],0.,0.,0.])
    exercise(exe,s,jobs)

def exercise(exe,s,jobs):
    with tempfile.TemporaryDirectory() as tmp:
        fixture=Path(tmp)/"sample"
        fixture.write_bytes(encoded(s))
        actor,reader=socket.socketpair(socket.AF_UNIX,socket.SOCK_SEQPACKET)
        ctrl,loader=socket.socketpair()
        ctrl.settimeout(35)
        proc=sp.Popen([sys.executable,"-IBu",HERE/"reference.py",str(actor.fileno()),str(loader.fileno())],
                      pass_fds=(actor.fileno(),loader.fileno()),stdin=sp.DEVNULL,
                      env=dict(site.ENV,CUDA_VISIBLE_DEVICES=""))
        actor.close();loader.close()
        client=None
        try:
            assert stream_recv(ctrl)==startup_binding(field_mount.profile())
            client=sp.Popen([exe,str(reader.fileno()),fixture],pass_fds=(reader.fileno(),),stdin=sp.PIPE,stdout=sp.PIPE)
            reader.close()
            def tick(k,n,i,ok=True):
                client.stdin.write(HEAD.pack(k,n,i,int(ok),0,0));client.stdin.flush()
                head=HEAD.unpack(client.stdout.read(HEAD.size))
                response=client.stdout.read(PROMPT_BYTES)
                assert len(response)==PROMPT_BYTES
                return head,response
            _,first=tick(0,0,0)
            for _ in range(3):
                a,b=tick(0,0,0);assert a[4] and b==first
            for kind,segments in jobs:
                token=77+kind
                blob=path_bytes(kind,token,segments)
                started=clock()
                stream_send(ctrl,blob)
                requests=[]
                if kind==WALK:
                    # Run full hold requests against the real C++ prompt
                    # cache while the independent worker is encoding FK11.
                    while not select.select([ctrl],[],[],.002)[0]:
                        before=clock()
                        h,data=tick(STATIC,0,0)
                        requests.append((clock()-before)/1.e6)
                        assert data==first and h[4]==1
                        assert clock()-started<4_000_000_000
                answer=stream_recv(ctrl)
                if kind==WALK:
                    print("FK11 CPU prefill ms",(clock()-started)/1.e6,
                          "concurrent R1 cached requests",len(requests),
                          "cached P50/P99/max",np.percentile(requests,[50,99,100]),flush=True)
                    assert len(requests)>0
                k,n,c=struct.unpack("<3q",answer[:24])
                assert (k,n)==(kind,token) and answer[24:]==hashlib.sha256(blob).digest()
                phases=[0]*6
                delay=[]
                for i in range(c):
                    dropped=None
                    if i in (0,c//2):_,dropped=tick(k,n,i,False)
                    start=clock();h,data=tick(k,n,i);delay.append((clock()-start)/1.e6)
                    if dropped is not None:assert data==dropped
                    if not i and kind in (RAISE,SPREAD,COMPACT):assert data==first
                    phases[h[2]]+=1
                print("IPC",kind,c,phases,"P50/P99 ms",np.percentile(delay,[50,99]),flush=True)
                if kind==GRIP:assert phases[1:]==[r.n for r,d in segments]
                _,first=tick(0,0,0)
            tick(FREEZE,0,0)
            client.stdin.close()
            assert client.wait(timeout=5)==0
        finally:
            ctrl.close();reader.close()
            if client and client.poll() is None:client.terminate();client.wait()
            if proc.wait(timeout=10)!=0:raise ValueError("reference worker failed")

if __name__=="__main__":main(sys.argv[1])

