"""CPU-only first-input and reference transition check. No controller or device."""
from pathlib import Path
import io,json,os,socket,struct,subprocess,sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from common import HERE,ROOT,FRAME,STATIC,HEAD,SPREAD,NS,inside,np,signature,site,stream_recv,clock
import reference as ref,field_mount,binding,standing_spread,ready_service,terminal_feedback
from torso_target import level_torso

def unpack(blob):
    f=io.BytesIO(blob)
    out={}
    for i in range(37):
        name,flag,*dims=f.readline().decode().split()
        shape=tuple(map(int,dims))
        dtype=np.dtype("?" if int(flag) else "<f4")
        assert name not in out
        out[name]=np.frombuffer(f.read(int(np.prod(shape))*dtype.itemsize),dtype).reshape(shape)
    goal=np.frombuffer(f.read(),"<f8").reshape(5,4,4)
    return out,goal

def fixture(z):
    t=clock()
    raw=struct.pack("<12q",1,1,1,t,t,t,t,t,t,t,t,8)+np.r_[z,np.zeros(36)].astype("<f8").tobytes()
    assert len(raw)==FRAME
    return raw

def probe(exe,z):
    a,b=socket.socketpair(type=socket.SOCK_SEQPACKET)
    ctrl,loader=socket.socketpair()
    with a,b,ctrl,loader:
        ctrl.settimeout(35)
        worker=subprocess.Popen([sys.executable,"-IBu",HERE/"reference.py",str(a.fileno()),str(loader.fileno())],
              pass_fds=(a.fileno(),loader.fileno()),env=dict(site.ENV,CUDA_VISIBLE_DEVICES=""),
              stdin=subprocess.DEVNULL)
        a.close();loader.close()
        try:
            assert stream_recv(ctrl)==ref.startup_binding(field_mount.profile())
            data=subprocess.check_output([exe,str(b.fileno())],input=fixture(z),pass_fds=(b.fileno(),),timeout=12)
        finally:
            b.close();ctrl.close()
            assert worker.wait(timeout=10)==0
    return unpack(data)

def verify(exe):
    src=ROOT/"data/validation/s0-start-input-20261228/upright/level-measured"
    assert signature(HERE/"torso_target.py")=="c1fba87e6e67742b376feed91e4542a784edd71e11c08041cfea44e03204db6d"
    assert signature(src/"primary/first37.npz")=="1326b0a0ace8f8b20a2ab02cb15d17fa2dd4ee96f84e4c8d7df227b1163954e9"
    assert signature(src/"primary/samples.npz")=="897877cc698cd9fc707066fc6ec4382e57a1fa49b5ea968e10fd7133ed5fd3f9"
    assert signature(src/"five.npz")=="545956cc8f05518a5085e97dfbd2d4a7aa2da1b23bdc495b966650e7acbb5f78"
    with np.load(src/"primary/samples.npz",allow_pickle=False) as f:z=f["signals"][0].copy()
    with np.load(src/"five.npz",allow_pickle=False) as f:
        measured=f["measured"].copy()
        expected=f["goal"].copy()
    actual,goal=probe(exe,z)
    with np.load(src/"primary/first37.npz",allow_pickle=False) as f:
        assert len(actual)==37 and set(actual)==set(f.files)
        for key,x in actual.items():
            assert x.shape==f[key].shape and x.dtype==f[key].dtype,key
            np.testing.assert_array_equal(x,f[key],err_msg=key)
    np.testing.assert_array_equal(goal,expected)
    np.testing.assert_array_equal(goal[1:],measured[1:])
    np.testing.assert_array_equal(goal[:,:3,3],measured[:,:3,3])
    bundle=binding.verify_local()
    s=dict(seq=1,mapped=6_000_000_000,q=z[:29],dq=z[29:58],imu=z[87:94],root=z[94:97],velocity=z[97:],
           fingers=np.zeros(12),rates=np.zeros(12))
    lane=ref.FieldLane(bundle)
    unaccepted=lane.propose(dict(s,root=s["root"]+np.array([.01,0.,0.])),0,STATIC,0,0)
    assert lane.live is None and lane.last_ack==0
    state=dict(s,seq=2)
    packet=lane.propose(state,0,STATIC,0,0)
    assert unaccepted[HEAD.size:]!=packet[HEAD.size:]
    np.testing.assert_array_equal(lane.pending[1].last,expected)
    original=ref.Lane(bundle)
    original.propose(s,0,STATIC,0,0)
    changed=sorted(k for k in actual if k.startswith("masked_mimic_") and
                   not np.array_equal(actual[k],original.prompt.inputs[k]))
    assert changed==["masked_mimic_local_ref_rot","masked_mimic_ref_rot","masked_mimic_style_pose_samples"]
    held=lane.propose(dict(s,seq=3,root=s["root"]+np.array([.002,0.,0.])),2,STATIC,0,0)
    assert held[HEAD.size:]==packet[HEAD.size:]
    assert np.array_equal(lane.live.last,expected)
    # An accepted static reference and the O preview must have the same first window.
    folder=ROOT/"data/hardware/chair3-preflight-s0-um7holii"
    import local_diagnosis
    start=local_diagnosis.read_sample(folder,"spread-input.json")
    start["seq"]=1
    lane=ref.FieldLane(bundle)
    origin=lane.propose(start,0,STATIC,0,0)
    start["anchor"]=lane.pending[1].last.copy()
    p=ready_service.new_robot(bundle,start);p.prepare();p.passive_fingers=p.track_palms=True
    plan=standing_spread.plan(p,start)
    lane.load(ref.path_bytes(SPREAD,7,plan.parts,terminal_feedback.HAND_XYZ))
    next_packet=lane.propose(dict(start,seq=2),1,SPREAD,7,0)
    assert origin[HEAD.size:]==next_packet[HEAD.size:]
    np.testing.assert_array_equal(lane.live.last,start["anchor"])
    print(json.dumps(dict(profile=ref.START_PROFILE,identical_tensors=37,changed_from_previous=changed,
        same_initial_O_window=True,same_hold=True,discarded_draft=True,command_output=0,physical_acceptance=None)))

if __name__=="__main__":verify(sys.argv[1])
