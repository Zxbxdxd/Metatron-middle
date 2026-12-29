"""Inspect the installed graph contracts and historical records. No network or controller launch."""
from pathlib import Path
import hashlib
import json
import os
import sys
import tarfile
import re
import yaml

os.environ.update(CUDA_VISIBLE_DEVICES="",OMP_NUM_THREADS="1",OPENBLAS_NUM_THREADS="1")
import numpy as np
import onnxruntime as ort
dest=Path(__file__).resolve().parent
rt=dest.parents[1]
root=rt.parents[3]
sys.path[:0]=[str(rt),str(root/"data/validation/rsi-compact-20261224/sim-deps")]
from station import TRACE,POLICY,audit,ensure
from scipy.spatial.transform import Rotation
import mujoco as mj
sensor=root/'data/hardware/put_cup-20261217/metatron'
native=root/'data/local-runtime/metatron/ProtoMotions/deployment/native'
inc=native/'include/protomotions/deployment'
hardware=root/'data/hardware'
evidence=rt/'evidence'
BASE="fw5s6e7d"

def sha(file):
    with file.open("rb") as f:
        h=hashlib.sha256()
        for block in iter(lambda:f.read(1<<20),b""):h.update(block)
        return h.hexdigest()
def jsonfile(f):return json.loads(f.read_bytes())
def sidecar(f):return yaml.safe_load(f.read_bytes())
def pin(b):return hashlib.sha256(b).hexdigest()
def onnx(name):
    o=ort.SessionOptions()
    o.intra_op_num_threads=o.inter_op_num_threads=1
    o.graph_optimization_level=ort.GraphOptimizationLevel.ORT_DISABLE_ALL
    return ort.InferenceSession(str(sensor/name),sess_options=o,providers=["CPUExecutionProvider"])

def contract():
    files=['robot37.fp32.plan','fk.fp32.plan','generic/unified_pipeline.onnx','fk.onnx','robot.xml',
           'engine37.o','engine37.cpp','generic/unified_pipeline.yaml','fk.yaml','robot37.json',
           'build/libprotomotions_deployment.a','build/libprotomotions_metatron_v1_engine.a']
    hashes={n:sha(sensor/n) for n in files}
    cfg=jsonfile(sensor/'robot37.json')
    scene=sidecar(sensor/'generic/unified_pipeline.yaml')
    fk=sidecar(sensor/'fk.yaml')
    for key,path in [('plan_sha256',files[0]),('fk_sha256',files[1]),('graph_sha256',files[2])]:
        ensure(hashes[path]==cfg[key],"model changed")
    ensure(cfg['control']==scene['control'] and scene['metadata']['onnx_sha256']==cfg['graph_sha256']
           and scene['dt']==scene['timing']['control_dt']==.02,"graph sidecar")
    for key,count in [('joint_names',29),('body_names',33)]:
        ensure(scene[key]==fk[key]==cfg[key] and len(set(fk[key]))==count,"order")
    ensure(scene["robot"]["anchor_body_name"]==fk["anchor_body_name"]=="torso_link" and
           scene["robot"]["anchor_body_index"]==fk["anchor_body_index"]==16,"anchor")
    plan=onnx('generic/unified_pipeline.onnx')
    declared={item['name']:item for item in scene['policy_inputs']}
    inputs={a.name:a for a in plan.get_inputs()}
    def batch1(t):
        ensure(t.shape[0] in (1,"batch_size"),"unexpected batch dimension")
        return [1]+t.shape[1:]
    manifest=(inc/'metatron_v1_contract.hpp').read_text()
    native_inputs=re.findall(r'\{"([a-z0-9_]+)", \{([^}]+)\}, (\d+), (true|false)\}',manifest)
    ensure(len(native_inputs)==39,"C++ contract")
    mapping=[30,*range(2,30),*range(31,39)]
    matches=[]
    for j,slot in enumerate(mapping):
        key,dims,rank,b=native_inputs[slot]
        shape=[int(k) for k in dims.split(',')][:int(rank)]
        if j==0:
            ensure(key=='raw_action_history' and shape==[1,9,29],"incoming slot")
            key,shape='current_action',[1,29]
        dtype='bool' if b=='true' else 'float32'
        ensure(declared[key]['dtype']==dtype and inputs[key].type==('tensor(bool)' if b=='true' else 'tensor(float)') and
               batch1(inputs[key])==shape==declared[key]['shape'],"input "+key)
        matches.append(dict(name=key,native_slot=slot,shape=shape,dtype=dtype))
    ensure(len(inputs)==len(declared)==len(matches)==37 and set(inputs)=={m['name'] for m in matches},"layout")
    ensure(declared["current_action"]["steps_back"]==[1] and
           declared["noisy_historical_raw_actions"]["steps_back"]==list(range(2,10)),"action time")
    outputs={a.name:batch1(a) for a in plan.get_outputs() if a.type=="tensor(float)"}
    ensure(outputs=={k:[1,29] for k in ("actions","joint_pos_targets","stiffness_targets","damping_targets")},"output")
    model=mj.MjModel.from_xml_path(str(sensor/'robot.xml'))
    ensure([model.joint(int(j)).name for j in model.actuator_trnid[:29,0]]==cfg['joint_names'],"physical axis order")
    chk=[native.parent/'README.md']+[native/'docs'/(k+'.md') for k in ('metatron_v1_native','metatron_v1_policy','metatron_export_verification','architecture','packet_gap_safety')]
    info=dict(hashes=hashes,official_docs={str(f.relative_to(native.parent)):sha(f) for f in chk},
              inputs=matches,outputs=outputs,model_anchor=fk["anchor_body_name"],joint_order=cfg["joint_names"],
              sensors=scene["sensors"],dt_s=scene["dt"],reference_runtime=cfg["tensorrt"],
              onnx_batch=inputs["current_action"].shape[0],engine_batch=1)
    return cfg,model,info


def baseline():
    pins=evidence/'stand-fw5s6e7d/runtime.sha256'
    old=jsonfile(hardware/('chair3-preflight-s0-'+BASE)/'receipt.json')
    ensure(sha(pins)==old["binding"]["source"],"wrong baseline")
    matches={}
    with tarfile.open(evidence/'ev87zjsh/before.tar.gz') as source:
        for line in pins.read_text().splitlines():
            checksum,relative=line.split('  ',1)
            if '/runtime3/' not in relative:continue
            name=Path(relative).name
            options=[evidence/'stand-fw5s6e7d'/name,evidence/'ivqeh9j0'/name,rt/name]
            proof=next((str(p.relative_to(rt)) for p in options if p.is_file() and sha(p)==checksum),None)
            if not proof and name in source.getnames() and pin(source.extractfile(name).read())==checksum:
                proof="evidence/ev87zjsh/before.tar.gz#"+name
            ensure(proof,"missing baseline "+name)
            matches[name]=dict(path=proof,sha256=checksum)
    ensure(matches["owner"]["sha256"]==old["binding"]["host"],"wrong baseline binary")
    return matches

def run(label,model,engine,cfg):
    folder=hardware/("chair3-preflight-s0-"+label)
    receipt=jsonfile(folder/"receipt.json")
    n=receipt["native"]
    result=audit(folder,n,True)
    ensure(n==jsonfile(folder/"native.json"),"native changed")
    for key in ("graph","plan","fk"):
        ensure(receipt['binding'][key]==cfg[key+"_sha256"],"model identity")
    body=[row for row in TRACE.iter_unpack((folder/"writes.bin").read_bytes()) if row[0]!=3]
    returned=np.array([r[11] for r in body],np.int64)
    policies=[r for r in POLICY.iter_unpack((folder/"policy.bin").read_bytes()) if r[6]==2]
    measured=np.asarray([r[13:42] for r in body])
    wxyz=np.asarray([r[-7:-3] for r in body])
    q=Rotation.from_quat(np.roll(wxyz,-1,axis=1))
    torso=q*Rotation.from_euler("ZXY",measured[:,12:15])
    off=np.stack([-.0039635*np.cos(measured[:,12]),-.0039635*np.sin(measured[:,12]),
                  np.full(len(body),.044)],axis=1)
    official=q.apply(off)
    data=mj.MjData(model)
    data.qpos[:3]=0. # identical origin to runtime3/robot.hpp
    byname={key:model.body(key).id for key in cfg["body_names"]}
    xi=byname["torso_link"]
    transforms=[]
    for j,row in enumerate(body):
        data.qpos[3:7]=wxyz[j]
        data.qpos[7:]=measured[j]
        mj.mj_kinematics(model,data)
        transforms.append(np.r_[data.xpos[xi],np.roll(data.xquat[xi],-1)])
    arr=np.stack(transforms)
    yaw=torso.as_euler("ZYX")[:,0]
    torso_diff=(Rotation.from_quat(arr[:,3:]).inv()*torso).magnitude()
    offsets=1000*np.linalg.norm(official-arr[:,:3],axis=1)
    errors=[];baseline_errors=[]
    # Feed the existing CPU FK graph measured arm, waist and leg angles.
    # No simulator dynamics, device access, target generation or policy replay.
    for k in np.flatnonzero([r[0]==1 for r in body]):
        args=dict(noisy_dof_pos=measured[k:k+1].astype("f"),noisy_anchor_rot=arr[k:k+1,3:].astype("f"))
        for xy,err in ((official,errors),(arr[:,:3],baseline_errors)):
            args["noisy_anchor_pos"]=xy[k:k+1].astype("f")
            pos,rot=engine.run(["body_pos","body_rot"],args)
            err.append(np.linalg.norm(pos[0,0])*1000)
    wire=np.array([r[100:187] for r in body],dtype="f")
    gains=np.array(cfg["control"]["stiffness"]+cfg["control"]["damping"],dtype="f")
    ensure(np.all(wire[:,29:]==gains),"gain drift")
    stamps=np.asarray([r[5] for r in policies])
    idx=np.searchsorted(returned,stamps)
    ensure(np.array_equal(returned[idx],stamps),"unpaired writes")
    prev=np.unwrap(yaw[idx])
    # At the write epoch only. The full historical actor input was not logged.
    filtered=[];s=prev[0]
    for x in prev:
        s+=(1-np.exp(-.02/.5))*(x-s)
        filtered.append(s)
    def summary(a):return np.percentile(a,[0,50,95,99,100]).tolist()
    return dict(run=label,actor_input_ns=stamps.size,accepted_native=n["accepted"],
        on_wire_gains_exact=True,receipt_binding=receipt["binding"],history=n["history_commits"],
        holds=n["hold_packets"],active_writes=len(body),delivery_unknown=n["unknown"],
        max_torso_rotation_difference_rad=float(max(torso_diff)),anchor_difference_mm=summary(offsets),
        original_pelvis_reconstruction_mm=summary(baseline_errors),reference_pelvis_reconstruction_mm=summary(errors),
        measured_heading_range_deg=float(np.ptp(np.degrees(prev))),
        proxy_heading_reference_change_deg=float(np.max(np.abs(np.degrees(np.array(filtered)-prev[0])))),
        raw_to_commit_ms=summary((stamps-np.asarray([r[1] for r in policies]))*1e-6),
        policy_spacing_ms=summary(np.diff(stamps)*1e-6),
        position_spacing_ms=summary(np.diff(returned)*1e-6),
        operator_X=n["key_X_ns"]!=0,damping=n["damping_returned"],
        source_gaps=n["source_gaps"],receive_gaps=n["rx_gaps"],prefix=result.get("verified_prefix"))

if __name__=="__main__":
    cfg,m,info=contract()
    info['baseline']=baseline()
    fk=onnx('fk.onnx')
    info["sessions"]=[run(n,m,fk,cfg) for n in (BASE,'o1ywnvhj','kascb5c2')]
    (dest/"deployment.json").write_text(json.dumps(info,ensure_ascii=False,indent=2,allow_nan=False))
    for v in info["sessions"]:
        print(v["run"],v["accepted_native"],"rot",v["max_torso_rotation_difference_rad"],
              "pelvis error mm",v["original_pelvis_reconstruction_mm"],"->",v["reference_pelvis_reconstruction_mm"],
              "yaw",v["measured_heading_range_deg"],"timing",v["raw_to_commit_ms"])

