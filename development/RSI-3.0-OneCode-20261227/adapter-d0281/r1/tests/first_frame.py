"""Verify R1 first observed pose, all input channels, native gains and CPU outputs."""
from pathlib import Path
import sys,os
os.environ.update(OPENBLAS_NUM_THREADS="1",OMP_NUM_THREADS="1",CUDA_VISIBLE_DEVICES="")
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from common import *
from reference import Lane
import onnxruntime as ort

def check():
    bundle=platform()
    source=PROJECT/'runs/r3-g0010-13316/job/receipt'
    data=np.load(source/'native-control.npz',allow_pickle=False)
    packets=data['packets'];initial=np.load(source/'trajectory.npz',allow_pickle=False)['initial']
    frame=dict(seq=1,mapped=1,q=packets[0,88:117],dq=packets[0,117:146],velocity=np.zeros(3),
               root=initial[:3],imu=np.r_[initial[3:7],0.,0.,0.])
    lane=Lane(bundle)
    lane.propose(frame,0,STATIC,0,0)
    five=lane.pending[1].last
    frozen=np.load(source/'view-reference.npz',allow_pickle=False)['anchor']
    anchor_err=float(np.max(abs(five-frozen)))
    assert anchor_err<1e-7
    cfg=bundle[3]['control']
    seed=((frame['q']-cfg['pd_action_offset'])/cfg['action_scale']).astype('f')
    np.testing.assert_allclose(seed,data['previous_actions'][0],atol=1.e-6,rtol=0)
    d=lane.w.data;idx=lane.w.torso
    values=dict(dof_pos=frame['q'],dof_vel=frame['dq'],root_local_ang_vel=frame['imu'][4:],
                anchor_rot=np.roll(d.xquat[idx],-1),raw_actions=seed)
    x=lane.prompt.inputs
    x['noisy_anchor_pos'][0]=d.xpos[idx];x['current_action'][0]=seed
    for key,v in values.items():
        if key!='raw_actions':x['noisy_'+key][0]=v
        x['noisy_historical_'+key][0]=v
    model=site.METATRON/'generic/unified_pipeline.onnx'
    assert signature(model)==site.GRAPH
    o=ort.SessionOptions()
    o.intra_op_num_threads=o.inter_op_num_threads=1
    net=ort.InferenceSession(str(model),o,providers=['CPUExecutionProvider'])
    assert len(x)==37 and set(x)=={f.name for f in net.get_inputs()}
    q,kp,kd,raw=net.run(['joint_pos_targets','stiffness_targets','damping_targets','actions'],x)
    err=float(np.max(abs(q[0]-data["raw"][0])))
    assert err<1e-4
    np.testing.assert_array_equal(kp[0],np.array(cfg['stiffness'],'f'))
    np.testing.assert_array_equal(kd[0],np.array(cfg['damping'],'f'))
    np.testing.assert_allclose(q[0],np.array(cfg['pd_action_offset'])+raw[0]*cfg['action_scale'],rtol=0,atol=2e-6)
    return dict(scope='archived_g0010_static_initial_only',actor='ONNX CPU',history_seed='measured',
        imu_start_gyro_assumed_zero=True,inputs=len(x),joint_target_max_abs_rad=err,
        gain_match=True,action_map_checked=True,anchor_max_abs=anchor_err,
        camera_access=False,hardware_access=False,physical_acceptance=None)

if __name__=="__main__":print(json.dumps(check(),indent=2))

