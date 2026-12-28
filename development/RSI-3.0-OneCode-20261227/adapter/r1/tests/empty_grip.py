"""Offline-only exercise of r08 grasp geometry from one registered *simulation* view.
The virtual body is expressed in the yaw and XY frame of a known aligned test
case. No assumption of successful landing or visibility. No contact body,
hardware output, real image or grip success decision is present in this test.
"""
import contextlib
import hashlib
import io
import json
import os
import sys
from pathlib import Path
import tempfile
from scipy.spatial.transform import Rotation

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from common import PROJECT,np,NS,ensure,acceptable,compile_plan,GRIP,PHASES,signature,inside
import ready_service
from reference import five_at
from planning import revo_to_rad


def geometry(bundle,s,report):
    from rsi_sim2real.metatron_walk import heading,rz,Reference
    path=PROJECT/"runs/r3-g0010-13316/job/receipt/tools.json"
    observation=json.loads(path.read_bytes())[5]["output"]["observation"]
    aligned=np.array(observation["robot"]["base_T"])
    p=ready_service.new_robot(bundle,s)
    base=p.records()["base"]
    offset=heading(aligned)-heading(base)
    transform=np.eye(4)
    transform[:3,:3]=rz(offset)
    transform[:2,3]=aligned[:2,3]-transform[:2,:2]@base[:2,3]
    frame=dict(s,root=(transform@np.r_[s["root"],1.])[:3],imu=s["imu"].copy(),
               velocity=transform[:3,:3]@s["velocity"],anchor=transform@s["anchor"])
    world=Rotation.from_matrix(transform[:3,:3])*Rotation.from_quat(np.roll(s["imu"][:4],-1))
    frame["imu"][:4]=np.roll(world.as_quat(),1)
    # Feed only the closed simulation observation to its own geometry test.
    # Never publish it on any live observation or approval channel.
    report.update(scope="Counterfactual aligned test pose, empty space. No vision or contact success.",
        registered_fixture_sha256=signature(path),simulated_sensor_seq=s["seq"],
        is_same_exposure_with_virtual_posture=False,virtual_frame_relocated_for_geometry=True,
        robot_or_chair_authority=False,physical_acceptance=None)
    view=observation["vision"]
    with tempfile.TemporaryDirectory() as tmp:
        solver=ready_service.new_robot(bundle,frame)
        ensure(solver.ready,"grip_fixture_not_settled")
        with contextlib.redirect_stdout(io.StringIO()):
            pub,plan=solver.preview(view,Path(tmp)/"geom",native_start=frame["anchor"])
        report["preview"]=pub["assessment"]
        ensure(acceptable(pub["assessment"]) and plan is not None,"grip_fixture_ik")
        segments=compile_plan(plan)
    inv=np.linalg.inv(transform)
    parts=[]
    for ref,digits,goals in segments:
        xyz=(ref.markers@inv[:3,:3].T)+inv[:3,3]
        relative=Reference(xyz,inv[:3,:3]@ref.rotations,ref.yaw-offset,ref.land,(),0)
        relative.correct=(3,4)
        parts.append((relative,digits,{k:inv@h for k,h in goals.items()}))
    report["lengths"]={key:r.n for key,(r,_,_) in zip(PHASES,parts,strict=True)}
    before=five_at(parts[0][0],0)
    report["aligned_wrist_join_mm"]=(1000*np.linalg.norm((before-s["anchor"])[3:,:3,3],axis=1)).tolist()
    ensure(np.allclose(before[:3],s["anchor"][:3],atol=1.e-7,rtol=0),"changed_support_in_grasp_test")
    return parts


def evaluate(plant,model,loader,report):
    from reference import path_bytes
    from common import stream_send,stream_recv
    import struct
    s=plant.measure()
    parts=geometry(plant.bundle,s,report)
    packed=path_bytes(GRIP,203,[(r,d) for r,d,_ in parts])
    stream_send(loader,packed)
    reply=stream_recv(loader)
    n=sum(r.n for r,_,_ in parts)
    ensure(reply==struct.pack("<3q",GRIP,203,n)+hashlib.sha256(packed).digest(),"grasp_protocol")
    origin=plant.d.xpos[plant.origin.walker.feet].copy()
    peak=0.
    i=0
    report["segments"]=[]
    trial=NS(parts=[(r,d) for r,d,_ in parts],raw=dict(paths=[dict(goal=g,label=name)
                for name,(_,_,g) in zip(PHASES,parts,strict=True)]))
    all_rows=[]
    from common import tensors
    layout={k:v for k,v in tensors().items() if k.startswith("masked_mimic_")}
    report["encoded_layout"]=list(layout)
    for phase,(key,(ref,digits,goal)) in enumerate(zip(PHASES,parts,strict=True),1):
        angular=[]
        measured_limit=[]
        before=plant.clip
        for j in range(ref.n):
            state=plant.step(model,GRIP,203,i,n,digits=digits[j],phase=phase)
            all_rows.append(dict(state,commands=digits[j]))
            packed=plant.last_grasp_prompt
            start=0
            for field,target in layout.items():
                end=start+target.nbytes
                target[...] = np.frombuffer(packed[start:end],target.dtype).reshape(target.shape)
                start=end
            ensure(start==len(packed) and np.array_equal(layout["masked_mimic_ref_rot"],
                   layout["masked_mimic_local_ref_rot"]),"rotation_encoding")
            rot=layout["masked_mimic_ref_rot"][0,0,[24,32]]
            intended=ref.rotations[min(j+4,ref.n),3:5]
            angular.append(np.rad2deg(Rotation.from_matrix(
                Rotation.from_quat(rot).as_matrix()@intended.swapaxes(-1,-2)).magnitude()))
            ids=plant.m.actuator_trnid[:29,0]
            residual=np.min(abs(plant.m.jnt_range[ids]-state["q"][:,None]),axis=1)
            measured_limit.append(np.degrees(residual))
            i+=1
            movement=np.linalg.norm((plant.d.xpos[plant.origin.walker.feet]-origin)[:,:2],axis=1)
            peak=max(peak,float(max(movement)))
        measured=ready_service.new_robot(plant.bundle,dict(state,commands=digits[-1]),holding=True)
        err=measured.ops.palm_tracking(goal,measured.sense()["hands"])
        now=five_at(ref,ref.n)
        mounts=measured.walker.measured()[1]
        for a,side in enumerate(("left","right"),3):
            ensure(np.allclose(now[a]@np.linalg.inv(mounts[side]),goal[side],
                          rtol=0,atol=1.e-7),"palm_marker_conversion")
        near=np.min(np.asarray(measured_limit),axis=0)
        gap={plant.m.joint(int(ids[j])).name.split("/")[-1]:round(float(near[j]),3)
             for j in range(15,29) if near[j]<7}
        at_cap=(np.array(angular)>np.degrees(1.0599)).sum(axis=0)
        report["segments"].append(inside(dict(name=key,ticks=ref.n,
              arm_joint_clearance_under_7deg=gap,refiner_increments=plant.clip-before,
              lookahead_rotation_delta_deg=np.asarray(angular)[-1].tolist(),
              rotation_samples_at_cap=at_cap.tolist(),
              ankle_peak_mm=peak*1000,hand_geometry=err,
              digit_max_command_vs_encoder=float(np.max(abs(digits[-1]-state["fingers"]))))))
    ensure(i==n,"incomplete_grasp_simulation")
    report["motion_readbacks"]=ready_service.grip_readbacks(plant.bundle,trial,all_rows)
    report["mount_round_trip_verified"]=True
    report["ticks"]=n
    report["hold_ticks"]=0
    for _ in range(50):
        plant.step(model)
        report["hold_ticks"]+=1
    report["terminal"]="free_space_no_chair"
    report["physical_acceptance"]=None


def actuators(plant,values):
    for j,k in enumerate(("left","right")):
        h=plant.origin.hands[k]
        plant.d.ctrl[h.aids]=revo_to_rad(h.profile,values[6*j:6*j+6])

