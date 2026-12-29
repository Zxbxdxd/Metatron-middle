"""Deployment-only FK. Inspect camera coverage without taking any pictures."""
from __future__ import annotations
import numpy as np


def project(bundle,arm):
    import mujoco as mj
    from rsi_vision import insight9
    m=bundle[1]
    q=np.asarray(arm,float)
    if q.shape!=(14,) or not np.isfinite(q).all():
        raise ValueError("expected_14_arm_readings")
    state=mj.MjData(m)
    joints=m.actuator_trnid[15:29,0]
    state.qpos[m.jnt_qposadr[joints]]=q
    mj.mj_kinematics(m,state)
    def frame(name):
        b=m.body("robot_1/"+name).id
        h=np.eye(4)
        h[:3,3]=state.xpos[b]
        h[:3,:3]=state.xmat[b].reshape(3,3)
        return h
    inv=np.linalg.inv(frame("torso_link"))
    cameras=insight9.camera_config()
    view={}
    for side in ("left","right"):
        palm=inv@frame("revo2_"+side+"/"+side+"_hand_base_link")
        marker=inv@frame(side+"_wrist_yaw_link")@np.array([.12,0.,0.,1.])
        # These are the actual candidate housing landmarks from visual_fit.detect.
        local=np.array([[.00088,.03318,.01332,1.],[.00088,.023,.009,1.],[.00088,.014,.026,1.]])
        if side=="left":
            local[:,1]*=-1.
        info=dict(marker_xyz_m=marker[:3].tolist(),palm_xyz_m=palm[:3,3].tolist())
        common=np.ones(len(local),dtype=bool)
        for role,cam in (("rgb",cameras),("depth",cameras["depth"])):
            pts=(np.linalg.inv(cam["body_T_camera"])@palm@local.T)[:3]
            uvz=np.asarray(cam["K"])@pts
            front=uvz[2]>cameras["near_m"]
            uv=(uvz[:2]/np.where(front,uvz[2],1.)).T
            w,h=cam["width"],cam["height"]
            # Predict the footprint of the existing 11x11 depth landmark test.
            border=5 if role=="depth" else 0
            margins=np.minimum(uv,[w-1,h-1]-uv).min(axis=1)
            visible=front & (margins>=border)
            common &= visible
            info[role]=dict(uv=uv.round(2).tolist(),width=w,height=h,
                            closest_margin_px=round(float(np.max(margins)),1),
                            visible_slots=np.flatnonzero(visible).tolist())
        info["common_slots"]=np.flatnonzero(common).tolist()
        view[side]=info
    return view


def readiness(bundle,prior,arm):
    before=project(bundle,prior["arm_rad"])
    view=project(bundle,arm)
    for side in view:
        current=view[side]
        old=before[side]
        changed=[]
        for i in current["common_slots"]:
            # A new visible landmark or a distinct sampling neighbourhood.
            # A tiny change inside the old depth patch cannot renew exposure.
            delta=np.abs(np.array(current["depth"]["uv"][i])-old["depth"]["uv"][i])
            if i not in old["common_slots"] or max(delta)>=11:
                changed.append(i)
        current["new_slots"]=changed
    missing=[s for s in view if not view[s]["common_slots"]]
    changed=any(view[s]["new_slots"] for s in prior["missing"])
    return dict(ready=not missing and changed,missing=missing,new_view=changed,
                pose_only=True,actual_visibility_verified=False,hands=view)


def describe(status):
    for side,label in (("left","左"),("right","右")):
        row=status["hands"][side]
        if row["common_slots"]:
            print(label+"手壳预计在两路视野内，实际可见性以取景为准。")
        else:
            results=[]
            for mode in ("rgb","depth"):
                c=row[mode]
                if c["visible_slots"]:continue
                uv=np.asarray(c["uv"])
                if uv[:,1].min()>c["height"]-1:msg="低于下边缘"
                elif uv[:,1].max()<0:msg="高于上边缘"
                elif uv[:,0].max()<0:msg="位于左边缘外"
                elif uv[:,0].min()>c["width"]-1:msg="位于右边缘外"
                else:msg="不在有效区域内"
                results.append(mode+" "+msg)
            print(label+"手壳", "，".join(results) or "没有共同可见特征点")

