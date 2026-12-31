"""Causal one-cycle state observer. No actuator/physics write access and no environment geometry.
Construct an isolated G1 from static CAD and the current robot pose from sensors.
Input is the previous known S0 ramp and the body snapshot, never a desired pose.
"""
import numpy as np
import mujoco as mj
import xml.etree.ElementTree as ET
from scipy.spatial.transform import Rotation
from .aligner import sole,project

def vec(a):return ' '.join('%.15g'%x for x in np.atleast_1d(a))
class Inertial:
    def __init__(self,w):
        m=w.model
        # Robot link parameters, 29 active axes only. Fingers contribute rigid mass.
        sim=ET.Element('mujoco')
        ET.SubElement(sim,'compiler',angle='radian',inertiafromgeom='false',fusestatic='true')
        ET.SubElement(sim,'option',timestep='.0025',integrator='implicitfast',cone='elliptic',impratio='10')
        world=ET.SubElement(sim,'worldbody')
        ET.SubElement(world,'geom',type='plane',size='1 1 .05')
        xml={};joints=m.actuator_trnid[w.e.a,0].astype(int)
        for b in np.flatnonzero(m.body_rootid==w.base):
            label=m.body(b).name
            el=ET.SubElement(world if b==w.base else xml[m.body_parentid[b]],'body',name=label,
                pos='0 0 0' if b==w.base else vec(m.body_pos[b]),quat='1 0 0 0' if b==w.base else vec(m.body_quat[b]))
            xml[b]=el
            if m.body_mass[b]>0:
                ET.SubElement(el,'inertial',mass=str(m.body_mass[b]),pos=vec(m.body_ipos[b]),
                    quat=vec(m.body_iquat[b]),diaginertia=vec(m.body_inertia[b]))
            if b==w.base:ET.SubElement(el,'freejoint')
            for j in joints[m.jnt_bodyid[joints]==b]:
                k=int(m.jnt_dofadr[j])
                ET.SubElement(el,'joint',axis=vec(m.jnt_axis[j]),pos=vec(m.jnt_pos[j]),type='hinge',
                    name=m.joint(j).name,range=vec(m.jnt_range[j]),limited='true',
                    damping=str(m.dof_damping[k]),armature=str(m.dof_armature[k]),frictionloss=str(m.dof_frictionloss[k]))
            if b in w.feet:
                for g in np.flatnonzero((m.geom_bodyid==b)&(m.geom_contype!=0)):
                    assert m.geom_type[g]==mj.mjtGeom.mjGEOM_SPHERE
                    ET.SubElement(el,'geom',type='sphere',pos=vec(m.geom_pos[g]),size=str(m.geom_size[g,0]))
        self.m=v=mj.MjModel.from_xml_string(ET.tostring(sim,encoding='unicode'))
        self.d=mj.MjData(v)
        assert v.nv==35 and v.nu==0 and v.nq==36
        self.q=np.array([v.joint(m.joint(j).name).qposadr[0] for j in joints],int)
        self.v=self.q-1
        self.tmin,self.tmax=(w.e.band*w.e.gear[:,None]).T.copy()
        self.soles=np.where(v.geom_type==mj.mjtGeom.mjGEOM_SPHERE)[0]
        self.radii=v.geom_size[self.soles,0]
    def forecast(self,q,v,wire,dt):
        s,a=self.m,self.d
        mj.mj_resetData(s,a)
        a.qpos[:7]=q[:7];a.qpos[self.q]=q[7:]
        a.qvel[:6]=v[:6];a.qvel[self.v]=v[6:]
        # Only relative height is required for the local flat-ground contact model.
        mj.mj_fwdPosition(s,a)
        z=np.min(a.geom_xpos[self.soles,2]-self.radii)
        a.qpos[2]+=-.00055-z
        pos=a.qpos[:3].copy()
        # Advance through exactly the already issued slots. Motor dynamics only
        # estimate the next observation. The model has no controllable actuators.
        for target,kp,kd in wire:
            a.qfrc_applied[self.v]=np.clip(kp*(target-a.qpos[self.q])-kd*a.qvel[self.v],self.tmin,self.tmax)
            mj.mj_step(s,a)
        return a.qpos[self.q],a.qvel[self.v],a.qpos[:3]-pos,a.qpos[3:7],a.qvel[3:6]

def predict(adapter,w,raw,cycle,stamp,now):
    method=adapter.method
    if not hasattr(adapter,'inertia'):
        adapter.inertia=Inertial(w)
    if adapter.last is None:return w
    v=w.data.qvel.copy();q=w.data.qpos.copy()
    dt=np.clip((now-stamp)*.001,0,.025)
    if dt<0.001:return w
    # At most the known part of the preceding ramp is used (never future wire).
    N=int(np.clip(round(dt/.0025),1,8))
    a,b,dp,ori,gyro=adapter.inertia.forecast(np.r_[q[:7],q[w.q]],np.r_[v[:6],v[w.v]],adapter.last[-N:],dt)
    q0=q.copy();v0=v.copy()
    adapter.future.sense(q,v,stamp*.001)
    q,v=project(adapter.future,q,v,dt,now*.001)
    arms=np.r_[w.arm_indices[0],w.arm_indices[1]]
    if method=='observer_arms':
        indices=arms
    else:
        indices=np.arange(29)
    q[w.q[indices]]=a[indices];v[w.v[indices]]=b[indices]
    if method=='observer_full':
        q[:3]=q0[:3]+dp;q[3:7]=ori;v[3:6]=gyro
    w.sense(q,v,now*.001)
    return w
