"""Predict a delayed floating base using joint encoders and angular rate only.

The pose at the measurement timestamp remains the anchor. Integrate the
increment of the lower (supporting) sole until the current actuator packet.
The history here contains no images, object states or desired gait targets.
"""
from collections import deque
import numpy as np
from scipy.spatial.transform import Rotation


class Proprioception:
    def __init__(self, b):
        import mujoco as mj
        self.m, self.d = b.model, mj.MjData(b.model)
        self.q = b.q
        self.feet = list(b.feet)
        self.delta = deque()

    def predict(self, obs):
        import mujoco as mj
        at = obs["odometry_time_s"]
        now = obs['cycle'] * .02
        R = Rotation.from_quat(obs['root_xyzw']).as_matrix()
        xyz = np.asarray(obs['root']).copy()
        d = self.d
        d.qpos[:7] = [0.,0.,0.,1.,0.,0.,0.]
        d.qpos[self.q] = obs['q_measured']
        mj.mj_kinematics(self.m,d)
        # Point in the middle of each sole in the floating pelvis frame.
        foot = d.xpos[self.feet]+d.xmat[self.feet].reshape(-1,3,3)@np.array([.035,0.,-.035])
        gyro = np.asarray(obs['root_gyro'])
        self.delta.append((now,foot.copy(),gyro.copy()))
        while len(self.delta)>2 and self.delta[1][0]<=at:
            self.delta.popleft()
        prev = self.delta[0]
        for cur in list(self.delta)[1:]:
            dt = cur[0]-prev[0]
            alpha = max(0., (at-prev[0])/dt)
            if alpha<1.:
                foot0 = ((1.-alpha)*prev[1]+alpha*cur[1]) @ R.T
                w = (.5-.5*alpha)*prev[2]+(.5+.5*alpha)*cur[2]
                R = R @ Rotation.from_rotvec(w*((1.-alpha)*dt)).as_matrix()
                foot1 = cur[1] @ R.T
                heights = .5*(foot0[:,2]+foot1[:,2])
                load = np.clip(1.-(heights-min(heights))/.006,0.,1.)
                xyz += np.clip((load@(foot0-foot1))/load.sum(),-.028,.028)
            prev = cur
        return dict(obs,root=xyz,root_xyzw=Rotation.from_matrix(R).as_quat())


class Stand:
    """Keep stabilizing on the sensed soles while vision and IK are busy.

    Separately allocated robot scratch state keeps the planning snapshot
    immutable. Only posture actuators are refreshed. The ongoing grip stays
    at the most recent finger command.
    """
    def __init__(self,b):
        from copy import copy
        from rsi_metatron.support_effort import SupportEffort
        self.b = copy(b)
        self.b.data = copy(b.data)
        self.b.observer = copy(b.observer)
        self.b.observer.jp = np.empty_like(b.observer.jp)
        self.b.observer.jr = np.empty_like(b.observer.jr)
        self.b.observer.filtered = None
        self.ref = b.data.qpos.copy()
        self.dyn = SupportEffort(b.model,self.b.data,b.robot.metatron_a)
        self.dyn.kd[[4,5,10,11]]=4.6
        self.dyn.kp[[4,5,10,11]]=360.

    def packet(self,obs):
        b,c = self.b,self.dyn
        b.state(obs)
        c.update(self.ref)
        kp = np.minimum(c.kp,200.)
        target = b.data.qpos[b.q]+(c.effort()+c.kd*b.data.qvel[b.v])/kp
        return np.stack([np.clip(target,*b.model.jnt_range[b.ids].T),kp,c.kd]).astype(np.float32)



def propagate_root(walker, device, time_s):
    """Predict one control pose from delayed odometry and measured rates.

    No visual observations enter this calculation. The recent samples are
    restricted to active joint encoders and body-frame gyros. No sample of
    the current root position or world speed is used.
    """
    import mujoco as mj
    now=round(time_s*1.e9)
    begin=max(device.initial,now-device.age_ns)
    samples=tuple(device.samples)
    if samples[-1].time!=now or samples[0].time>begin:
        raise ValueError('odometry is not aligned to the motor packet')
    base=device.odom(now)
    cache=getattr(walker,'_leg_history',None)
    if cache is None:
        cache=walker._leg_history={}
        walker._leg_fk=mj.MjData(walker.model)
        k=walker._leg_fk
        k.qpos[walker.rq:walker.rq+7]=[0.,0.,0.,1.,0.,0.,0.]
    k=walker._leg_fk
    for key in list(cache):
        if key < samples[0].time:del cache[key]
    local=np.array([.035,0.,-.035])
    for sample in samples:
        if sample.time in cache:continue
        k.qpos[walker.q]=sample.q[walker.q]
        mj.mj_kinematics(walker.model,k)
        feet=k.xpos[walker.feet]+k.xmat[walker.feet].reshape(2,3,3)@local
        gyro=sample.v[walker.e.base[3:6]]
        cache[sample.time]=(feet,gyro)
    for a,b in zip(samples,samples[1:]):
        if b.time<=begin:continue
        f0,w0=cache[a.time]
        f1,w1=cache[b.time]
        frac=max(0.,(begin-a.time)/(b.time-a.time))
        dt=(b.time-max(a.time,begin))*1.e-9
        start=((1.-frac)*f0+frac*f1)@base[:3,:3].T
        w=((1.-frac)*w0+(1.+frac)*w1)*.5
        base[:3,:3]=base[:3,:3]@Rotation.from_rotvec(w*dt).as_matrix()
        end=f1@base[:3,:3].T
        midpoint=(start[:,2]+end[:,2])*.5
        weight=np.clip(1.-(midpoint-midpoint.min())/.006,0.,1.)
        base[:3,3]+=np.clip(weight@(start-end)/weight.sum(),-1.4*dt,1.4*dt)
    return base
