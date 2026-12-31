"""SIM-B virtual sensors, timestamp units ms unless suffixed.
Reads only. No write to the physics MjData. All optional transport timestamps are simulated.
"""
import numpy as np
from scipy.spatial.transform import Rotation as R
from scipy.signal import lfilter
from types import SimpleNamespace as NS
from collections import defaultdict,deque
from copy import copy
import mujoco as mj

def times(r,n,p,v):return np.interp(r.random(n),p,v)
def ar(r,n,sigma,rho):
    u=r.normal(size=(n,len(sigma)))
    u[0]/=np.sqrt(1-rho*rho)
    return lfilter([np.sqrt(1-rho*rho)],[1,-rho],u,axis=0)*sigma
def quat(x):return R.from_quat(np.roll(x,-1,axis=-1))
def wxyz(r):return np.roll(r.as_quat(),1,axis=-1)
def yaw(r):return r.as_euler('ZYX')[...,0]
class Streams:
    def __init__(self,mode,seed,p,w,x):
        self.w=w;self.p=p;self.mode=mode; self.seed=seed;self.x=x
        if mode not in ('regular','stress','sensor_only','fixed10','fixed20'):
            raise ValueError('unknown fixture profile')
        self.delay={'regular':20,'stress':20,'fixed20':20,'fixed10':10,'sensor_only':0}[mode]
        self.use_prop=(mode=='policy_propagated')
        self.mixed=mode!='lag_only'
        self.samples=deque(maxlen=11)
        self.ticks=defaultdict(list)
        self.pending=None
        self.origin=w.data.qpos[:3].copy()
        self.ground=w.floor_z()
        hands=[p.hands[k] for k in ('left','right')]
        self.hand_q=np.stack([h.qadr[h.active_rows] for h in hands])
        self.hand_v=np.stack([h.vadr[h.active_rows] for h in hands])
        self.rng=lambda k:np.random.default_rng([seed,k])
        self.exact=mode in ['delay_only','lag_only']
        self.initial_q=p.d.qpos.copy();self.initial_v=p.d.qvel.copy()
        # Pre-roll is measurement-only, constant initial pose.
        self.last=None;self.period=2.5
        self._timeline()
        self.last=(p.d.qpos.copy(),p.d.qvel.copy(),p.d.qfrc_actuator[w.v].copy())
        self.idx={k:0 for k in self.streams}; self.latest_vio=None
        self.physics(p.d)
        self.raw=copy(w);self.raw.data=mj.MjData(p.m)
    def _timeline(self):
        t=np.arange(-270,47020,dtype=float)-.89
        r=self.rng(1);dup=r.random(len(t))<.042
        which=np.repeat(np.arange(len(t)),1+dup.astype(int))
        second=np.r_[False,np.diff(which)==0]
        first=np.r_[np.diff(which)==0,False]
        self.streams={'body':{},'vio':{},'left':{},'right':{}}
        b=self.streams['body'];b['source']=t[which];n=len(which)
        b['tick']=which;b['repeat']=second
        extra=times(r,n,[0,.5,.88,.95,.995,1],[0,.40,.76,2.72,3.76,4.95])
        extra[second]=extra[np.flatnonzero(second)-1]+.065
        b['arrival']=b['source']+.032+extra
        order=np.argsort(b['arrival'])
        floor=np.zeros(n);floor[order]=np.minimum.accumulate((b['arrival']-b['source'])[order])
        b['mapped']=b['source']+floor
        handling=.018+r.random(n)*.045
        handling[second]=.016
        bursts=r.choice(n,20,replace=False)
        handling[bursts]=np.minimum(7.24-extra[bursts],r.uniform(2.5,6.8,len(bursts)))
        b['ready']=b['arrival']+handling
        stdq=np.full(29,8.55e-6);stdq[[4,10,12]]=[1.45e-5,1.65e-5,2.55e-5]
        stddq=np.full(29,.00845);stddq[[4,10,12]]=[.013,.014,.017]
        b['nq']=ar(r,len(t),stdq,.05)[which]
        # A provisional report of one channel may be replaced on the same device tick.
        b['nq'][first,0]+=r.choice([-1,1],sum(first))*r.uniform(.0005,.0016,sum(first))
        b['ndq']=ar(r,len(t),stddq,.984)[which]
        b['ngyro']=r.normal(0,[.0041,.0044,.0048],size=(n,3))
        b['nimu']=r.normal(0,.000052,size=(n,3))
        b['ntau']=r.normal(0,.008,size=(n,29))
        for key,s in [('q',29),('dq',29),('tau',29),('gyro',3),('imu',4)]:b[key]=np.zeros((n,s))
        r=self.rng(2);v=self.streams['vio']
        dt=times(r,7900,[0,.1,.5,.95,.997,1],[4.2,5.3,6.56,7.97,9.54,17.4])
        v['source']=np.cumsum(dt)-265;n=len(dt)
        delay=26.15 if self.mode=='stress' else 6.67
        offset=delay+times(r,n,[0,.5,.95,.998,1],[-1.97,0,2.49,6.7,13.0])
        v['ready']=np.maximum.accumulate(v['source']+offset)
        v['np']=ar(r,n,np.full(3,.00034),.925)
        v['nr']=r.normal(0,.000095,size=(n,3))
        for key,s in [('p',3),('quat',4),('root',3),('velocity',3)]:v[key]=np.zeros((n,s))
        for side,k in [('left',3),('right',4)]:
            r=self.rng(k);a=self.streams[side]
            dt=times(r,5100,[0,.08,.5,.88,.95,.998,1],[5.,7.,9.85,13.,16.,19.8,27.2])
            a['source']=np.cumsum(dt)-205+r.uniform(-4,4)
            a['ready']=a['source']+r.uniform(.32,1.5,len(dt))
            a['nq']=np.zeros((len(dt),6));a['ndq']=np.zeros_like(a['nq'])
            a['nq'][:,2]=r.normal(0,.00049,size=len(dt))
            a['ndq'][:,2]=r.normal(0,.0058,size=len(dt))
            for key in ['q','dq']:a[key]=np.zeros_like(a['nq'])
        if self.exact:
            for stream in self.streams.values():
                for k in ['np','nr','nq','ndq','ngyro','nimu','ntau']:
                    if k in stream:stream[k].fill(0.)
        r=self.rng(5);N=2320
        self.inf=times(r,N,[0,.1,.5,.8,.95,.998,1],[2.6,4.05,5.94,8.5,11.43,15.85,17.87])
        self.ipc=times(r,N,[0,.5,.95,.998,1],[.008,.054,.33,.85,5.3])
        self.decide=r.uniform(.09,.45,N)
        # Deterministic scheduler-tail coverage. Triggers are still tested against actual deadlines.
        self.fault_slots=sorted(r.choice(np.arange(200,2190,90),3,replace=False).tolist())
        ll,rs,hh=self.fault_slots
        self.inf[ll]=17.87;self.ipc[ll]=5.20
        self.inf[rs]=17.73;self.ipc[rs]=.70
        self.inf[hh]=17.68;self.ipc[hh]=3.77
        self.inf[rs]=17.86;self.ipc[rs]=.92
        self.send=r.uniform(.015,.085,N)
    def physics(self,d):
        w=self.w
        t=round(d.time*1000.,5)
        q0,dq0,f0=self.last;q=d.qpos;dq=d.qvel;force=d.qfrc_actuator[w.v]
        for key,a in self.streams.items():
            lo=self.idx[key];hi=int(np.searchsorted(a['source'],t,side='right'))
            if hi<=lo:continue
            sl=slice(lo,hi);self.idx[key]=hi
            u=np.clip(1+(a['source'][sl]-t)/self.period,0,1)[:,None]
            def sample(v0,v):return v0+u*(v-v0)
            if key=='body':
                a['q'][sl]=np.round(sample(q0[w.q],q[w.q])+a['nq'][sl],6)
                a['dq'][sl]=sample(dq0[w.v],dq[w.v])+a['ndq'][sl]
                a['tau'][sl]=sample(f0,force)+a['ntau'][sl]
                g=w.e.base[3:6]
                a['gyro'][sl]=sample(dq0[g],dq[g])+a['ngyro'][sl]
                a['imu'][sl]=wxyz(quat(sample(q0[3:7],q[3:7]))*R.from_rotvec(a['nimu'][sl]))
            elif key=='vio':
                a['p'][sl]=sample(q0[:3],q[:3])+a['np'][sl]
                a['quat'][sl]=wxyz(quat(sample(q0[3:7],q[3:7]))*R.from_rotvec(a['nr'][sl]))
                if lo==0:
                    # World coordinates stay identical to D0444. Anchor using synchronized pre-roll samples.
                    idx=np.searchsorted(a['source'][:hi],-60.)-1
                    ib=np.searchsorted(self.streams['body']['source'],a['source'][idx])-1
                    heading=yaw(quat(self.streams['body']['imu'][ib]))-yaw(quat(a['quat'][idx]))
                    self.rot=R.from_euler('z',heading)
                    # floor here is sole height in WORLD. The VIO anchor frame has its
                    # origin at the pelvis, so floor_local = sole_z - initial_pelvis_z.
                    self.floor_local=self.ground-self.origin[2]
                    self.zero=a['p'][idx].copy();self.zero[2]+=self.floor_local
                a['root'][sl]=self.rot.apply(a['p'][sl]-self.zero)+np.r_[self.origin[:2],self.ground]
                if lo==0:
                    assert np.linalg.norm(a['root'][idx]-self.origin)<1e-10
                    assert np.max(np.linalg.norm(a['root'][sl]-self.origin,axis=1))<.005
                for j in range(max(1,lo),hi):
                    a['velocity'][j]=self.rot.apply(a['p'][j]-a['p'][j-1])*1000./(a['source'][j]-a['source'][j-1])
            else:
                j=int(key=='right');iq=self.hand_q[j];iv=self.hand_v[j]
                a['q'][sl]=np.round(sample(q0[iq],q[iq])+a['nq'][sl],4)
                a['dq'][sl]=np.round(sample(dq0[iv],dq[iv])+a['ndq'][sl],4)
        self.last=(q.copy(),dq.copy(),force.copy())
    def recent(self,key,t,field='ready'):
        st=self.streams[key];j=min(self.idx[key],np.searchsorted(st['source'],t,'right'))-1
        while j>0 and st[field][j]>t:j-=1
        assert st[field][j]<=t+1e-8
        return j
    def snapshot(self,clock,d,k,phase):
        w=self.w
        b,v,L,Rt=(self.streams[key] for key in ('body','vio','left','right'))
        request=round(d.time*1000.,5)-self.delay
        j=self.recent('body',request);stamp=b['mapped'][j]
        iv=self.recent('vio',stamp)
        il,ir=(self.recent(key,b['ready'][j]) for key in ['left','right'])
        l,r=L['source'][il],Rt['source'][ir]
        wait=0.
        if request-min(l,r)>19:
            st,idx=(L,il) if l<r else (Rt,ir)
            wait=min(6.,max(0.,st['ready'][idx+1]-request))
        produced=request+self.inf[clock];received=produced+self.ipc[clock]
        decision=received+self.decide[clock]+wait
        write_clock=round(d.time*1000.,5)
        jw=self.recent('body',write_clock); begin=write_clock+self.send[clock];end=begin+.012
        pose=v['source'][iv]
        late=decision-request>=20.
        drop=(decision-request>18.45) and not late
        stale=(request-stamp>8 or end-b['mapped'][jw]>8 or stamp-pose>(100 if not phase.startswith(('compute','initialize')) else 300) or request-min(l,r)>40)
        if self.delay==0 or self.mode in ('fixed10','fixed20'):
            late=drop=False
            wait=0.
            produced=received=decision=request+self.delay
        accepted=not (late or stale or drop)
        q=self.initial_q.copy();dq=self.initial_v.copy()
        q[w.q]=b['q'][j];dq[w.v]=b['dq'][j]
        q[:3]=v['root'][iv]; q[3:7]=b['imu'][j]; dq[:3]=v['velocity'][iv];dq[3:6]=b['gyro'][j]
        q[self.hand_q]=[L['q'][il],Rt['q'][ir]];dq[self.hand_v]=[L['dq'][il],Rt['dq'][ir]]
        stamp_ns=round(stamp*1e6);pose_ns=round(pose*1e6)
        self.samples.append(NS(time=stamp_ns,q=q,v=dq))
        # Bound memory of 50 Hz samples. Retain a bracket for the first pose.
        if len(self.samples)==1:
            for tt in range(1,5):
                ix=self.recent('body',stamp-20*tt)
                old=q.copy();vel=dq.copy()
                old[w.q]=b['q'][ix];old[3:7]=b['imu'][ix];vel[3:6]=b['gyro'][ix]
                self.samples.appendleft(NS(time=round(b['mapped'][ix]*1e6),q=old,v=vel))
        m0=np.eye(4);m0[:3,3]=q[:3]
        for a,c in zip(list(self.samples),list(self.samples)[1:]):
            if a.time<=pose_ns<=c.time:
                u=(pose_ns-a.time)/(c.time-a.time)
                aa=quat(a.q[3:7]);cc=quat(c.q[3:7])
                m0[:3,:3]=(R.from_rotvec(u*(cc*aa.inv()).as_rotvec())*aa).as_matrix()
                break
        else:raise ValueError('unbracketed VIO')
        dev=NS(initial=self.samples[0].time,age_ns=stamp_ns-pose_ns,samples=self.samples,odom=lambda now:m0.copy())
        w.sense(q,dq,stamp_ns*1e-9,device=dev)
        self.raw.sense(q,dq,stamp_ns*1e-9)
        bgyro=b['gyro'][j];tmat=self.raw.data.xmat[w.torso].reshape(3,3)
        omega=self.raw.data.cvel[w.torso,:3].copy()
        data=dict(clock=clock,k=k,body_id=j,hand_index=[il,ir],vio_id=iv,hand_stamps=[l,r],hand_q=q[self.hand_q],hand_dq=dq[self.hand_v],
             source=b['source'][j],mapped=stamp,arrival=b['arrival'][j],ready=b['ready'][j],pose=pose,
             request=request,produced=produced,received=received,decision=decision,
             write_mapped=b['mapped'][jw],begin=begin,end=end,slot_start=write_clock,
             reserve_drop=drop,late=late,stale=stale,wait=wait,accepted=accepted,
             q=q[w.q],dq=dq[w.v],tau=b['tau'][j],gyro=bgyro,imu=q[3:7],root=q[:3],velocity=dq[:3],
             track_root=w.data.qpos[:3],track_quat=w.data.qpos[3:7],base_quat=self.raw.data.xquat[w.torso],
             base_omega=tmat.T@omega,gravity=tmat.T@np.array([0.,0.,-1.]))
        for key,u in data.items():self.ticks[key].append(np.array(u,copy=True))
        return accepted
    def save(self,out):
        np.savez_compressed(out/'clock.npz',**self.ticks)
        for key,stream in self.streams.items():
            np.savez_compressed(out/(key+'.npz'),**{k:a[:self.idx[key]] for k,a in stream.items()})
