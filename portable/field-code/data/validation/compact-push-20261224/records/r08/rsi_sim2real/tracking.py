"""Measured end-effector feedback for one native five-point stream.

All poses are world_T_frame in the *estimated* odometry frame. No goals, names,
measurements or contacts from the scene and no second joint controller.
"""
from __future__ import annotations
import numpy as np
from scipy.spatial.transform import Rotation as R
from .metatron_walk import SIDES, DT, AHEAD

def bounded(a,cap):
    return a*min(1.,cap/max(1e-12,float(np.linalg.norm(a))))

def measured(data,ids):
    tf=np.repeat(np.eye(4)[None],len(ids),0)
    tf[:,:3,3]=data.xpos[ids]
    tf[:,:3,:3]=data.xmat[ids].reshape(-1,3,3)
    return tf

def pose_error(goal,actual):
    return np.r_[goal[:3,3]-actual[:3,3],R.from_matrix(goal[:3,:3]@actual[:3,:3].T).as_rotvec()]

def near(delta,pos=.020,ang=.10):
    return bool(np.linalg.norm(delta[:3])<=pos and np.linalg.norm(delta[3:])<=ang)


def push_correction(bias, error, gain, reserve):
    """Move a planted grasp correction into the gait envelope gradually.

    The wider planted correction can be carrying a real load. Clipping
    the entire difference in one frame can peel one hand off at lift-off.
    """
    length = max(.145 + reserve, np.linalg.norm(bias[:3]) - .002)
    angle = max(.91, np.linalg.norm(bias[3:]) - .005)
    bias[:3] = bounded(bias[:3] + bounded(error[:3] * 4.1 * gain, .0032), length)
    bias[3:] = bounded(bias[3:] + bounded(error[3:] * 3.1 * gain, .016), angle)
    return bias + np.r_[bounded(.15 * error[:3], .012), bounded(.35 * error[3:], .12)]


class Tracking:
    def __init__(self,w,five):
        self.ids=[w.model.body('robot_1/revo2_'+s+'/'+s+'_hand_base_link').id for s in SIDES]
        self.marker=np.linalg.inv(measured(w.data,self.ids))@five[3:]
        self.palm=np.linalg.inv(self.marker)
        self.bias=np.zeros((2,6))
        self.active=set()
        self.error=np.zeros_like(self.bias)
        self.history=[]
        self.torso=w.model.body('robot_1/torso_link').id
        self.headroom=1.
        self.landing_offset=np.zeros(2)
        self.level=np.zeros(2)
        self.edge=None
        self.clearance=np.zeros(2)
        self.reserve=np.zeros(2)
        self.tip=np.zeros((2,3))
        self.interaction=np.zeros((2,3))
        self.pair_ramp=0.
        self.span=ArmSpan(w,five,self.marker)
        self.crouch=0.

    def reset(self):
        self.active.clear()
        self.pair_ramp=0.
        for v in (self.error,self.bias,self.level,self.clearance,self.landing_offset,
                  self.interaction,self.tip,self.reserve):
            v.fill(0.)
        self.headroom=1.
        self.crouch=0.

    def correct(self,w,ref,i,window,*,shift=None,paired=None):
        moving=bool(ref.transfers)
        enabled=set(getattr(ref,'correct',()))
        if moving:
            enabled={j+3 for j,name in enumerate(SIDES) if name in ref.held}
        if paired is not None:
            paired=np.asarray(paired, float)
            if ref.mode!='push' or paired.shape!=(2,6) or not np.isfinite(paired).all():
                raise ValueError('paired feedback must be a pair of palm displacements and rotations')
        if not enabled.issubset({3,4}):
            raise ValueError('invalid hand feedback slot')
        if enabled!=self.active:
            for slot in self.active-enabled:
                self.bias[slot-3].fill(0)
                self.reserve[slot-3]=0.
                self.tip[slot-3].fill(0.)
                self.interaction[slot-3].fill(0.)
            self.active=enabled
        if not enabled:
            self.pair_ramp=0.
            self.level.fill(0.)
            self.clearance.fill(0.)
            self.crouch=0.
            return
        # Use the native walking mask during steps. The precision
        # prompt would also constrain the moving ankles as if planted.
        window["precision"]=not moving
        fk=measured(w.data,self.ids)
        at=np.minimum(i+AHEAD,ref.n)
        reserve=[]
        for slot in enabled:
            j=slot-3
            name=SIDES[j]
            now=np.eye(4)
            now[:3,:3]=ref.rotations[i,slot]
            now[:3,3]=ref.markers[i,slot]
            if shift is not None:now[:2,3]+=shift
            if moving:
                now[:2,3]+=self.landing_offset
                if ref.mode!='push':
                    # Maintain the load in the measured body frame when odometry lags.
                    goal=ref.markers[i,0,:2]+self.landing_offset
                    if shift is not None:goal=goal+shift
                    now[:2,3]+=w.data.xpos[self.torso,:2]-goal
            ideal=now@self.palm[j]
            reserve.append((j,self.span.geometry(j,ideal)[1]))
            err=self.error[j]=pose_error(ideal,fk[j])
            # Track the estimated interaction point when carrying or pulling.
            # Account for rotation about the wrist without another servo.
            err[:3]+=(ideal[:3,:3]-fk[j,:3,:3])@self.tip[j]
            if not moving and hasattr(ref,"contact_local"):
                # Compensate the arc of the requested interaction point, using
                # delayed robot FK only. Do not change the trunk reach prior.
                arc=(ideal[:3,:3]-fk[j,:3,:3])@ref.contact_local[j]
                self.interaction[j]+=bounded(bounded(.85*arc,.052)-self.interaction[j],.0035)
                err[:3]+=self.interaction[j]
            else:
                self.interaction[j].fill(0.)
            # Integrate against the present uncorrected pose, not the lookahead.
            # Avoid integrating the normal tracking lag along a fast approach.
            rho=min(1.,np.linalg.norm(ref.markers[i,slot]-ref.markers[max(i-1,0),slot])/(DT*.16))
            b=self.bias[j]
            if np.linalg.norm(self.tip[j])>0.:
                # The nominal reach can be kinematically feasible but dynamically short.
                reserve[-1]=(j,reserve[-1][1]+.58*bounded(err[:3],.055))
            if moving:
                gain=DT*(1.-.70*rho)
                if ref.mode == 'push':
                    offset=push_correction(b,err,gain,self.reserve[j])
                else:
                    b[:3]=bounded(b[:3]+bounded(err[:3]*4.1*gain,.0032),.125+self.reserve[j])
                    b[3:]=bounded(b[3:]+bounded(err[3:]*3.1*gain,.016),.88)
                    offset=b.copy()
            else:
                # Fixed feet allow a faster measured correction. The two
                # vector limits are in metres and radians of the prompt.
                gain=DT*(1.-.25*rho)
                limit=getattr(w,"paired_position_limit",.125) if len(enabled)==2 else .125
                b[:3]=bounded(b[:3]+bounded(err[:3]*8.*gain,.004),limit+self.reserve[j])
                b[3:]=bounded(b[3:]+bounded(err[3:]*10.*gain,.042),.94)
                offset=b+np.r_[bounded(.15*err[:3],.012),bounded(.35*err[3:],.12)]
            # Paired feedback is Cartesian as well. Do not feed it to a joint solver.
            if paired is not None:offset+=paired[j]
            r=R.from_rotvec(offset[3:]).as_matrix()
            arm=ref.rotations[at,slot]
            # Rotate about the palm origin. Preserve the physical mount lever.
            lever=arm@self.palm[j,:3,3]
            window['points'][:,slot]+=offset[:3]+lever-lever@r.T
            quat=R.from_matrix(r@arm).as_quat().tolist()
            if name in ref.held:
                entry=next(v for v in window['carry']['hands'] if v['side']==name)
                entry['rotations']=quat
            else:
                window['carry']['palm_arc'][name]=quat
                window['carry']['idle_palms'][name]=quat[0]
            self.history.append(np.r_[w.data.time,j,err,b,window['points'][0,slot],fk[j,:3,3]])

        if moving:return
        torso=w.data.xmat[self.torso].reshape(3,3)
        angle=float(np.arccos(np.clip(torso[2,2],-1.,1.)))
        # Reduce excess trunk lean with a torso cue. No competing joint action.
        error=R.from_matrix(torso).as_euler('ZYX')[1:]
        excess=max(0.,angle-np.radians(11.5))
        aim=-bounded(1.25*excess*error/max(angle,1e-6),.16)
        self.level+=bounded(.16*(aim-self.level),.010)
        window['upright_cue']=self.level.copy()
        # For a raised pair with planted feet, a gradual counter-pitch
        # gives the forearms space to turn without crossing the shoulders.
        # Limit this cue to the initial free approach, never a loaded step.
        if len(enabled)==2 and getattr(w, "paired_pitch", 0.):
            self.pair_ramp=min(1.,self.pair_ramp+.018)
            window['upright_cue'][0]+=self.pair_ramp*w.paired_pitch
        if self.edge is not None:
            n=self.edge['forward']
            front=self.edge['front']
            for j in range(2):
                if j+3 in enabled:continue
                pos=fk[j,:3,3]
                gap=float((front[:2]-pos[:2])@n)
                # Keep the free hand behind a nearby observed ledge.
                if gap<.14 and pos[2]<front[2]+.09:
                    self.clearance[j]=min(.105,self.clearance[j]+min(.003,max(0.,.14-gap)*.09))
                elif gap>.18:self.clearance[j]=max(0.,self.clearance[j]-.001)
                window['points'][:,j+3,:2]-=self.clearance[j]*n
        self.headroom+=np.clip((np.clip((np.radians(19.)-angle)/.080,0.,1.)-self.headroom)*.15,-.06,.025)
        loaded=any(np.linalg.norm(self.tip[k-3])>.01 for k in enabled)
        # A short, raised grasp otherwise drives an unnecessary trunk shift
        # as the elbow passes under the shoulder. Fade the reach cue out.
        low=max(window['points'][0,0,2]-window['points'][0,k,2] for k in enabled)
        assist=1. if loaded else np.clip((low+.025)/.16,0.,1.)
        self.span.guide(window,[(j,v*assist) for j,v in reserve],loaded,self.headroom)
        if getattr(w,'low_reach',False):
            # An extended low wrist otherwise pitches the upper body into
            # its forward limit. Ask the same policy for knee flexion with
            # a counteracting trunk rotation. The soles are unchanged.
            delta=ref.markers[i,sorted(enabled)]-ref.markers[i,0]
            depth=np.clip((-delta[:,2]-.025)/.12,0.,1.)
            reach=np.clip((delta[:,:2]@self.span.dir-.20)/.16,0.,1.)
            target=float(np.max(depth*reach))
            self.crouch+=float(np.clip(.12*(target-self.crouch),-.010,.015))
            window['support_pitch']-=.305*self.crouch
            window['points'][:,0]+=self.crouch*np.r_[.012*self.span.dir,-.060]

class ArmSpan:
    """Soft reach prior from shoulder and elbow FK. Never commands an arm joint."""
    def __init__(self,w,five,marker):
        self.mount=marker
        def ids(x):return [w.model.body('robot_1/'+s+'_'+x+'_link').id for s in SIDES]
        self.upper=np.array([sum(np.linalg.norm(w.model.body_pos[k]) for k in points)
                             for points in zip(ids('shoulder_yaw'),ids('elbow'))])
        self.fore=np.array([sum(np.linalg.norm(w.model.body_pos[k]) for k in points)
                            for points in zip(ids('wrist_roll'),ids('wrist_pitch'),ids('wrist_yaw'))])
        self.pivot=ids('shoulder_roll')
        self.reset(w,five)

    def reset(self,w,five):
        self.shoulders=w.data.xpos[self.pivot].copy()
        self.dir=five[0,:2,0].copy()
        self.dir/=np.linalg.norm(self.dir)
        self.side=np.r_[-self.dir[1],self.dir[0]]
        self.delta=np.zeros(3)
        self.turn=0.
        self.pitch=0.

    def geometry(self,j,pose):
        # Predict elbow location with a neutral distal wrist. Rank only,
        # without replacing the actual measured joint angles in FK.
        marker=pose@self.mount[j]
        elbow=marker[:3,3]-(self.fore[j]+.12)*marker[:3,0]
        v=elbow-self.shoulders[j]
        length=np.linalg.norm(v)
        error=length-self.upper[j]
        outward=(1-2*j)*(v[:2]@self.side)
        cost=abs(error)+1.25*max(0.,-.02-outward)+.6*max(0.,v[2]-.035)
        return cost,v*(error/max(.001,length))

    def guide(self,window,active,loaded,headroom):
        # Task-independent stance reserve, bounded in metres. No modification to ankles.
        need=np.mean([v for _,v in active],axis=0)
        # Rotate the body to give the active shoulder fore/aft room while
        # keeping both ankles on their measured references.
        target=np.mean([(2*j-1)*(self.dir@v[:2]) for j,v in active])
        if np.linalg.norm(need)<.060:target*=np.linalg.norm(need)/.060
        width=.49 if loaded else .30
        self.turn+=np.clip((np.clip(target/.20,-width,width)-self.turn)*.08,-.010,.010)
        reach=max(0.,float(self.dir@need[:2]))
        aim=headroom*min(.17,.96*reach) if loaded else 0.
        self.pitch+=np.clip((aim-self.pitch)*.08,-.005,.005)
        window['support_pitch']=self.pitch
        window['yaw']+=self.turn
        window['carry']['headings']=[v+self.turn for v in window['carry']['headings']]
        need[:2]=headroom*bounded(need[:2],.029)
        need[2]=np.clip(need[2],-.155 if loaded else -.105,.012)
        self.delta+=bounded(.075*(need-self.delta),.0018)
        window['points'][:,0]+=self.delta

def expand(previous,target,step_s,latency_ticks):
    """Resample the one accepted PD position at the actuator clock; never add torques.

    A small change is applied on the first available tick. A large change ramps
    linearly in the same policy frame. The endpoint and gains are untouched.
    """
    n=round(DT/step_s)
    if not 0<=latency_ticks<n or abs(n*step_s-DT)>1.e-8:
        raise ValueError("inconsistent clocks")
    dq=target[0]-previous[0]
    extent=max(float(np.max(np.abs(dq)*target[1]))/12.,float(np.max(abs(dq)))/.22)
    span=int(np.clip(np.ceil(extent),1,n-latency_ticks))
    out=np.repeat(target[None],n,axis=0)
    out[:latency_ticks]=previous
    if span>1:
        out[latency_ticks:latency_ticks+span-1,0]=previous[0]+np.arange(1,span)[:,None]*dq/span
    return out,span

class Landing:
    """Blend a measured double-support footprint into the final gait hold.
    Preserve each planned swing, yaw and stance width until the last landing.
    """
    def __init__(self,model):
        self.feet=[model.body('robot_1/'+s+'_ankle_roll_link').id for s in SIDES]
        self.reset()
    def reset(self):
        self.delta=np.zeros((2,2))
        self.supported=0
        self.anchor=None

    def update(self,ref,i,window,w,shift=None):
        if not ref.transfers or not i:self.reset()
        if not ref.transfers or i<ref.land-45:return
        feet=w.data.xpos[self.feet]
        goal=ref.markers[i,1:3].copy()
        if shift is not None:goal[:,:2]+=shift
        grounded=np.abs(feet[:,2]-goal[:,2])<.012
        # The previous swing can be late even when the nominal one is over.
        # Keep the original swing curve, and translate its frame only by the
        # observed lag of supported feet. Never query a navigation error draw.
        difference=feet[:,:2]-goal[:,:2]
        if i<ref.land-4:
            stance=np.argmin(goal[:,2])
            error=difference[stance]
            if grounded[stance] and np.linalg.norm(error)>.065:
                offset=bounded(error,.115)
                self.delta+=bounded((offset-self.delta.mean(0))*.13,.004)
        else:
            self.supported=self.supported+1 if np.all(grounded) else 0
            if self.supported>=3:
                if self.anchor is None and self.supported>=9:
                    self.anchor=difference.copy()
                offsets=difference if self.anchor is None else self.anchor
                for j in range(2):
                    self.delta[j]+=bounded((bounded(offsets[j],.10)-self.delta[j])*.105,.004)
        window['points'][:,1:3,:2]+=self.delta
        window['points'][:,[0,3,4],:2]+=self.delta.mean(0)
