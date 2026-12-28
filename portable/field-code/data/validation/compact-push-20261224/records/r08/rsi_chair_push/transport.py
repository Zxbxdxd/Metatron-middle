"""Measured contact transport through a single five-point reference. No chair coordinates, force sensors or simulation targets."""
import math
from types import SimpleNamespace as NS
import numpy as np
from rsi_sim2real.compact_approach import settle_free
from rsi_sim2real.metatron_walk import SIDES,heading
from rsi_sim2real.navigation import Navigation
from rsi_sim2real.profile import yaw_matrix
from rsi_cola.walk import shift
from .feedback import CoupledHands

def contact_guidance(p,view):
    """Offer a loaded stance estimate with wrist mount and palm depth included.

    Forearm reach alone stops at the wrist. For pushing, estimate where a
    bent-finger contact near the knuckles can be sustained in front of the body.
    The public suggestion is advisory and never changes a submitted goal.
    """
    hint=view.get('guidance')
    if not hint or hint.get('source')!='registered_region':return
    m=p.m;ext=[]
    for s in SIDES:
        b=p.palms[s]
        rows=[j for j in np.where(m.body_parentid==b)[0] if 'proximal' in m.body(int(j)).name and 'thumb' not in m.body(int(j)).name]
        if not len(rows):return
        ext.append(float(np.linalg.norm(m.body_pos[b])+np.median(np.linalg.norm(m.body_pos[rows],axis=1))))
    r=hint['reach_scale_m']
    # A bent elbow leaves a reach reserve for compliant contact.
    # Leave room to lean into the push without asking for full elbow
    # extension already at first contact.
    stance=float(.70*r+min(ext))
    rot=yaw_matrix(-heading(p.records()['base']))
    axis=rot@np.asarray(view['registered_pose'])[:2,2]
    normal=axis/max(np.linalg.norm(axis),1.e-8)
    if normal@np.asarray(view['grasp_center_robot_m'][:2])<0:normal=-normal
    hint['normal_robot_xy']=normal.tolist()
    hint['max_extension_m']=round(float(r+min(ext)),4)
    offset=np.array(view['grasp_center_robot_m'][:2])-stance*normal
    offset*=min(1.,.56/max(1e-9,np.linalg.norm(offset)))
    hint.update(grasp_only_distance_m=hint['target_distance_m'],target_distance_m=round(stance,4),
                xy_m=offset.round(5).tolist(),loaded_standoff_m=round(stance,4))

def align(p,xy_m,yaw_rad):
    if p.step_count>=8 or p.stage!='free':raise ValueError('free stance required')
    if p.latest is None or p.latest.get('stale'):raise ValueError('need current capture')
    start=p.actions
    try:
        result=shift(p,p.controller,dict(xy_m=xy_m,yaw_rad=yaw_rad,held=[]))
        p.step_count+=1
        return dict(result,**settle_free(p))
    finally:
        if p.actions>start:p.invalidate()

def loaded_plan(w,ik,delta,heading_delta,extras):
    if 'extend' not in extras:
        return w.plan(delta,heading_delta,SIDES,edge=None)
    # Wrist travel equals the requested displacement. Reserve extension at
    # the pelvis when the measured starting configuration is highly flexed.
    from rsi_sim2real.paired_reach import arm_lengths
    from rsi_sim2real.metatron_walk import smooth
    length=np.linalg.norm(delta)
    axis=delta/max(1e-9,length)
    neutral=.82*np.mean(arm_lengths(ik,w.data.qpos))
    flex=np.mean(w.data.xpos[w.palms,:2]-w.data.xpos[w.base,:2],axis=0)@axis
    reach=min(.18*length,.105,max(0.,neutral-flex))
    if reach <= .005:return w.plan(delta,heading_delta,SIDES,edge=None)
    ref=w.plan(delta-reach*axis,heading_delta,SIDES,edge=None)
    times=np.arange(ref.n+1)*.02
    ref.markers[:,3:5,:2]+=reach*axis*smooth(times[:,None,None]/min(times[-1],1.7))
    return ref

def prepare_load(p):
    """First part of a requested push, under the full contact evaluator.

    A direct transition from a counter-pitched reach to a walking prompt
    can produce a transient roll. Keep both wrist goals and all feedback
    live while moving the torso reference towards level on planted soles.
    """
    from rsi_sim2real.metatron_walk import smooth
    w=p.walker
    if p.stage!='grip' or not getattr(w,'paired_pitch',0.):
        return 0.
    if set(getattr(w.native.ref,'correct',()))!={3,4}:
        raise ValueError('both wrist references required for loaded handoff')
    initial=w.paired_pitch
    ticks=42
    for i in range(1,ticks+1):
        w.paired_pitch=initial+(-.065-initial)*smooth(i/ticks)
        p.tick('push',p.q,p.f)
    p.events.append(dict(type='loaded_handoff',ticks=ticks,
                         initial_pitch=initial,final_pitch=w.paired_pitch))
    return .02*ticks


def transport(p,xy_m,yaw_rad=0.):
    """One continuous Metatron goal with both wrists, one sampled navigation error."""
    if p.stage not in ('grip','push'):raise ValueError('grip required')
    if p.push_count>=4:raise ValueError('transport command budget exhausted')
    local=np.array(xy_m,float)
    if (local.shape!=(2,) or not .025<=np.linalg.norm(local)<=2.75
            or not math.isfinite(yaw_rad) or abs(yaw_rad)>.6):raise ValueError('push XY or turn range')
    initial=p.sense()
    pose=np.asarray(initial['base_T'])
    yaw=heading(pose)
    rot=yaw_matrix(yaw)
    travel=rot@local
    goal=pose[:2,3]+travel
    if not hasattr(p,'navigation'):p.navigation=Navigation(p.ep,[])
    changed=p.navigation.submit(goal,yaw+yaw_rad)
    target,facing=changed.at(goal,yaw+yaw_rad)
    w=p.walker;h=p.host
    handoff=prepare_load(p)
    current=np.asarray(p.sense()['base_T']) if handoff else pose
    def sense():w.sense(p.body(),h.d.qvel,h.d.time,device=p.device)
    sense()
    _,*extras=getattr(p,'study_style','center+grip+thumb+guard').split('+')
    preview=w.preview()
    ref=p.during('transport_plan',lambda:loaded_plan(preview,p.ik,target-current[:2,3],
                 math.remainder(facing-heading(current),math.tau),extras))
    ref.mode='push'
    sense()
    # CoupledHands receives the robot-only, delayed FK projection used by the gait.
    enc=NS(hands=p.p.hands,records=p.records,palms=p.palms,m=p.m,ik=p.ik,d=w.data)
    paired=CoupledHands(enc,np.r_[travel,0.],p.events)
    # The approach posture has ended. Keep the measured load when the
    # gait finishes and throughout any explicit fine motion or release.
    w.paired_pitch=0.
    p.stage='push'
    p.push_count+=1
    if 'line' in extras:
        paired.lateral_gain=.055
    reserve={}
    if 'grip' in extras:
        for s in SIDES:
            hand=p.solver.hands[s]
            q=hand.profile.vector(p.f[s])
            # One rate-limited closing reserve for a static bilateral grasp.
            delta=np.clip((q-np.asarray(p.open_fingers[s]))*.18,-.074,.074)
            delta[0]=0.
            if 'space' in extras or 'thumb' in extras:
                delta[0]=min(0.,hand.opposition_limit()-.135-q[0])
            if 'clear' in extras:
                margin=hand.opposition_limit()-.065
                delta[0]=min(0.,margin-q[0])
                delta[1]=min(.032,delta[1])
            for scale in (1.,.5):
                drive=np.clip(q+scale*delta,hand.profile.lower,hand.profile.upper)
                if not hand.collision_pairs(.00004,drive=drive):
                    reserve[s]=(q,drive-q)
                    break
        p.events.append(dict(type='loaded_reserve',delta_rad={s:v[1]for s,v in reserve.items()}))
    from rsi_sim2real.metatron_walk import smooth
    for i in range(ref.n):
        sense()
        offsets=paired.update(enc,ref.n-i)
        finger=dict(p.f)
        for s,(start,delta) in reserve.items():
            finger[s]=dict(zip(p.joint_names[s],start+smooth(i*.02/.34)*delta))
        p.tick('push',p.q,finger,reference=ref,index=i,paired=offsets)
    from rsi_sim2real.native_plant import reanchor
    reanchor(p, SIDES)
    p.controller.solved=p.body()
    h.ref[w.rq:w.rq+7]=w.data.qpos[w.rq:w.rq+7]
    p.controller.solved[w.rq:w.rq+7]=h.ref[w.rq:w.rq+7]
    for _ in range(20):p.tick('contact_settle',p.q,p.f,False)
    measured=p.sense()
    p.controller.goal={s:np.asarray(measured['hands'][s]['fk'])for s in SIDES}
    end=np.asarray(measured['base_T'])
    observed_pair=np.array([rot.T@(np.asarray(measured['hands'][s]['fk'])[:2,3]-
                             np.asarray(initial['hands'][s]['fk'])[:2,3]) for s in SIDES])
    answer=dict(handoff_s=handoff,actual_xy_m=rot.T@(end[:2,3]-pose[:2,3]),actual_yaw_rad=math.remainder(heading(end)-yaw,math.tau),
        palm_mean_xy_m=observed_pair.mean(0),palm_delta_xy_m=observed_pair,
        estimated_weak=paired.weak.tolist(),encoder_resistance_rad=paired.load.tolist())
    p.events.append(dict(type='contact_transport',measured=answer,reference=ref.audit(),navigation=p.navigation.log[-1]))
    p.invalidate()
    return answer

def fine_translation(p,xy_m):
    """A program-directed translation of the common palm frame with planted feet."""
    from .unloaded_clearance import translate
    if p.stage!='push':raise ValueError('active transport required')
    vector=np.asarray(xy_m,dtype=float)
    if vector.shape!=(2,)or not np.isfinite(vector).all()or not .005<=np.linalg.norm(vector)<=.10:
        raise ValueError('use a 5 to 100 mm planar translation')
    pose=p.sense()
    yaw=heading(np.asarray(pose['base_T']))
    rot=yaw_matrix(yaw)
    basis=rot@vector
    def center(obs):return np.mean([np.asarray(obs['hands'][s]['fk'])[:2,3] for s in SIDES],axis=0)
    before=p.actions
    try:
        info=translate(p,[('pair_adjust',np.r_[basis,0.])],unloaded=False)
        return dict(actual_xy_m=rot.T@(center(p.sense())-center(pose)),path=info)
    finally:
        if p.actions>before:p.invalidate()

def release(p,withdraw_m,raise_m):
    if p.stage!='push':raise ValueError('push before opening')
    if not 0<=withdraw_m<=.25 or not 0<=raise_m<=.22:raise ValueError('invalid clearance')
    forward=np.r_[yaw_matrix(heading(np.asarray(p.sense()['base_T'])))[:,0],0.]
    rows=[dict(label='open',seconds=.76,**{s:dict(use_measured=True,joints_rad=p.open_fingers[s]) for s in SIDES})]
    from .unloaded_clearance import translate
    p.controller.apply(rows,False)
    p.stage='released'
    p.invalidate()
    vectors=[('withdraw',np.r_[0.,0.,raise_m]),('clear',-withdraw_m*forward)]
    info=translate(p,[(label,delta) for label,delta in vectors if np.linalg.norm(delta)>1.e-5],unloaded=True)
    return dict(released=True,departure=info)
