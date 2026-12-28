"""One-way actuator-prefix study. Diagnostic only. Never serves a decision model."""
import json
import contextlib
from pathlib import Path
import sys
import numpy as np
import mujoco as mj
from rsi_sim2real.io import save,read,sha,plain
from rsi_sim2real.gpu0_bridge import require
from rsi_sim2real.tilt import TiltStop
from rsi_sim2real.navigation import Navigation
from rsi_cola.motion import Coordinator
from .worker import build
from .transport import transport,release

def advance(p,trace,end):
    """Reintegrate every substep from cold start, compare with the sealed reference."""
    d,m=p.d,p.m
    assert np.array_equal(d.qpos,trace['initial'])
    states=trace['states'];u=trace['controls'];refs=trace['refs']
    worst=0.
    audit=getattr(p,'release_test',False)
    phases=trace['phases']
    for i in range(end):
        for j in range(8):
            d.ctrl[:]=u[8*i+j]
            assert not d.qfrc_applied.any() and not d.xfrc_applied.any()
            mj.mj_step(m,d)
            if audit:p.monitor.sample(d,phases[i])
            mj.mj_forward(m,d)
            if audit:p.judge.sample(d,phases[i])
        worst=max(worst,float(np.max(abs(states[i]-np.r_[d.time,d.qpos,d.qvel]))))
        p.device.push(d)
    require(worst<1e-8,'non-equivalent prefix')
    for j,s in enumerate(('left','right')):
        h=p.p.hands[s]
        p.f[s]=dict(zip(h.profile.active,refs[end-1,29+6*j:35+6*j]))
        h.set_hand_joints(p.f[s])
        h.state['command'][:]=d.ctrl[h.aids]
    p.q=refs[end-1,:29].copy()
    p.host.ref[:]=p.body()
    p.host.ref[p.host.arm.q]=p.q
    p.controller=Coordinator(p)
    p.stage='grip'
    p.push_count=0
    return worst

def study(source,base,parent,req,seal):
    work=base/'jobs'/req['run']
    work.mkdir()
    out=work/'receipt';out.mkdir()
    src=base/'jobs'/req['study_of']/'receipt'
    assert src.resolve().parent.parent==base/'jobs'
    manifest=read(src/'closed.json')
    for key in ('result.json','tools.json','initial.json','trajectory.npz','timing.json'):
        require(sha(src/key)==manifest['files'][key],key)
    assert read(src/'result.json')['seed']==req['seed']
    require(not read(src/'result.json')['accepted'] and read(src/'result.json')['mode']=='explore','diagnosis of unsuccessful physical runs only')
    trace=np.load(src/'trajectory.npz')
    if req['styles']==['compact']:
        return walk_only(source,base,parent,req,seal,trace,manifest,work,out,src)
    if req['styles']==['stood']:
        return arrival_only(source,base,parent,req,seal,trace,manifest,work,out)
    ib=int(np.flatnonzero(trace['phases']=='push')[0])
    inputs=read(src/'tools.json')
    push=next(a['args']for a in inputs if a['skill']=='push_bimanual')
    prior=[a for a in inputs if a['skill']=='change_stance'and a['output'].get('physical_state_changed')]
    result=[]
    import gc
    for style in req['styles']:
        folder=work/style/'raw';folder.mkdir(parents=True)
        with (folder/'progress.log').open('x')as log,contextlib.redirect_stdout(log):
            p,_=build(base,parent,folder,req,seal)
            replay_release=style.startswith('depart')
            begin=ib
            if replay_release:
                p.release_test=True
                p.parking=__import__('rsi_chair_push.score',fromlist=['Parking']).Parking(p.p)
                sample=p.judge.sample
                def record(d,label):
                    sample(d,label)
                    p.parking.sample(d,label)
                p.judge.sample=record
                p.parking.grasp=read(src/'grip-audit.json')
                begin=int(np.flatnonzero(trace['phases']=='contact_settle')[-1]+1)
            worst=advance(p,trace,begin)
            moved=next(a for a in reversed(inputs) if a['skill']=='move_bimanual')
            plan=next(json.loads(t.read_bytes()) for t in sorted(src.glob('pair_*/request.json'),reverse=True) if t.is_file())
            p.open_fingers={s:plan[0][s]['joints_rad']for s in ('left','right')}
            p.navigation=Navigation(p.ep,[])
            for j in range(len(prior)):p.navigation.submit([0,0],0.)
            p.study_style=style
            # Preserve the issue timestamp from the recorded action for transfer attribution.
            # These diagnostic runs get no completion credit. Formal runs use the live clock.
            recorded=read(src/'timing.json')
            same=next((r for r in recorded if r['operation']=='transport_plan'),None)
            if same is not None:
                p.slow.credit=same['remainder_ns']-same['advanced_ns']+same['wall_ns']
            outcome='ran'
            if replay_release:
                p.slow.credit=0
                p.stage='push'
                try:
                    command=next(x['args'] for x in inputs if x['skill']=='release_bimanual')
                    if 'relieve'in style:
                        from .transport import fine_translation
                        fine_translation(p,[-.026,0.])
                    release(p,**command)
                    for _ in range(155):p.tick('hold',p.q,p.f,False)
                except (TiltStop,ValueError) as e:
                    outcome=str(e)
                row=dict(style=style,seed=req['seed'],prefix_error=worst,status=outcome,watch=p.parking.result(p),
                    last=p.monitor.evidence(),links=sorted(set(item for r in p.judge.disallowed for item in r)),
                    stationary=p.parking.goals[-1],tail_nearby=sorted(set(item for g in p.parking.goals[-100:] for item in g['desk'])),
                    note=[e for e in p.events if e['type']in ('unloaded_departure','paired_translation')])
                result.append(row)
                np.savez_compressed(out/(style+'.npz'),states=p.states,controls=p.ctrl,refs=p.refs,phase=p.phases,seat=p.judge.chair)
                p.sensor.close();del p
                print(style,outcome,row['watch']['gates'],row['watch']['wheel_m'],row['watch']['under'],flush=True)
                gc.collect()
                continue
            try:
                transport(p,**push)
            except TiltStop as e:outcome=str(e)
            fin=p.monitor.evidence()
            m=p.m
            force=np.array(p.judge.contact).sum(2)
            d0=trace['seat'][8*ib-1]
            seat=p.d.xpos[p.p.score.seat]
            lag=trace['states'][ib:]
            avail=min(len(lag),len(p.states))
            overlap=float(np.max(abs(np.asarray(p.states[:avail])-lag[:avail]))) if avail else None
            row=dict(style=style,seed=req['seed'],prefix_error=worst,post_error=overlap,sim_ticks=len(p.states),status=outcome,
                continued_m=float(np.linalg.norm((seat-d0)[:2])),samples=len(force),both=int((force>0).all(1).sum()),
                peak=fin['peak_deg'],last=fin['stop'],bad_links=sorted(set(x for z in p.judge.disallowed for x in z)),
                unsupported=int((np.asarray(p.judge.loads).sum(1)<=.03).sum()))
            result.append(row)
            row['projection']=[e for e in p.events if e.get('type')=='contact_projection']
            row['bad_counts']={str(item):int(sum(item in t for t in p.judge.disallowed)) for item in row['bad_links']}
            np.savez_compressed(out/(style+'.npz'),states=p.states,controls=p.ctrl,attitude=p.walker.native.tracking.history,contact=force,
                                seat=p.judge.chair,loads=p.judge.loads,refs=p.refs,phase=p.phases)
            p.sensor.close();del p
        print(style,round(row['continued_m'],4),row['both'],row['samples'],outcome,len(row['bad_links']),row['unsupported'],round(max(row['peak'].values()),1),flush=True)
        gc.collect()
    save(out/'study.json',dict(protocol='actuator-prefix-diagnostic-only',accepted=False,source=req['study_of'],origin_sha=manifest['files']['trajectory.npz'],results=result))
    save(out/'closed.json',dict(plan=sha(source/'release.json'),files={f.name:sha(f)for f in out.iterdir()}))
    return 0


def arrival_only(source,base,parent,req,seal,trace,manifest,work,out):
    """Isolate the final transfer into a planted arm posture using the same upstream motors."""
    from .balanced_ready import finish_free
    indices=np.flatnonzero(trace['phases']=='stance_ready')
    end=int(indices[-1])
    begin=int(indices[np.flatnonzero(np.r_[True,np.diff(indices)>1])[-1]])
    assert trace['phases'][begin-1]!='stance_ready'
    folder=work/'stance'/'raw';folder.mkdir(parents=True)
    with (folder/'progress.log').open('x') as stream,contextlib.redirect_stdout(stream):
        p,_=build(base,parent,folder,req,seal)
        worst=advance(p,trace,begin)
        p.stage='free'
        final=trace['refs'][end,:29].copy()
        outcome='ran'
        try:
            finish_free(p,p.controller,final,occupied=[])
            for i in range(240):p.tick('stance_settle',p.q,p.f,False)
        except (TiltStop,ValueError) as exc:outcome=str(exc)
        fin=p.monitor.evidence()
        contact=np.array(p.judge.contact).sum(2)
        foot=np.asarray(p.judge.loads)
        ref0=trace['seat'][begin*8-1]
        move=np.linalg.norm(np.asarray(p.judge.chair)-ref0,axis=1)
        row=dict(status=outcome,seed=req['seed'],source=req['study_of'],prefix_error=worst,
            begin=begin,n=len(p.states),samples=fin['samples'],peak_deg=fin['peak_deg'],stop=fin['stop'],
            minimum_load=foot.min(0),peak_contact_N=contact.max(0),seat_max_mm=float(np.max(move)*1000),
            events=p.events,reference_end_error=max(abs(final[np.concatenate(p.walker.arm_indices)]-p.q[np.concatenate(p.walker.arm_indices)])))
        np.savez_compressed(out/'arrival.npz',states=p.states,controls=p.ctrl,phase=p.phases,contact=contact,load=foot)
        p.sensor.close()
    save(out/'study.json',dict(protocol='isolated_standing_control/1',accepted=False,results=[row],origin_sha=manifest['files']['trajectory.npz']))
    save(out/'closed.json',dict(plan=sha(source/'release.json'),files={f.name:sha(f)for f in out.iterdir()}))
    print(row['seed'],row['status'],row['peak_deg'],row['n'],row['peak_contact_N'],flush=True)
    return 0

def walk_only(source,base,parent,req,seal,trace,manifest,work,out,src):
    """Same submitted stances and noise stream. Never count a prefix as an episode."""
    from rsi_cola.walk import shift
    from .balanced_ready import finish_free
    phases=trace['phases']
    first=int(np.flatnonzero(phases=='change_stance')[0])
    moves=[s['args']for s in read(src/'tools.json')if s['skill']=='change_stance'and s['output'].get('physical_state_changed')]
    assert moves and len(moves)<=8
    folder=work/'walk'/'raw';folder.mkdir(parents=True)
    with (folder/'progress.log').open('x') as stream,contextlib.redirect_stdout(stream):
        p,_=build(base,parent,folder,req,seal)
        worst=advance(p,trace,first)
        p.stage='free'
        p.view=None
        outcome='ran'
        regions=[]
        try:
            for move in moves:
                i=len(p.states)
                shift(p,p.controller,dict(move,held=[]))
                for j in range(20):p.tick('stance_settle',p.q,p.f,False)
                final=p.empty_ready.copy()
                if 'home' not in req.get('approach',''):
                    for side,rows in enumerate(p.walker.arm_indices):
                        final[rows[1]]*=.91
                        final[rows[2]]+=(-.23 if not side else .23)
                finish_free(p,p.controller,final,occupied=[])
                for j in range(150):p.tick('stance_settle',p.q,p.f,False)
                regions.append([i,len(p.states)])
        except (TiltStop,ValueError) as exc:outcome=str(exc)
        fin=p.monitor.evidence()
        foot=np.array(p.judge.loads)
        links=sorted(set(item for r in p.judge.disallowed for item in r))
        row=dict(status=outcome,seed=req['seed'],source=req['study_of'],prefix_error=worst,
            begin=first,n=len(p.states),samples=fin['samples'],peak_deg=fin['peak_deg'],stop=fin['stop'],
            feet_N=foot.min(0),flight=int((foot.sum(1)<.03).sum()),bad_links=links,
            contact_count=sum(bool(x)for x in p.judge.disallowed),regions=regions)
        np.savez_compressed(out/'approach.npz',states=p.states,controls=p.ctrl,phase=p.phases,load=foot)
        p.sensor.close()
    save(out/'study.json',dict(protocol='isolated_stance_reference/1',accepted=False,results=[row],origin_sha=manifest['files']['trajectory.npz']))
    save(out/'closed.json',dict(plan=sha(source/'release.json'),files={f.name:sha(f)for f in out.iterdir()}))
    print(row['seed'],row['status'],row['peak_deg'],row['n'],row['contact_count'],row['flight'],row['bad_links'][:2],flush=True)
    return 0
