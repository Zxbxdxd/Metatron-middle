o=robo.observe()
v=o['vision']
ctx['target']=None
if o['robot']['control_phase']=='free' and v.get('static_target_available') and not v.get('stale'):
    for end in [[0.232,0.184,-0.048,-0.30,1.7],[0.212,0.190,-0.051,-0.34,1.9],[0.222,0.199,-0.044,-0.32,2.0]]:
        p=robo.call('preview_bimanual', observation_id=v['frame_id'], motion='view_ready', profile=[[0.153,0.213,-0.091,-0.76,1.8],end])
        if p.get('assessment',{}).get('feasible') and p.get('plan_id'):
            r=robo.call('move_bimanual',plan_id=p['plan_id'])
            ctx['raise_status']=r.get('status')
            target=r.get('locked_target')
            if not target and (r.get('status')=='view_ready' or r.get('view_ready')):
                shot=robo.call('observe',mode='capture')
                nv=robo.observe()['vision']
                if shot.get('status')=='completed' and nv.get('status')=='captured' and not nv.get('stale') and nv.get('frame_id')!=v['frame_id'] and nv.get('registered',{}).get('chair'):
                    target=nv['frame_id']
            if isinstance(target,dict):
                target=target.get('observation_id')
            ctx['target']=target
            break
if ctx['target']:
    for gap in [0.046,0.065,0.083,0.028]:
        g=robo.call('preview_bimanual', observation_id=ctx['target'],raise_outward_m=gap)
        if g.get('assessment',{}).get('feasible') and g.get('plan_id'):
            grip=robo.call('move_bimanual',plan_id=g['plan_id'])
            ctx['grip_status']=grip.get('status')
            break
s=robo.observe()
ctx['phase']=s['robot']['control_phase']
ctx['task']=s['task']