# 原地双手握椅 · D12 开发候选

适用纯翻译仿真宿主。只验证了固定视觉和候选记录下的本地物理重播。代码中的物理目标和策略输入路点分别声明。

## __initial_rgb

~~~python
result = robo.call('observe', mode='capture')
ctx['initial_rgb'] = result['observation']['vision']
~~~

## stage_2

~~~python
m=robo.observe()['motion_state']
req=[dict(side=s,reserve_for=t,grasp_type='power_wrap',role='push',intent='grasp_and_push',loads=['push'],seed=0,reference=dict(palm_normal=[0,-1,0],wrist_to_knuckles=[0,0,1])) for s,t in [('left','right'),('right','left')]]
r=robo.call('grasp_candidates',state_id=m['state_id'],frame_id=m['frame_id'],requests=req)
ctx['choices']=r.get('candidates',[])
ctx['query_status']=[r.get('status'),r.get('reason')]
~~~

## stage_3

~~~python
m=robo.observe()['motion_state']
sel={s:[c for c in ctx['choices'] if c['side']==s and c['frame_id']==m['frame_id']][0] for s in ('left','right')}
ctx['sel']=sel
p=robo.call('pair_hands',state_id=m['state_id'],relation='co_grasp',**{s:dict(role='candidate',candidate=c['candidate_id']) for s,c in sel.items()})
ctx['pair']=p.get('pairs')
ctx['targets']={s:c['geometry']['grasp'] for s,c in sel.items()}
~~~

## stage_4

~~~python
import numpy as np
from scipy.spatial.transform import Rotation
m=robo.observe()['motion_state']
req=[dict(side=s,reserve_for=t,grasp_type='power_wrap',role='push',intent='grasp_and_push',loads=['push'],seed=0,reference=dict(palm_normal=[0,-1,0],wrist_to_knuckles=[0,0,1])) for s,t in [('left','right'),('right','left')]]
cs=robo.call('grasp_candidates',state_id=m['state_id'],frame_id=m['frame_id'],requests=req)['candidates']
sel={s:[c for c in cs if c['side']==s][0] for s in ['left','right']}
p=robo.call('pair_hands',state_id=robo.observe()['motion_state']['state_id'],relation='co_grasp',**{s:dict(role='candidate',candidate=c['candidate_id']) for s,c in sel.items()})
o=robo.observe()
m=o['motion_state']
R=np.array(m['objects']['chair_upper'])[:3,:3]
seg=[dict(label=l,seconds=d,settle_s=t) for l,d,t in [('raise',2.16,.46),('over',1.42,.46),('lower',1.18,.32),('grip',.74,0),('secure',.36,0)]]
seg[0]['chest']=robo.chest_target(o,12,-3,0,[.012,0,-.005])['spec']
for i,s in enumerate(['left','right']):
 c=sel[s]
 k=c['candidate_id']
 a=np.array(c['digits']['pregrasp'])
 b=np.clip(np.array(c['digits']['squeeze'])+[0,.078,.055,.055,.055,.055],0,m['finger_limits_rad'][s]['upper'])
 for j,st,off,q in [(0,'grasp',[[.060,.113,-.084],[-.032,.101,-.084]][i],[[.045,.149,.726,-.668],[.166,.105,.714,-.671]][i]),(1,'pregrasp',[[.006,.041,-.002],[-.006,.038,-.005]][i],[[-.0012,.0743,.7374,-.6714],[.0959,.051,.7227,-.6825]][i])]:
  seg[j][s]=dict(candidate=k,finger_stage='pregrasp',xyz=(np.array(c['geometry'][st]['xyz'])+R@off).tolist(),xyzw=(Rotation.from_matrix(R)*Rotation.from_quat(q)).as_quat().tolist())
 seg[2][s]=dict(candidate=k,stage='grasp',delta_m=(R@[0,[.016,.022][i],-.002]).tolist(),joints_rad=(a+.15*(b-a)).tolist())
 seg[3][s]=dict(candidate=k,stage='squeeze',delta_m=(R@[0,[.007,.011][i],[-.001,-.003][i]]).tolist(),joints_rad=b.tolist())
ctx['plan']=dict(pair_id=p['pairs'][0]['pair_id'],hands={s:dict(mode='move',tracking='fk',fk_start_s=1.46) for s in sel},chest=dict(mode='track',adjustment_m=[.02,.02,.01]),feet=dict(mode='fixed'),priority=['left','right','chest','feet'],segments=seg)
ctx['cs']=cs
ctx['basis']=R.tolist()
ctx['selected']=sel
~~~

## stage_5

~~~python
import numpy as np
from scipy.spatial.transform import Rotation
o=robo.observe()
m=o['motion_state']
segs=[]
for j,(x,w,h,slope,d) in enumerate([(.153,.213,-.091,-.76,1.8),(.232,.184,-.048,-.30,1.7)]):
 g=dict(label=['bend','view'][j],seconds=d,settle_s=[.12,.54][j])
 for s,sign in [('left',1),('right',-1)]:
  z=np.array([1,0,slope])/np.hypot(1,slope)
  y=np.array([0,1,0])
  g[s]=dict(frame='chest',xyz=[x,sign*w,h],xyzw=Rotation.from_matrix(np.column_stack([np.cross(y,z),y,z])).as_quat().tolist())
 segs.append(g)
segs[0]['chest']=robo.chest_target(o,11,0,0,[.006,0,-.004])['spec']
r=robo.call('move_bimanual',id='view_fixed08',state_id=m['state_id'],hands={s:dict(mode='move',tracking='native') for s in ['left','right']},chest=dict(mode='track',adjustment_m=[.01,.01,.01]),feet=dict(mode='fixed'),priority=['left','right','chest','feet'],segments=segs)
if r.get('completed') and r['motion_receipt']['active']>0:
 v=robo.call('observe',mode='capture')
 ctx['vision2']=robo.observe()['vision']
~~~

## stage_6

~~~python
m=robo.observe()['motion_state']
req=[dict(side=s,reserve_for=t,grasp_type='power_wrap',role='push',intent='grasp_and_push',loads=['push'],seed=0,reference=dict(palm_normal=[0,-1,0],wrist_to_knuckles=[0,0,1])) for s,t in [('left','right'),('right','left')]]
r=robo.call('grasp_candidates',state_id=m['state_id'],frame_id=m['frame_id'],requests=req)
ctx['new_candidates']=r.get('candidates')
ctx['candidate_format']=str(r.get('candidates'))[:1600]
~~~

## stage_7

~~~python
import numpy as np
from scipy.spatial.transform import Rotation
sides=['left','right']
m=robo.observe()['motion_state']
req=[dict(side=s,reserve_for=sides[1-i],grasp_type='power_wrap',role='push',intent='grasp_and_push',loads=['push'],seed=0,reference=dict(palm_normal=[0,-1,0],wrist_to_knuckles=[0,0,1])) for i,s in enumerate(sides)]
v=robo.call('grasp_candidates',state_id=m['state_id'],frame_id=m['frame_id'],requests=req)
m=robo.observe()['motion_state']
c={s:[a for a in v['candidates'] if a['side']==s][0] for s in sides}
p=robo.call('pair_hands',state_id=m['state_id'],relation='co_grasp',**{s:dict(role='candidate',candidate=c[s]['candidate_id']) for s in sides})
m=robo.observe()['motion_state']
B=np.array(m['objects']['chair_upper'])[:3,:3]
segs=[dict(label=l,seconds=d,settle_s=t) for l,d,t in [('raise',2.36,.46),('over',1.68,.42),('lower',1.28,.32),('grip',.72,.12),('secure',.36,0)]]
T=np.array(m['chest'])
yaw=np.arctan2(T[1,0],T[0,0])
segs[0]['chest']=dict(xyzw=Rotation.from_euler('ZYX',[yaw,-0.084,0]).as_quat().tolist())
for i,s in enumerate(sides):
 a=c[s]
 k=a['candidate_id']
 pos=np.array(a['geometry']['grasp']['xyz'])
 for j,(off,quat) in enumerate([([[.068,-.03][i],.113,-.098],[[.0822,.2083,.7247,-.6517],[.2129,.1337,.6972,-.6714]][i]),([[.009,-.009][i],.061,-.003],[[-.0012,.0743,.7374,-.6714],[.0959,.051,.7227,-.6825]][i])]):
  segs[j][s]=dict(candidate=k,finger_stage='pregrasp',xyz=(pos+B@np.array(off)).tolist(),xyzw=(Rotation.from_matrix(B)*Rotation.from_quat(quat)).as_quat().tolist())
 pre=np.array(a['digits']['pregrasp'])
 close=np.clip(np.array(a['digits']['squeeze'])+[0,.082,.066,.066,.066,.07],0,m['finger_limits_rad'][s]['upper'])
 for j,h,f in [(2,[.019,.018][i],.15),(3,[.009,.007][i],1)]:
  segs[j][s]=dict(candidate=k,stage='grasp',delta_m=(B@np.array([0,h,-.002])).tolist(),joints_rad=(pre+f*(close-pre)).tolist())
# Explicit S0 guide poses. The task poses, candidate identities and finger schedule stay independent.
waypoints=[[[0.023229, 0.0572, -0.016338, 0.374646, -0.087285, 0.080647], [0.032813, 0.042984, -0.023125, 0.373297, -0.208189, -0.023763]], [[-0.014074, 0.01354, -0.005907, 0.105264, 0.143161, 0.044197], [0.03041, -0.001406, -0.005652, 0.024981, -0.223975, 0.010834]], [[-0.040143, -0.020237, 0.004292, -0.053601, 0.336005, 0.094138], [0.045617, 0.051141, -0.021571, 0.302725, -0.339048, -0.173296]], [[-0.040918, -0.037329, 0.001546, -0.079414, 0.335865, 0.086253], [0.048243, 0.024405, -0.027995, 0.269822, -0.35327, -0.182848]]]
for j,row in enumerate(waypoints):
 for h,s in enumerate(sides):
  goal=segs[j][s]
  g=c[s]['geometry']['grasp']
  xyz=np.array(goal['xyz']) if 'xyz' in goal else np.array(g['xyz'])+np.array(goal['delta_m'])
  quat=goal['xyzw'] if 'xyzw' in goal else g['xyzw']
  v=np.array(row[h])
  guide=Rotation.from_rotvec(B@v[3:])*Rotation.from_quat(quat)
  goal['reference_palm']=dict(xyz=(xyz+B@v[:3]).tolist(),xyzw=guide.as_quat().tolist())
args=dict(id='pure_grip_D12',state_id=m['state_id'],frame_id=m['frame_id'],hands={s:dict(mode='move',tracking='native') for s in sides},feet=dict(mode='fixed'),chest=dict(mode='track',adjustment_m=[0,0,0]),priority=['left','right','chest','feet'],segments=segs)
if p.get('pairs'):
 pair=p['pairs'][0] if isinstance(p['pairs'],list) else p['pairs']
 if pair.get('pair_id'):
  args['pair_id']=pair['pair_id']
if p.get('completed'):
 r=robo.call('move_bimanual',**args)
 if r.get('completed'):
  ctx['holds']=robo.observe()['motion_state']['grips']
  e=robo.call('evaluate_grip',state_id=robo.observe()['motion_state']['state_id'])
  ctx['result']=robo.observe()['task']
~~~

