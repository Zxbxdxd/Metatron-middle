"""Non-actuating O to A packet check. No camera, DDS, owner or GPU."""
import sys, json, copy
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent))
import chain,ipc
from common import *
import binding, ready_service, standing_spread, field_view
from reference import path_bytes, Path as Packet, five_at

b=binding.verify_local()
from view_clearance import plan_view,resting_pair
d=ROOT/"data/hardware/chair3-preflight-s0-kli4qvxx"
assert signature(d/"field.jsonl")=="3aeb267fc322e30863a7679d00de3b3aa480c211c6ddc42344abd425080927d5"
obs=json.loads((d/"field.jsonl").read_bytes().splitlines()[1])["reply"]["observation"]
s=chain.sample(b,obs,1)
p=ready_service.new_robot(b,s)
p.prepare()
s["anchor"]=p.walker.measured()[0]
job=standing_spread.plan(p,s)
assert job.public["requested_deg"]==[5,-5]
payload=Packet(path_bytes(SPREAD,123,job.parts))
assert payload.count==SPREAD_TICKS and payload.parts[0][1] is None
service=ready_service.Service(d,b,{"spread_requested":True},{},None)
service.offer(job,dict(preview=digest(job.public)))
assert job.frame is None and job.count==SPREAD_TICKS
try: service.offer(job,{})
except ValueError:pass
else:raise AssertionError("duplicate O")
fresh=copy.deepcopy(s)
fresh["seq"]+=1
standing_spread.verify_start(ready_service.new_robot(b,fresh),fresh,job)
# Project a perfect response for the FK and packet checks only. No new observation.
x=copy.deepcopy(fresh)
x["q"][16]+=np.deg2rad(5)
x["q"][23]-=np.deg2rad(5)
x["anchor"]=five_at(job.raw["reference"],job.raw["reference"].n)
post=ready_service.new_robot(b,x)
post.prepare()
assert standing_spread.verify_end(post,job,dict(values={},checks={}))["passed"]
assert not standing_spread.verify_end(p,job,dict(values={},checks={}))["passed"]
five,mounts,_=post.walker.measured()
np.testing.assert_allclose(x["anchor"],five,rtol=0,atol=1e-8)
_,program,_=binding.load(PROJECT/"delivery/OneCode-chair-approach-grip-g0010.zip")
profiles=binding.normalize(program.document["stages"][1]["cells"][0]["code"])[1]
snap=dict(post.sense(),finger_origin=copy.deepcopy(post.f))
field_view.check_empty(snap,five[0])
plans=[]
for profile in profiles:
 rows=field_view.local_view_rows(five[0],profile)
 parts,a=plan_view(post,rows,snap,post.body())
 assert acceptable(a),a
 ref=field_view.join_view(x["anchor"],mounts,parts)
 if not plans:first=ref
 plans.append(a["feasible"])
print("nominal_only",job.public["predicted_outward_mm"],"post_O_geometry",plans,flush=True)
ipc.exercise(str(HERE/"tests/packet"),s,[(SPREAD,job.parts),(RAISE,[(first,None)])])
print("PASS simulated packet continuity only, no physical acceptance")

