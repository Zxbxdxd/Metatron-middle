"""Interface-only tests with a local non-actuating fake. No device access or motion plans."""
from pathlib import Path
import sys,os,tempfile,json
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from common import *
import binding
from port import Port
from ready_service import public
from chair_approach_grip.guards import registered
from geometry_preview import placement

def fixture(tag):
    src=PROJECT/f"runs/r3-{tag}-13316/job/receipt/tools.json"
    return [i["output"] for i in json.loads(src.read_bytes())]

class Fixture:
    motion=False
    commissioned=False
    lease="non-actuating"
    issued=False
    def __init__(self,step):
        self.step=step;self.epoch=0;self.n=0
        self.a=fixture("g0007")
        self.g=fixture("g0001")
        self.tokens=[]
        self.frames=[]
        self.commands=[]
    def capture(self):
        assert self.n==self.epoch
        sample=clone(self.a[0] if self.n==0 else self.a[3] if self.n==1 and self.step else self.g[2])
        state=sample["observation"]
        state["task"]=dict(id=TASK,success=False)
        state["robot"].pop("stationary_ready",None)
        state["robot"]["kinematic_ready"]=True
        state["time_s"]=self.n*10+1.
        self.n+=1
        self.state=state;self.view=state["vision"]
        assert self.view["frame_id"] not in self.frames
        self.frames.append(self.view["frame_id"])
        return state
    def preview(self,args,num):
        kind=RAISE if "motion" in args else GRIP
        src=self.a[1] if kind==RAISE else self.g[3]
        p={k:src[k] for k in ("assessment","motion","reference_version","reference_sha256","prefix_ticks",
                               "reference_ticks","preview","observation_id") if k in src}
        p["observation_id"]=self.view["frame_id"]
        return p,NS(kind=kind)
    def offer(self,plan,binding):
        k=digest(binding)
        assert k not in self.tokens
        self.tokens.append(k);plan.key=k
        return k
    def stance(self,args):
        assert self.epoch==1 and self.step
        p=dict(waypoint=args["approach_palms"],before="fixture",after="fixture",frame_id=self.view["frame_id"],
               initial_same=True,changed_slots=[3,4],motion_authorized=False)
        return dict(transit_input=p),NS(kind=WALK)
    def compact(self):
        return {"assessment":self.a[1]["assessment"]},NS(kind=COMPACT)
    def dispatch(self,plan):
        assert plan.key==self.tokens[-1]
        if plan.kind==COMPACT:
            self.commands.append(plan.kind)
            return dict(frame_id=self.view["frame_id"],preview=plan.public["assessment"],
                        reference_sha256="fixture",body_translation_m=.01)
        self.epoch+=1
        self.commands.append(plan.kind)
        stale=clone(self.state)
        stale["vision"]["stale"]=True;stale["time_s"]+=1
        if plan.kind==RAISE:
            data=dict(motion="view_ready",plan_id=plan.key,reference_sha256=plan.public["reference_sha256"],
                      assessment=self.a[2]["assessment"],view_ready=True)
        elif plan.kind==WALK:
            data=dict(actual_xy_m=[.12,.13],actual_yaw_rad=.01,transit_input=plan.public["transit_input"],entry=plan.public.get("entry"))
        else:
            data={k:self.g[4][k] for k in ("tracking","segments","preview","assessment")}
            stale["robot"]=clone(self.g[4]["observation"]["robot"])
            stale["robot"].pop("stationary_ready",None)
            stale["robot"]["kinematic_ready"]=True
            stale["task"]["success"]=False
        return data,stale

def run(path):
    info,program,api=binding.load(path)
    for step in [False,True]:
        with tempfile.TemporaryDirectory() as folder:
            service=Fixture(step)
            port=Port(Path(folder),service,program,api)
            result=port.run()
            print(step,result,service.commands)
            assert not result["physical_success"] and not result["program_verified"]
            assert service.commands in ([[RAISE,COMPACT,WALK,GRIP],[RAISE,WALK,GRIP]] if step else [[RAISE,GRIP]])
            assert result["outcome"]["reason"]=="independent_grip_not_verified"
            assert result["exposures"]==2+int(step)
            assert port.call("move_bimanual",plan_id=service.tokens[-1])["dispatch"]=="none"
        with tempfile.TemporaryDirectory() as folder:
            service=Fixture(step)
            service.to_view=True
            port=Port(Path(folder),service,program,api)
            result=port.run()
            assert result["blocked"]=="operator_scope_ends_at_second_view",result
            assert not result["physical_success"] and not result["program_verified"]
            assert service.commands==[RAISE] and result["exposures"]==2
            assert len(service.tokens)==1 and service.epoch==1
            assert port.call("move_bimanual",plan_id="any")["dispatch"]=="none"
            print("PASS view-only",step,result["blocked"],service.commands)
    with tempfile.TemporaryDirectory() as folder:
        s=Fixture(False);p=Port(Path(folder),s,program,api)
        assert p.call("observe",mode="capture")["status"]=="completed"
        assert p.call("move_bimanual",plan_id="foreign")["status"]=="declined" and not s.commands
    print("PASS: two v2 branches and plan rejection. Protocol only.")
if __name__=="__main__":
    run(Path(sys.argv[1]) if len(sys.argv)>1 else PROJECT/"candidates/ready_grip")

