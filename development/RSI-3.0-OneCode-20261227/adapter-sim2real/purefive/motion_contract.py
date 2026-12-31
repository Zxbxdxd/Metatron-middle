"""Only specify intent syntax. No gait defaults, paths, grasp choices or task order."""
from copy import deepcopy

def obj(required,**fields):return dict(type="object",properties=fields,required=required.split(),additionalProperties=False)
def number(a,b):return dict(type="number",minimum=a,maximum=b)
def array(item,lo,hi):return dict(type="array",items=item,minItems=lo,maxItems=hi)
def vector(size,a=-100.,b=100.):return array(number(a,b),size,size)
def enum(*values):return dict(type="string",enum=list(values))
def spec(description,params,**extra):
    return dict(description=description,parameters=params,returns=dict(optional=[
        "status","completed","reason","error","observation","motion","pairs","candidates","preview",
        "execution_status","physical_state_changed","motion_receipt","confirmed_ticks","measured_segments","next_state","clock"]),**extra)
TEXT=dict(type="string",minLength=1,maxLength=120)
SIDE=enum("left","right")
def contract():
    v=vector(3)
    role=obj("mode tracking",mode=enum("move","world","body","carry","region"),
             tracking=enum("native"),object_id=TEXT,grip_id=TEXT,upright=dict(type="boolean"),
             join_s=dict(number(.06,15.),description="move only. Blend the initial marker residual over the first segment, including pivot paths. No added foot or hand segment."),
             min_world_m=v,max_world_m=v,follow_weight=vector(3,0.,1.))
    swing=enum("left","right","both","none")
    swing["description"]="Only these feet may swing. Zero translation keeps a foot planted unless expressly selected for an in-place swing."
    offset=obj("left_m right_m",left_m=vector(2,-.70,.70),right_m=vector(2,-.70,.70),swing=swing)
    offset["description"]=("Offsets from the last accepted nominal ankle references, in current horizontal pelvis axes. "
        "The measured ankle may differ. landing_options can explicitly convert desired measured travel into a proposal. "
        "No movement is submitted by that helper.")
    offset["allOf"]=[{"if":dict(required=["swing"],properties={"swing":enum(keep,"none")}),
                      "then":dict(properties={rest+"_m":{"const":[0,0]}})}
                       for keep,rest in (("left","right"),("right","left"))]
    feet=obj("mode",mode=enum("fixed","specified","adaptive"),first=SIDE,
         start_s=number(0,60),latest_s=number(0,60),swing_s=number(.20,2.),spacing_s=number(.2,2.5),
         clearance_m=number(.001,.16),sway_m=number(0,.10),options=array(offset,1,16),
         min_margin_mm=number(-100.,250.),max_tilt_deg=number(0,20.),min_gain_mm=number(-50,200),
         landing_blend_s=dict(type="number",minimum=0.,maximum=3.,
            description="Optional R1 coordinate transition after a swing. Fade only the last accepted FK11 landing translation, ending within the submitted timeline."))
    feet["properties"].pop("landing_blend_s")
    feet["properties"]["sway_m"]["description"]="Requested lateral chest cue in the support direction. Requires chest.mode=track if nonzero. Choose zero to keep the chest locked."
    feet["properties"]["apex_hold_fraction"]=dict(type="number",minimum=0.,exclusiveMaximum=1.,
        description="Optional fraction of the authorized swing at full height, centered in that swing with quintic rise and fall. Omit for the original bell. No change to step count, side, time, landing or non-selected foot.")
    feet["properties"]["weight_lead_s"]=dict(type="number",minimum=0.,maximum=.32,
          description="Begin the lateral chest shift this many seconds before the swing, reach its peak at toe-off and unwind by landing. Never changes ankle trajectories.")
    feet["properties"]["weight_hold_fraction"]=dict(type="number",minimum=0.,exclusiveMaximum=1.,
          description="With a positive weight_lead_s and sway_m, retain the support-side chest cue for this fraction of the selected swing and then unwind by touchdown. Does not activate a step or extend the clock.")
    feet["allOf"]=[{"if":dict(required=["weight_hold_fraction"],properties=dict(weight_hold_fraction={"exclusiveMinimum":0})),
                    "then":dict(required=["weight_lead_s","sway_m"],properties=dict(
                        mode=enum("specified","adaptive"),weight_lead_s={"exclusiveMinimum":0},sway_m={"exclusiveMinimum":0}))}]
    pose=dict(frame=TEXT,xyz=v,delta_m=v,rotvec=vector(3,-6.3,6.3),xyzw=vector(4,-1,1),interval=vector(2,0.,1.))
    phase=enum("pregrasp","grasp","squeeze")
    goal=obj("",**pose,pivot_m=v,sweep_rotvec=v,contact_local_m=v,object_delta_m=v,object_rotvec=v,
          candidate=TEXT,stage=phase,joints_rad=vector(6,-4,4),finger_stage=phase,finger_interval=vector(2,0.,1.))
    goal["properties"]["reference_palm"]=dict(obj("xyz xyzw",xyz=v,xyzw=vector(4,-1,1)),
        description="可选。仅 fixed + move。你明确选择的世界系掌心参考，须同时声明独立的物理目标。只在规划阶段生成五点输入，验收仍按物理目标与实测接触。")
    item=obj("label seconds",label=TEXT,seconds=number(.04,15.),settle_s=number(0,4.),
             chest=obj("",**pose),left=goal,right=goal)
    intent=obj("id state_id hands chest feet priority segments",id=TEXT,state_id=TEXT,
         hands=obj("left right",left=role,right=role),pair_id=TEXT,frame_id=TEXT,
         chest=obj("mode",mode=enum("track","world"),adjustment_m=vector(3,0,.50)),feet=feet,
         priority=array(enum("chest","feet","left","right"),4,4),segments=array(item,1,32))
    intent["properties"]["chest"]["properties"]["step_follow"]=dict(
        type="number",minimum=0.,maximum=1.,description=(
        "For track, scale the extra common translation from the mean of selected foot offsets. Default 1. "
        "Use 0 if your segment already specifies that chest travel. This does not change lateral sway, "
        "ankle references or region following. adjustment_m caps each added component before execution."))
    intent["properties"]["priority"].update(uniqueItems=True,
        description="Only the order of each region hand relative to feet is used. A hand before feet stays independent. A hand after feet follows with follow_weight within its bounds. The chest, fixed targets and order between hands are unaffected.")
    # Coordinate errors are contract errors, never reachability judgments.
    intent["allOf"]=[{"if":dict(properties=dict(chest=dict(properties=dict(mode={"const":"world"})))),
                      "then":dict(properties=dict(feet=dict(properties=dict(sway_m={"const":0})),
                          chest=dict(properties=dict(step_follow={"const":0}))))}]
    for side in ("left","right"):
        def goals(rule):
            return dict(properties=dict(segments=dict(items=dict(properties={side:rule}))))
        held=dict(properties=dict(hands=dict(properties={side:dict(properties=dict(mode=enum("carry","region")))})))
        obj_fields=("object_delta_m","object_rotvec")
        any_object={"anyOf":[{"required":[k]} for k in obj_fields]}
        incompatible=set(goal["properties"])-set(obj_fields)-{"interval","frame"}
        object_only={**any_object,"properties":{"frame":{"const":"world"}},
             "not":{"anyOf":[{"required":[k]}for k in sorted(incompatible)]}}
        intent["allOf"].append({"if":held,"then":goals(object_only),"else":goals({"not":any_object})})
    item_ref=obj("role",role=enum("candidate","measured_hold","observed_relation","free"),candidate=TEXT,grip_id=TEXT,object_id=TEXT)
    query=obj("state_id relation left right",state_id=TEXT,relation=enum("co_grasp","carry_manipulate","compare_relation","independent"),
         left=item_ref,right=item_ref)
    return dict(move_bimanual=spec("新版直达接口。从当前实测状态生成一条五点和手指参考并提交给原生 S0。无须预演令牌。只执行你明确选择的动作。",intent),
        inspect_motion=spec("可选计算。输入和 move_bimanual 一致。报告参考胸倾角和动作时长。给定脚位方案时，用本体 FK 静态比较各方案的质心余量。结果不能证明动态稳定或接触，不执行也不颁发许可。",deepcopy(intent)),
        pair_hands=spec("当帧双手关系查询。carry_manipulate 要求测得稳定握持，compare_relation 只比较当帧手物关系与另一只手的候选。未预演仍未评估。",query))

def chair_contract():
    req=obj("side grasp_type reference role intent seed loads",side=SIDE,grasp_type=TEXT,role=TEXT,
        intent=TEXT,seed=dict(type="integer",minimum=0,maximum=2147483647),loads=array(TEXT,1,4),
        reserve_for=SIDE,
        reference=obj("palm_normal wrist_to_knuckles",palm_normal=vector(3),wrist_to_knuckles=vector(3)))
    return dict(grasp_candidates=spec("查询当前椅背的 AgentHand 候选。请求指定手、抓法、物体系掌法向和指根方向。返回全部经身份核验的候选，不代选。",
        obj("state_id frame_id requests",state_id=TEXT,frame_id=TEXT,requests=array(req,1,2))),
        evaluate_grip=spec("只对已经执行完的双手握持调用原独立验收。没有自动运动或释放。",obj("state_id",state_id=TEXT)))
