"""g0001 live observations, B74 grasp generation and five-point references.

No camera, network, actuator or simulation step in this module. Planners see
only measured robot channels and a single explicitly requested RGB-D exposure.
"""
from __future__ import annotations
import hashlib
import importlib
import json
import sys
from pathlib import Path
from functools import lru_cache
from types import SimpleNamespace as NS
from policy import assets,ensure,ROOT,site,SIDES,PHASES,np

DEPLOY=ROOT/"data/validation/compact-grip-20261224/deploy/allowlist"
RT=DEPLOY/"runtime"
EXTRA=ROOT/"data/validation/compact-push-20261224/records/r08"
ORDER=np.array([1,0,2,3,4,5])
INV="e4920a9f975a90afb98a5fd1d7a947cc60abfb3da4b6bee72ba87f61464103e1"
PUSH="8e265e31002e8e53d5e796479545e97b1d8d77fbc75ef6c26968586f81001e3c"


def plain(v):
    if isinstance(v,(np.ndarray,np.integer,np.floating,np.bool_)):
        return v.tolist()
    raise ValueError("non_public_type_"+type(v).__name__)


def dump(v):
    return json.dumps(v,default=plain,allow_nan=False,separators=(",",":"),sort_keys=True).encode()


def digest(v):
    return hashlib.sha256(dump(v)).hexdigest()


def read(p):
    return json.loads(p.read_bytes())


def check_assets():
    ensure(site.fingerprint(assets.RUN/"release.json")==assets.RELEASE,"wrong_task_release")
    release=read(assets.RUN/"release.json")["files"]
    for root,pin in ((DEPLOY,INV),(EXTRA,PUSH)):
        ensure(site.fingerprint(root/"inventory.json")==pin,"planner_inventory")
        for k,v in read(root/"inventory.json").items():
            p=root/k
            ensure(p.resolve()==p and root in p.parents and site.fingerprint(p)==v,"planner_drift_"+k)
            if root==EXTRA and k not in ("entry.py","frame.sh","rsi_onepass_a4/remote.py"):
                ensure(release.get(k)==v,"wrong_task_overlay_"+k)


@lru_cache(maxsize=1)
def bindings():
    check_assets()
    import rsi_sim2real
    ensure(Path(rsi_sim2real.__path__[0])==EXTRA/"rsi_sim2real","run_assets_resolve_first")
    rsi_sim2real.__path__.insert(1,str(RT/"rsi_sim2real"))
    sys.path[:0]=[str(RT),str(EXTRA)]
    # signals_rgbd.W must resolve the immutable local mesh, not a sim run.
    import signals_rgbd
    ensure(signals_rgbd.W==DEPLOY,"wrong_vision_asset_root")
    import rsi_cola,rsi_chair_mobile
    for pkg in (rsi_cola,rsi_chair_mobile):
        if str(EXTRA/pkg.__name__) not in pkg.__path__:
            pkg.__path__.insert(0,str(EXTRA/pkg.__name__))
    sys.path[:2]=[str(EXTRA),str(RT)]
    import chair_scene as scene
    import visual_fit
    from rsi_chair_push.transport import contact_guidance
    from rsi_chair_mobile.guidance import assess_view
    from rsi_chair_mobile.recipe import approach,align_free
    from rsi_agent_hand.provider import AgentHand
    from rsi_cola.motion import Coordinator
    from planted_host import Plant
    from rsi_sim2real.native_plant import palm_path
    from rsi_sim2real.compact_approach import ConfinedApproach
    from rsi_sim2real.tracking import Tracking
    from rsi_sim2real.recovery import relocalize
    from rsi_sim2real.paired_reach import arm_lengths,inspect
    from rsi_sim2real.registration_evidence import palm_tracking
    from rsi_vision.grasp_regions import resolve_region
    from rsi_revo2.control import HandController
    for root,names in ((RT,("visual_fit","chair_scene","signals_rgbd","rsi_agent_hand.provider",
                            "rsi_sim2real.paired_reach","rsi_revo2.control","rsi_sim2real.recovery")),
                       (EXTRA,("rsi_chair_push.transport","rsi_chair_mobile.recipe","rsi_chair_mobile.guidance",
                               "rsi_cola.motion","planted_host","rsi_sim2real.native_plant"))):
        for name in names:
            m=importlib.import_module(name)
            ensure(Path(m.__file__).resolve()==root/(name.replace(".","/")+".py"),"wrong_import_"+name)
    cfg=read(DEPLOY/"config/geometry.json")
    region=resolve_region(cfg["grasp_registry"]["chair_upper"])
    ensure(site.fingerprint(scene.CAD)==region["mesh_sha256"],"chair_mesh_drift")
    settings=read(DEPLOY/"config/parameters.json")
    return NS(**locals())


def tf(a):
    a=np.asarray(a,float)
    ensure(a.shape==(4,4) and np.isfinite(a).all() and np.allclose(a[3],[0,0,0,1],rtol=0,atol=1e-7) and
           np.allclose(a[:3,:3].T@a[:3,:3],np.eye(3),atol=1e-5) and np.linalg.det(a[:3,:3])>0,
           "invalid_transform")
    return a


def revo_to_rad(profile,digits):
    a=np.asarray(digits,float)
    ensure(a.shape==(6,) and (a>=0).all() and (a<=1).all(),"Revo2_normalized_input")
    return profile.lower+(profile.upper-profile.lower)*a[ORDER]


def rad_to_revo(profile,radians):
    r=np.asarray(radians,float)
    ensure(r.shape==(6,) and (r>=profile.lower).all() and (r<=profile.upper).all(),"Revo2_active_axes")
    return ((r-profile.lower)/(profile.upper-profile.lower))[ORDER]


class Measured:
    """FK projection of one base, 29 actuators and two six-channel hands."""

    def __init__(self,bundle,s,*,commands=None):
        self.ops=ops=bindings()
        _,self.m,layout,cfg,_,quat=bundle
        self.cfg=ops.cfg
        self.ctx=NS(settings=ops.settings,trial=ops.scene)
        w=self.walker=ops.ConfinedApproach(self.m,layout,runtime=(None,cfg))
        d=self.d=w.data
        self.seq=s["seq"]
        self.ns=s["mapped"]
        d.qpos[:3]=s["root"]
        d.qpos[3:7]=quat(np.asarray(s["imu"][:4]))
        d.qpos[w.q]=s["q"]
        d.qvel[w.v]=s["dq"]
        d.qvel[:3]=s["velocity"]
        d.qvel[3:6]=s["imu"][4:]
        self.hands={}
        self.f={}
        self.palms=dict(zip(SIDES,w.palms))
        self.joint_names={}
        self.command_source="last_confirmed" if commands is not None else "encoder_at_entry"
        for i,side in enumerate(SIDES):
            offset=slice(i*6,i*6+6)
            hand=self.hands[side]=ops.HandController(self.m,self.cfg["profiles"][side],
                prefix="robot_1/"+self.cfg["mounts"][side]["hand_prefix"])
            p=hand.profile
            self.joint_names[side]=list(p.active)
            enc=revo_to_rad(p,s["fingers"][offset])
            command=enc.copy() if commands is None else revo_to_rad(p,commands[offset])
            hand.state["command"][:]=command
            self.f[side]=dict(zip(p.active,command))
            d.qpos[hand.qadr]=p.expand(enc)
            d.qvel[hand.vadr]=p.mapping@((p.upper-p.lower)*np.asarray(s["rates"])[offset][ORDER])
        ensure(len(w.channels)==58 and set(w.channels)==set(range(58)),"mjb_robot_channels")
        w.sense(d.qpos,d.qvel,self.ns/1e9)
        for j,side in enumerate(SIDES):
            expected=ops.scene.body(d,w.wrists[j])@ops.scene.mount(self.cfg["mounts"],side)
            ensure(np.allclose(expected,ops.scene.body(d,w.palms[j]),atol=1e-7),"wrong_hand_mount")
        self.host=NS(m=self.m,d=d,arm=layout,joints=self.m.actuator_trnid[:29,0],hands=self.hands)
        self.grasps,self.registrations={},{}
        self.frame=None
        self.last_registration=None
        self.controller=None

    def records(self):
        w=self.walker
        return dict(time_s=self.d.time,com=self.d.subtree_com[w.base].copy(),
            soles=[self.ops.scene.body(self.d,i) for i in w.feet],
            base=self.ops.scene.body(self.d,w.base),
            shoulders={s:self.d.xpos[w.shoulders[i]].copy() for i,s in enumerate(SIDES)},
            hinges=self.d.qpos[w.q].copy(),
            palms={s:self.ops.scene.body(self.d,b) for s,b in self.palms.items()},
            commands={s:h.state["command"].copy() for s,h in self.hands.items()})

    def body(self):
        row=np.zeros(self.m.nq)
        row[self.m.jnt_qposadr[self.m.jnt_type==0]+3]=1
        row[self.walker.channels]=self.d.qpos[self.walker.channels]
        return row

    def sense(self):
        p=self.records()
        w=self.walker
        return dict(time_s=p["time_s"],base_T=p["base"],q_rad=p["hinges"],
            dq_rad_s=self.d.qvel[w.v].copy(),
            hands={side:dict(fk=p["palms"][side],wrist_fk=self.ops.scene.body(self.d,w.wrists[j]),
                    encoder_rad=self.d.qpos[h.qadr[h.active_rows]].copy(),
                    command_rad=h.state["command"].copy(),command_source=self.command_source)
                   for j,(side,h) in enumerate(self.hands.items())})

    def during(self,label,fn):
        return fn()

    def prepare(self):
        if self.controller is None:
            self.controller=self.ops.Coordinator(self)
        return self.controller


    def register(self,folder):
        """Only the explicit frame directory of this exposure. No retries."""
        ensure(self.frame is None,"one_exposure_per_station")
        ops=self.ops
        self.frame=site.fingerprint(folder/"rgb.png")
        rec=self.records()
        measurement,details=ops.visual_fit.detect(folder,rec["palms"])
        frames={}
        for k in ("chair",*SIDES):
            item=details.get(k) or {}
            if k in measurement and item.get("n",0)>0 and not item.get("error"):
                tf(measurement[k])
                frames[k]=self.frame
        offset=dict(source="unknown",bias=None)
        if set(SIDES)<=set(frames):
            pairs=[(measurement[k][:3,3],details[k]["encoder"]) for k in SIDES]
            ensure(all(np.linalg.norm(a-b)<=.015 for a,b in pairs),"unverified_hand_housing")
            offset=ops.relocalize({},pairs,calibration=None)
        bias=offset["bias"]
        reason=(details.get("chair") or {}).get("error")
        if len(frames)==3 and offset["source"]=="current":
            self.last_registration=tf(measurement["chair"]).copy()
            self.last_registration[:3,3]-=bias
        elif not reason:
            reason="missing_current_registration_"+",".join(sorted({"chair",*SIDES}-set(frames)))
        controller=self.prepare()
        view=ops.assess_view(rec["base"],self.last_registration,ops.region,None,None,bias,
                      ops.arm_lengths(controller.k,self.body()),reason)
        view.update(frame_id=self.frame,frame_time_s=rec["time_s"],source="sam3_wapr_rgbd",
            stale=False,status="captured",calibration=offset["source"],calibration_qualified=False,
            field_extrinsics_qualified=None,registration_frames=frames)
        ops.contact_guidance(self,view)
        return json.loads(dump(dict(vision=view,offset=offset,measurement=measurement,details=details,
                exposure_seq=self.seq,registered_frame=self.frame)))

    def preview(self,view,out,*,native_start):
        """Compute exactly one IK preview from the current view. Return only
        five-point references and digit positions to the private policy lane."""
        ensure(self.last_registration is None or self.frame==view.get("frame_id"),
               "another_frame_on_planner")
        ensure(view.get("status")=="captured" and view.get("registered") is True and
               view.get("source")=="sam3_wapr_rgbd" and view.get("stale") is False and
               view.get("calibration")=="current" and view.get("calibration_qualified") is False and
               view.get("frame_id") and view.get("registration_frames")==
               dict.fromkeys(("chair",*SIDES),view["frame_id"]),"current_triplet_required")
        self.frame=view["frame_id"]
        self.last_registration=tf(view["registered_pose"]).copy()
        ensure(not hasattr(self,"solver"),"preview_already_used")
        ops=self.ops
        self.out=out
        out.mkdir(mode=0o700)
        self.solver=ops.AgentHand(DEPLOY/"hands",out/"candidates")
        c=self.prepare()
        w=self.walker
        five,mounts,_=w.measured()
        w.native=NS(tracking=ops.Tracking(w,five))
        proposal=ops.Plant.propose(self)
        ensure(proposal.get("available"),"no_bimanual_candidate")
        orient=self.last_registration[:3,:3]
        seq=ops.approach(proposal,orient[:,2],orient[:,1])
        ops.align_free(seq,c,w,orient[:,2],orient[:,1])
        parts=c.plan(seq,dict(self.sense(),finger_origin=self.f),self.body(),None)
        segments=[part[-1] for part in parts]
        ensure(tuple(s["label"] for s in segments)==PHASES[1:],"phase_order")
        assessment=ops.inspect(segments)
        public=dict(preview=True,observation_id=self.frame,assessment=assessment,
            duration_s=sum(float(x["duration"]) for x in segments),
            approach_xyzw=[{s:r[s]["xyzw"] for s in SIDES} for r in seq[:2]])
        (out/"request.json").write_bytes(dump(seq))
        (out/"preview.json").write_bytes(dump(dict(**public,segments=segments)))
        if not acceptable(assessment):
            return json.loads(dump(public)),None
        paths=[]
        origin=np.array(native_start,dtype=float,copy=True)
        ensure(origin.shape==(5,4,4),"origin_requires_five_points")
        for row in origin:tf(row)
        active=set()
        for row,part in zip(seq,parts,strict=True):
            params,source,target,goals,selected,palms,displacement,meta=part
            active.update(s for s in SIDES if row.get(s))
            path=ops.palm_path(origin,mounts,palms,active=active,displacement=displacement)
            ensure(not path.transfers and tuple(path.correct)==(3,4) and len(params)==path.n+1,
                   "invalid_stationary_reference")
            digits=[]
            for u in params[1:]:
                pair=[]
                for side in SIDES:
                    profile=self.hands[side].profile
                    cmd={k:float(q+u*(target[side][k]-q)) for k,q in source[side].items()}
                    pair.extend(rad_to_revo(profile,profile.vector(cmd)).tolist())
                digits.append(pair)
            paths.append(dict(label=meta["label"],markers=path.markers,rotations=path.rotations,
                              yaw=path.yaw,correct=path.correct,digits=digits,goal=goals))
            origin[:,:3,3]=path.markers[-1]
            origin[:,:3,:3]=path.rotations[-1]
        # No IK angles are serialized. Plan keys bind the session separately.
        result=json.loads(dump(dict(paths=paths,segments=segments,observation_id=self.frame,
                                  preview_seq=self.seq,request_sha256=digest(seq))))
        return json.loads(dump(public)),result


def acceptable(a):
    def number(v):
        return type(v) in (int,float,np.float64) and np.isfinite(v)
    if a.get("field_advisory_override") is True:
        # Adapter field policy: numeric over-limit values stay recorded in
        # field_advisory and the original assessment fields; the action is
        # still offered so the operator can observe the complete execution.
        return bool(a.get("feasible") is True and a.get("issues")==[] and
                    (a.get("max_tilt_deg") is None or number(a.get("max_tilt_deg"))))
    advisory=a.get("fixed_stance_advisory") or {}
    tolerated=advisory.get("support_margin_tolerated") is True
    floor=-2.0 if tolerated else 0.0
    strict=all(number(a.get(k)) and a[k]>0 for k in ("com_margin_mm","capture_margin_mm"))
    margins=strict or (tolerated and all(number(a.get(k)) and a[k]>=floor for k in
                                        ("com_margin_mm","capture_margin_mm")))
    return bool(a.get("feasible") is True and a.get("issues")==[] and number(a.get("max_tilt_deg")) and
                0<=a["max_tilt_deg"]<20 and margins)

