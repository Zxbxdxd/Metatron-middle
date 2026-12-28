"""Deployment-owned AgentHand. Generate from observation, never from a successful episode."""
from copy import deepcopy
import json
from pathlib import Path
from time import monotonic

import numpy as np

from . import FAMILIES,PHASES,SIDES, VERSION
from .catalog import Archive,active,check_timing
from .common import (Rejection,canonical,digest,frame, require,rotation_distance)
from .assembly import enclosing_box, visibility
from .fit import Fit
from .early_capacity import enough, report as search_report
from .hand import Hand
from .intent import INTENTS,normalized
from .load import load_envelope
from .path import contacts_at,preview_path,stages
from .proposals import proposals


class AgentHand:
    def __init__(self,directory,output):
        self.hands={s:Hand(directory,s) for s in SIDES}
        self.archive=Archive(Path(output)/"provider-archive","agent_hand",VERSION,
                             {s:h.profile for s,h in self.hands.items()})

    def describe(self):
        return dict(provider="agent_hand",version=VERSION,
                    families=list(FAMILIES),sides=list(SIDES),intents=list(INTENTS),
                    hand_contact_ids=self.hands["left"].ids,
                    joints={s:dict(order=h.profile.names, active=h.profile.active,
                           lower_rad=h.profile.lower.tolist(),upper_rad=h.profile.upper.tolist(),
                           speed_rad_s=h.profile.speed.tolist(),coupling=h.profile.mapping.tolist(),
                           offset_rad=h.profile.offset.tolist(),profile_sha256=h.spec["profile_sha256"])
                        for s,h in self.hands.items()},
                    positions="object_m",orientations="xyzw",load_test="disabled")

    def verify(self,candidate,binding,*,request=None):
        return self.archive.verify(candidate,binding,request=request)

    def generate(self,request,scene):
        start=monotonic()
        try:
            q=normalized(request,scene.binding,scene.surface.regions)
            hand=self.hands[q["side"]]
            box=enclosing_box(scene)
            if box is not None:
                raise Rejection("no_solution","target_enclosed_by_solid",obstacle_id=box,
                                adjustable=["inspect_or_move_obstacle","observation_id"])
            budget=q["budget"]
            deadline=start+budget["timeout_ms"]*.001
            failed=[]
            plans=[]
            tried=0
            exhausted=False
            reached=False
            for prop in proposals(hand,scene,q):
                tried+=1
                report={}
                try:
                    t,x,report=Fit(hand,scene,q,prop,deadline).solve()
                    data=self._candidate(hand,scene,q,prop,t,x,report)
                    if monotonic()>deadline:
                        exhausted=True
                        break
                    plans.append(data)
                    if enough(plans,budget,duplicates):
                        reached=True
                        break
                except Rejection as exc:
                    if exc.status=="budget_exhausted":
                        exhausted=True
                        break
                    if exc.status!="no_solution":raise
                    limited=(report.get("evaluations",0)>=budget["iterations"] and not report.get("converged"))
                    failed.append(dict(start=prop.offset_index,reason=exc.reason,iteration_limit=limited,
                                       evaluations=report.get("evaluations"),**exc.detail))
            timing=round(1000*(monotonic()-start),3)
            meta=dict(solve_ms=timing,starts=tried,timeout=exhausted,failures=failed,
                      budget=budget,provider="agent_hand",cache_hit=False)
            meta.update(search_report(plans,budget,tried,reached,exhausted,duplicates))
            if not plans:
                best=min(failed,key=lambda d:abs(d.get("minimum_residual_m") if
                             d.get("minimum_residual_m") is not None else 1e3),default={})
                if exhausted:
                    return Rejection("budget_exhausted","time_limit",adjustable=["budget.timeout_ms"]).receipt(**meta)
                if failed and len(failed)==tried and all(f.get("iteration_limit") for f in failed):
                    return Rejection("budget_exhausted","iteration_limit",adjustable=["budget.iterations"]).receipt(**meta)
                return Rejection("no_solution",best.get("reason","no_feasible_contact"),
                     **{k:v for k,v in best.items() if k!="reason"}).receipt(**meta)
            chosen=[]
            for plan in sorted(plans,key=lambda p:-p["preview"]["rank_score"]):
                if any(duplicates(plan,c) for c in chosen):continue
                chosen.append(self.archive.store(q,scene.binding,plan))
                if len(chosen)>=budget["max_candidates"]:break
            return dict(status="completed",completed=True,physics_advanced=False,candidates=chosen,
                    rank=[c["id"] for c in chosen],**meta)
        except Rejection as exc:
            return exc.receipt(solve_ms=round(1000*(monotonic()-start),3))
        except (KeyError,TypeError,ValueError,IndexError) as exc:
            return Rejection("invalid_request","invalid_contact_geometry",message=str(exc)).receipt()

    def _candidate(self,hand,scene,q,prop,t,x,report,*,edited=None):
        rows,groups,opposition=contacts_at(hand,scene,q,prop,t,x)
        if edited is None:points,preload=stages(hand,scene,q,prop,t,x,rows)
        else:points,preload=edited,{"model":"explicit_agent_edit","measured_N":None}
        path=preview_path(hand,scene,q,points,rows)
        load=load_envelope(hand,scene,t,x,rows,q["contact_intent"])
        hidden=visibility(rows,scene.surface)
        p=hand.profile
        margin=np.minimum(x-p.lower,p.upper-x)
        thumb=t[:3,1]*(1 if hand.side=="right" else -1)
        ref=float(np.trace(t[:3,:3].T@prop.hint)/3) if prop.hint is not None else 0.
        alignment=float(thumb@scene.up)
        travel=float(np.linalg.norm(scene.initial[:3,3]-frame(points["pregrasp"][0])[:3,3]))
        span=float(np.linalg.norm(scene.shoulder-t[:3,3]))
        # Visible and auditable soft preferences. Never substitute the winner
        # for a lower-ranked candidate selected by the caller.
        scores=dict(load=.65*min(load["relative_capacity"] or 0.,2.),contacts=.12*len(rows),
            opposition=.48*(opposition or 0.),rotation=(.68 if "grip_reference" in q else .27)*ref,
            forehand=.12*alignment if prop.hint is not None else 0.,
            joint_margin=.8*min(.18,float(min(margin))),travel=-.46*travel,arm_span=-2.3*span,
            residual=-.02*min(float(report.get("cost",0)),20.))
        from .path import preferences
        matched=preferences(hand,scene,q,rows)
        if matched:scores["contact_preferences"]=.32*sum(matched)/len(matched)
        preview=dict(hand_path=path,predicted_preferences=matched,occluded_contact_digits=hidden,rank_score=sum(scores.values()),components=scores,
            minimum_drive_margin_rad=float(min(margin)),thumb_world=(scene.world[:3,:3]@thumb).tolist(),
            forehand_alignment=alignment,estimated_shoulder_span_m=span,
            estimated_load=load,continuation=q.get("continuation"),body_checked=False)
        constraints=dict(required_contact_groups=groups,contact_intent=q["contact_intent"],
                        earliest_contact="grasp", observed_support_ids=scene.binding["support_observations"])
        if q["contact_intent"].get("max_closure_correction_rad"):
            from .closure import plan
            constraints["encoder_closure"]=plan(hand,scene,q,points,rows)
        return dict(**points,grasp_type=q["grasp_type"],object_region=q.get("object_region"),
            contacts=rows,constraints=constraints,preview=preview,grasp_binding=scene.binding,
            contact_selection={k:q[k] for k in ("contact_point_ids","contact_template") if k in q},
            evidence=dict(fit=report,start=prop.offset_index,geometry=scene.surface.describe(),
                approach_surfaces=scene.support_planes,
                input_sha256=digest(scene.evidence()),preload=preload,measured_contacts=None,
                observation_source=scene.binding["source"],load_verified=False))

    def edit(self,original,scene,edits):
        try:
            self.verify(original,scene.binding)
            require(isinstance(edits,list) and 1<=len(edits)<=32,"missing_edits")
            request=json.loads((self.archive.root/(original["id"]+".json")).read_bytes())["request"]
            hand=self.hands[original["side"]]
            points={phase:deepcopy(original[phase]) for phase in PHASES}
            changes=[]
            for edit in edits:
                phase=edit["stage"]
                index=edit["index"]
                require(phase in PHASES and type(index) is int and 0<=index<len(points[phase]),
                        "edit_phase_or_index")
                patch={k:v for k,v in edit.items() if k not in ("stage","index")}
                require(patch and set(patch)<={"time_s","position_in_object_m","orientation_in_object_xyzw","joints_rad"},
                        "immutable_candidate_field")
                points[phase][index].update(deepcopy(patch))
                changes.append(edit)
            require(canonical(points)!=canonical({k:original[k] for k in PHASES}),"no_change")
            check_timing(points,hand.profile)
            base=original["evidence"]["start"]
            prop=next(p for p in proposals(hand,scene,request) if p.offset_index==base)
            target=points["grasp"][-1]
            t=frame(target)
            x=active(hand.profile,target["joints_rad"])
            data=self._candidate(hand,scene,request,prop,t,x,{"edited":True},edited=points)
            # An edited squeeze must retain the originally requested groups.
            final=points["squeeze"][-1]
            final_pose=frame(final)
            final_q=active(hand.profile,final["joints_rad"])
            hand.fk(final_q)
            d,_=scene.surface.sdf(hand.support(0)@final_pose[:3,:3].T+final_pose[:3,3])
            ids=hand.samples(0)[1]
            for row in data["contacts"]:
                if row["required"]:
                    keep=np.isin(ids,[hand.index[link] for link in row["contact_group"]])
                    require(d[keep].min()<=row["tolerance_m"],"edited_squeeze_loses_contact","no_solution",
                        finger=row["digit"],minimum_residual_m=float(d[keep].min()),adjustable=["edits"])
            request["parent_id"]=original["id"]
            request["edits"]=changes
            data["evidence"]["parent_id"]=original["id"]
            result=self.archive.store(request,scene.binding,data)
            return dict(status="completed",completed=True,physics_advanced=False,candidates=[result],
                        parent_id=original["id"],candidate_id=result["id"])
        except Rejection as exc:return exc.receipt()
        except (KeyError,TypeError,IndexError,ValueError,StopIteration) as exc:
            return Rejection("invalid_request","malformed_edit",message=str(exc)).receipt()


def duplicates(a,b):
    ta,tb=(frame(c["grasp"][-1]) for c in (a,b))
    return (np.linalg.norm(ta[:3,3]-tb[:3,3])<.004 and rotation_distance(ta,tb)<.10
            and [r["link"] for r in a["contacts"]]==[r["link"] for r in b["contacts"]])
