"""Directional, quasi-static wrench ranking. Not a force measurement or a lift test."""
import warnings
import numpy as np
from scipy.optimize import linprog,OptimizeWarning
from .common import axis,require,scalar,unit,vector


def pyramid(normal,mu,edges=8):
    z=-np.asarray(normal)
    u=unit(np.cross(z,np.eye(3)[np.argmin(abs(z))]))
    v=np.cross(z,u)
    a=np.arange(edges)[:,None]*(2*np.pi/edges)
    return z+mu*(np.cos(a)*u+np.sin(a)*v)


def load_envelope(hand,scene,pose,q,contacts,intent):
    """Maximise a common multiple of the requested wrench with friction and drive limits."""
    return joint_envelope(scene,[(hand,pose,q,contacts)],intent)


def joint_envelope(scene,parts,intent):
    """All wrenches act on one rigid object. A registered hinge reacts off-axis loads.

    Each hand has its own six motor limits. Only the payload is shared. No
    assumption that the second hand can double the capacity of the first.
    """
    require(len(parts) in (1,2) and len({h.side for h,_,_,_ in parts})==len(parts),"distinct_hands_required")
    info=scene.loads
    hinge=info.get("hinge")
    labels=intent.get("loads",["gravity"])
    assumptions={}
    unknown=[]
    def value(name, nominal, lo, hi):
        if info.get(name) is None:
            unknown.append(name)
            x=nominal
        else:x=info[name]
        assumptions[name]=x
        return scalar(x,name,lo,hi)
    mass=value("mass_kg",.15,.001,30)
    force_limit=value("normal_limit_N",4.,.05,60)
    mu=value("mu_min",.45,.01,3.)
    mu_high=value("mu_max",max(.8,mu),mu,3.)
    center=info.get("center_object_m")
    if center is None:
        unknown.append("center_object_m")
        center=scene.surface.center.tolist()
    center=vector(center)
    assumptions["center_object_m"]=center.tolist()
    force=-scene.up*mass*9.81 if "gravity" in labels else np.zeros(3)
    torque=np.zeros(3)
    if "counter_torque" in labels:
        amount=value("torque_Nm",.08,0.,20.)
        torque=unit(vector(info.get("torque_axis_object",scene.up)))*amount
        require(np.linalg.norm(torque)>1e-8,"nonzero_torque_direction")
    if "lateral" in labels or (set(labels)&{"pull","push"} and
                (not hinge or info.get("force_object_N") is not None)):
        if info.get("force_object_N") is None:
            unknown.append("force_object_N")
        force=force+vector(info.get("force_object_N",[1.,0.,0.]))
    assumptions["external_force_N"]=force.tolist()
    assumptions["external_torque_Nm"]=torque.tolist()
    ext=np.r_[force,torque]
    common=dict(kind="quasi_static_inner_friction_pyramid",measured_load_N=None,
                unknown=unknown,assumptions=assumptions,offline_load_test=False)
    project=np.eye(6)
    if hinge is not None and set(labels)&{"pull","push"}:
        direction=axis(hinge["axis_object"])
        pivot=vector(hinge["pivot_object_m"])
        resistance=scalar(hinge["resistance_Nm"],"resistance_Nm",0.,100.)
        project=np.r_[np.cross(direction,center-pivot),direction][None]
        ext=project@ext-resistance
        assumptions.update(hinge=dict(axis_object=direction.tolist(),pivot_object_m=pivot.tolist(),
            resistance_Nm=resistance,projected_external_Nm=float(ext[0]),off_axis_reactions="unbounded"))
        common["kind"]="one_direction_hinge_moment"
        if ext[0]>=-1e-7:
            return dict(**common,relative_capacity=None,reason="no_resisting_torque")
    if np.linalg.norm(ext)<1e-7:
        return dict(**common,relative_capacity=None,reason="no_task_wrench")
    rows=[]
    drives=[]
    effort=[]
    for hand,pose,q,contacts in parts:
        hand.fk(q)
        rot=pose[:3,:3]
        profile=hand.profile
        prefix=hand.side+"/" if len(parts)>1 else ""
        ix=len(drives)
        drives.extend(prefix+d for d in profile.active)
        effort.extend(profile.effort)
        for c in contacts:
            require(c["side"]==hand.side,"contact_hand_mismatch","source_mismatch")
            p=np.asarray(c["point_object_m"])
            J=hand.jacobian(rot.T@(p-pose[:3,3]),c["link"])
            rows.append((prefix+c["digit"],p,axis(c["normal_object"]),J.T@rot.T,ix,profile))
    digits=sorted({r[0] for r in rows})
    if not rows:
        return dict(**common,relative_capacity=0.,reason="no_remaining_contact")
    effort=np.array(effort)
    def solve(friction):
        basis=[]
        joint=[]
        limits=[]
        for digit,p,normal,jt,ix,profile in rows:
            forces=pyramid(normal,friction)
            basis.append(np.c_[forces,np.cross(p-center,forces)])
            block=np.zeros((len(forces),len(drives)))
            block[:,ix:ix+len(profile.active)]=[profile.active_torque(jt@f) for f in forces]
            joint.append(block)
            limits.append(np.tile([float(digit==k) for k in digits],(len(forces),1)))
        w=project@np.vstack(basis).T
        tau=np.vstack(joint).T
        finger=np.vstack(limits).T
        A=np.vstack([finger,tau,-tau])
        b=np.r_[np.full(len(digits),force_limit),effort,effort]
        with warnings.catch_warnings():
            warnings.filterwarnings("ignore","Unrecognized options detected",OptimizeWarning)
            result=linprog(np.r_[np.zeros(w.shape[1]),-1.],
                A_ub=np.c_[A,np.zeros(len(b))], b_ub=b,
                A_eq=np.c_[w,ext],b_eq=np.zeros(len(ext)),bounds=(0,None),
                method="highs",options={"threads":1,"parallel":False})
        if not result.success:
            return dict(mu=friction,capacity=None,status=int(result.status))
        sol=result.x[:-1]
        return dict(mu=friction,capacity=float(result.x[-1]),
           normal_N=dict(zip(digits,(finger@sol).tolist())),
           active_torque_Nm=dict(zip(drives,(tau@sol).tolist())),
           peak_effort_fraction=float(max(abs(tau@sol)/effort)),
           equilibrium_residual=float(np.linalg.norm(w@sol+result.x[-1]*ext)))
    low=solve(mu)
    high=solve(mu_high) if mu_high>mu else low
    return dict(**common,relative_capacity=low["capacity"],low=low,high=high)
