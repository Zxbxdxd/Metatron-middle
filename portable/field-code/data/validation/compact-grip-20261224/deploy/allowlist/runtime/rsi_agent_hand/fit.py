"""Joint contact, normal and clearance solve with analytic coupled FK derivatives."""
from time import monotonic

import numpy as np
from .algebra import contiguous_ranges, minima
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from .common import tf, Rejection, unit
from .geometry import box_distance
from .proposals import surface_ids


def skew(v):
    x,y,z=v
    return np.array([[0.,-z,y],[z,0.,-x],[-y,x,0.]])


def left_jac(v):
    a=np.linalg.norm(v)
    W=skew(v)
    if a<1e-5:return np.eye(3)+.5*W+W@W/6.
    return np.eye(3)+((1-np.cos(a))/a**2)*W+((a-np.sin(a))/a**3)*(W@W)


def angular_jac(vectors,H):
    # spatial derivative of rotated vectors for a finite rotation vector.
    out=np.empty((len(vectors),3,3))
    x,y,z=vectors.T
    out[:,0,:]=z[:,None]*H[1]-y[:,None]*H[2]
    out[:,1,:]=x[:,None]*H[2]-z[:,None]*H[0]
    out[:,2,:]=y[:,None]*H[0]-x[:,None]*H[1]
    return out


def min_id(value, geom):
    """One minimum per link. Hand samples of one link are contiguous."""
    return minima(value,contiguous_ranges(geom))


def pose_at(proposal,x):
    r=Rotation.from_rotvec(x[3:6]).as_matrix()@proposal.basis
    return tf(proposal.center+x[:3]-r@proposal.focus,r)


def derivative(hand,L,idx,R,dx,H):
    n=len(L)
    J=np.empty((n,3,12))
    J[:,:,:3]=np.eye(3)
    J[:,:,3:6]=angular_jac(dx,H)
    J[:,:,6:]=R@hand.position_derivative(L,idx)
    return J


class Fit:
    """Analytic first derivatives at the active mesh support features."""
    def __init__(self, hand, scene, request, prop, deadline):
        self.hand=hand
        self.scene=scene
        self.q=request
        self.p=prop
        self.deadline=deadline
        self.ci=request["contact_intent"]
        self.banned={int(i) for a in self.ci.get("forbidden",[])
                     if not (set(a)&{"point_object_m","region","normal_object","distal_direction_object"})
                     for i in surface_ids(hand,a["digit"],a.get("surface","any"))}
        self.targets=[]
        for a in prop.anchors:
            region=a.spec.get("region",request.get("object_region"))
            target=a.spec.get("point_object_m")
            if target is None and region and a.spec.get("region"):
                target=np.mean(scene.surface.regions[region]["bounds_object_m"],axis=0)
            self.targets.append(None if target is None else np.array(target,float))
        if prop.family=="hook":
            from .hook import aperture
            axis,inward,gap,center,radius=aperture(scene,request)
            self.direction=inward
            self.across=unit(np.cross(inward,axis))*(1 if hand.side=="right" else -1)
            self.centre_bar=center
            self.radius_bar=radius
            self.prebend=(.68,.78,.74,.85,.62)[prop.offset_index%5]
            self.seat=center+radius*inward
            self.panel_offset=float(inward@center+radius+gap)
        self.x0=np.r_[np.zeros(6),prop.q]
        scale=np.array([.014,.014,.013,.21,.21,.20,.35,.34,.4,.4,.4,.4])
        if any(a.spec.get("point_object_m") is not None for a in prop.anchors):
            scale[:6]*=2.5
        self.inv_scale=1./scale
        self.local=hand.samples(38)
        self.ids=self.local[1]
        self.ranges=contiguous_ranges(self.ids)
        self.digits=hand.digits
        self.group=np.arange(len(self.digits))
        self.penalty=np.zeros(len(self.digits))-.00012
        self.strength=np.full(len(self.digits),1./.00032)
        self.support_clearance=np.full(len(self.digits),.0025)
        if prop.family=="plate_rim":
            free=set(range(5))-set(self.digits[a.ids[0]] for a in prop.anchors if a.required)
            self.support_clearance[np.isin(self.digits,list(free))]=.0055
        for k in self.banned:self.penalty[k]=.004
        unused=set(range(5))-set(self.digits[a.ids[0]] for a in prop.anchors)
        if prop.family in ("tip_pinch","tripod","hook"):
            for i in unused:
                self.penalty[self.digits==i]=.003
        self.last=None
        self.calls=0

    def evaluate(self,x):
        if monotonic()>self.deadline:
            raise Rejection("budget_exhausted","deadline",evaluations=self.calls)
        self.calls+=1
        h=self.hand
        h.fk(x[6:])
        pose=pose_at(self.p,x)
        R,t=pose[:3,:3],pose[:3,3]
        H=left_jac(x[3:6])
        all_local=h.at(*self.local)
        all_world=all_local@R.T+t
        distances,normals=self.scene.surface.sdf(all_world)
        idx=minima(distances,self.ranges)
        if self.p.family=="hook":
            from .bar import witnesses
            P,g,n=witnesses(self.scene.surface,all_world,self.ids,idx,distances,normals)
            local=(P-t)@R
        else:
            local=all_local[idx]
            P,g,n=all_world[idx],distances[idx],normals[idx]
        dx=(local-self.p.focus)@R.T
        J=derivative(h,local,self.group,R,dx,H)
        G=np.einsum("ij,ijk->ik",n,J)
        contact_active=g<self.penalty
        residual=[(x-self.x0)*self.inv_scale,np.minimum(g-self.penalty,0)*self.strength]
        jac=[np.diag(self.inv_scale),G*(contact_active*self.strength)[:,None]]
        def append(v,j,w):
            residual.append(np.atleast_1d(v)*w)
            jac.append(np.atleast_2d(j)*w)
        # Capped clearance penalties apply to every link, even a nonparticipating digit.
        planes=list(self.scene.clearances(all_world))
        if self.p.family=="hook":
            planes.append(("panel",self.panel_offset-all_world@self.direction,
                           np.broadcast_to(-self.direction,all_world.shape)))
        for name in self.ci.get("avoid_regions",[]):
            d,no=box_distance(all_world,self.scene.surface.regions[name]["bounds_object_m"])
            planes.append((name,d,no))
        for _,d,no in planes:
            sel=minima(d,self.ranges)
            # A thin plate leaves little room for a non-bearing ring or
            # small finger as the grasp relaxes. Keep extra clearance from
            # registered supports while solving the contact pose.
            need=self.support_clearance
            swept=(all_local[sel]-self.p.focus)@R.T
            B=derivative(h,all_local[sel],self.group,R,swept,H)
            D=np.einsum("ij,ijk->ik",no[sel],B)
            append(np.minimum(d[sel]-need,0),D*(d[sel]<need)[:,None],1./.00065)
        markers,n_pad,dirs,_=h.pads()
        for a,target in zip(self.p.anchors,self.targets):
            k=a.ids[np.argmin(g[a.ids])]
            point=P[k]
            normal=n[k]
            Jp=J[k]
            gap=g[k]
            digit=self.digits[k]
            if a.local is not None:
                bid=h.bodies[k]
                l=h.data.xmat[bid].reshape(3,3)@a.local["xyz"]+h.data.xpos[bid]
                point=R@l+t
                Jp=derivative(h,l[None],np.array([k]),R,(R@(l-self.p.focus))[None],H)[0]
                ds,ns=self.scene.surface.sdf(point[None])
                gap,normal=ds[0],ns[0]
            append(gap,normal@Jp,a.weight/(.00068 if a.required else .00125))
            if self.p.family=="hook" and a.required and target is None and a.digit not in ("thumb","palm"):
                # Load the rear quadrant of the bar, not the side closest to the wrist.
                append(self.direction@(point-self.seat),self.direction@Jp,a.weight/.0028)
            if target is not None:
                tol=a.spec.get("tolerance_m",.006)
                append(point-target,Jp,a.weight/max(.00035,.4*tol))
            if "normal_object" in a.spec:
                # A target outward direction also constrains the arm of the contact.
                goal=np.array(a.spec["normal_object"])
                probe=point-goal*np.dot(point-self.p.center,goal)
                if target is None:
                    tangent=np.eye(3)-np.outer(goal,goal)
                    append(tangent@(probe-self.p.center),tangent@Jp,a.weight/.009)
            is_pad=a.spec.get("surface")=="pad"
            if digit<5 and (is_pad or "distal_direction_object" in a.spec or a.local is not None):
                if a.local is not None:
                    link_normal=h.data.xmat[h.bodies[k]].reshape(3,3)@a.local["normal"]
                else:link_normal=n_pad[digit]
                dnormal=R@link_normal
                # Derivative wrt all six independent drives, not the passive joints.
                def orient(v,geom_id):
                    Jn=np.zeros((3,12))
                    Jn[:,3:6]=-skew(v)@H
                    axes=h.data.xaxis.T*h._parents[geom_id]
                    Jn[:,6:]=-skew(v)@R@axes@h.profile.mapping
                    return Jn
                tol=a.spec.get("angular_tolerance_rad",.9)
                if is_pad or a.local is not None:
                    desired=a.spec.get("normal_object",normal)
                    append(dnormal+desired,orient(dnormal,k),a.weight/(max(.16,.60*tol)))
                if "distal_direction_object" in a.spec:
                    v=R@dirs[digit]
                    end=h.index[h._contact_link(a.digit)]
                    append(v-a.spec["distal_direction_object"],orient(v,end),a.weight/(.45*tol))
        if self.p.family=="hook":
            # Sweep a partly curled hand in from the side. The closest
            # point on each line is analytic, so entry is part of the fit.
            h.fk(self.prebend*x[6:])
            probe=h.at(*self.local)
            trace=probe@R.T+t-self.centre_bar
            transverse=trace@self.across
            rear=trace@self.direction
            width=self.radius_bar+.043
            near=transverse+np.clip(-transverse,0.,width)
            norm=np.hypot(near,rear)
            gap=norm-self.radius_bar
            projector=(near[:,None]*self.across+rear[:,None]*self.direction)/np.maximum(norm[:,None],1.e-9)
            wall=(self.panel_offset-self.centre_bar@self.direction)-rear
            for distance,normal,need in [(gap,projector,.0016),(wall,np.broadcast_to(-self.direction,probe.shape),.0024)]:
                sel=minima(distance,self.ranges)
                B=derivative(h,probe[sel],self.group,R,(probe[sel]-self.p.focus)@R.T,H)
                B[:,:,6:]*=self.prebend
                D=np.einsum("ij,ijk->ik",normal[sel],B)
                append(np.minimum(distance[sel]-need,0),D*(distance[sel]<need)[:,None],1./.00080)
            h.fk(x[6:])
        self.last=(x.copy(),np.concatenate(residual),np.vstack(jac))
        return self.last[1]

    def jacobian(self,x):
        if self.last is None or not np.array_equal(self.last[0],x):self.evaluate(x)
        return self.last[2]

    def solve(self):
        profile=self.hand.profile
        limits=np.array([.045,.045,.052,.57,.57,.57])
        if self.p.family=="plate_rim":limits[3:]=.96
        upper=profile.upper.copy()
        opposition=self.hand.opposition_limit()
        # A hard rectangular bound rescales every dogleg step even at poses
        # far from thumb-palm contact. Counter-torque fits search inside the
        # motor limits; an independent geometry gate applies before return.
        if "counter_torque" not in self.q["contact_intent"].get("loads",()):
            upper[0]=opposition
        self.x0[6]=min(upper[0],self.x0[6])
        # Finger-to-palm interference is checked again along the entire sweep.
        if self.p.family=="hook":limits[3:]=.9
        budget=self.q["budget"]["iterations"]
        if self.p.family in ("hook","plate_rim") and budget>=16:
            budget-=min(16,budget//3)
        res=least_squares(self.evaluate,self.x0,jac=self.jacobian,
                  bounds=(np.r_[-limits,profile.lower],np.r_[limits,upper]),
                  max_nfev=budget,x_scale=1./self.inv_scale,
                  ftol=1e-4,xtol=4e-5,gtol=1.e-6)
        calls=res.nfev
        # Add supporting vertices missed by coarse angular sampling. This keeps
        # the optimisation small while testing the full mesh at each refinement.
        points,ids=self.hand.samples(0)
        rounds=0
        for _ in range(2):
            left=self.q["budget"]["iterations"]-calls
            if left<2:break
            t=pose_at(self.p,res.x)
            self.hand.fk(res.x[6:])
            world=self.hand.at(points,ids)@t[:3,:3].T+t[:3,3]
            d,_=self.scene.surface.sdf(world,normals=False)
            nearest=min_id(d,ids)
            if d.min()>-.00018 and rounds:break
            nearest=np.unique(np.concatenate([nearest]+[min_id(clear,ids)
                               for _,clear,_ in self.scene.clearances(world)]))
            new=np.r_[self.ids,ids[nearest]]
            order=np.argsort(new,kind="stable")
            self.ids=new[order]
            self.ranges=contiguous_ranges(self.ids)
            self.local=(np.vstack((self.local[0],points[nearest]))[order],self.ids)
            self.last=None
            res=least_squares(self.evaluate,res.x,jac=self.jacobian,
                  bounds=(np.r_[-limits,profile.lower],np.r_[limits,upper]),
                  max_nfev=min(9,left),x_scale=1./self.inv_scale,
                  ftol=1e-4,xtol=4e-5,gtol=1.e-6)
            calls+=res.nfev
            rounds+=1
        # At an active bound project only the optimiser's next iterate, then
        # refit the complete wrist and six drives on the refined mesh. A raw
        # clipped command must never become the accepted contact solution.
        refined_opposition=False
        if res.x[6]>opposition+1.e-9 and calls+2<=self.q["budget"]["iterations"]:
            seed=res.x.copy()
            upper[0]=seed[6]=opposition
            self.last=None
            res=least_squares(self.evaluate,seed,jac=self.jacobian,
                  bounds=(np.r_[-limits,profile.lower],np.r_[limits,upper]),
                  max_nfev=self.q["budget"]["iterations"]-calls,x_scale=1./self.inv_scale,
                  ftol=1e-4,xtol=4e-5,gtol=1.e-6)
            calls+=res.nfev
            refined_opposition=True
        if res.x[6]>opposition+1.e-9:
            raise Rejection("no_solution","opposition_clearance",finger="thumb",
                       adjustable=["grip_reference","contact_intent.preferred","object_region"])
        return (pose_at(self.p,res.x),res.x[6:].copy(),
                {"evaluations":calls,"cost":float(res.cost),"converged":bool(res.success),
                 "active_feature_rounds":rounds,"opposition_refit":refined_opposition})
