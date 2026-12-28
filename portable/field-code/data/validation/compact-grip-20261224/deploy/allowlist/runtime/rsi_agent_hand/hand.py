"""Robot geometry only. Planner state never aliases a live control session."""
import json
from pathlib import Path

import mujoco as mj
import numpy as np
from .algebra import cross3
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation

from rsi_revo2.model import HandProfile
from . import FINGERS, SIDES
from .common import digest,file_hash,require, unit, vector


def directions(n):
    i=np.arange(n)
    a=i*np.pi*(3.-np.sqrt(5.))
    z=(i+.5)*2./n-1.
    r=np.sqrt(1-z*z)
    return np.c_[r*np.cos(a),r*np.sin(a),z]


class Hand:
    """Single-writer MuJoCo FK workspace. All positions are in the hand base."""

    def __init__(self, directory, side):
        require(side in SIDES,"hand_side")
        directory=Path(directory)
        assets=json.loads((directory/"assets.json").read_bytes())[side]
        source=directory/side
        spec=json.loads((source/"profile.json").read_bytes())
        require(spec["side"]==side and spec["profile_sha256"]==assets["profile_sha256"]==
                digest({k:v for k,v in spec.items() if k!="profile_sha256"})
                and spec["model_sha256"]==assets["robot_xml_sha256"]
                and file_hash(source/"collision.xml")==assets["collision_xml_sha256"],
                "hand_assets","source_mismatch")
        self.side=side
        self.spec=spec
        self.profile=p=HandProfile(spec)
        self.active_rows=[p.names.index(n) for n in p.active]
        self.model=m=mj.MjModel.from_xml_path(str(source/"collision.xml"))
        self.data=mj.MjData(m)
        require(m.nq==11 and m.nu==6 and m.neq==5 and
                [m.joint(i).name for i in range(m.njnt)]==p.names and
                [m.actuator(i).name for i in range(m.nu)]==p.active,
                "revo2_joint_order","source_mismatch")
        self.markers=np.array([[m.body(f"{side}_{f}_{part}_link").id for f in FINGERS]
                               for part in ("distal","touch","tip")])
        self.links=[m.body(i).name for i in m.geom_bodyid]
        self.parts=[("palm" if name==spec["base_body"] else name.split("_")[1])
                    for name in self.links]
        self.digits=np.array([(*FINGERS,"palm").index(name) for name in self.parts])
        self.index={name:i for i,name in enumerate(self.links)}
        self.meshes=[]
        self._planes={}
        self._samples={}
        self.mids=[]
        self.axes=[]
        for i,k in enumerate(m.geom_dataid):
            start=m.mesh_vertadr[k]
            raw=m.mesh_vert[start:start+m.mesh_vertnum[k]]
            local=Rotation.from_quat(np.roll(m.geom_quat[i], -1)).apply(raw)+m.geom_pos[i]
            self.meshes.append(local)
            self.mids.append((local.max(0)+local.min(0))*.5)
            self.axes.append(np.linalg.svd(local-local.mean(0),full_matrices=False)[2][0])
        self.mids=np.asarray(self.mids)
        self.axes=np.asarray(self.axes)
        self.fk(p.lower,collision=True)
        self.ids=[f"{f}.pad" for f in FINGERS]+["palm.center"]
        self.bodies=m.geom_bodyid.copy()
        self._parents=np.array([[bool(m.dof_bodyid[j] in self.ancestors(b))
                                 for j in range(m.nv)] for b in self.bodies])

    def opposition_limit(self):
        """Conservative opposition bound inferred from this hand's own hulls.

        This affects the solver's search box only. It does not modify the
        manufacturer's six limits, coupling or motor configuration.
        """
        if not hasattr(self,"_opposition"):
            saved=self.data.qpos[self.active_rows].copy()
            q=self.profile.lower.copy()
            values=[]
            try:
                for flex in np.linspace(q[1],self.profile.upper[1],7):
                    q[1]=flex
                    low,high=float(self.profile.lower[0]),float(self.profile.upper[0])
                    for _ in range(11):
                        q[0]=.5*(low+high)
                        self.fk(q)
                        pairs=self.collision_pairs(1.e-6)
                        if any("thumb" in (a+b) and "hand_base" in (a+b) for a,b,_ in pairs):
                            high=float(q[0])
                        else:low=float(q[0])
                    values.append(low)
                self._opposition=max(float(self.profile.lower[0]),min(values)-.020)
            finally:self.fk(saved)
        return self._opposition

    def ancestors(self,bid):
        while bid:
            yield bid
            bid=self.model.body_parentid[bid]

    def fk(self,q, *, collision=False):
        d,m=self.data,self.model
        d.qpos[:]=self.profile.expand(q)
        if collision:
            mj.mj_fwdPosition(m,d)
        else:
            mj.mj_kinematics(m,d)
            mj.mj_comPos(m,d)
        return d

    def pads(self):
        start,marker,tip=self.data.xpos[self.markers]
        direct=unit(tip-start)
        delta=marker-start
        normal=unit(delta-np.sum(delta*direct,axis=1,keepdims=True)*direct)
        return marker,normal,direct,tip

    def named(self,q):
        return dict(zip(self.profile.active,np.asarray(q).tolist()))

    def samples(self,n=32):
        """Support samples for search. Final collision tests use all hull vertices."""
        key=int(n)
        if key not in self._samples:
            xyz=[]
            ids=[]
            dirs=np.vstack((np.eye(3),-np.eye(3),directions(max(1,n))))
            for i,mesh in enumerate(self.meshes):
                if n:
                    support=mesh[np.unique(np.argmax(mesh@dirs.T,axis=0))]
                    cloud=np.vstack((support, self.mids[i]))
                else:
                    cloud=mesh
                xyz.append(cloud)
                ids.extend([i]*len(cloud))
            self._samples[key]=(np.vstack(xyz),np.array(ids,dtype=int))
        return self._samples[key]

    def at(self,xyz,ids):
        bids=self.bodies[ids]
        r=self.data.xmat[bids].reshape(-1,3,3)
        return self.data.xpos[bids]+np.einsum("nij,nj->ni",r,xyz)

    def support(self, n=32):
        return self.at(*self.samples(n))

    def jacobian(self,point,link):
        J=np.empty((3,self.model.nv))
        mj.mj_jac(self.model,self.data,J,None,np.asarray(point,float),self.model.body(link).id)
        return J

    def contact_torques(self,point,link,forces):
        J=self.jacobian(point,link)
        return np.array([self.profile.active_torque(J.T@f) for f in forces])

    def position_derivative(self, points, geom_ids, *, angular=False):
        d=self.data
        axes=d.xaxis[None,:,:]*self._parents[geom_ids,:,None]
        full=axes if angular else cross3(axes,points[:,None,:]-d.xanchor[None,:,:])
        return np.swapaxes(full,1,2)@self.profile.mapping

    def collision_pairs(self,threshold=0.0006,*,drive=None):
        self.fk(self.data.qpos[self.active_rows] if drive is None else drive,collision=True)
        contacts=self.data.contact
        if not len(contacts):return []
        below=contacts.dist < -threshold
        if not below.any():return []
        keep=below & (self.digits[contacts.geom1]!=self.digits[contacts.geom2])
        return [(self.links[contacts.geom1[k]],self.links[contacts.geom2[k]],float(-contacts.dist[k]))
                for k in np.flatnonzero(keep)]

    def _contact_link(self, finger):
        return self.spec["base_body"] if finger=="palm" else f"{self.side}_{finger}_touch_link"

    def projected_pad(self, finger):
        if finger=="palm":
            i=self.index[self.spec["base_body"]]
            return self.mids[i],np.array([1.,0.,0.]),np.array([0.,0.,1.])
        pads,normals,directions,_=self.pads()
        i=FINGERS.index(finger)
        return pads[i], normals[i], directions[i]

    def point_template(self, q, ids):
        """Produce hand-frame support points at these drives, never object-frame targets."""
        self.profile.vector(self.named(q))
        self.fk(q)
        points={}
        for pid in ids:
            require(pid in self.ids, "unknown_hand_contact_id", available=self.ids)
            digit=pid.split(".")[0]
            name=self._contact_link(digit)
            k=self.index[name]
            point,normal,_=self.projected_pad(digit)
            b=self.bodies[k]
            rot=self.data.xmat[b].reshape(3,3)
            if k not in self._planes:
                self._planes[k]=ConvexHull(self.meshes[k]).equations
            planes=self._planes[k]
            # Intersect the convex support planes. The closest mesh vertex
            # alone may lie on the back of a flat palm.
            center=self.meshes[k].mean(0)
            ray=rot.T@normal
            den=planes[:,:3]@ray
            hit=-(planes[:,:3]@center+planes[:,3])/np.maximum(den,1e-12)
            face=int(np.argmin(hit))
            x=rot@(center+ray*hit[face])+self.data.xpos[b]
            points.setdefault(name,[]).append(np.r_[x,rot@planes[face,:3]].tolist())
        return {"qpos":self.data.qpos.tolist(),"contact":points}

    def parse_template(self, template):
        """Check the 11-DOF configuration and attach every submitted sample to its real link."""
        require(isinstance(template,dict) and set(template)=={"qpos","contact"} and
                isinstance(template["contact"],dict) and template["contact"],"invalid_contact_template")
        full=vector(template["qpos"],11,"template_joint_order")
        q=self.profile.vector(self.named(full[self.active_rows]))
        require(np.allclose(full,self.profile.expand(q),atol=1e-6,rtol=0),"template_mimic_mismatch")
        self.fk(q)
        samples=[]
        for name,rows in template["contact"].items():
            require(name in self.index and isinstance(rows,list) and 1<=len(rows)<=64,
                    "template_link_or_count",link=name)
            k=self.index[name]
            b=self.bodies[k]
            r=self.data.xmat[b].reshape(3,3)
            if k not in self._planes:
                self._planes[k]=ConvexHull(self.meshes[k]).equations
            planes=self._planes[k]
            for row in rows:
                point=vector(row,6,"hand_frame_point_normal")
                x=r.T@(point[:3]-self.data.xpos[b])
                n=r.T@point[3:]
                dist=planes[:,:3]@x+planes[:,3]
                near=dist>=dist.max()-.0015
                require(abs(np.linalg.norm(n)-1)<.002 and abs(dist.max())<.0015 and
                        np.max(planes[near,:3]@n)>.55,
                        "recompute_template_points_and_normals_at_submitted_qpos",link=name)
                samples.append(dict(link=name,digit=self.parts[k],xyz=x.tolist(),normal=n.tolist()))
        return q,samples

    def remap_template(self,template,targets):
        _,samples=self.parse_template(template)
        self.fk(self.profile.vector(targets))
        out={"qpos":self.data.qpos.tolist(),"contact":{}}
        for point in samples:
            name=point["link"]
            b=self.model.body(name).id
            r=self.data.xmat[b].reshape(3,3)
            x=r@point["xyz"]+self.data.xpos[b]
            n=r@point["normal"]
            out["contact"].setdefault(name,[]).append(np.r_[x,n].tolist())
        return out
