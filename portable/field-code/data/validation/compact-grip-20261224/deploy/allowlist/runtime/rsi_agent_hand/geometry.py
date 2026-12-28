"""Observation-bound geometry. Surface normals point out of the object, distances are metres."""
from dataclasses import dataclass,field
import hashlib
from pathlib import Path

import numpy as np
from scipy.spatial import ConvexHull

from .common import digest, require, rigid, unit, vector
from .hand import directions
from .assembly import joined_profile, spherical_samples


def box_distance(points, bounds):
    bounds=np.asarray(bounds)
    x=points-bounds.mean(0)
    d=np.abs(x)-(bounds[1]-bounds[0])*.5
    outside=np.maximum(d,0.)
    norm=np.linalg.norm(outside,axis=1)
    face=np.argmax(d,axis=1)
    n=np.sign(x)*unit(outside)
    inside=norm<1e-10
    rows=np.arange(len(points))[inside]
    n[inside]=0.
    n[rows,face[inside]]=np.where(x[rows,face[inside]]<0,-1.,1.)
    return norm+np.minimum(np.max(d,axis=1),0),n


def checked_bounds(value):
    b=np.asarray(value,float)
    require(b.shape==(2,3) and np.isfinite(b).all() and np.all(b[1]>b[0]),"invalid_bounds")
    return b


def angles(n):
    return np.arange(n)*(2*np.pi/n)


def cylinder(radius,length, center=(0.,0.,0.), n=64):
    """Metre CAD fixture helper, also used by independently registered cylindrical components."""
    theta=angles(n)
    ring=np.c_[radius*np.cos(theta),radius*np.sin(theta)]
    return np.vstack([np.c_[ring,np.full(len(ring),z)] for z in (-length*.5,length*.5)])+center


class Surface:
    """Outermost reachable surface. Concave parts need registered part geometry.
    
    For an axisymmetric mesh use its meridian, for box CAD the exact box, otherwise
    outward supporting planes. Concavity is never silently presented as verified.
    """
    def __init__(self, vertices, mesh_sha=None, *, regions=None, occlusion=None, components=None):
        v=np.unique(np.asarray(vertices,dtype=float),axis=0)
        require(v.ndim==2 and v.shape[1]==3 and 4<=len(v)<=1000000 and
                np.isfinite(v).all(),"invalid_registered_mesh")
        self.sha=mesh_sha or digest(v.tolist())
        self.bounds=b=checked_bounds([v.min(0),v.max(0)])
        require(np.max(b[1]-b[0])<10 and np.min(b[1]-b[0])>.00005,"mesh_units_m")
        self.vertices=v
        self.center=b.mean(0)
        self.span=b[1]-b[0]
        self.regions=regions or {}
        self.occlusion=occlusion or []
        self.components=components or []
        self.meridian=None
        for r in self.regions.values():
            checked_bounds(r["bounds_object_m"])
            require(r.get("mesh_sha256",self.sha)==self.sha,"region_mesh_digest","source_mismatch")
        for r in self.occlusion: checked_bounds(r)
        if self.components:
            self.kind="registered_parts"
            return
        normalized=(v-self.center)/(self.span*.5)
        if np.count_nonzero(np.all(np.abs(normalized)>.9999,axis=1))==8:
            self.kind="box"
            return
        rel=v-self.center
        outer=np.linalg.norm(rel,axis=1)
        if spherical_samples(rel,outer,self.span):
            self.kind="sphere"
            self.radius=float(np.max(outer))
            return
        # Detect rings from the CAD instead of inferring radius from a semantic label.
        r=np.linalg.norm(rel[:,:2],axis=1)
        meridian=np.c_[r,v[:,2]]
        rings,count=np.unique(meridian.round(6),return_counts=True,axis=0)
        rings=rings[count>=10]
        if len(rings)>=2 and abs(self.span[0]-self.span[1])<.0015 and (
                np.ptp(rings[:,1])>=self.span[2]-.00015 and
                np.max(rings[:,0])>=np.max(r)-.00015):
            self.kind="lathe"
            height=np.unique(rings[:,1])
            radius=np.array([max(rings[rings[:,1]==z,0]) for z in height])
            self.levels=height
            self.radii=radius
            self.slopes=np.diff(radius)/np.diff(height)
            self.radius=float(max(radius))
            self.ring_error_m=float(self.radius*(1.-np.cos(np.pi/np.min(count[count>=10]))))
            return
        self.kind="convex_envelope"
        hull=ConvexHull(v)
        planes=np.unique(hull.equations.round(9),axis=0)
        if len(planes)>180:
            norms=np.vstack([directions(132),np.eye(3),-np.eye(3)])
            planes=np.c_[norms,-np.max(v[hull.vertices]@norms.T,axis=0)]
        self.planes=planes

    @classmethod
    def read(cls,path,mesh_sha,**kwargs):
        payload=Path(path).read_bytes()
        require(hashlib.sha256(payload).hexdigest()==mesh_sha,"registration_mesh_digest","source_mismatch")
        # OBJ coordinates only, never follow external material paths.
        v=[list(map(float,row.split()[1:4])) for row in payload.splitlines() if row.split(None,1)[:1]==[b"v"]]
        surface=cls(v,mesh_sha,**kwargs)
        if surface.regions and surface.kind=="convex_envelope":
            from .top_edge import split_region
            split_region(surface,payload.splitlines(),v)
        if surface.kind=="lathe":
            from .meridian import profile_from_obj
            lines=payload.splitlines()
            surface.meridian=profile_from_obj(lines,v,surface.center)
            if surface.meridian is None:
                surface.meridian=joined_profile(lines,v,surface.center)
        return surface

    def sdf(self,points,*,normals=True):
        p=np.asarray(points,dtype=float).reshape(-1,3)
        if self.kind=="registered_parts":
            if not normals:
                return np.minimum.reduce([part.sdf(p,normals=False)[0] for part in self.components]),None
            values=[part.sdf(p) for part in self.components]
            best=np.argmin([v[0] for v in values],axis=0)
            rows=np.arange(len(p))
            return tuple(np.array(group)[best,rows] for group in zip(*values))
        if self.kind=="box":
            dist,n=box_distance(p,self.bounds)
            return dist,n if normals else None
        d=p-self.center
        if self.kind=="sphere":
            return np.linalg.norm(d,axis=1)-self.radius, unit(d) if normals else None
        if self.kind=="lathe":
            z=p[:,2]
            r=np.sqrt(d[:,0]*d[:,0]+d[:,1]*d[:,1])
            if self.meridian is not None:
                distance,dirs=self.meridian.distance(r,z,normals=normals)
                if not normals:return distance,None
                return distance,np.c_[d[:,:2]*(dirs[:,0]/np.maximum(r,1.e-12))[:,None],dirs[:,1]]
            straight=len(self.levels)==2 and self.radii[0]==self.radii[1]
            if straight:
                slope=0.
                lateral=r-self.radii[0]
            else:
                k=np.searchsorted(self.levels[1:-1],z)
                slope=self.slopes[k]
                radii=np.interp(z,self.levels,self.radii)
                outside=(z<self.levels[0])|(z>self.levels[-1])
                slope=np.where(outside,0,slope)
                co=1./np.sqrt(1+slope**2)
                lateral=(r-radii)*co
            end=np.abs(d[:,2])-.5*self.span[2]
            side=lateral>=end
            sd=np.where(side,lateral,end)
            edge=(lateral>0)&(end>0)
            if edge.any():sd[edge]=np.hypot(end[edge],lateral[edge])
            if not normals:return sd,None
            norm=np.empty_like(d)
            norm[:,:2]=d[:,:2]/np.maximum(r,1.e-12)[:,None]
            norm[:,2]=-slope
            if not straight:norm*=co[:,None]
            cap=~side
            norm[cap,:2]=0.
            norm[cap,2]=np.where(d[cap,2]>0,1.,-1.)
            if edge.any():
                norm[edge,:2]=unit(d[edge,:2])*(lateral[edge]/sd[edge])[:,None]
                norm[edge,2]=np.where(d[edge,2]>0,1.,-1.)*end[edge]/sd[edge]
            return sd,norm
        out=p@self.planes[:,:3].T+self.planes[:,3]
        if not normals:return out.max(axis=1),None
        k=np.argmax(out,axis=1)
        return out[np.arange(len(out)),k],self.planes[k,:3]

    def contains(self,region,x,tol=0.):
        b=checked_bounds(self.regions[region]["bounds_object_m"])
        return np.all((x>=b[0]-tol)&(x<=b[1]+tol),axis=-1)

    def section(self,region=None):
        b=checked_bounds(self.regions[region]["bounds_object_m"]) if region else self.bounds
        center=b.mean(0)
        r=.25*np.sum(b[1,:2]-b[0,:2])
        if self.kind=="lathe" and not region:
            r=float(np.interp(center[2],self.levels,self.radii))
            if self.meridian is not None:r=self.radius
        return center,float(r),b

    def describe(self):
        return dict(mesh_sha256=self.sha, fit=self.kind,bounds_object_m=self.bounds.tolist(),
                    components=[part.sha for part in self.components],
                    max_ring_chord_m=getattr(self,"ring_error_m",None),
                    visibility="unobserved_patches_unknown" if not self.occlusion else "occlusions_marked",
                    meridian_error_bound_m=self.meridian.fit_error_m if self.meridian else None,
                    concavity="mesh_ring_profile" if self.meridian else "unknown" if self.kind in ("lathe","convex_envelope") else "declared_geometry")


@dataclass
class Scene:
    surface: Surface
    binding: dict
    shoulder_world_m: list
    hand_world: list
    command_rad: dict
    support_planes: list=field(default_factory=list)
    obstacles: list=field(default_factory=list)
    loads: dict=field(default_factory=dict)
    pelvis_yaw: float=0.
    frame_time_s: float=0.

    def __post_init__(self):
        require(self.binding["identity"]["mesh_sha256"]==self.surface.sha,"observed_mesh","source_mismatch")
        self.world=rigid(self.binding["world_T_object"])
        self.up=self.world[2,:3]
        self.shoulder=self.world[:3,:3].T@(vector(self.shoulder_world_m)-self.world[:3,3])
        self.initial=np.linalg.inv(self.world)@rigid(self.hand_world)
        for p in self.support_planes:
            a=vector(p["normal_object"])
            require(abs(np.linalg.norm(a)-1.)<1.e-5 and np.isfinite(p["offset_m"]),"support_plane")
        self.radial={}
        for item in self.obstacles:
            lo,hi=checked_bounds(item["bounds_object_m"])
            if item.get("cylinder"):
                require(abs((hi-lo)[0]-(hi-lo)[1])<1.e-6 and item["id"] not in self.radial,
                        "circular_keepout_bounds")
                self.radial[item["id"]]=Surface(cylinder((hi[0]-lo[0])*.5,hi[2]-lo[2],(hi+lo)*.5))

    def evidence(self):
        return dict(surface=self.surface.describe(),regions=self.surface.regions,occlusion=self.surface.occlusion,
             shoulder_world_m=self.shoulder_world_m, hand_world=self.hand_world,
             command_rad=self.command_rad,support_planes=self.support_planes,obstacles=self.obstacles,
             loads=self.loads,pelvis_yaw=self.pelvis_yaw,frame_time_s=self.frame_time_s)

    def clearances(self, points):
        for plane in self.support_planes:
            x=np.asarray(plane["normal_object"])
            d=points@x-plane["offset_m"]
            if "bounds_object_m" in plane:
                b=np.asarray(plane["bounds_object_m"])
                projected=points-d[:,None]*x
                d[~np.all((projected>=b[0]) & (projected<=b[1]),axis=1)]=np.inf
            yield plane["id"], d, np.broadcast_to(x,points.shape)
        for obs in self.obstacles:
            if obs.get("cylinder"):d,n=self.radial[obs["id"]].sdf(points)
            else:d,n=box_distance(points,obs["bounds_object_m"])
            yield obs["id"],d,n
