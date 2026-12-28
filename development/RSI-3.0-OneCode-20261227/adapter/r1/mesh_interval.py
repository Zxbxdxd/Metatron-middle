"""Bound separation of two *convex collision meshes* in the current FK pose.

A support plane over all vertices gives a lower bound. The norm of a
convex combination of differences gives an upper bound. Accept a close
positive gap only when the bounds agree. Do not use a zero, an overlap,
a small iterate or an iteration count as evidence of separation.
"""
from itertools import combinations
import numpy as np

# Numerical margins for the stored double-precision FK geometry in metres.
# They do not express accuracy of the manufactured shell or its mounting.
EPS=2.e-11
WIDTH=2.e-10


def closest(points):
    """Closest point to zero on a simplex or a lower-dimensional face."""
    best=None
    for size in range(1,min(4,len(points))+1):
        for take in combinations(range(len(points)),size):
            chosen=points[list(take)]
            if size==1:
                weights=np.ones(1)
            else:
                edge=(chosen[1:]-chosen[0]).T
                coeff,_,rank,_=np.linalg.lstsq(edge,-chosen[0],rcond=1.e-12)
                if rank<size-1:continue
                weights=np.r_[1.-coeff.sum(),coeff]
                if not np.isfinite(weights).all() or np.min(weights)<-1.e-11:continue
                weights=weights.clip(min=0.)
                weights/=weights.sum()
            value=weights@chosen
            square=value@value
            if best is None or square<best[0]:
                best=(square,value,chosen[weights>0.])
    if best is None:raise ValueError("empty_distance_simplex")
    return best[1:]


def bounds(a,b,margin=0.):
    """Both meshes in one local frame. None denotes unresolved or nonpositive."""
    a,b=(np.asarray(x,dtype=np.float64) for x in (a,b))
    if (not np.isfinite(margin) or margin<0 or any(x.ndim!=2 or x.shape[1]!=3 or
            len(x)<1 or not np.isfinite(x).all() for x in (a,b))):
        raise ValueError("invalid_mesh_distance_inputs")
    initial=b.mean(axis=0)-a.mean(axis=0)
    if np.linalg.norm(initial)<EPS:return None
    difference=initial
    active=np.empty((0,3))
    lower=0.
    upper=float("inf")
    for _ in range(48):
        distance=float(np.linalg.norm(difference))
        if distance<=EPS or not np.isfinite(distance):return None
        normal=difference/distance
        # Minimum projection of B - A onto this unit direction.
        support=b[np.argmin(b@normal)]-a[np.argmax(a@normal)]
        lower=max(lower,float(support@normal)-margin-EPS)
        if lower>0 and lower<=upper<=lower+WIDTH:
            return lower,upper
        if np.any(np.all(active==support,axis=1)):return None
        difference,active=closest(np.vstack((active,support)))
        upper=min(upper,float(np.linalg.norm(difference))-margin+EPS)
        if upper<=EPS or lower>upper:return None
        if lower>0 and upper<=lower+WIDTH:return lower,upper
    return None


def mesh_bounds(model,data,pair):
    import mujoco as mj
    if any(model.geom_type[i]!=mj.mjtGeom.mjGEOM_MESH for i in pair):return None
    origin=data.geom_xpos[pair[0]]
    def vertices(i):
        key=model.geom_dataid[i]
        if key<0 or model.mesh_vertnum[key]<=0:
            raise ValueError("missing_collision_mesh")
        start=model.mesh_vertadr[key]
        raw=model.mesh_vert[start:start+model.mesh_vertnum[key]].astype(np.float64)
        return raw@data.geom_xmat[i].reshape(3,3).T+(data.geom_xpos[i]-origin)
    a,b=pair
    return bounds(vertices(a),vertices(b),float(model.geom_margin[a]+model.geom_margin[b]))

