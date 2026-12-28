"""Find contacts between a straight bar and the edges of convex finger links.

Vertex-only sampling misses the middle of long links. Project each convex
link along the spindle and use a bounded support iteration to find closer
witnesses on the side wall. The finite ends still use the mesh samples.
"""
import numpy as np
from .algebra import contiguous_ranges, minima


def segment(a,b):
    u=b-a
    t=np.clip(-np.einsum("ij,ij->i",a[:,:2],u[:,:2])/
              np.maximum(1.e-20,np.einsum("ij,ij->i",u[:,:2],u[:,:2])),0.,1.)
    return a+t[:,None]*u


def witnesses(surface,points,groups,idx,dist,normals):
    """One near point, signed gap and object normal per link in object coordinates."""
    base=points[idx]
    if not (surface.kind=="lathe" and surface.meridian is None and
            len(surface.levels)==2 and np.ptp(surface.radii)<1.e-7):
        return base,dist[idx],normals[idx]
    relative=points-surface.center
    spans=contiguous_ranges(groups)
    left=right=x=relative[idx]
    for _ in range(5):
        terms=np.einsum("ij,ij->i",relative[:,:2],x[groups,:2])
        ids=minima(terms,spans)
        vertex=relative[ids]
        # Retain the closest segment incident to the new support point.
        lo,hi=segment(left,vertex),segment(right,vertex)
        select=(lo[:,0]**2+lo[:,1]**2)<(hi[:,0]**2+hi[:,1]**2)
        trial=np.where(select[:,None],lo,hi)
        improve=(x[:,0]**2+x[:,1]**2)-(trial[:,0]**2+trial[:,1]**2)>1.e-13
        if not improve.any():break
        left=np.where(improve[:,None],np.where(select[:,None],left,right),left)
        right=np.where(improve[:,None],vertex,right)
        x=np.where(improve[:,None],trial,x)
    probe=x+surface.center
    d,n=surface.sdf(probe)
    keep=d<dist[idx]
    return np.where(keep[:,None],probe,base),np.minimum(d,dist[idx]),np.where(keep[:,None],n,normals[idx])
