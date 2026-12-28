"""Detect a concave lathed wall using mesh connectivity, including its lower lip.

Two independent axial caps and a single chain of closed, evenly sampled rings
are required. Point clouds, overlapping parts and obstructions cannot satisfy
this test. Distances refer to the rotational fit. Its error is reported.
"""
from __future__ import annotations

import numpy as np
from .algebra import meridian_distance


def profile_from_obj(lines,vertices,center):
    xyz=np.asarray(vertices)-np.asarray(center)
    radius=np.linalg.norm(xyz[:,:2],axis=1)
    # A sampled circle can straddle a decimal rounding boundary. Cluster
    # measured radii by gaps and check total width to avoid chaining distinct
    # surfaces together. The error allowance below already includes 5 μm.
    order=np.argsort(radius,kind="stable")
    r0=radius[order]
    starts=np.r_[0,np.flatnonzero(np.diff(r0)>2.e-6)+1]
    if not 4<=len(starts)<=65:return None
    last=np.r_[starts[1:],len(r0)]-1
    if np.max(r0[last]-r0[starts])>4.e-6:return None
    counts=last+1-starts
    rings=np.add.reduceat(r0,starts)/counts
    labels=np.empty_like(order)
    labels[order]=np.repeat(np.arange(len(starts)),counts)
    if (len(rings)<4 or len(rings)>65 or rings[0]>1e-5 or counts[0]!=2
        or np.min(counts[1:])<16 or np.max(counts[1:])>np.min(counts[1:])*1.5):
        return None
    poly=np.empty((len(rings)+1,2))
    centers=np.flatnonzero(labels==0)
    centers=centers[np.argsort(xyz[centers,2])]
    labels[centers[1]]=len(rings)
    poly[[0,-1]]=np.c_[[0.,0.],xyz[centers,2]+center[2]]
    if poly[-1,1]-poly[0,1]<.0005:return None
    worst=0.
    for i,r in enumerate(rings[1:],1):
        v=xyz[labels==i]
        angle=np.sort(np.arctan2(v[:,1],v[:,0]))
        step=np.max(np.diff(np.r_[angle,angle[0]+2*np.pi]))
        if step>2.1*np.pi/len(angle) or np.ptp(v[:,2])>.002:return None
        height=v[:,2].mean()
        poly[i]=[r,height+center[2]]
        worst=max(worst,float(r*(1.-np.cos(.5*step))+np.max(abs(v[:,2]-height)))+.000005)
    edges=[set() for _ in poly]
    count=0
    for row in lines:
        words=row.split()
        if not words or words[0]!=b"f":continue
        if len(words) not in (4,5):return None
        indexes=[int(w.partition(b"/")[0])-1 for w in words[1:]]
        if min(indexes)<0 or max(indexes)>=len(labels):return None
        ids=set(labels[indexes])
        if len(ids)!=2:return None
        a,b=ids
        edges[a].add(b);edges[b].add(a)
        count+=len(indexes)-2
    if count!=2*(len(vertices)-2):return None
    if len(edges[0])!=1 or len(edges[-1])!=1 or any(len(e)!=2 for e in edges[1:-1]):return None
    visit=[0]
    for _ in range(len(edges)-1):
        nxt=edges[visit[-1]]-set(visit)
        if len(nxt)!=1:return None
        visit.append(nxt.pop())
    p=poly[visit]
    if visit[-1]!=len(edges)-1:return None
    a,b=p[:-1],p[1:]
    v=b-a
    # Simple open meridian from lower pole to upper pole. No self-crossings.
    def cross(x,y):return x[...,0]*y[...,1]-x[...,1]*y[...,0]
    orient=cross(v[:,None,:],a[None,:,:]-a[:,None,:])*cross(v[:,None,:],b[None,:,:]-a[:,None,:])
    if np.any(np.triu((orient<=0)&(orient.T<=0),k=2)):return None
    if cross(a,b).sum()<=0 or np.min(np.linalg.norm(v,axis=1))<.0002:return None
    return Meridian(p,worst)


class Meridian:
    def __init__(self,profile,error):
        self.profile=profile
        self.fit_error_m=error
        a=self.a=profile[:-1]
        b=self.b=profile[1:]
        steps=self.steps=b-a
        self.inv=1./np.einsum("ij,ij->i",steps,steps)
        self.outward=np.c_[steps[:,1],-steps[:,0]]*np.sqrt(self.inv)[:,None]
        self.x_per_z=np.divide(steps[:,0],steps[:,1],out=np.zeros(len(steps)),where=abs(steps[:,1])>1.e-12)
        self.z_per_x=np.divide(steps[:,1],steps[:,0],out=np.zeros(len(steps)),where=abs(steps[:,0])>1.e-12)
        self.radius=float(np.max(profile[:,0]))

    distance=meridian_distance

    def at_radius(self,r):
        hit=(self.a[:,0]<=r)!=(self.b[:,0]<=r)
        if hit.sum()!=2:return None
        z=(self.a[:,1]+(r-self.a[:,0])*self.z_per_x)[hit]
        order=np.argsort(z)
        return z[order],self.outward[hit][order]
