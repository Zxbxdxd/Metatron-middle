"""Single-view CAD fitting. Only uses the same depth, masks and WAPR outputs."""
from __future__ import annotations

import numpy as np


def full_panel(path,depth,cal,estimates,details):
    """Extend a cropped double door across its measured coplanar returns."""
    from visual_fit import points,mesh
    from rsi_vision.registered_depth import neighbourhood
    from kitchen_fit import panel,Unobserved
    import json
    with np.load(path/'masks.npz',allow_pickle=False) as archive:
        keep=[archive[k] for k in archive.files if k.split('_')[0] in ('appliance','fridge')]
    if not keep:
        return
    prior=json.loads((path/'wapr.json').read_bytes())['output']
    raw=[np.asarray(cal['world_T_camera'])@np.array(v['camera_T_object']) for k,v in prior.items()
         if k.split('_')[0]=='fridge']
    if not raw:return
    z,ok,K,T,label=neighbourhood(cal,depth,depth>0,np.logical_or.reduce(keep))
    masked=points(z,K,T,label&ok)
    if len(masked)<500:return
    allpts=points(z,K,T,ok)
    near=allpts[np.linalg.norm(allpts[:,:2]-np.median(masked[:,:2],axis=0),axis=1)<.77]
    options=[]
    eye=T[:3,3]
    profile=mesh('fridge')[:,:2]
    # One leaf's long planar extent. Includes the tiny central joint.
    _,_,axes=np.linalg.svd(profile-profile.mean(0),full_matrices=False)
    width=2*np.ptp(profile@axes[0])
    if 'appliance' in estimates:
        options.append((estimates['appliance'],details['appliance']))
    try:
        options.append(panel(masked,raw,eye))
    except (Unobserved,ValueError,IndexError):
        pass
    for seed,meta in options[:]:
        normal,left=seed[:3,0],seed[:3,1]
        diff=near-seed[:3,3]
        hit=near[(abs(diff@normal)<.012)&(abs(diff@left)<width*.78)]
        try:
            options.append(panel(hit,raw,eye))
        except (Unobserved,ValueError,IndexError):
            continue
    if not options:return
    # Prefer a measured leaf pair and a sharp horizontal recess. Never infer
    # an unobserved panel edge by assuming a fixed cabinet position.
    fit,evidence=min(options,key=lambda t:abs(t[1]['width']-width)+max(.013-t[1]['gap'],0.))
    if abs(evidence['width']-width)<.057 and evidence['gap']>.010:
        estimates['appliance']=fit
        details['appliance']=dict(evidence,raw=raw,extent_prior_m=width,source='registered_coplanar_faces')



def extend_handles(path,depth,cal,estimates,details):
    """Recover a partially segmented shaft within this exposure only.

    Require a segmented support with a WAPR pose. The observed rim and shaft
    jointly resolve axial ambiguity. A second camera frame is never used.
    """
    import json
    from visual_fit import points,Unobserved
    from kitchen_fit import pan,utensil,Rz,axial
    from rsi_vision.registered_depth import neighbourhood
    if 'pot' in estimates and 'spoon' in estimates:
        return
    with np.load(path/'masks.npz',allow_pickle=False) as archive:
        if 'pot' not in archive or not ({'spoon','bar'}&set(archive.files)):
            return
        mask=archive['pot']
    raw=json.loads((path/'wapr.json').read_bytes())['output']
    if 'pot' not in raw:
        return
    camera=np.asarray(cal['world_T_camera'])
    prior={k:camera@np.asarray(v['camera_T_object']) for k,v in raw.items()}
    z,valid,K,T,label=neighbourhood(cal,depth,depth>0,mask)
    eye=T[:3,3]
    allpoints=points(z,K,T,valid)
    if 'pot' not in estimates:
        masked=points(z,K,T,valid&label)
        best=None
        # A near-circular rim leaves WAPR yaw ambiguous. Evaluate the
        # physical line of the visible low handle in a finite set of sectors.
        for delta in (0.,-.42,.42,-.85,.85,-1.32,1.32,-1.95,1.95,-2.55,2.55,np.pi):
            guess=prior['pot'].copy()
            guess[:3,:3]=Rz(delta)@guess[:3,:3]
            try:
                Tpan,meta=pan(masked,guess,eye,allpoints)
            except (Unobserved,ValueError,IndexError):
                continue
            g,axis,L,profile=axial('pan_grip')
            diff=(allpoints-Tpan[:3,3])@Tpan[:3,:3]-g
            s=diff@axis
            rad=np.linalg.norm(diff-axis*s[:,None],axis=1)
            ok=(s>L.min()+.009)&(s<L.max()-.009)&(abs(rad-profile.max())<.004)
            if ok.sum()<90 or np.ptp(s[ok])<.55*np.ptp(L):
                continue
            if best is None or ok.sum()>best[0]:
                best=(ok.sum(),Tpan,meta)
        if not best:
            return
        count,estimates['pot'],data=best
        details['pot']=dict(data,raw=prior['pot'],sector_inliers=count)
    if 'spoon' in estimates:
        return
    # Limit unrelated high points to the neighbourhood of the visible
    # pan before applying the same end, shaft and CAD residual tests.
    center=estimates['pot'][:3,3]
    near=allpoints[np.linalg.norm(allpoints[:,:2]-center[:2],axis=1)<.47]
    src=prior.get('spoon',prior['pot'])
    try:
        Ttool,meta=utensil(near,src,eye,estimates['pot'])
    except (Unobserved,ValueError,IndexError):
        return
    if meta['median_mm']>3. or meta['shaft_n']<140:
        return
    estimates['spoon']=Ttool
    details['spoon']=dict(meta,raw=src,source='registered rim and continuous shaft')

def vertical_crown(path,depth,cal,estimates,details):
    """Reconcile ambiguous CAD origin by fitting a fully visible upper rim."""
    import json
    from visual_fit import points,basis,backrest,mesh,Unobserved
    from rsi_vision.registered_depth import neighbourhood
    if 'chair' in estimates:
        return
    with np.load(path/'masks.npz',allow_pickle=False) as labels:
        if 'chair' not in labels:return
        mask=labels['chair']
    raw=json.loads((path/'wapr.json').read_bytes())['output']
    if 'chair' not in raw:return
    prior=np.array(cal['world_T_camera'])@np.array(raw['chair']['camera_T_object'])
    z,ok,K,T,label=neighbourhood(cal,depth,depth>0,mask)
    xyz=points(z,K,T,ok&label)
    if len(xyz)<440:return
    eye=T[:3,3]
    cad=mesh('chair')
    rim=cad[cad[:,1]>cad[:,1].max()-.011]
    n=prior[:3,2].copy()
    if n@(prior[:3,3]-eye)<0:n=-n
    if np.linalg.norm(n[:2])<.70:return
    n=basis(n)[:,0]
    side=np.r_[-n[1],n[0],0.]
    crown=np.quantile(xyz[:,2],.99)
    top=xyz[(xyz[:,2]>crown-.014)&(xyz[:,2]<crown+.004)]
    if len(top)<90:return
    bounds=np.quantile(top@side,[.008,.992])
    width=np.ptp(rim[:,0])
    if abs(np.ptp(bounds)-width)>.063:return
    hypoth=prior.copy()
    hypoth[:3,3]=(n*(np.quantile(top@n,.03)-rim[:,2].min())
                  +side*(np.mean(bounds)-.5*(rim[:,0].min()+rim[:,0].max())))
    hypoth[2,3]=crown-cad[:,1].max()
    try:
        fit,ev=backrest(xyz,hypoth,eye)
    except (Unobserved,ValueError,IndexError):
        return
    residual=abs(np.ptp(ev['edges'])-width)
    # Require independent agreement with the observed width, vertical
    # extent and several horizontal sections, all from the single frame.
    if (residual>.028 or ev['fit_strips']<6 or abs(ev['z']-crown)>.019
            or np.linalg.norm(fit[:2,3]-prior[:2,3])>.12):return
    estimates['chair']=fit
    details['chair']=dict(ev,source='visible_crown',raw=prior,span_residual_m=float(residual))


def return_wall(depth,cal,panel,leaf_width):
    """Detect a broad surface beside the hinge from this same image.

    All dimensions are expressed in the visible facade frame. No map or room
    labels enter this search. Missing or sparse depth never implies a wall.
    """
    k=np.asarray(cal['K'])
    tr=np.asarray(cal['world_T_camera'])
    y,x=np.nonzero((depth>.08)&(depth<3.))
    take=max(1,len(y)//64000)
    y,x=y[::take],x[::take]
    rays=np.column_stack(((x-k[0,2])/k[0,0],(y-k[1,2])/k[1,1],np.ones(len(y))))
    cloud=(rays*depth[y,x,None])@tr[:3,:3].T+tr[:3,3]
    f,l,h=((cloud-panel[:3,3])@panel[:3,:3]).T
    lateral=-l-leaf_width
    use=((f<-.03)&(f>-.65)&(abs(h)<.65)&(lateral>-.025)&(lateral<.33))
    if use.sum()<64:
        return None
    val=lateral[use]
    # A one-dimensional peak still needs two independent surface extents.
    bins=np.round(val/.012).astype(int)
    peak=np.unique(bins,return_counts=True)
    selected=np.abs(bins-peak[0][np.argmax(peak[1])])<=1
    if selected.sum()<64:
        return None
    horizontal=np.ptp(np.quantile(f[use][selected],[.04,.96]))
    height=np.ptp(np.quantile(h[use][selected],[.04,.96]))
    if horizontal<.12 or height<.25:
        return None
    return dict(clearance_m=float(np.quantile(val[selected],.5)),depth_m=horizontal,
                height_m=height,returns=int(selected.sum()))
