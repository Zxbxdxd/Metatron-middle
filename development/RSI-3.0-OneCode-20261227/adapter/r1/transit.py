"""Empty-hand task references only. No access to policy outputs, balance or motors."""
from copy import copy
import hashlib
import json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation


def load_waypoint(path,request):
    """Load signed data only, never code or executable configuration."""
    raw=Path(path).read_bytes()
    if len(raw)>4096:
        raise ValueError('invalid task reference size')
    spec=json.loads(raw)
    keys={'schema','program_version','tool_contract','selector','transit_palms'}
    if (not isinstance(spec,dict) or set(spec)!=keys or spec['schema']!='onecode-transit-palms/1'
            or spec['selector']!=request.get('task') or not spec['selector']
            or spec['program_version']!=request.get('candidate_original') or
            not all(isinstance(spec[name],str) and len(spec[name])==64 and
                    all(c in '0123456789abcdef' for c in spec[name]) for name in ('program_version','tool_contract'))):
        raise ValueError('wrong task reference version')
    row=spec['transit_palms']
    bounds=((.06,.20),(.14,.275),(-.04,.14),(-.45,.95),(1.2,2.8))
    if not isinstance(row,list) or len(row)!=5 or any(
            type(v) not in (int,float) or not lo<=v<=hi for v,(lo,hi) in zip(row,bounds)):
        raise ValueError('invalid task waypoint')
    return tuple(row)


def signature(*arrays):
    h=hashlib.sha256()
    for item in arrays:
        h.update(np.ascontiguousarray(item,dtype='<f8').tobytes())
    return h.hexdigest()


def triplet(ref):
    return signature(ref.yaw,ref.markers[:,:3],ref.rotations[:,:3])


def unit(x):
    size=np.linalg.norm(x)
    if not np.isfinite(size) or size<1.e-7:
        raise ValueError('degenerate hand frame')
    return x/size


def project(ref, hands, params, dt):
    """Blend measured palms to chest-relative targets at the existing policy times.

    params = forward, half-width, height relative to chest, finger-axis
    rise per horizontal metre and duration. All positions in metres.
    """
    if (ref.mode!='walk' or ref.held or not ref.transfers or dt!=.02 or
            len(ref.yaw)!=ref.n+1 or set(hands)!={'left','right'}):
        raise ValueError('only a complete empty walk can carry free hand references')
    front,width,height,lift,seconds=params
    if (not .06<=front<=.20 or not .14<=width<=.275 or not -.04<=height<=.14 or
            not -.45<=lift<=.95 or not 1.2<=seconds<=2.8 or ref.n*dt<seconds):
        raise ValueError('unsupported palm waypoint')
    origin=triplet(ref)
    before=signature(ref.markers[:,3:],ref.rotations[:,3:])
    candidate=copy(ref)
    candidate.markers=ref.markers.copy()
    candidate.rotations=ref.rotations.copy()
    yaw=Rotation.from_rotvec(np.outer(ref.yaw,[0.,0.,1.])).as_matrix()
    alpha=np.clip(np.arange(ref.n+1)*dt/seconds,0.,1.)
    u=alpha**3*(10.-15.*alpha+6.*alpha**2)
    chest=ref.markers[:,0]
    for j,(side,sign) in enumerate((('left',1.),('right',-1.)),3):
        measured=np.asarray(hands[side]['fk'],float)
        if (measured.shape!=(4,4) or not np.isfinite(measured).all() or
                not np.allclose(measured[:3,:3].T@measured[:3,:3],np.eye(3),rtol=0.,atol=.002)):
            raise ValueError('invalid palm frame')
        to_marker=measured[:3,:3].T@(ref.markers[0,j]-measured[:3,3])
        mount=measured[:3,:3].T@ref.rotations[0,j]
        if not .04<np.linalg.norm(to_marker)<.12:
            raise ValueError('unverified palm to policy marker')
        start=yaw[0].T@(measured[:3,3]-chest[0])
        goal=np.array([front,sign*width,height])
        local=yaw[0].T@measured[:3,:3]
        # Revo2 local X is the palm normal, local Z the knuckle axis.
        # Both palms face the chest midline. Interpolate the full frame,
        # not just the direction of the fingers.
        normal=np.array([0.,-sign,0.])
        fingers=unit(np.array([1.,0.,lift]))
        goal_axes=np.column_stack((normal,np.cross(fingers,normal),fingers))
        rotvec=Rotation.from_matrix(goal_axes@local.T).as_rotvec()
        theta=float(np.linalg.norm(rotvec))
        if theta>1.42 or np.linalg.norm(start-goal)>.30:
            raise ValueError('excessive initial palm motion')
        orient=yaw@Rotation.from_rotvec(np.outer(u,rotvec)).as_matrix()@local
        center=chest+np.einsum('nij,nj->ni',yaw,start+u[:,None]*(goal-start))
        candidate.markers[:,j]=center+orient@to_marker
        candidate.rotations[:,j]=orient@mount
    if (not np.allclose(candidate.markers[0],ref.markers[0],rtol=0.,atol=1.e-8)
            or not np.allclose(candidate.rotations[0],ref.rotations[0],rtol=0.,atol=1.e-8)):
        raise ValueError('palm origin discontinuity')
    candidate.markers[0]=ref.markers[0]
    candidate.rotations[0]=ref.rotations[0]
    candidate.__post_init__()
    if (triplet(candidate)!=origin or triplet(ref)!=origin or
            before!=signature(ref.markers[:,3:],ref.rotations[:,3:]) or
            candidate.land!=ref.land or candidate.n!=ref.n or candidate.transfers!=ref.transfers):
        raise ValueError('non-hand reference changed')
    return candidate,dict(waypoint=list(params),ticks=candidate.n,palm_normals='inward',
           before=origin,after=triplet(candidate),hands_before=before,
           hands_after=signature(candidate.markers[:,3:],candidate.rotations[:,3:]),
           initial_same=True,changed_slots=[3,4],motion_authorized=False)


def for_approach(host,reference):
    view=host.view or {}
    edge=view.get('findings',{}).get('worktop')
    if not edge or reference.held or reference.mode!='walk' or not reference.transfers:
        return reference,None
    current=host.latest or {}
    item=host.registrations.get('cup') or {}
    if (edge.get('frame_id')!=host.frame or view.get('id')!=host.frame or
            current.get('frame_id')!=host.frame or current.get('stale') is not False or
            current.get('calibration')!='current' or item.get('pose_source')!='current' or
            item.get('observation_id')!=edge.get('observation_id') or
            edge.get('object_id')!='cup' or 'cup' in current.get('invalidated',{})):
        raise ValueError('unbound task hand reference')
    from rsi_sim2real.metatron_walk import DT
    measured=host.sense()
    base=np.asarray(measured['base_T'])
    local=base[:3,:3].T@(np.asarray(item['world_T_object'])[:3,3]-base[:3,3])
    if not (local[0]>.78 and local[1]>.38):
        return reference,None
    current_hands=measured['hands']
    if any(np.max(np.abs(np.asarray(h['command_rad'])-h['encoder_rad']))>.085
           or np.max(np.abs(h['command_rad']))>.15 for h in current_hands.values()):
        raise ValueError('unverified open fingers')
    resolved,proof=project(reference,current_hands,host.transit_palms,DT)
    proof.update(frame_id=host.frame,observation_id=edge['observation_id'])
    return resolved,proof
