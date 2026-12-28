"""Mesh-bound contact patches, expressed in the same frame as the WAPR reference."""
import hashlib
from pathlib import Path

import numpy as np

CHAIR_HINT = (
    '推椅和握椅均从椅背后侧操作最上端。参考同次注册的 region_advice 世界坐标，先用可见深度核对顶部。'
    '张掌推送用顶部下方约 3–10 cm 的后表面中央，保持手指张开并顺桌口方向小段推进。'
    '握椅用 backrest_top，优先选择可达且 center_offset_m 小的上沿中间抓姿。先在椅背外侧抬手，实测最低指尖越沿后水平跨过并下放，让拇指与其余手指分居两面，核实双侧接触再推进。'
    '若支持 preserve_existing_grasp，右手握稳后先完成左手配对，再按实测双手接触选择推进方式。相机模式每段用新帧定位椅子。若初始推进方向对准桌口，参考 locate_visible_object 回执的 push_alignment，'
    '根据 push_axis_xy 和偏移选定五点参考，核实持物扫掠后用 move_base 提交 point_frames 和对应的 carry_hand。'
    '不要改抓坐垫、扶手或下框。每段复查脚轮着地、倾斜、滑脱与实际位移，异常时停止推进。'
)

# These are object model annotations, never world positions or scene poses.
_REGIONS = {
    'chair_upper': dict(name='backrest_top', part='backrest', region='top_edge', approach='from_above',
        mesh_sha256='10d96d776e00e251bcc80c04f82f9cad9771fe8e89c75763ba952dd387598dc5',
        # Keep the complete edge for collision clearance. Only the proposal
        # patch is narrower, so refinement can still wrap around the edge.
        bounds_object_m=[[-.158, .366, -.286], [.158, .467, -.204]],
        sampling_bounds_object_m=[[-.055, .366, -.286], [.055, .467, -.204]],
        grip_point_object_m=[.0012,.457,-.270], push_point_object_m=[.0012,.408,-.267],
        push_direction_object=[0.,0.,1.], up_object=[0.,1.,0.]),
    'kettle': dict(name='handle_upper', part='handle', region='upper', approach='forehand',
        mesh_sha256='050941e3e8c4a672d18ee41b830e496ad18d9271d60938fc5e70dcae6c6ff5b6',
        bounds_object_m=[[.200,-.025,.089],[.244,.025,.202]],
        grip_point_object_m=[.228,0.,.154], up_object=[0.,0.,1.]),
    'fridge_handle': dict(name='recessed_handle', part='recessed_handle', region='lower_edge',
        approach='from_below', grip_point_object_m=[0.,0.,0.], sampling_mesh='handle.obj'),
}

# The bridge and handle eye belong to this mesh. The camera and live shoulder
# determine how the right hand approaches them at each registration.
_HANDLE_HOOK = dict(_REGIONS['kettle'], name='handle_hook', region='under_rail',
    bounds_object_m=[[.121,-.025,.093],[.243,.025,.201]],
    grip_point_object_m=[.18,0.,.18],
    through_handle=dict(under_rail=True, rail_x_m=[.175,.192,.157],
                        radius_m=.013, top_inner_m=.167))

# Object-relative initialization from the registered vertical handle. Use the
# measured camera and station for the current query and full-body preview.
_HANDLE_RING = dict(_REGIONS['kettle'], name='handle_ring', region='shaft_ring',
    bounds_object_m=[[.198,-.025,.057],[.245,.025,.170]],
    grip_point_object_m=[.225,0.,.111],
    through_handle=dict(ring=True, shaft_xy_m=[.225,0.], radius_m=.013,
                        top_inner_m=.167, bottom_inner_m=.053, inner_x_m=.105,
                        heights_m=[.113,.125,.132],
                        seed_xyzw=[.165578707,.611610049,.760809534,.140305712],
                        palm_offset_m=[-.00789,-.07535,-.04710]))


def resolve_region(entry, requested=None, *, side="right"):
    spec = (entry or {}).get('contact_region') or _REGIONS.get((entry or {}).get('native_name'))
    if requested is None:
        return _HANDLE_RING if spec is _REGIONS["kettle"] and side == "right" else spec
    if spec is _REGIONS['kettle']:
        for option in (_HANDLE_HOOK, _HANDLE_RING):
            if (requested == option['name'] or
                    isinstance(requested, dict) and requested.get('region') == option['region']):
                spec = option
                break
    if spec is not None:
        if requested == spec['name']:
            return spec
        if isinstance(requested, dict) and {'part','region'} <= requested.keys() and all(
                k in ('part','region','approach') and v == spec[k] for k,v in requested.items()):
            return spec
    raise ValueError('unsupported_object_region')


def center_distance(candidate, region):
    """Lateral offset of the native contact centroid from the registered grip line."""
    points = np.asarray(candidate.get('contacts', {}).get('obj_cpn_in_object', []), dtype=float)
    if points.ndim != 2 or not len(points) or points.shape[1] < 3 or not np.isfinite(points[:, :3]).all():
        return float('inf')
    lateral = np.cross(region['up_object'], region['push_direction_object'])
    length = np.linalg.norm(lateral)
    if length < 1.e-8:
        return float('inf')
    offset = points[:, :3].mean(axis=0) - region['grip_point_object_m']
    return abs(float(offset @ lateral / length))


def push_alignment(entry, registered, current, robot_xy, robot_yaw):
    """Propose a small correction against the original visual track, never a motion."""
    spec = resolve_region(entry)
    if not spec or spec.get('name') != 'backrest_top':
        return None
    if any(obj['identity']['mesh_sha256'] != spec.get('mesh_sha256') for obj in (registered, current)):
        return None
    before, after = (np.asarray(o['world_T_object'], dtype=float) for o in (registered, current))
    if any(t.shape != (4, 4) or not np.isfinite(t).all() for t in (before, after)):
        return None
    # Use the registered chair origin, not the grasp point: swivelling the
    # backrest around its post would otherwise look like lateral translation.
    axis = (before[:3, :3] @ spec['push_direction_object'])[:2]
    if np.linalg.norm(axis) < .5:
        return None
    axis /= np.linalg.norm(axis)
    left = np.array([-axis[1], axis[0]])
    delta = after[:2, 3] - before[:2, 3]
    lateral = float(delta @ left)
    # Ignore small visual jitter. Limit one corrective step to 3 cm sideways
    # while retaining the measured torso heading and the original push axis.
    correction = -np.sign(lateral) * min(.03, .5 * max(0., abs(lateral) - .015))
    return dict(registered_observation_id=registered['observation_id'],
                observation_id=current['observation_id'], source=current.get('source', 'sam3_wapr_rgbd'),
                forward_m=float(delta @ axis), lateral_m=lateral, correction_m=float(correction),
                push_axis_xy=axis.tolist(), clearance_checked=False)


def region_advice(entry, visual, requested=None):
    spec = resolve_region(entry, requested)
    if not spec:
        return None
    if spec.get('mesh_sha256') and spec['mesh_sha256'] != visual['identity']['mesh_sha256']:
        return dict(status='region_mesh_mismatch')
    world = np.asarray(visual['world_T_object'], dtype=float)
    advice = dict(object_region=spec['name'], approach=spec['approach'],
                  observation_id=visual['observation_id'], source='simulator_truth' if visual.get('source') == 'simulator_truth' else 'registered_visual_pose')
    for mode in ('push','grip'):
        key = mode + '_point_object_m'
        if key in spec:
            advice[mode+'_point_world_m'] = (world[:3,:3] @ spec[key] + world[:3,3]).tolist()
    if 'push_direction_object' in spec:
        advice['push_direction_world'] = (world[:3,:3] @ spec['push_direction_object']).tolist()
    return advice


def prepare_sampling_mesh(folder, obj, spec):
    """Clip only the sampling surface. Preserve full XML collision geometry during refinement."""
    if 'sampling_mesh' in spec:
        if obj['file_path'] != spec['sampling_mesh']:
            raise ValueError('region_sampling_mesh_mismatch')
        return
    source = Path(folder) / obj['file_path']
    if hashlib.sha256(source.read_bytes()).hexdigest() != spec['mesh_sha256']:
        raise ValueError('region_mesh_mismatch')
    import trimesh
    mesh = trimesh.load(source, force='mesh', process=False)
    scale = np.broadcast_to(np.asarray(obj.get('scale',1.),dtype=float), (3,))
    if not np.isfinite(scale).all() or (scale<=0).any():
        raise ValueError('invalid_region_mesh_scale')
    # Open contact patches do not define a volume or a center of mass.
    # Keep the full reference center for native wrench equilibrium.
    center = mesh.center_mass
    if not np.all(np.isfinite(center) & (center >= mesh.bounds[0]) & (center <= mesh.bounds[1])):
        raise ValueError('invalid_full_mesh_center')
    obj['reference_center_object_m'] = center.tolist()
    lo,hi = np.asarray(spec.get('sampling_bounds_object_m', spec['bounds_object_m'])) / scale
    for origin, sign in ((lo,1.), (hi,-1.)):
        for axis in np.eye(3):
            # Do not fabricate contact surfaces at the clipping planes.
            mesh = mesh.slice_plane(origin, sign*axis, cap=False)
            if not len(mesh.faces):
                raise ValueError('empty_grasp_region')
    if spec.get('approach') == 'from_above' and 'observed_topdown' not in obj:
        up = np.asarray(spec['up_object'])
        forward = np.asarray(spec['push_direction_object'])
        obj['current_hand_R_object_frame'] = np.column_stack((-up, np.cross(up, forward), forward)).tolist()
    obj['file_path'] = 'region-samples.obj'
    mesh.export(str(Path(folder)/obj['file_path']))


def in_region(candidate, spec):
    if 'bounds_object_m' not in spec:
        # The dedicated handle reference is already a separate native sampling surface.
        return True
    contacts = np.asarray(candidate.get('contacts',{}).get('obj_cpn_in_object', []))
    if contacts.ndim != 2 or not len(contacts) or contacts.shape[1] < 3:
        return False
    lo,hi = np.asarray(spec.get('sampling_bounds_object_m', spec['bounds_object_m']))
    xyz = contacts[:,:3]
    return bool(np.all((xyz>=lo-1.e-6) & (xyz<=hi+1.e-6)))
