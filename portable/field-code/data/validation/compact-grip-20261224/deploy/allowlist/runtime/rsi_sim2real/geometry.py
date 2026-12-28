"""Physical edits at t=0 only. Scene roles come from asset bindings, never policy code."""
from __future__ import annotations

from dataclasses import dataclass
from math import atan2
import numpy as np
from scipy.spatial.transform import Rotation



def matrix(wxyz):
    return Rotation.from_quat(np.roll(wxyz, -1)).as_matrix()


def yaw(wxyz):
    r = matrix(wxyz)
    return atan2(r[1, 0], r[0, 0])


def turn(wxyz, angle):
    r = Rotation.from_rotvec([0., 0., angle]) * Rotation.from_quat(np.roll(wxyz, -1))
    return np.roll(r.as_quat(), 1)


def qaddr(model, body):
    j = int(model.body_jntadr[body])
    if j < 0 or model.jnt_type[j] != 0 or model.body_parentid[body] != 0:
        raise ValueError("a floating root is required")
    return int(model.jnt_qposadr[j])


def shift_root(q, i, shift):
    q[i:i+2] += shift.xy
    q[i+3:i+7] = turn(q[i+3:i+7], shift.yaw)


@dataclass(frozen=True)
class Deck:
    center: np.ndarray
    axes: np.ndarray
    extent: np.ndarray
    top: float

    @classmethod
    def from_box(cls, model, name):
        g = model.geom(name)
        rot = matrix(g.quat)
        up = int(np.argmax(abs(rot[2])))
        if g.type[0] != 6 or g.bodyid[0] or abs(rot[2, up]) < .99999:
            raise ValueError("expected a horizontal world box")
        cols = [i for i in range(3) if i != up]
        return cls(g.pos[:2].copy(), rot[:2, cols], g.size[cols], float(g.pos[2]+g.size[up]))

    def contains(self, xy, radius, slack=0.):
        return np.all(np.abs((np.asarray(xy)-self.center) @ self.axes) + radius <= self.extent+slack)


def on_deck(deck, objects):
    """Separated circular contact footprints, never a reach/visibility test."""
    placed = []
    for name, center, footprint, clearance in objects:
        if not deck.contains(center, footprint):
            return "unsupported/" + name
        if any(np.linalg.norm(np.subtract(center, other)) < clearance+r for other, r in placed):
            return "overlap/" + name
        placed.append((center, clearance))
    return None


def conflicts(m, d, robot, groups=(), ground='ground'):
    """Only reject introduced intersections. Tolerate nominal sole/floor contact."""
    roots = m.body_rootid[m.geom_bodyid]
    floor = m.geom(ground).id
    owners = {idx: k for k, ids in enumerate(groups) for idx in ids}
    for c in d.contact:
        a, b = map(int, c.geom)
        ra, rb = int(roots[a]), int(roots[b])
        if ra == rb or c.dist >= -1.e-5:
            continue
        if robot in (ra, rb):
            if floor in (a, b):
                continue
            return "robot_overlap"
        if ra in owners or rb in owners:
            if owners.get(ra) == owners.get(rb):
                continue
            if c.dist < -.0005:
                return "interpenetration"
    return None


def materials(m, episode, robot):
    """Preserve friction anisotropy, zero entries, nominal actuators and robot gains."""
    roles = {}
    for i in range(m.ngeom):
        if not (m.geom_contype[i] or m.geom_conaffinity[i]):
            continue
        b = int(m.geom_bodyid[i])
        root = int(m.body_rootid[b])
        if root == robot:
            name = m.body(b).name.lower()
            if 'ankle' in name:
                role = 'soles'
            elif 'revo2_' in name or 'hand' in name:
                role = 'fingers'
            else:
                continue
        else:
            role = 'surface' if not b else 'body/' + m.body(root).name
        if role not in roles:
            roles[role] = episode.material('friction', role)
        m.geom_friction[i] *= roles[role]
    for j in range(m.njnt):
        b = int(m.jnt_bodyid[j])
        if m.body_rootid[b] == robot or m.jnt_type[j] not in (2, 3):
            continue
        # Damping and dry resistance on passive revolute and sliding joints.
        # Group identical caster axes so a material remains coherent.
        kind = m.body(int(m.body_rootid[b])).name
        axis = tuple(np.round(abs(m.jnt_axis[j]), 3).astype(float).tolist())
        i = int(m.jnt_dofadr[j])
        for attr in ('damping', 'frictionloss'):
            vals = getattr(m, 'dof_' + attr)
            if not vals[i]:
                continue
            key = f"{kind}/{attr}/{axis}"
            roles.setdefault(key, episode.material(key))
            vals[i] *= roles[key]
    for i in range(m.npair):
        role = 'pair/' + str(i)
        roles[role] = episode.material(role)
        m.pair_friction[i] *= roles[role]
    return roles


def _storage(m, prop, idx):
    a = int(getattr(m, prop + 'adr')[idx])
    n = int(getattr(m, prop + 'num')[idx])
    return slice(max(a, 0), max(a, 0) + n)


def _pad_tree(m, prop, idx, pad):
    # Conservative bounds also cover the original primitives. Narrow phase
    # still uses the exact geometry. No contact thresholds are changed.
    tree = _storage(m, prop + '_bvh', idx)
    m.bvh_aabb[tree, 3:] += pad


def scale_body(m, body, load, done):
    """Scale a complete rigid prop, including its visual and collision meshes."""
    if m.body_rootid[body] != body or np.count_nonzero(m.body_rootid == body) != 1:
        raise ValueError("articulated mechanisms must retain their joints and geometry")
    s = load.scale
    m.body_mass[body] *= load.mass
    m.body_inertia[body] *= load.mass * s**2
    m.body_ipos[body] = s*m.body_ipos[body] + load.com_m
    m.body_sameframe[body] = 0
    pad = 0.
    for i in np.flatnonzero(m.geom_bodyid == body):
        if m.geom_type[i] not in (2, 3, 4, 5, 6, 7):
            raise ValueError("unsupported solid")
        pad = max(pad, np.linalg.norm(m.geom_pos[i])+m.geom_rbound[i])
        m.geom_pos[i] *= s
        m.geom_size[i] *= s
        m.geom_rbound[i] *= s
        m.geom_aabb[i] *= s
        m.geom_sameframe[i] = 0
        if m.geom_type[i] != 7:
            continue
        k = int(m.geom_dataid[i])
        if k in done:
            if done[k] != s:
                raise ValueError("incompatible instances of shared mesh")
            continue
        use = (m.geom_dataid == k) & (m.geom_type == 7)
        if np.any(m.geom_bodyid[use] != body):
            raise ValueError("prop shares mesh with another body")
        m.mesh_vert[_storage(m, 'mesh_vert', k)] *= s
        m.mesh_pos[k] *= s
        m.mesh_scale[k] *= s
        m.bvh_aabb[_storage(m, 'mesh_bvh', k)] *= s
        done[k] = s
    _pad_tree(m, 'body', body, abs(s-1.)*pad*2 + np.linalg.norm(load.com_m))


def _motion_height(z, top, dz):
    # Keep the ground fixed. Vertical supports grow, objects on top translate.
    return dz*np.clip(np.asarray(z)/max(.01, top-.05), 0., 1.)


def _vertical_box(m, idx, top, dz):
    R = matrix(m.geom_quat[idx])
    up = np.argmax(abs(R[2]))
    if m.geom_type[idx] != 6 or abs(R[2, up]) < .999:
        m.geom_pos[idx, 2] += _motion_height(m.geom_pos[idx, 2], top, dz)
        return
    half = m.geom_size[idx, up]
    z = m.geom_pos[idx, 2]
    bottom, upper = _motion_height([z-half, z+half], top, dz)
    m.geom_pos[idx, 2] += (upper+bottom)/2
    m.geom_size[idx, up] += (upper-bottom)/2
    m.geom_aabb[idx, up+3] = m.geom_size[idx, up]
    m.geom_rbound[idx] = np.linalg.norm(m.geom_size[idx])


def slab_vertices(world, faces, deck, skin_margin):
    """Match a render skin to a support, including duplicated trim vertices.

    A room mesh may contain many separate work surfaces. Only extend the
    footprint to include shallow, horizontal faces at this support height
    which actually span its interior. Moving just the in-bounds corner of a
    large triangle leaves a sloping, visually opaque countertop.
    """
    xy = (world[:, :2]-deck.center) @ deck.axes
    z = world[:, 2]
    mask = ((np.abs(xy) <= deck.extent + skin_margin).all(axis=1) &
            (z > .001) & (z < deck.top+.58))
    overhang = np.minimum(.20, .6*deck.extent.min())
    near = ((np.abs(xy) <= deck.extent+overhang).all(axis=1) &
            (np.abs(z-deck.top) <= .045))
    if not (near & ~mask).any():
        return mask
    # Use the same predicate on every packed vertex, including UV seams.
    outer = np.zeros(len(world), dtype=bool)
    for start in range(0,len(faces),32768):
        f = faces[start:start+32768]
        f = f[near[f].all(axis=1)]
        if not len(f):
            continue
        flat = np.ptp(z[f],axis=1) <= .006
        inside = (np.abs(xy[f].mean(axis=1)) < deck.extent).all(axis=1)
        outer[f[flat & inside]] = True
    if (outer & ~mask).any():
        # UV and normal boundaries often duplicate an identical vertex.
        ids = np.flatnonzero(near & ~mask)
        xyz = np.round(world[ids], 5)
        packed = {tuple(a) for a in xyz[outer[ids]]}
        mask[ids] = [tuple(a) in packed for a in xyz]
    return mask


def move_deck(m, deck, dz, geoms, fixtures, skin_margin):
    """Fit both the rigid proxies and the corresponding pieces of a merged room skin."""
    for i in geoms:
        _vertical_box(m, i, deck.top, dz)
        m.geom_sameframe[i] = 0
    for i in fixtures:
        if m.body_parentid[i] != 0 or m.body_rootid[i] != i:
            raise ValueError("expected a world-mounted fixture")
        m.body_pos[i, 2] += dz
        m.body_sameframe[i] = 0
    _pad_tree(m, "body", 0, abs(dz)+1.e-6)
    # Many office assets use render-only meshes covering several rooms.
    # Work in room coordinates and never translate a whole room with a table.
    touched = 0
    for i in np.flatnonzero((m.geom_bodyid == 0) & (m.geom_type == 7) &
                            (m.geom_contype == 0) & (m.geom_conaffinity == 0)):
        if i in geoms:
            continue
        rot = matrix(m.geom_quat[i])
        k = int(m.geom_dataid[i])
        if np.count_nonzero((m.geom_dataid == k) & (m.geom_type == 7)) != 1:
            continue
        verts = m.mesh_vert[_storage(m, 'mesh_vert', k)]
        world = verts @ rot.T + m.geom_pos[i]
        faces = m.mesh_face[_storage(m, 'mesh_face', k)]
        mask = slab_vertices(world, faces, deck, skin_margin)
        count = int(mask.sum())
        if count:
            move = _motion_height(world[mask, 2], deck.top, dz)
            verts[mask] += move[:, None] * rot[2]
            _pad_tree(m, 'mesh', k, abs(dz))
            m.geom_rbound[i] += abs(dz)
            m.geom_aabb[i, 3:] += abs(dz)
            m.geom_size[i] += abs(dz)
            touched += count
    return touched

