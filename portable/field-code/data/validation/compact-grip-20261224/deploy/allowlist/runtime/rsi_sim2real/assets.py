"""Geometric roles of the immutable December workcells (simulation side only).

Mappings describe the asset, including which parts make up the same support.
There are no target waypoints or policy decisions here.
"""
from __future__ import annotations

from dataclasses import dataclass, asdict, replace
import numpy as np

from .geometry import (Deck, conflicts, materials, move_deck, on_deck, qaddr,
                       scale_body, shift_root, turn, yaw)
from .profile import LIMITS, RANDOMIZE_PHYSICS, yaw_matrix


@dataclass(frozen=True)
class Assembly:
    members: tuple
    footprint: float  # outer radius of the part that bears on the work surface
    clearance: float  # seed proposal only, actual contact pairs checked separately


@dataclass(frozen=True)
class Workcell:
    deck: str
    parts: tuple
    fixtures: tuple
    loads: tuple
    skin_margin: float = .015


RACK = Workcell('rack_top', ('rack_',), (), (
    Assembly(('wok', 'target/world'), .068, .135),
    *(Assembly((f'bowl{i}',), .037, .075) for i in range(1, 4))))
WORKCELLS = {
    'pot1': RACK, 'pot2': RACK,
    'fridge': Workcell('office_Storage0', ('office_Storage0', 'office_Microwave_', 'office_microwave_'),
                       ('office_appliance_Microwave_Door',), (Assembly(('target/world',), .04, .04),)),
    'putin_oven2': Workcell('RearCounterDeck',
                           ('Rear', 'LowerDoor', 'Base', 'Microwave', 'RiceCooker', 'Caddy',
                            'PatternedCaddy', 'BlackDish', 'Cream', 'Tap', 'Knife', 'Plant', 'Soap'),
                           ('microwave',), (Assembly(('target/world',), .035, .035),)),
    'chair2m': Workcell('office_Desk1_61', ('office_Desk1_',), (), ()),
}


def sync_supports(cfg, moving, dz):
    updated = []
    for item in cfg.get("office_apple_task", {}).get("supports", ()):
        if item["geom"] in moving:
            item["origin_world_m"] = np.add(item["origin_world_m"], [0., 0., dz]).tolist()
            updated.append(item["geom"])
    return updated


def materialize(mj, m, cfg, init, episode, task, log):
    """Only called on a fresh asset copy, before constructing the final plant."""
    cell = WORKCELLS[task]
    robot = m.body('robot_1/pelvis').id
    ir = qaddr(m, robot)
    nominal = m.qpos0.copy()
    heading = yaw(nominal[ir+3:ir+7])
    deck = Deck.from_box(m, cell.deck)
    dz = episode.table(cell.deck)
    parts = {i for i in np.flatnonzero(m.geom_bodyid == 0) if m.geom(i).name.startswith(cell.parts)}
    fixtures = [m.body(b).id for b in cell.fixtures]
    if m.geom(cell.deck).id not in parts:
        raise ValueError("unbound work surface")
    corrected = sync_supports(cfg, {m.geom(i).name for i in parts}, dz)
    skin = move_deck(m, deck, dz, parts, fixtures, cell.skin_margin)
    log.update(table_dz_m=dz, support=cell.deck, attached_supports=corrected, moved_skin_vertices=skin,
               material=materials(m, episode, robot), loads={}, rejections=[])
    meshes = {}
    groups = []
    scales = {}
    for assembly in cell.loads:
        ids = [m.body(key).id for key in assembly.members]
        groups.append(ids)
        primary = assembly.members[0]
        scales[primary] = episode.load(primary).scale
        for key, idx in zip(assembly.members, ids):
            load = replace(episode.load(key), scale=scales[primary])
            if RANDOMIZE_PHYSICS:
                scale_body(m, idx, load, meshes)
            log['loads'][key] = asdict(load)
    mj.mj_setConst(m, mj.MjData(m))
    # Keep accepted layouts when only the base proposal is invalid. In a
    # narrow aisle repeated independent layout draws would bias the task.
    layout_try = spawn_try = 0
    for _ in range(LIMITS.attempts):
        candidate = nominal.copy()
        base = episode.base(spawn_try, heading)
        shift_root(candidate, ir, base)
        objects, footprints = {}, []
        for assembly, ids in zip(cell.loads, groups):
            key = assembly.members[0]
            move = episode.prop(key, layout_try)
            s = scales[key]
            j = qaddr(m, ids[0])
            center = nominal[j:j+2]
            xy = center + move.xy
            footprints.append((key, xy, assembly.footprint*s, assembly.clearance*s))
            for idx in ids:
                i = qaddr(m, idx)
                candidate[i:i+2] = xy + yaw_matrix(move.yaw) @ ((nominal[i:i+2] - center) * s)
                candidate[i+2] = deck.top + dz + (nominal[i+2] - deck.top)*s
                candidate[i+3:i+7] = turn(nominal[i+3:i+7], move.yaw)
            objects[key] = asdict(move)
        reason = on_deck(deck, footprints)
        if not reason and deck.contains(candidate[ir:ir+2], 0.):
            reason = 'robot_overlap'
        if not reason:
            m.qpos0[:] = candidate
            scratch = mj.MjData(m)
            init(m, scratch, cfg)
            reason = conflicts(m, scratch, robot, groups)
        if not reason:
            log.update(initial=asdict(base), object_offsets=objects,
                       proposals=dict(base=spawn_try+1, layout=layout_try+1))
            # No data instance of the final plant exists at this point.
            mj.mj_setConst(m, mj.MjData(m))
            m.qpos0[:] = candidate
            return
        log['rejections'].append(reason)
        if reason == 'robot_overlap':
            spawn_try += 1
        else:
            layout_try += 1
    raise ValueError("no valid physical start within the proposal budget")


def cup_deck(scene):
    return Deck(np.array([.51, 0.]), np.eye(2), np.array([.32, .44]), scene.z)


def cup_layout(episode, scene, radii, rejected):
    deck = cup_deck(scene)
    xy = np.asarray(scene.xy)
    for attempt in range(LIMITS.attempts):
        shifts = [episode.prop(k, attempt) for k in ('vessel', 'dish')]
        moved = xy + np.array([s.xy for s in shifts])
        error = on_deck(deck, [(k, p, r, r) for k, p, r in zip(('vessel', 'dish'), moved, radii)])
        if not error:
            scene.xy = moved
            scene.z += episode.table("table")
            return shifts
        rejected.append(error)
    raise ValueError("no separated table layout")


def resize_xml(body, load, angle, world):
    """Before compilation, keep render, mass properties and contact panels in sync."""
    s = load.scale
    inertial = body.find('inertial')
    def scaled(e, attr, factor=s, offset=0.):
        if attr in e.attrib:
            e.set(attr, world.vec(np.fromstring(e.get(attr), sep=' ')*factor + offset))
    inertial.set('mass', str(float(inertial.get('mass'))*load.mass))
    scaled(inertial, 'pos', offset=load.com_m)
    scaled(inertial, 'diaginertia', load.mass*s*s)
    body.set('quat', world.axisrot(angle))
    for g in body.findall('geom'):
        scaled(g, 'pos')
        scaled(g, 'size')


def cup_scene(world, episode, log):
    class Table(world.Scene):
        def add(self, xml):
            super().add(xml)
            w = xml.find('worldbody')
            for key, shift in zip(('vessel','dish'), shifts):
                load = episode.load(key)
                b = w.find(f"body[@name='{key}']")
                if RANDOMIZE_PHYSICS:
                    resize_xml(b, load, shift.yaw, world)
                else:
                    b.set('quat', world.axisrot(shift.yaw))
                log["loads"][key] = asdict(load)
            if not RANDOMIZE_PHYSICS:
                return
            mesh = xml.find("asset/mesh[@name='panel']")
            mesh.set('vertex', world.vec(np.fromstring(mesh.get('vertex'), sep=' ')*episode.load('vessel').scale))
            vessel = w.find("body[@name='vessel']")
            xyz = np.fromstring(vessel.get('pos'), sep=' ')
            xyz[2] += .5 * world.H * (episode.load('vessel').scale - 1.)
            vessel.set('pos', world.vec(xyz))

    scene = Table(episode.rng('nominal'), False, 10., .8)
    log.update(loads={}, rejections=[], table_dz_m=episode.table("table"))
    radii = (world.R1 * episode.load('vessel').scale, (scene.radius+.003) * episode.load('dish').scale)
    shifts = cup_layout(episode, scene, radii, log['rejections'])
    log['object_offsets'] = {k:asdict(v) for k, v in zip(('vessel','dish'), shifts)}
    return scene

