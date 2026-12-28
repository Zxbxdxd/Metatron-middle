import numpy as np,math,mujoco as mj
from chair_scene import axes,UPPER
CHAIR_BODY = 'office_push_chair/articulate_base'
CHAIR_JOINT = 'office_push_chair/articulate_floating_base'
PARKED_SECONDS = 1.
MIN_WHEELS_UNDER = 6
class ChairParkingGoal:
    """The chair's parking evaluator, shared by the old and common workers."""

    def initialize_task_object(self):
        super().initialize_task_object()
        parking = self.runtime['office_chair_tidy_task']
        region = parking.get('parking_circle')
        if region:
            self.parking_origin = np.asarray(region['center_xy_m'])
            self.parking_radius = float(region['radius_m'])
            if self.parking_radius <= 0:
                raise ValueError('Parking radius must be positive')
        else:
            self.parking_origin = np.asarray(parking['desk_origin_xy_m'])
            self.parking_axes = np.asarray(parking['desk_axes_world_xy'])
            self.parking_bounds = np.asarray(parking['desk_bounds_m'])
        self.wheel_geom_ids = np.array([self.model.geom(name).id for name in parking['wheel_geoms']])
        self.floor_geom_id = self.model.geom('ground').id
        self.parked_since_s = None

    def parking_geometry(self):
        wheel_xy = self.data.geom_xpos[self.wheel_geom_ids, :2]
        if hasattr(self, 'parking_radius'):
            return np.linalg.norm(wheel_xy.mean(axis=0) - self.parking_origin) <= self.parking_radius, None
        wheel_local = (wheel_xy - self.parking_origin) @ self.parking_axes
        center = wheel_local.mean(axis=0)
        low, high = self.parking_bounds
        wheels_under = np.count_nonzero(np.all((wheel_local >= low) & (wheel_local <= high), axis=1))
        centered = np.all((center >= low + .06) & (center <= high - .06))
        return centered, int(wheels_under)

    def parking_ready(self):
        centered, wheels_under = self.parking_geometry()
        if not centered or (wheels_under is not None and wheels_under < MIN_WHEELS_UNDER):
            return False
        if getattr(self, 'push_observation', {}).get('touching'):
            return False
        velocity = self.data.joint(CHAIR_JOINT).qvel
        upright = self.data.body(CHAIR_BODY).xmat[8] >= np.cos(np.deg2rad(12))
        stable = np.linalg.norm(velocity[:3]) < .03 and np.linalg.norm(velocity[3:]) < .15
        if not upright or not stable:
            return False
        return any(contact.efc_address >= 0 and contact.dist <= .001
                   and ((first == self.floor_geom_id and second in self.wheel_geom_ids)
                        or (second == self.floor_geom_id and first in self.wheel_geom_ids))
                   for contact in self.data.contact for first, second in (contact.geom,))

    def parked(self, unsafe):
        time = float(self.data.time)
        if unsafe or not self.parking_ready():
            self.parked_since_s = None
        elif self.parked_since_s is None:
            self.parked_since_s = time
        return self.parked_since_s is not None and time - self.parked_since_s >= PARKED_SECONDS - 1e-9

def wheel_target(session):
    """Nearest translation satisfying both wheel constraints at the current yaw.

    Each caster defines a rectangle of valid translations. The closest point
    covered by enough rectangles is either at zero or on their boundaries.
    Keep the independent time, speed, contact and tilt score in parking_ready.
    """
    wheels = session.data.geom_xpos[session.wheel_geom_ids, :2]
    if hasattr(session, 'parking_radius'):
        delta = session.parking_origin - wheels.mean(axis=0)
        distance = float(np.linalg.norm(delta))
        remaining = max(0., distance - session.parking_radius)
        return dict(wheels_under=None, wheel_center_inside=not remaining,
                    wheel_geometry_ready=not remaining, needs_reorientation=False,
                    remaining_m=remaining, center_distance_m=distance,
                    to_parking_xy_m=(delta * (remaining / max(distance, 1e-9))).tolist())
    local = (wheels - session.parking_origin) @ session.parking_axes
    low, high = session.parking_bounds
    center = local.mean(axis=0)
    lo, hi = low + .06 - center, high - .06 - center
    centered = bool(np.all(lo <= 0) and np.all(hi >= 0))
    under = int(np.count_nonzero(((local >= low) & (local <= high)).all(axis=1)))
    delta = np.clip(np.zeros(2), lo, hi)
    shifted = local + delta
    feasible = np.count_nonzero(((shifted >= low) & (shifted <= high)).all(axis=1)) >= MIN_WHEELS_UNDER
    if not feasible:
        edges = np.clip(np.vstack((low - local, high - local, delta)), lo, hi)
        grid = np.stack(np.meshgrid(*edges.T), axis=-1).reshape(-1, 2)
        trial = local[None, :, :] + grid[:, None, :]
        valid = ((trial >= low-1e-10) & (trial <= high+1e-10)).all(axis=2)
        choices = grid[valid.sum(axis=1) >= MIN_WHEELS_UNDER]
        if len(choices):
            delta = choices[np.argmin(np.sum(choices ** 2, axis=1))]
            feasible = True
    ready = centered and under >= MIN_WHEELS_UNDER
    return dict(wheels_under=under, wheel_center_inside=centered,
                wheel_geometry_ready=ready, needs_reorientation=not bool(feasible),
                remaining_m=float(np.linalg.norm(delta)),
                to_parking_xy_m=(session.parking_axes @ delta).tolist())

def observe_manual_push(session):
    """Require real rolling progress under hand load, independent of the chosen API."""
    import mujoco
    m, d = session.model, session.data
    root = m.body(CHAIR_BODY).id
    hands = tuple('robot_1/' + p['hand_prefix'] for p in session.runtime['mounts'].values()
                  if p.get('hand_prefix'))
    wrench = np.zeros(6)
    loaded = touching = grounded = False
    for index, c in enumerate(d.contact):
        if c.efc_address < 0 or c.dist > .001:
            continue
        a, b = c.geom
        if m.body_rootid[m.geom_bodyid[b]] == root:
            a, b = b, a
        if m.body_rootid[m.geom_bodyid[a]] != root:
            continue
        name = m.body(int(m.geom_bodyid[b])).name or ''
        touching |= name.startswith('robot_1/')
        mujoco.mj_contactForce(m, d, index, wrench)
        if wrench[0] > .03:
            grounded |= bool(b == session.floor_geom_id and a in session.wheel_geom_ids)
            loaded |= name.startswith(hands)
    current = wheel_target(session)['remaining_m']
    record = getattr(session, 'push_observation', {})
    time = float(d.time)
    dt = time - record.get('time', time)
    supported = loaded and grounded and d.body(CHAIR_BODY).xmat[8] >= math.cos(math.radians(12.))
    gain = record.get('progress_under_hand_m', 0.)
    duration = record.get('rolling_contact_s', 0.)
    if supported and record.get('supported') and 0 < dt <= .041:
        gain += record['remaining_m'] - current
        duration += dt
    session.push_observation = dict(time=time, remaining_m=current, supported=bool(supported),
                                    touching=bool(touching), rolling_contact_s=duration,
                                    progress_under_hand_m=gain, pushed=bool(
                                        record.get('pushed') or (duration >= .15 and gain >= .04)))
class Judge(ChairParkingGoal):
    def __init__(self,m,d,cfg):
        self.model=m;self.data=d;self.runtime=cfg
        park=cfg['office_chair_tidy_task']
        self.parking_origin=np.array(park['desk_origin_xy_m'])
        self.parking_axes=np.array(park['desk_axes_world_xy'])
        self.parking_bounds=np.array(park['desk_bounds_m'])
        self.wheel_geom_ids=np.array([m.geom(n).id for n in park['wheel_geoms']])
        self.floor_geom_id=m.geom('ground').id
        self.parked_since_s=None
        self.O,self.W=axes(cfg)
        self.robot=m.body('robot_1/pelvis').id;self.torso=m.body('robot_1/torso_link').id
        self.seat=m.body(UPPER).id;self.chair=m.body(CHAIR_BODY).id
        self.hands={b:(0 if 'left' in m.body(b).name else 1) for b in range(m.nbody) if m.body(b).name.startswith('robot_1/revo2_')}
        self.root=m.body_rootid[m.geom_bodyid]
        self.wheelset=set(self.wheel_geom_ids.tolist())
        self.go=None
    def pos(self):
        d=self.data
        return (np.vstack([d.geom_xpos[self.wheel_geom_ids].mean(0),d.xpos[self.seat],d.xpos[self.robot]])-self.O)@self.W
    def __call__(self):
        m,d=self.model,self.data
        pos=self.pos()
        if self.go is None or d.time<=3.+1e-8:self.go=pos.copy()
        tilt=lambda b: float(np.degrees(np.arccos(np.clip(d.xmat[b,8],-1,1))))
        unsafe=pos[2,2]<.20 or tilt(self.robot)>60
        observe_manual_push(self)
        ok=self.parked(unsafe or not self.push_observation['pushed'])
        hands=np.zeros((2,3));other=set();floor=set();desk=set();collision=set()
        force=np.empty(6)
        for j,c in enumerate(d.contact):
            if c.efc_address<0 or c.dist>.001:continue
            a,b=c.geom;ra,rb=self.root[a],self.root[b]
            if ra not in (self.robot,self.chair) and rb not in (self.robot,self.chair):continue
            if rb==self.chair:a,b=b,a;ra,rb=rb,ra
            mj.mj_contactForce(m,d,j,force)
            if force[0]<=.03:continue
            if ra==self.chair:
                if b==self.floor_geom_id and a in self.wheelset:floor.add(int(a))
                if rb==self.robot:
                    k=m.geom_bodyid[b];name=m.body(k).name
                    if k in self.hands:
                        ix=0 if 'thumb' in name else 1 if any(t in name for t in ('index','middle','ring','pinky')) else 2
                        hands[self.hands[k],ix]+=force[0]
                    else:other.add(name)
                if rb==0 and b!=self.floor_geom_id:desk.add(m.geom(b).name)
            if self.robot in (ra,rb) and 0 in (ra,rb) and self.floor_geom_id not in (a,b):
                collision.add(m.geom(a if ra==0 else b).name)
        shift=pos-self.go
        ry=d.xmat[self.seat].reshape(3,3)[:,2]@self.W
        vel=d.joint(CHAIR_JOINT).qvel
        centered,under=self.parking_geometry()
        return dict(time_s=float(d.time),success=bool(ok),stable_hold_s=d.time-self.parked_since_s if self.parked_since_s is not None else 0.,
            failure='lost_balance' if unsafe else None,travel=shift,local=pos,hands=hands,other=sorted(other),ground=len(floor),desk=sorted(desk),collision=sorted(collision),
            approach=float(shift[0,0]),park_center=bool(centered),under=under,tilt=tilt(self.chair),torso=tilt(self.torso),pelvis=tilt(self.robot),
            speed=float(np.linalg.norm(vel[:3])),spin=float(np.linalg.norm(vel[3:])),yaw=float(np.degrees(np.arctan2(ry[1],ry[0]))),touch=self.push_observation['touching'])
    def report(self):
        return dict(original_parking=self.push_observation,source='rsi_office.chair_tidy_task.ChairParkingGoal',initial=self.go)
