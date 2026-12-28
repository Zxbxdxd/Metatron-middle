"""Simulation adapter for the isolated AgentHand single-pass package.

The parent controller, task programs and scoring functions are executed from
a checked temporary stage. Bindings here live for one private worker process.
"""
from __future__ import annotations

from contextlib import contextmanager
from copy import copy, deepcopy
import re
import sys
from threading import get_ident
from time import monotonic

import numpy as np

from .clock import LiveClock
from .io import inference_receipt
from .sensors import Camera, Device, ns
from .assets import materialize
from .navigation import Navigation, bind_continuous, bind_transfers
from .quality import Audit, Tap
from .posture import OPERATIONAL_LIMIT_DEG


class Direct:
    """Keep the nominal Revo2 model, including its normal physical response."""
    def __init__(self, p, seed):
        self.kgain = self.dgain = np.ones(29)
        self.cmd = {s:h.state['command'].copy() for s,h in p.hands.items()}

    def sample(self, p, fingers):
        for s, q in (fingers or {}).items():
            self.cmd[s] = np.asarray(q).copy()
        for s, hand in p.hands.items():
            hand.set_hand_joints(dict(zip(hand.profile.active, self.cmd[s].tolist())))
        return np.zeros(29)

    def spec(self):
        return dict(nominal_kp=self.nominal_kp, nominal_kd=self.nominal_kd, hz=50,
                    substeps=8, control='native_hand_and_balance', extra_delay_ms=0)


class Exposure:
    def __init__(self, p, tag):
        from exposure import W
        self.dir = W / 'frames' / tag
        self.dir.mkdir(parents=True, exist_ok=False)
        self.plant, self.cam = p, None
        self.seen = set()
        self.last_action = -1
        self.log = []

    def capture(self, state, phase, keys, palms, range_patch=None):
        from exposure import camera, camera_config, PIN, mj, request, detect, sha, write
        from PIL import Image
        p = self.plant
        if (state is not p.view or not p.slow.busy or phase in self.seen or
                self.last_action == p.actions or not re.fullmatch(r'[A-Za-z0-9_-]+', phase)):
            raise RuntimeError("one new explicit exposure per changed action state")
        if self.seen:
            rows = p.robot_rows
            q = state.qpos[rows]
            if np.linalg.norm(q[:7]-self.initial[:7]) < .0001 and np.max(abs(q[7:]-self.initial[7:])) < .025:
                raise RuntimeError("stationary exposure barred")
        self.initial = state.qpos[p.robot_rows].copy()
        self.last_action = p.actions
        self.seen.add(phase)
        pair = p.exposure
        out = self.dir / phase
        out.mkdir()
        start = monotonic()
        if self.cam is None:
            self.cam = Camera(mj, p.m, camera.RGBDCamera, camera_config(), PIN, p.device.episode, p.palms)
        (rgb, depth, meta), aligned = self.cam.capture(pair)
        rendered = monotonic()
        Image.fromarray(rgb).save(out/'rgb.png', compress_level=2)
        np.savez_compressed(out/'depth.npz', z=depth)
        write(out/'camera.json', meta)
        before = monotonic()
        service = request(out, keys)
        received = monotonic()
        from .wapr import MeasuredFrame
        frame = MeasuredFrame(out, p.device.episode)
        estimates, details = detect(frame, aligned)
        if 'chair' in keys:
            from .surfaces import vertical_crown
            vertical_crown(frame,depth,meta,estimates,details)
        if 'pot' in keys:
            from .surfaces import extend_handles
            extend_handles(frame,depth,meta,estimates,details)
        if 'appliance' in keys and range_patch is None:
            from .surfaces import full_panel, return_wall
            full_panel(frame,depth,meta,estimates,details)
            if 'appliance' in estimates:
                panel=details['appliance']
                width=panel.get('extent_prior_m',panel.get('width'))
                self.leaf_span=None if not width else .5*float(width)
                self.neighbour=None if not width else return_wall(
                    depth,meta,estimates['appliance'],float(width)*.5)
                panel['alongside']=self.neighbour
        adjacent=None
        for key in ('pot','cup','apple'):
            if key in estimates:
                from .worktop import edge
                deck=edge(depth,meta,p.records()['base'][:3,3],near_z=estimates[key][2,3])
                point=estimates[key][:3,3]
                if deck and -.008<(point[:2]-deck['front'][:2])@deck['forward']<.385:
                    self.deck=deck
                    adjacent=deck
                    details[key]['visible_support']=deck
                break
        from .scan_clearance import surface_observation
        self.scan_planes=surface_observation(depth,meta,p.records()['base'][:3,3],
                                              p.device.episode.readout,adjacent)
        intr = np.array(meta["K"])
        with np.load(out/'masks.npz',allow_pickle=False) as labels:
            from .approach_view import measured_samples
            self.depth_samples=measured_samples(labels,depth,meta,p.device.episode.readout)
            self.rays = {}
            for key in labels.files:
                mask = np.flatnonzero(labels[key].any(0))
                if not len(mask): continue
                u = (mask[0]+mask[-1])*.5
                self.rays[key]=float(np.arctan2(intr[0,2]-u,intr[0,0]))
            if 'apple' in estimates and 'apple' in labels:
                # A circular cap can resemble fruit at the edge. Verify
                # angular coverage against the CAD diameter in this image.
                item=details['apple']
                w2c=np.linalg.inv(meta['world_T_camera'])
                centre=(w2c@estimates['apple'])[:3,3]
                extent=max(item['radii'])
                expected=np.pi*intr[0,0]*intr[1,1]*(extent/max(centre[2],.10))**2
                item['mask_ratio']=float(labels['apple'].sum()/expected)
                if item['mask_ratio']<.31:
                    item['error']='partial or undersized silhouette'
                    estimates.pop('apple')
            for item in {k.split('_')[0] for k in self.rays}:
                cluster=[v for k,v in self.rays.items() if k.split('_')[0]==item]
                self.rays[item]=.5*(min(cluster)+max(cluster))
        if range_patch is not None:
            from doorway import interval
            from .panel_observer import observe_face
            self.panel_reading=observe_face(depth,meta,getattr(p.ik,'sweep',None))
            details['articulated_face']=self.panel_reading
            target, details['inside'] = interval(depth, meta, range_patch)
            if target is not None:
                estimates['inside'] = target
        values = {k:p.device.episode.readout(v) for k,v in estimates.items() if v is not None}
        refs = {s:details[s]['encoder'].copy() for s in aligned if s in values}
        hashes = {n:sha(out/n) for n in ('camera.json', 'rgb.png', 'depth.npz',
                                        'sam3.json', 'wapr.json', 'masks.npz')}
        # The hashed depth already preserves the evidence. Do not copy
        # thousands of per-cell point coordinates into every receipt.
        plane_summary=[dict(front=x['front'],forward=x['forward'],width_m=x['width_m'],
                            depth_m=x['depth_m'],sample_count=len(x['samples_xy_m']))
                       for x in self.scan_planes]
        row = dict(phase=phase, **pair.times(), time_s=meta['time_s'], keys=keys, hashes=hashes,
                   details=details, measurement=deepcopy(values), scan_planes=plane_summary,
                   service=service, **inference_receipt(out),
                   render_s=rendered-start, pack_s=before-rendered, request_s=received-before,
                   post_s=monotonic()-received, elapsed_s=monotonic()-start)
        self.log.append(row)
        write(out/'sensor.json', row)
        return values, refs, hashes['rgb.png']

    def close(self):
        if self.cam is not None:
            self.cam.close()
            self.cam = None


def plant_class(parent, task, episode, log):
    import mujoco as mj
    from physical import init

    class Live(parent):
        view = None
        _measured = False
        _fk_view = None
        _support_target = None
        walker = None

        @property
        def ik(self):
            # The finger brace and the IK planner can both write the
            # reusable Jacobian arrays while a solve is in flight.
            if self.view is not None and get_ident() != self.caller:
                return self._servo_ik
            return self._ik

        @ik.setter
        def ik(self, value):
            self._ik = value

        @contextmanager
        def measured_positions(self, enabled=True):
            before, self._measured = self._measured, enabled
            try:
                yield
            finally:
                self._measured = before

        @property
        def d(self):
            if self.view is not None and get_ident() == self.caller:
                return self.view
            if self._measured and get_ident() == self.caller:
                # Position-only readers (the live ankle anchor and the
                # tracking Jacobian) may not bypass the odometry delay.
                # Never overwrite the root in the plant or its contact data.
                if self._fk_view is None:
                    self._fk_view = mj.MjData(self.m)
                    self._fk_view.time = -1.
                fk = self._fk_view
                if fk.time != self._data.time:
                    fk.qpos[:] = self.robot_reference()
                    fk.time = self._data.time
                    mj.mj_kinematics(self.m, fk)
                    mj.mj_comPos(self.m, fk)
                return fk
            return self._data

        @d.setter
        def d(self, value):
            self._data = value

        def create_scene(self, cfg, options):
            m = super().create_scene(cfg, options)
            if abs(m.opt.timestep-.0025) > 1.e-12:
                raise RuntimeError("unknown actuator clock")
            materialize(mj, m, cfg, init, episode, task, log)
            return m

        def warmup(self):
            self.caller = get_ident()
            self._quality = Audit(self, bilateral=task=='chair2m',limit=OPERATIONAL_LIMIT_DEG)
            self.controls=Tap(self._quality,self)
            self._servo_ik = copy(self._ik)
            self._servo_ik.jp = self._ik.jp.copy()
            self._servo_ik.jr = self._ik.jr.copy()
            self._servo_ik.scratch = mj.MjData(self.m)
            self.device = Device(episode, self.ik.rq, self.d)
            self.actions = self.views = 0
            self.slow = LiveClock(self.continue_control, lambda: ns(self._data))
            log['compute'] = self.slow.log
            super().warmup()
            # Identify a sole's local support points once while both feet
            # are planted. For a later swing, this encodes shoe geometry
            # only. It never asserts actual ground contact.
            import support
            self.planted_soles = support.support(self)
            log['support_planner']=self.events
            from .stance_feedback import StandFeedback
            self.standing=StandFeedback(self)
            self.hold_ticks={'tracked':0,'contact_fallback':0}

        def tick(self, name, q, fingers=None, feed=None, track=None, *, support_hold=False):
            if self._quality.monitor.stop is not None:
                from .tilt import TiltStop
                raise TiltStop(self._quality.monitor.stop['reason'])
            if self.view is not None and get_ident() == self.caller:
                raise RuntimeError("computation attempted a concurrent physics write")
            if track is not None and 'metatron' in track[0]:
                from .locomotion import motor_tick
                path,i=track
                if feed is not None or support_hold:
                    raise RuntimeError('two simultaneous walking references')
                shift=path['rows'][i,self.ik.rq:self.ik.rq+2]-path['base_xy'][i]
                return motor_tick(self,name,path['metatron'],i,shift=shift,fingers=fingers)
            with self.measured_positions(False):
                try:
                    if not support_hold:
                        self._support_target=None
                    elif self._support_target is not None:
                        from .stance_feedback import loaded_soles
                        soles=loaded_soles(self)
                        if soles is not None and getattr(self,'servo',None) is None:
                            self._support_target['soles']=soles
                            track=(self._support_target,0)
                            self.hold_ticks['tracked']+=1
                        else:
                            self.hold_ticks['contact_fallback']+=1
                    self.controls.name=name
                    from .metatron_runtime import MotorPacket
                    if hasattr(self,'standing') and not isinstance(self.eff,MotorPacket):
                        adjustment=self.standing.joint_moment(self,q,track)
                        if adjustment is not None:
                            feed=adjustment if feed is None else feed+adjustment
                    super().tick(name, q, fingers, feed, track)
                    self.controls.flush_tick()
                except ValueError as problem:
                    if str(problem)!='missing_step_support':
                        raise
                    # Let the parent archive the failed continuous prefix.
                    raise RuntimeError('missing_step_support') from problem
            self.device.push(self._data)
            if get_ident() == self.caller and name != 'initialize':
                self.actions += 1

        def records(self):
            if self.view is not None and get_ident() == self.caller:
                return deepcopy(self.snapshot)
            with self.measured_positions(False):
                return self.device.records(super().records())

        def robot_reference(self):
            if self.view is not None and get_ident() == self.caller:
                return self.snapshot_q.copy()
            with self.measured_positions(False):
                q = super().robot_reference()
            pose = self.device.odom()
            i = self.ik.rq
            from scipy.spatial.transform import Rotation
            q[i:i+3] = pose[:3, 3]
            q[i+3:i+7] = np.roll(Rotation.from_matrix(pose[:3, :3]).as_quat(), 1)
            return q

        def continue_control(self):
            # At a service boundary this parent has consumed the preceding
            # synchronous path. The original servo, fingers, contact and
            # scorer must all stay active, including on a failed request.
            self.tick('compute/'+self.operation, self.qref, support_hold=True)

        def retain_support(self, track, index):
            from .stance_feedback import terminal_support
            self._support_target=terminal_support(track,index)

        def compute(self, name, fn):
            if self.view is not None:
                raise RuntimeError("recursive planning or observation")
            self.snapshot, self.snapshot_q = self.records(), self.robot_reference()
            if name == "observe":
                self.exposure = self.device.pair(mj, self.m, self.views)
                self.views += 1
            self.operation = name
            self.view = copy(self._data)
            try:
                return self.slow.during(name, fn)
            finally:
                self.view = None
                self.exposure = None

        def report_feedback(self):
            return dict(time_s=self.d.time, odometry_s=self.records()['odometry_time_s'])

    return Live


def task_class(parent, log):
    class Metered(parent):
        def __init__(self,*args,**kwargs):
            super().__init__(*args,**kwargs)
            from coordinated import ForearmDistance
            self.p.ik.arm_clearance=ForearmDistance(self.p.ik,.012,3.1)

        def path(self,goals,seconds,pelvis):
            if getattr(self,'free_after_placement',False):
                from coordinated import coordinated_path
                return coordinated_path(self,goals,seconds,pelvis)
            base=super().path(goals,seconds,pelvis)
            if getattr(self,'loaded_crossing',False):
                from .tool_clearance import clear_crossing
                return clear_crossing(self,base,super().path,goals,seconds,pelvis)
            if getattr(self,'single_approach',None) is not None:
                from .reach_policy import select
                return select(self,goals,seconds,pelvis,base,self.single_approach)
            return base

        def solve_body(self,goals,pelvis=None,seed=None,steps=44,tracking=False,nominal=None,center=None):
            if getattr(self,'raised_arc',None) is not None:
                from .tool_clearance import higher_point
                side,start,end,rise=self.raised_arc
                goals=dict(goals)
                goals[side]=higher_point(goals[side],start,end,rise)
            result=super().solve_body(goals,pelvis,seed,steps,tracking,nominal,center)
            if getattr(self,'edge_ik',None) is None:
                return result
            from .clearance import refine
            return refine(self,result,goals,pelvis,steps,nominal,center)

        def move(self,name,seconds,targets=None,*args,**kwargs):
            if name=='aperture' and getattr(self,'release_corridor',None):
                # The idle wrist no longer holds the door and should not
                # force the shoulders through a second world constraint.
                arm=self.release_corridor[0]
                other='right' if arm=='left' else 'left'
                start=22 if other=='right' else 15
                ids=self.p.ik.q[start:start+7]
                self.passive=(other,self.p.robot_reference()[ids].copy())
                self.events.append(dict(type='folded_posture',side=other))
            if name=='lower_fruit' and getattr(self,'release_corridor',None):
                # Use the measured wrist residual to choose a gentle
                # descent when entering a deep or low opening.
                arm=self.release_corridor[0]
                lag=self.targets[arm][:3,3]-self.p.records()['palms'][arm][:3,3]
                if np.linalg.norm(lag)>.036:
                    super().move('entry_hold',.20)
                    seconds=max(seconds,1.10)
            if name=='open_hand' and hasattr(self,'carrier') and kwargs.get('fingers'):
                from .compliance import release_tool
                return release_tool(self,super().move,kwargs['fingers'],seconds)
            if name=='release_fruit' and targets and getattr(self,'release_corridor',None):
                from .compliance import align_support
                arm=self.release_corridor[0]
                # Let the delayed estimate reach the end of descent. Keep
                # supporting the load through a short change in stance.
                target=targets[arm]
                super().move('seat_hold',.18)
                from .closed_loop import approach_support
                adjusted=align_support(self,super().move,arm,target)
                approach_support(self,super().move,arm,adjusted,np.array([0.,0.,1.]))
                # Regenerating the same IK during opening can shift the
                # shoulder beneath the load. Preserve the reached reference.
                targets=None
            if name=='firm' and args and args[0]:
                from .grip_margin import reserve
                # In the existing grip phase, before moving the load.
                drives=self.call('preview_clearance',lambda:reserve(self,args[0]))
                args=(drives,*args[1:])
            if name=='replace' and targets and getattr(self.p,'servo',None) is not None:
                # Do not drive a tool down at transport speed. Transfer its
                # weight before opening the fingers of the supporting hand.
                from .feedback import tool_return
                targets=tool_return(self,targets)
                seconds=max(seconds,1.1)
            if name=='lift_to_push' and targets:
                from movement import offset
                # Pass on the robot side of the free edge before moving
                # around it. Crossing diagonally can catch the fingertips
                # behind the edge and pull the door open on withdrawal.
                arm=next(iter(targets))
                target=targets[arm]
                width=abs((self.panel-self.hinge)@self.Y)
                along=float((target[:3,3]-self.panel)@self.F)
                extra=np.clip(width+.136+along,.0,.16)
                if extra>.022:
                    lateral=.038-min(.038,1.8*getattr(self,'edge_retreat',0.))
                    via=offset(target,-extra*self.F+lateral*self.Y)
                    super().move('round_edge',1.10,{arm:via},*args,**kwargs)
                    seconds=.91
            if name=='separate' and targets and getattr(self,'release_corridor',None):
                from movement import offset
                arm,lateral=self.release_corridor
                pose=self.p.records()['palms'][arm]
                # Constrain escape to the gap available beside the open
                # fingers. No lateral sweep until the payload is clear.
                direction=-pose[:3,0]
                # Preserve clearance until all the open fingers pass the
                # released object. Compute any missing lateral width from
                # measured wrist tracking, never from the shelf scorer.
                gap=float((pose[:3,3]-self.targets[arm][:3,3])@lateral)
                sign=np.sign(direction@lateral)
                width=.014+np.clip(.022-sign*gap,0.,.010)
                side=width*(direction@lateral)
                correction=lateral*side+np.r_[0.,0.,max(.009,direction[2]*.032)]
                self.departure_extra=correction.copy()
                targets=dict(targets)
                targets[arm]=offset(targets[arm],correction)
                self.events.append(dict(type="separation",offset_m=correction,side=arm,observed_gap=gap))
            if name=='exit' and targets and getattr(self,'release_corridor',None):
                from movement import offset
                arm,lateral=self.release_corridor
                if hasattr(self,'departure_extra') and arm in targets:
                    targets=dict(targets)
                    targets[arm]=offset(targets[arm],self.departure_extra)
            if name=='off_panel' and targets:
                # Unload along the normal before moving sideways. Avoid
                # pulling the wrist too close to the body at full flexion.
                from movement import offset
                targets={arm:offset(self.targets[arm],-.072*self.F)
                         for arm in targets}
            if name=='ready' and targets and len(targets)==2 and hasattr(self,'objects'):
                from .feedback import pass_near_edge, raised_staging
                goals=pass_near_edge(self,targets)
                if goals:
                    super().move("stow_before_raise",.68,goals)
                from .precontact import overhead
                raised=raised_staging(self,targets)
                targets=self.call('preview_clearance',lambda:overhead(self,raised))
                from .approach_view import stage_empty
                targets,back=self.call('preview_clearance',lambda:stage_empty(self,targets))
                if back is not None:super().move('clear_protrusion',.77,back)
            if name=='out_of_sweep' and targets and hasattr(self,'obs'):
                from .feedback import carry_clearance
                targets=carry_clearance(self,targets)
            if name=='ready' and targets and len(targets)==1 and not getattr(self,'passive',None):
                from .reach_policy import elbow_entry
                side,aim=next(iter(targets.items()))
                lead=elbow_entry(self.p.records(),side,aim)
                if lead is not None:
                    super().move("elbow_entry",.86,{side:lead},*args,**kwargs)
                    seconds=max(.80,.78*seconds)
            if (name in ('ready','pregrasp') and targets and len(targets)==1
                    and not getattr(self,'passive',None) and not getattr(self.p,'servo',None)):
                self.single_approach=next(iter(targets))
            guard=getattr(self,'guard_lip',False) and name in ('aperture','past_seal','carry_to_mouth')
            if guard:
                side='right' if name=='carry_to_mouth' else 'left'
                start_palm=self.p.records()['palms'][side].copy()
            self.loaded_crossing=(hasattr(self,'carrier') and name.startswith(('serve_', 'return_')))
            try:
                result=super().move(name,seconds,targets,*args,**kwargs)
            finally:
                self.single_approach=None
                self.loaded_crossing=False
            from .appliances import record_pull
            record_pull(self,name,targets)
            if guard:
                from movement import End
                from .appliances import entry_motion
                progress=entry_motion(start_palm,targets[side],self.p.records()['palms'][side])
                self.events.append(dict(type='lip_tracking',stage=name,**progress))
                if progress['blocked']:
                    raise End('blocked at threshold')
            return result

        def call(self, name, fn, **kw):
            if name in ('move_base','move_hand','wait','push_object'):
                return super().call(name, fn, **kw)
            if name not in ('observe','build_move_reference','plan_waist','plan_wrist_path',
                            'plan_support','prepare_grasp','edit_grasp','preview_clearance'):
                raise RuntimeError("unclassified simulation operation " + name)
            try:
                return super().call(name, lambda:self.p.compute(name, fn), **kw)
            finally:
                if self.p.slow.log:
                    call = self.p.slow.log[-1]
                    log['handoffs'].append(dict(name=name, **self.p.report_feedback(),
                                                compute_wall_s=call.wall_ns*1e-9,
                                                start_ns=call.start_ns, ready_ns=call.result_ns))
    return Metered


def run(stage, host, task, episode, report, group, shared=None, *, sealed=None):
    if 'chairplant' in sys.modules or 'physical' in sys.modules:
        raise RuntimeError("fresh one-pass process required")
    v, chair = stage/host.V, stage/host.CHAIR
    plan = host.load(v/'freeze'/f'{group}-{task}-plan.json')
    opts = dict(plan['settings'], seed=episode.seed)
    sys.path[1:1] = [str(v/'oven'), str(v/'kitchen'), str(chair/'src')]
    import chair2m, chairplant, support, transport, gait
    from .coordinated_ik import fixed
    import coordinated, movement, reach
    # Every parent is imported once in its own worker. Bind the very same
    # solver before importing any of the single- or paired-arm programs.
    reach.fixed=movement.fixed=gait.fixed=coordinated.fixed=fixed
    from .time_scaling import move
    movement.Run.move=move
    if sealed is not None:
        from .gpu0_bridge import bind_camera
        bind_camera(sealed.base, False)
    tag_prefix = ''
    if shared is not None:
        import signals_rgbd, exposure
        signals_rgbd.W = exposure.W = shared
        signals_rgbd.D = shared/'cache'
        tag_prefix = stage.parent.name+'/'
        report['frames'] = str(shared/'frames'/stage.parent.name)
    report.update(policy=plan['code'], handoffs=[], locomotion=[])
    nav = Navigation(episode, report['locomotion'])
    from .approach import relocate,measured_step
    transport.relocate = relocate
    support.approach = measured_step
    bind_transfers(transport, support, nav)
    bind_continuous(gait, nav)
    if task == 'chair2m':
        import trial
        from .active_view import confirm_progress
        trial.confirm_position=confirm_progress
        import kitchen_plant  # bind waist planning to the parent Robot class
        module = chairplant
        cfg, meta = chair2m.bindings() if sealed is None else sealed.bindings(chair2m)
        plant, program = 'Robot', 'Experiment'
        args = (deepcopy(cfg), opts, True)
    elif task == 'putin_oven2':
        import oven_plant as module
        cfg, meta, schedule = module.bindings() if sealed is None else sealed.bindings(module)
        plant, program = 'OvenRobot', 'OvenControl'
        args = (deepcopy(cfg), opts, schedule, True)
    else:
        import kitchen_plant as module
        rt, cfg, rule, doc, schedule, meta = module.bindings(task) if sealed is None else sealed.bindings(module)
        plant, program = 'KitchenRobot', 'Kitchen'
        args = (rt, deepcopy(cfg), rule, doc, opts, schedule, True)
    from .feedback import install
    install(module,task)
    chairplant.Drives = Direct
    module.Sensor = lambda _, seed, tag: Exposure(instances[0], tag_prefix + tag)
    instances = []
    implementation = plant_class(getattr(module, plant), task, episode, report)

    def construct(*args):
        p = implementation(*args)
        from .metatron_runtime import Walker
        from .metatron_walk import VERSION,GRAPH
        p.walker=Walker(p.m,p.eff,None if sealed is None else sealed.base)
        report['walking_controller']=dict(version=VERSION,graph=GRAPH)
        instances.append(p)
        return p

    setattr(module, plant, construct)
    setattr(module, program, task_class(getattr(module, program), report))
    name = "v2_" + task + "_" + str(episode.seed)
    out = (stage/host.program(task))/'receipts'/name
    out.mkdir()
    host.require(plan['task']==task and plan['group']==group, "invalid parent program")
    module.write(out/'manifest.json', dict(name=name, mode='simulation-v2', options=opts, meta=meta))
    report['receipt'] = str(out.relative_to(stage))
    report['simulation_started'] = True
    if task=='chair2m':
        from .chair_program import run as chair_program
        chair_program(out,*args)
    else:
        module.run(out, *args)
    result = host.load(out/'report.json')
    report['quality']=instances[0]._quality.finish(out,result['physical_complete'])
    report['support_correction']=dict(peak_nm=instances[0].standing.peak,frames=instances[0].standing.count,
                                      view_hold_ticks=instances[0].hold_ticks)
    report.update(physical_complete=result['physical_complete'], stopped=result['ended'],
                  timed_accepted=result['timed_accepted'], sim_s=result['physical_s'],
                  execution_s=result['execution_s'])
    report['accepted']=bool(report['quality']['accepted'])
    return report['accepted']

