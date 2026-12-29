"""Deterministic public Toolkit fixtures. No dynamics, controller or task judge."""
import copy
import json
import math
import unittest
from pathlib import Path

import numpy as np


SOURCE = Path(__file__).resolve().parents[1] / "programs" / "putin_oven2.py"
CELL = compile(SOURCE.read_text(), str(SOURCE), "exec")
FIT = dict(wrist_reach_fraction=.74, flags=[])
HINGE = np.array([.0235, .3825, 0.])


def rz(angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])


def pose(origin, rotation):
    t = np.eye(4)
    t[:3, :3] = rotation
    t[:3, 3] = origin
    return t.tolist()


class OvenFixture:
    def __init__(self, fault=None, yaw=.6):
        self.fault = fault
        self.calls = []
        self.motions = []
        self.r = rz(yaw)
        self.center = np.array([1.3, -.48, .97])
        self.arm = None
        self.allowed = None
        self.shifts = 0
        self.current = self.sample(0)

    def sample(self, index):
        fid = 'frame-' + str(index)
        angle = 1.42 if 3 <= index <= 7 else 0.
        if index == 4 and self.fault == 'rebound':
            angle = .14
        if index == 9 and self.fault == 'reopen':
            angle = .25
        rot = self.r @ rz(-angle)
        door = self.center + self.r @ HINGE - rot @ HINGE
        start = np.array([-.107, .06, -.12])
        pos = start.copy()
        if index == 1 and self.fault != 'dropped':
            pos[2] += .093
        if 2 <= index <= 4:
            pos += [-.135, -.195, .112]
        if index >= 5:
            pos = np.array([.128, .116, -.076])
        if index >= 6 and self.fault == 'stuck':
            pos[0] -= .055
        cup = self.center + self.r @ pos
        left = door - .09 * self.r[:, 0]
        right = cup - .085 * self.r[:, 0]
        if index >= 6:
            right += self.r @ [-.055, -.040, .006]
        if index >= 7:
            right += self.r @ [-.383, -.15, .083]
        grip = 1 <= index <= 5 and self.fault != 'empty_fingers'
        if index == 4 and self.fault == 'slip':
            right += self.r @ [.06, 0, 0]
        hands = {}
        for side, point, closed in [('left', left, index == 3), ('right', right, grip)]:
            hands[side] = dict(fk=pose(point, self.r), command_rad=[.4 if closed else .0]*6,
                               encoder_rad=[.33 if closed else .0]*6)
        robot = dict(hands=hands, base_T=pose(self.center + self.r @ [-.49, .0, -.19], self.r),
                     dq_rad_s=[.31 if self.fault == 'fast' else .04]*29)
        reg = {}
        for name, xyz, orientation, bounds in [
                ('door', door, rot, [[-.008, -.018, -.138], [.0465, .377, .14]]),
                ('cup', cup, self.r, [[-.036, -.036, -.052], [.036, .036, .054]])]:
            reg[name] = dict(object_id=name, instance_id=name, observation_id=fid, frame_id=fid,
                             frame_time_s=2. + index, depth_time_s=2. + index,
                             source='sam3_wapr_rgbd', calibration='current', pose_source='current',
                             cad=name, world_T_object=pose(xyz, orientation),
                             fit_score=.91, profile=dict(bounds=bounds))
        if self.fault == 'historical' and index == 1:
            reg['cup']['pose_source'] = 'historical'
        bar = dict(supported=self.fault != 'ambiguous', region='vertical_handle')
        instance = dict(object_id='door', component=bar)
        vision = dict(registered=reg, frame_id=fid, frame_time_s=2. + index,
                      source='sam3_wapr_rgbd', calibration='current', stale=False, status='captured',
                      targets=dict(door=dict(instances={'door': instance})))
        if self.fault in ('bearing', 'blind', 'search', 'fast', 'alias_again', 'short_turn') and (
                not self.shifts or self.fault == 'alias_again'):
            vision['registered'] = {}
            if self.fault == 'bearing':
                vision['navigation_only'] = dict(cup=dict(bearing_rad=.27))
            elif self.fault != 'blind':
                vision['targets']['door'] = dict(found=True, reason='ambiguous_alias')
        if self.shifts:
            vision['frame_id'] = fid + '-shift'
            vision['frame_time_s'] += 1.
            for item in reg.values():
                item.update(frame_id=vision['frame_id'], observation_id=vision['frame_id'],
                            frame_time_s=vision['frame_time_s'], depth_time_s=vision['frame_time_s'])
        return dict(robot=robot, vision=vision, time_s=vision['frame_time_s'],
                    task=dict(id='cam4_putin_oven2',success=False))

    def observe(self):
        return copy.deepcopy(self.current)

    def call(self, name, **kw):
        self.calls.append((name, copy.deepcopy(kw)))
        index = len(self.motions)
        v = self.current['vision']
        r = dict(status='completed', completed=True, physical_state_changed=False, physics_advanced=True)
        if name=='observe' and not self.calls[:-1]:
            return dict(r, observation_id=v['frame_id'], observation=self.observe())
        if 'observation_id' in kw:
            assert kw['observation_id'] == v['frame_id']
            item = v['registered'][kw['object_id']]
            binding = {k:item[k] for k in ('object_id', 'observation_id', 'frame_id', 'instance_id',
                                          'pose_source', 'frame_time_s', 'depth_time_s', 'source', 'calibration')}
            r.update(binding)
        if name == 'observe':
            assert v['stale'] and kw == {'mode':'capture'}
            self.current = self.sample(index - self.shifts)
            r.update(observation_id=self.current['vision']['frame_id'], observation=self.observe())
        elif name == 'change_stance':
            yaw = .27 if self.fault == 'bearing' else math.radians(18.)
            assert kw == dict(xy_m=[0.,0.], yaw_rad=yaw, held=[])
            self.shifts += 1
            r.update(actual_xy_m=kw['xy_m'], actual_yaw_rad=.002 if self.fault=='short_turn' else yaw, held=[],
                     physical_state_changed=True, vision_stale=True)
        elif name == 'register_support_surface':
            found = self.fault != 'shelf_missing' or index != 5
            r.update(found=found, patch=dict(normal_world=[0,0,1], offset_m=-.052,
                                             bounds_object_m=[[-.1]*3,[.1]*3]) if found else None)
        elif name == 'generate_grasps':
            candidate = dict(id='b74-'+kw['object_id'], side=kw['side'], feasible=True,
                             registration=binding, arm_fit=FIT, issues=[])
            found = not (self.fault == 'first_empty' and kw['grasp_type'] == 'power_wrap')
            r.update(found=found, candidates=[candidate] if found else [])
        elif name == 'preview_bimanual':
            assert not v['stale']
            rows = copy.deepcopy(kw['segments'])
            if kw['clearance_mode'] == 'approach':
                rows.insert(0, dict(seconds=.6, label='clear'))
            if kw['clearance_mode'] != 'direct':
                r['clear_segments'] = rows
            ok = self.fault != 'preview'
            a = dict(feasible=True, issues=[], arm_issues=[], max_tilt_deg=13. if ok else 21.,
                     com_margin_mm=55., capture_margin_mm=49., arm_fit=dict(left=FIT,right=FIT),
                     environment=dict(checked=True, stale=False, frame_id=v['frame_id'], hits=[]))
            envelope = dict(arm_clearance={side:dict(min_rad=.04) for side in ('left','right')})
            r.update(assessment=a, plan_envelope=[envelope]*len(rows))
            self.bindings = []
            for row in rows:
                link = {}
                if 'registration' in row:
                    link['rigid'] = row['registration']
                for side in ('left', 'right'):
                    target = row.get(side, {})
                    if 'candidate' in target:
                        link[side] = dict(candidate=target['candidate'])
                    if 'contact_object_id' in target:
                        link[side] = dict(object_id=target['contact_object_id'],
                                          observation_id=target['contact_observation_id'])
                self.bindings.append(link)
            r['registration_bindings'] = self.bindings
            self.allowed = copy.deepcopy(rows)
        elif name == 'move_bimanual':
            assert kw == {'segments': self.allowed}
            self.allowed = None
            self.motions.append(copy.deepcopy(kw['segments']))
            v['stale'] = True
            if self.fault == 'protection':
                return dict(status='attitude_protection', completed=False, error='predicted_angle_protection')
            if self.fault == 'unknown':
                return dict(status='declined', completed=True, physical_state_unknown=True)
            track = dict(available=True, stalled=self.fault=='stalled',
                         left=dict(mm=5., deg=4.), right=dict(mm=6., deg=5.))
            reads = {s:dict(finger_error_rad=[.04]*6, remaining_mm=[0.,0.,0.],
                            measured_delta_mm=[0.,0.,93.],
                            remaining_rotvec_rad=[0.,0.,0.]) for s in ('left','right')}
            if self.fault == 'wrist_error':
                reads['right']['remaining_mm'][0] = 104.
            r.update(execution_status='obstructed' if track['stalled'] else 'completed',
                     physical_state_changed=True, tracking=track, hand_readbacks=[reads]*len(kw['segments']),
                     registration_bindings=[] if self.fault == 'bad_binding' else self.bindings)
        elif name == 'rigid_hand_path':
            assert kw['hands']==['right'] and kw['use_measured']
            self.arm = copy.deepcopy(kw['via'])
            start = np.array(item['world_T_object'])[:3, 3]
            rows = []
            for goal in kw['via']:
                end = np.array(goal['origin_world_m'])
                rows.append(dict(seconds=goal['seconds'], registration=binding,
                                 right=dict(pivot_m=start.tolist(), delta_m=(end-start).tolist(),
                                            rotvec=[0.,0.,0.], use_measured=not rows)))
                start = end
            r['segments'] = rows
        elif name == 'palm_contact_pose':
            r.update(self_overlap=False,
                     pose=dict(xyz=kw['anchor_world'], xyzw=[0.,0.,0.,1.], joints_rad=kw['joints_rad']))
        elif name == 'hold':
            r.update(seconds=kw['seconds'])
            self.current['task']['success'] = index - self.shifts == 9 and self.fault not in ('judge_failed','reopen')
        else:
            raise AssertionError(name)
        return r

    def run(self):
        ctx = {}
        exec(CELL, dict(robo=self, ctx=ctx, obs=self.observe(), math=math, np=np))
        return ctx


class OvenTest(unittest.TestCase):
    def test_fast_retraction_settles_without_second_exposure(self):
        class Slowing(OvenFixture):
            def call(self, name, **args):
                r = super().call(name, **args)
                if name == 'move_bimanual' and not self.shifts:
                    self.current['robot']['dq_rad_s'][3] = .42
                if name == 'hold':
                    self.current['robot']['dq_rad_s'][3] = .08
                return r
        robot = Slowing('search')
        self.assertTrue(robot.run()['success'])
        self.assertEqual([t for t, args in robot.calls[:5]],
                         ['preview_bimanual', 'move_bimanual', 'hold', 'change_stance', 'observe'])

    def test_registered_cup_guides_new_stance_but_never_an_unregistered_grip(self):
        class Partial(OvenFixture):
            def call(self, name, **kw):
                if name != 'change_stance':
                    return super().call(name, **kw)
                self.calls.append((name, kw))
                if len([t for t, _ in self.calls if t == name]) == 1:
                    return dict(status='declined', declined=True, completed=True,
                                physical_state_changed=False,
                                reason='ValueError: stance sweep right hand vs depth',
                                outcome=dict(dispatch=self.dispatch))
                self.shifts += 1
                return dict(status='completed', completed=True, physics_advanced=True,
                            physical_state_changed=True, vision_stale=True, held=[],
                            actual_xy_m=kw['xy_m'], actual_yaw_rad=kw['yaw_rad'])
        for dispatch in ('none', 'partial'):
            robot = Partial()
            robot.dispatch = dispatch
            v = robot.current['vision']
            del v['registered']['door']
            v['registered']['cup']['world_T_object'] = pose(robot.center + robot.r @ [.46,.61,0.],robot.r)
            result = robot.run()
            self.assertEqual(result['success'], dispatch == 'none', result)
            steps = [kw for t, kw in robot.calls if t == 'change_stance']
            self.assertGreater(steps[0]['xy_m'][0], .2)
            self.assertGreater(steps[0]['xy_m'][1], .1)
            if dispatch == 'none':
                self.assertEqual(len(steps), 2)
                np.testing.assert_allclose(steps[1]['xy_m'], np.array(steps[0]['xy_m']) * .6)
                self.assertEqual([t for t, _ in robot.calls[2:5]], ['change_stance', 'change_stance', 'observe'])
            else:
                self.assertEqual(result['outcome']['status'], 'locked')
                self.assertEqual(len(robot.calls), 3)

    def test_after_stance_waits_are_bounded_and_do_not_expose(self):
        class Moving(OvenFixture):
            def call(self, name, **args):
                r = super().call(name, **args)
                if name == 'change_stance':
                    self.current['robot']['dq_rad_s'][0] = .6
                return r
        robot = Moving('search')
        result = robot.run()
        self.assertEqual(result['outcome']['reason'], 'unsettled_after_stance')
        self.assertEqual([t for t, args in robot.calls],
                         ['preview_bimanual', 'move_bimanual', 'change_stance', 'hold', 'hold'])

    def test_recover_only_from_known_rejection(self):
        class Refusing(OvenFixture):
            def call(self, name, **args):
                r = super().call(name, **args)
                if name == 'generate_grasps' and args['object_region'] == 'body':
                    return dict(status='declined', declined=True, completed=True,
                                reason='no_candidate', physical_state_changed=False, outcome=detail)
                return r
        for detail in (dict(dispatch='none'), dict(physical_state_unknown=True),
                       dict(dispatch='partial'), dict(stop_run=True), dict(physical_lock=True)):
            with self.subTest(detail=detail):
                robot = Refusing()
                result = robot.run()
                if detail == dict(dispatch='none'):
                    self.assertTrue(result['success'])
                    self.assertEqual(robot.calls[2][1]['object_region'], 'upper')
                else:
                    self.assertEqual(result['outcome']['status'], 'locked')
                    self.assertEqual(len(robot.calls), 2)

    def test_nominal_requested_seconds(self):
        # Sum only the chosen executable segments, never double-count preview.
        robot = OvenFixture()
        self.assertTrue(robot.run()['success'])
        seconds = sum(s['seconds'] for rows in robot.motions for s in rows)
        hold = sum(kw['seconds'] for tool, kw in robot.calls if tool == 'hold')
        self.assertAlmostEqual(seconds, 24.09)
        self.assertAlmostEqual(hold, 2.08)

    def test_recorded_unbound_first_view(self):
        # Real historical API prefix only. No replay of the archived walk:
        # the new request is a turn in place, so explicitly decline it here.
        path = (SOURCE.parents[3] / "data/validation/onecode-a4-putin-oven2/jobs"
                / "oven2-25w/receipt/tools.json")
        recorded = json.loads(path.read_bytes())[:3]
        parent = self
        class Recorded:
            index = 0

            def observe(self):
                return recorded[self.index]['output']['observation']

            def call(self, name, **kw):
                if self.index == 2:
                    parent.assertEqual(name, 'change_stance')
                    parent.assertEqual(kw['xy_m'], [0., 0.])
                    parent.assertEqual(kw['held'], [])
                    parent.assertGreater(kw['yaw_rad'], .12)
                    self.declined = True
                    return dict(status='declined', declined=True, completed=True,
                                physical_state_changed=False, reason='test_boundary')
                self.index += 1
                parent.assertEqual(name, recorded[self.index]['skill'])
                parent.assertEqual(kw, recorded[self.index]['args'])
                return recorded[self.index]['output']

        robot = Recorded()
        ctx = {}
        exec(CELL, dict(robo=robot, ctx=ctx, obs=robot.observe(), math=math, np=np))
        self.assertEqual(ctx['outcome']['reason'], 'test_boundary', ctx)
        self.assertTrue(robot.declined)
        self.assertFalse(ctx['success'])

    def test_geometry_and_approval(self):
        for yaw in (.6, -1.15):
            robot = OvenFixture('first_empty', yaw)
            result = robot.run()
            self.assertTrue(result['success'], result)
            self.assertEqual(result['outcome']['status'], 'verified')
            self.assertEqual(len(set(result['frames'])), 9)
            self.assertEqual(len(robot.motions), 9)
            self.assertEqual(robot.motions[0][0]['label'], 'clear')
            np.testing.assert_allclose(robot.motions[2][-1]['left']['pivot_m'],
                                       robot.center + robot.r @ HINGE)
            np.testing.assert_allclose(robot.arm[-1]['origin_world_m'],
                                       robot.center + robot.r @ [.128,.116,-.076])
            self.assertEqual(robot.calls[-1], ('hold', {'seconds':2.08}))
            self.assertEqual(sum(name=='generate_grasps' for name,kw in robot.calls),3)

    def test_bearing_is_only_for_view(self):
        for fault in ('bearing', 'search', 'alias_again'):
            robot = OvenFixture(fault)
            result = robot.run()
            self.assertEqual(result['success'], fault != 'alias_again', result)
            self.assertEqual([t for t,args in robot.calls[:4]],
                             ['preview_bimanual','move_bimanual','change_stance','observe'])
            self.assertEqual(robot.shifts, 1)
            if fault == 'alias_again':
                self.assertEqual(len(robot.calls), 4)

    def test_unsettled_or_small_motion_does_not_trigger_capture(self):
        for fault in ('fast', 'short_turn'):
            robot = OvenFixture(fault)
            result = robot.run()
            self.assertFalse(result['success'])
            self.assertEqual(robot.shifts, int(fault=='short_turn'))
            self.assertNotIn('observe', [t for t,args in robot.calls])

    def test_negative_cases(self):
        for fault,count in [('ambiguous',0), ('preview',0), ('stalled',1), ('dropped',1),
                            ('historical',1), ('empty_fingers',1), ('rebound',4), ('slip',4),
                            ('shelf_missing',5), ('stuck',6), ('reopen',9), ('judge_failed',9),
                            ('blind',0), ('wrist_error',1)]:
            with self.subTest(fault=fault):
                robot = OvenFixture(fault)
                result = robot.run()
                self.assertFalse(result['success'], result)
                self.assertEqual(result['outcome']['status'], 'blocked')
                self.assertEqual(len(robot.motions), count, result)

    def test_stop_or_unknown_ends_all_calls(self):
        for fault in ('protection','unknown','bad_binding'):
            robot = OvenFixture(fault)
            result = robot.run()
            self.assertEqual(result['outcome']['status'], 'locked')
            self.assertFalse(result['success'])
            self.assertEqual(robot.calls[-1][0],'move_bimanual')
            self.assertEqual(len(robot.motions),1)


if __name__ == '__main__':
    unittest.main()
