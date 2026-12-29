"""Exercise the real guarded v2 Python run path with strictly in-memory observations."""
import json
import math
import tempfile
import unittest
from pathlib import Path

from jsonschema import Draft202012Validator
from rsi_code.executor import RpentExecutor
from rsi_code.experiment_access import guard_executor
from rsi_code.runner import Runner
from rsi_code.store import Store

import onecode
from test_chair_push import Toolkit
from test_putin_oven2 import OvenFixture


ARCHIVE = {
    'chair_push': ('compact-push-20261224/jobs/push-r08-13314', 22),
    'putin_oven2': ('onecode-a4-putin-oven2/jobs/oven2-25w', 166),
}


def records(name):
    path, length = ARCHIVE[name]
    rows = json.loads((onecode.DATA / path / 'receipt/tools.json').read_text())
    assert len(rows) == length
    return rows


def validators(api):
    return {k: Draft202012Validator(v['parameters']) for k, v in api.items()}


class Offline:
    forward_only = True

    def __init__(self, program, api, fixture):
        self.scenario = dict(id=program.document['task_id'], episode_id='fixture', split='offline')
        self.identity = program.dependencies
        self.fixture, self.tools = fixture, api
        self.validation = validators(api)
        self.calls = []

    def api(self):
        return self.tools

    def observe(self):
        obs = self.fixture.observe()
        obs['time_s'] = float(10 + len(self.calls))  # Simulated service clock advances each receipt.
        if not self.calls:
            obs['vision'] = dict(status='not_captured')
        return obs

    def snapshot(self):
        return dict(kind='live_boundary', restorable=False, episode='fixture', calls=len(self.calls))

    def quiesce(self):
        pass

    def task_success(self):
        return self.observe()['task']['success']

    def call(self, name, **kwargs):
        self.validation[name].validate(kwargs)
        self.calls.append(name)
        if len(self.calls) == 1 and isinstance(self.fixture, Toolkit):
            assert name == 'observe' and kwargs == {'mode': 'capture'}
            r = dict(status='completed', completed=True, physical_state_changed=False)
        else:
            r = self.fixture.call(name, **kwargs)
        r.setdefault('physics_advanced', True)
        r['observation'] = self.observe()
        return r


class ContractTests(unittest.TestCase):
    def test_recorded_chair_registration_and_grasp(self):
        # Recorded observations can test individual decisions. Never feed
        # the next historic result to a different request.
        rows = records('chair_push')
        program, api = onecode.build('chair_push')
        code = program.document['stages'][1]['cells'][0]['code']
        validate = validators(api)
        for start, end, expected in ((0, 0, 'change_stance'), (6, 7, 'change_stance'),
                                     (16, 18, 'push_bimanual')):
            with self.subTest(first=start):
                index = start
                stopped = []

                class Prefix:
                    def observe(self):
                        return rows[index]['output']['observation']

                    def call(self, name, **args):
                        nonlocal index
                        validate[name].validate(args)
                        if index == end:
                            stopped.append(name)
                            return dict(status='control_stop', completed=False, error='test_boundary')
                        index += 1
                        row = rows[index]
                        if (name, args) != (row['skill'], row['args']):
                            raise AssertionError('Historical prefix diverged')
                        return row['output']

                robot = Prefix()
                ctx = {'initial_rgb': robot.observe()['vision']}
                exec(code, dict(robo=robot, ctx=ctx, obs=robot.observe(), math=math))
                self.assertEqual(index, end)
                self.assertEqual(stopped, [expected], ctx['outcome'])
                self.assertEqual(ctx['outcome']['status'], 'locked')

    def test_public_arguments_from_recorded_runs(self):
        for name in ARCHIVE:
            with self.subTest(name=name):
                _, api = onecode.build(name)
                check = validators(api)
                for row in records(name):
                    check[row['skill']].validate(row['args'])

    def exercise(self, name, fixture, passed):
        program, api = onecode.build(name)
        backend = Offline(program, api, fixture)
        with tempfile.TemporaryDirectory() as path:
            root = Path(path)
            runtime = guard_executor(RpentExecutor(root / 'cells'))
            runner = Runner(backend, runtime, Store(root / 'evidence'))
            report = runner.run(program, mode='frozen')
        failure = report.get('failure', {})
        self.assertEqual(report['status'], 'passed' if passed else 'failed',
                         (backend.calls, failure.get('kind'), str(failure.get('details'))[:1100]))
        self.assertEqual(backend.calls[0], 'observe')
        if not passed:
            self.assertEqual(failure['kind'], 'cell_postcondition', str(failure)[:600])
        return backend.calls

    def test_r08_v2_program(self):
        for accepted in (True, False):
            chair = Toolkit()
            chair.accepted = accepted
            calls = self.exercise('chair_push', chair, accepted)
            self.assertEqual(calls.count('observe'), 2)
            self.assertEqual(calls[-2:], ['release_bimanual', 'hold'])

    def test_oven_v2_program(self):
        for fault in (None, 'bearing', 'search', 'first_empty', 'stalled', 'judge_failed'):
            with self.subTest(fault=fault):
                calls = self.exercise('putin_oven2', OvenFixture(fault),
                                      fault not in ('stalled', 'judge_failed'))
                if fault == 'stalled':
                    self.assertEqual(calls[-1], 'move_bimanual')
                if fault is None:
                    self.assertEqual(calls[-1], 'hold')


if __name__ == '__main__':
    unittest.main()
