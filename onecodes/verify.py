"""Check original OneCode digests and acceptance evidence. Does not execute a task."""
import hashlib
import json
import sys
from pathlib import Path

BASE = Path(__file__).resolve().parent


def check(ok, label):
    if not ok:
        raise ValueError(label)


def read(path):
    return json.loads(path.read_bytes())


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def digest(obj):
    text = json.dumps(obj, sort_keys=True, ensure_ascii=False, separators=(',', ':'), allow_nan=False)
    return hashlib.sha256(text.encode()).hexdigest()


def local(name):
    path = BASE / name
    check(path.resolve() == path and path.is_relative_to(BASE) and not Path(name).is_absolute(),
          f'unexpected path {name}')
    return path


def checksums():
    seen = set()
    for line in (BASE / 'SHA256SUMS').read_text(encoding='utf-8').splitlines():
        expected, name = line.split('  ', 1)
        check(name not in seen and sha(local(name)) == expected, f'digest mismatch: {name}')
        seen.add(name)
    present = {p.relative_to(BASE).as_posix() for p in BASE.rglob('*') if p.is_file()
               and p.name != 'SHA256SUMS' and '.git' not in p.parts and '__pycache__' not in p.parts}
    check(seen == present, f'unexpected or missing files: {sorted(seen ^ present)}')
    return len(seen)


def check_run(directory, doc, run, release):
    name = run['id']
    folder = directory / 'evidence' / name
    record = read(folder / 'run.json')
    runner = record['runner']
    closed = read(folder / 'closed.json')
    result = read(folder / 'result.json')
    runtime = read(folder / 'bound-program.json')
    check(record['run'] == name and record['seed'] == run['seed'] == result['seed'], name + ' identity')
    check(record['task_id'] == result['task'] == doc['task_id'], name + ' task')
    check(record['receipt_sha256'] == run['receipt_sha256'] == sha(folder / 'closed.json')
          and closed['files']['result.json'] == sha(folder / 'result.json')
          and len(closed['files']) == record['verified_receipt_files'], name + ' receipt')
    check(record['program_sha256'] == digest(doc) and
          digest(runtime) == runner['program_version'] == run['runtime_program_sha256'], name + ' version')
    if runtime != doc:
        check(runtime['dependencies']['controller'] == record['runtime_sha256'], name + ' host binding')
        runtime['dependencies']['controller'] = doc['dependencies']['controller']
    check(runtime == doc, name + ' unexpected runtime difference')
    check(runner['status'] == 'passed' and runner['accepted'] is run['accepted'] is result['accepted'] is True
          and runner['worker_exit_code'] == 0 and runner['reconciliation']['status'] == 'RECONCILED'
          and not runner['reconciliation']['issues'] and runner['classification'] == 'development_only',
          name + ' execution or independent result')
    check(runner['timed_accepted'] is run['timed_accepted'] is result['timed_accepted'] is None,
          name + ' time scope')
    ctrl = record['control']
    check(ctrl['graph'] == release['graph'] and ctrl['owner'] == 'Metatron' and ctrl['body_dofs'] == 29
          and ctrl['fingers'] == 'Revo2' and ctrl['pd'] == 'graph_native' and ctrl['ik'] == 'preview_only'
          and ctrl['arm_servo'] is False and ctrl['auxiliary_torque'] is False, name + ' control')
    check(result['simulation_only'] and not result['robot_output'] and not result['restores']
          and result['unassisted'] and result['tilt']['within_limit'] and not result['stopped'], name + ' physics')
    if directory.parent.name == 'programs':
        check(record['natural_start'] == 'natural-inward/2' and
              record['feedback_policy'] == 'kinematic-feedback/1' and record['foot_force_feedback'] is False,
              name + ' primary scope')
    if doc['task_id'] == 'd01_right_lift':
        audit = read(folder / 'review.json')
        ident = read(folder / 'identity.json')
        gates = audit['measured']['gates']
        check(ident['program'] == digest(doc) and ident['receipt'] == audit['sealed'] == sha(folder / 'closed.json')
              and ident['method_verified'] and audit['runner_accepted'] and audit['stage_accepted']
              and audit['synchronized'] and len(gates) == 10 and all(gates.values())
              and result['metrics']['lifted'] and result['metrics']['independent_hold']
              and result['method_success'][doc['required_method']], name + ' lift stage')
    else:
        check(result['gates'] and all(result['gates'].values()), name + ' chair gates')
    return len(closed['files'])


def verify():
    n = checksums()
    index = read(BASE / 'index.json')
    programs, runs = set(), set()
    count = 0
    for p in index['programs']:
        directory = local(p['folder'])
        check(read(directory / 'manifest.json') == p, p['folder'] + ' manifest')
        doc, tools = read(directory / 'onecode.json'), read(directory / 'tools.json')
        pid = digest(doc)
        check(pid not in programs and pid == p['program_sha256'] == p['program_version'], 'program version')
        programs.add(pid)
        check(sha(directory / 'onecode.json') == p['program_file_sha256'] and
              sha(directory / 'tools.json') == p['tool_file_sha256'], p['folder'] + ' source bytes')
        check(doc['schema_version'] == 2 and doc['task_id'] == p['task_id'] == doc['dependencies']['task']
              and doc['dependencies'] == p['dependencies'] and len(tools) == p['tool_count']
              and digest(tools) == p['tool_contract'] == doc['dependencies']['tool_contract'],
              p['folder'] + ' tool contract')
        check(len(doc['stages']) == 2 and p['runs'], p['folder'] + ' stages or trials')
        for stage, path in zip(doc['stages'], p['source_files']):
            code = local(p['folder'] + '/' + path).read_bytes()
            check(len(stage['cells']) == 1 and stage['cells'][0]['code'].encode() == code, path + ' source')
            compile(code, path, 'exec', dont_inherit=True)
        for run in p['runs']:
            check(run['id'] not in runs, 'repeated run')
            runs.add(run['id'])
            count += check_run(directory, doc, run, index)
        print(f"OK  {p['folder']}  {pid[:12]}  {len(tools)} tools")
    check(len(programs) == index['program_count'] and len(runs) == index['run_count']
          and count == index['source_receipt_members_verified'], 'index totals')
    print(f'OK  {len(programs)} programs / {len(runs)} accepted trials / {n} packaged files checked.')
    print('Local evidence only. No tasks executed. Full source archives are not included.')


if __name__ == '__main__':
    try:
        verify()
    except (OSError, ValueError, KeyError, TypeError, SyntaxError) as exc:
        sys.exit(f'Verification failed: {exc}')
