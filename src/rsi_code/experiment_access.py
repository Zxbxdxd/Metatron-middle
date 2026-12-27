"""Model-facing capabilities and restricted cell admission; private recovery stays host-owned."""
import ast
import json
import math
import re
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

from .contracts import digest
from .execution_budget import CircuitOpen
from .helpers import CellHelpers, NAMES as CELL_METHODS

POLICY = 'experiment-capabilities/1'
CAPABILITY_TOOLS = frozenset(('search_capabilities', 'declare_exploration', 'record_capability'))
TOOLS = frozenset(('describe_skill', 'list_checkpoints', 'restore_checkpoint', 'program_contract', 'observe_environment', 'record_context', 'submit_action', 'submit_stage',
    'submit_program', 'complete_plan', 'finish', 'read_evidence', 'query_object_memory',
    'read_grasp_candidate', 'read_observation_images', 'read_demonstration', 'align_demo_motion', 'check_navigation_clearance',
    'search_tools', 'read_tool', 'search_experience', 'record_lesson', 'record_resolution',
    'search_memory', 'read_memory', 'search_capabilities', 'declare_exploration',
    'record_capability', 'propose_tool'))
PRIVATE_KEYS = frozenset(('completion', 'source_files', 'dependencies', 'backend', 'native',
    'goal_contract', 'task_goal', 'physical_state', 'initial_state', 'qpos', 'qvel',
    'qacc', 'ctrl', 'model_xml', 'mjdata', 'native_data', 'checkpoint_groups',
    'evaluator', 'evaluation', 'goal_evaluator', 'checker_source', 'goal_parameters',
    'success_criteria', 'goal_thresholds', 'evaluator_config'))
PATH = re.compile(r'/(?:home|shared|tmp|usr|etc|proc|sys|dev|root|var)/[^\s\"\'<>;,)]*')


def public_view(value):
    if isinstance(value, dict):
        if value.get('native_data_required') or ('restorable' in value and any(
                k in value for k in ('state', 'groups', 'components', 'observation'))):
            return {'restorable': bool(value.get('restorable')), 'physical_state': 'private_to_recovery'}
        return {k: public_view(v) for k, v in value.items()
                if k not in PRIVATE_KEYS and (not k.startswith('_') or k == '_finish')
                and 'private' not in k.lower()}
    if isinstance(value, (tuple, list)):
        return [public_view(v) for v in value]
    if isinstance(value, str):
        return PATH.sub('<host-path>', value)
    return value


def public_system(text):
    # Task goal text is supplied separately. Do not carry old backend evaluator
    # thresholds embedded in historical Task02 coaching into the experiment model.
    private_goal_phrases = ('成功条件是', '独立成功要求', '独立成功判据为', '成功要求苹果',
                           'Independent success requires', 'Success criteria:')
    # Drop legacy coaching at the Codex boundary. Keep the human-owned Agent
    # entry and the original evidence intact.
    obsolete = ('修改阶段 code 扩大', '失败会停止程序并保存证据', '修改已完成单元或阶段结构',
                '长距离导航按可独立', '已准备好时优先执行', '若有新风险，progress.change_reason',
                '用 record_context 保存', '首次编写程序前调用 search_tools')
    return public_view('\n'.join(line for line in text.splitlines()
                                 if not line.strip().startswith(obsolete)
                                 if not any(p in line for p in private_goal_phrases)))


def capability_exposure(runner):
    value = getattr(runner, 'capability_exposure', 'full')
    if value not in ('off', 'full'):
        raise ValueError('Expected capability_exposure off or full')
    return value


def _five_config():
    from rsi_metatron.native_five import LINKS
    return dict(reference_backend='metatron', body_actuation='metatron_only', five_point_owner='agent/1',
                sparse_targets=[[*LINKS[start:3], hand] for start in (1, 0) for hand in LINKS[3:]])


def reach_settings(profile):
    """Host-side fallbacks only. The independent evidence reader gives the receipt priority."""
    keys = {'position_tolerance_m', 'orientation_tolerance_rad', 'max_pelvis_tilt_rad'}
    limits = profile.get('reach_tolerances')
    sources = profile.get('reach_tolerance_sources')
    if (not isinstance(limits, dict) or set(limits) != keys
            or not isinstance(sources, dict) or set(sources) != keys):
        raise ValueError('Missing reach tolerance or source')
    for key, value in limits.items():
        if value is None and sources[key] == 'pending_calibration':
            continue
        if (sources[key] != 'explicit_pending_calibration' or type(value) not in (int, float)
                or not math.isfinite(value) or value <= 0 or key.endswith('_rad') and value > math.pi):
            raise ValueError('Invalid reach tolerance or source: ' + key)
    return dict(reach_tolerances=limits, reach_tolerance_sources=sources)


def exam_runs(profile):
    """Expand paired initial states. Group metadata never enters the worker runtime."""
    groups = {g: dict(capability_exposure='full' if g in 'BD' else 'off',
                      sparse_enabled=g in 'CD') for g in 'ABCD'}
    runtime = profile['worker_runtime']
    if (profile['schema'] != 'rsi-standing-reach-exam/1' or profile['entrypoint'] != 'agent_five'
            or profile['task_id'] != 'rsi/G1HandAboveTable-v1' or digest(profile['groups']) != digest(groups)
            or type(profile['dry_run_only']) is not bool
            or profile['acceptance'] != 'independent_task_and_method'
            or any(runtime.get(k) != value for k, value in _five_config().items())
            or runtime.get('simulation_space') != 'vision' or runtime.get('microtask') != 'hand_above_table/1'
            or runtime.get('experience_enabled') is not False
            or runtime.get('move_base_segment_intent') != 'agent_required/1'
            or runtime.get('move_base_settling') != 'bounded/1'
            or runtime.get('move_base_interface') != 'five-point-unified/1'
            or runtime.get('local_pose_policy') != 'requested-visible-rgb/1'
            or set(runtime) != {*_five_config(), 'move_base_segment_intent', 'move_base_settling',
                                'move_base_interface', 'local_pose_policy', 'simulation_space',
                                'experience_enabled', 'microtask'}):
        raise ValueError('Unexpected standing reach configuration')
    budget, binding = profile['model_budget'], profile['binding']
    if (set(budget) != {'agent_backend', 'model', 'service_tier', 'reasoning_effort', 'max_turns'}
            or budget['agent_backend'] != 'codex' or type(budget['max_turns']) is not int
            or budget['max_turns'] < 1 or not all(isinstance(v, str) and re.fullmatch(r'[\w.-]+', v)
                                               for k, v in budget.items() if k != 'max_turns')
            or set(binding) != {'deployment', 'runtime_sha256', 'family', 'snapshot_version', 'snapshot_sha256'}
            or any(v is not None and (not isinstance(v, str) or not re.fullmatch('[a-f0-9]{64}', v))
                   for v in binding.values())):
        raise ValueError('Invalid model budget or deployment binding')
    states = profile['initial_states']
    if (not states or {row['split'] for row in states} != {'exam', 'holdout'}
            or any(set(row) != {'initial_state_id', 'seed', 'split'}
                          or not re.fullmatch(r'[A-Za-z0-9_.-]{1,80}', row['initial_state_id'])
                          or type(row['seed']) is not int or row['seed'] < 0
                          for row in states) or len({r['seed'] for r in states}) != len(states)
            or len({r['initial_state_id'] for r in states}) != len(states)):
        raise ValueError('Invalid or duplicate exam initial state')
    policy = dict(entrypoint=profile['entrypoint'], task_id=profile['task_id'],
                  model_budget=budget, config_sha256=digest(profile),
                  five_point_config_sha256=digest(_five_config()), **reach_settings(profile), **binding)
    return [dict(policy, group=group, **options, **state)
            for state in states for group, options in groups.items()]


def checked_snapshot(profile, snapshot):
    """All groups validate the same public evidence, even when hidden from the Agent."""
    from rsi_memory.capabilities import validate_snapshot
    binding = profile['binding']
    return validate_snapshot(snapshot, deployment=binding['deployment'],
                             snapshot_version=binding['snapshot_version'],
                             snapshot_sha256=binding['snapshot_sha256'],
                             excluded_initial_state_ids=[r['initial_state_id'] for r in profile['initial_states']])


def load_capability_exam(spec, seed, policy, max_turns):
    profile_path, group, initial, snapshot_path = spec
    profile = json.loads(Path(profile_path).read_bytes())
    runs = exam_runs(profile)
    if profile.get('dry_run_only') is not False or not profile['binding']['runtime_sha256']:
        raise ValueError('Candidate is unbound. Only offline dry-run is available')
    exam = next((r for r in runs if r['group'] == group and r['initial_state_id'] == initial), None)
    if not exam or exam['seed'] != seed or any(
            (max_turns if k == 'max_turns' else policy.get(k)) != v for k, v in exam['model_budget'].items()):
        raise ValueError('Unpaired initial state, model or budget')
    snapshot = checked_snapshot(profile, json.loads(Path(snapshot_path).read_bytes()))
    return exam, snapshot


def control_view(value):
    """Hide the unavailable skill in A/B public text, never in the sealed source.

    Historical identifiers use the same opaque digest in previews and detail pages.
    A displayed identifier is not a replacement training snapshot or a new mode.
    """
    if isinstance(value, str):
        return value.replace('move_sparse', digest('move_sparse')) if 'move_sparse' in value else value
    if isinstance(value, dict):
        return {k: control_view(v) for k, v in value.items() if 'move_sparse' not in k}
    if isinstance(value, (list, tuple)):
        return [control_view(v) for v in value]
    return value


def exam_view(runner, value):
    exam = getattr(runner, 'capability_exam', None)
    return control_view(value) if exam and not exam['sparse_enabled'] else value


class ExamBackend:
    """Host projection of one worker. Check the final call too, including dynamic cell names."""
    def __init__(self, backend, sparse_enabled):
        self._backend = backend
        self.sparse_enabled = sparse_enabled
        self.conventions = dict(getattr(backend, 'conventions', {}))
        if not sparse_enabled:
            self.conventions = control_view(self.conventions)

    def __getattr__(self, name):
        return getattr(self._backend, name)

    def api(self):
        api = self._backend.api()
        return dict(api) if self.sparse_enabled else control_view(api)

    def call(self, name, **arguments):
        if not self.sparse_enabled and name == 'move_sparse':
            raise ValueError('Skill unavailable in this run')
        return self._backend.call(name, **arguments)


def bind_capability_exam(runner, exam, snapshot):
    """Apply a checked run before EvolutionToolkit initializes lookup or captures an image."""
    from rsi_memory.capabilities import family_key
    from rsi_metatron.native_five import sparse_allowlist, sparse_schema, schema
    backend = runner.backend
    identity = backend.identity
    api = backend.api()
    proofs = getattr(backend, 'conventions', {})
    if (digest(identity) != exam['deployment'] or family_key(identity) != exam['family']
            or identity.get('runtime_sha256') != exam['runtime_sha256']
            or digest(snapshot) != exam['snapshot_sha256'] or snapshot['deployment'] != exam['deployment']
            or backend.task.get('id') != exam['task_id'] or backend.task.get('five_point_owner') != 'agent/1'
            or backend.scenario.get('seed') != exam['seed'] or identity.get('simulation_space') != 'vision'
            or identity.get('grasp_provider') == 'agent_hand' or 'scene_truth' in api
            or proofs.get('five_point_api_sha256') != digest(api)
            or proofs.get('five_point_config_sha256') != exam['five_point_config_sha256']
            or api.get('move_native_five') != schema()
            or api.get('move_sparse') != sparse_schema(sparse_allowlist(_five_config()['sparse_targets']))):
        raise ValueError('Candidate deployment, initial state or capability snapshot mismatch')
    runner.backend = ExamBackend(backend, exam['sparse_enabled'])
    runner.capability_exposure = exam['capability_exposure']
    runner.capability_exam = exam
    runner.capability_snapshot = snapshot
    runner.exam_harness_sha256 = digest({
        name: digest(Path(__file__).with_name(name + '.py').read_text())
        for name in ('__main__', 'agent', 'codex_context', 'codex_planner', 'context_window',
                     'decision_contract', 'experiment_access', 'grounding', 'harness', 'run_archive')})


def _without_capabilities(value):
    """Do not forward the optional side channel through programs or tool results."""
    if isinstance(value, dict):
        return {k: _without_capabilities(v) for k, v in value.items() if k not in
                ('capability_context', 'capability_version', 'operation_reach', 'capability_snapshot')}
    if isinstance(value, list):
        return [_without_capabilities(v) for v in value]
    return value


def _sdk_would_truncate(result):
    try:
        from rpent.tools.base import MAX_TOOL_TEXT_BYTES
        text = result.to_text()
        return len(text) == MAX_TOOL_TEXT_BYTES and text.endswith('\n[truncated]')
    except (ValueError, TypeError, OverflowError, RecursionError):
        return None


def _without_exploration(tool):
    # RPent declarations are cached. Never edit the declaration for another run.
    schema = tool.input_schema
    if 'exploration' not in schema.get('properties', {}):
        return tool
    schema['properties'].pop('exploration')
    if 'required' in schema:
        schema['required'] = [key for key in schema['required'] if key != 'exploration']
    for key in ('$defs', 'definitions'):
        if key in schema:
            schema[key].pop('Exploration', None)
            if not schema[key]:
                del schema[key]
    return replace(tool, _input_schema=schema, description='\n'.join(
        line for line in tool.description.splitlines() if 'Optional exploration declares' not in line))


BLOCKED_NAMES = frozenset(('open', 'eval', 'exec', 'compile', 'getattr', 'setattr', 'delattr',
    'globals', 'locals', 'vars', 'dir', 'type', 'object', 'breakpoint', 'input', 'help',
    'exit', 'quit', 'memoryview', 'display'))
SAFE_NUMPY = frozenset(('array', 'asarray', 'zeros', 'ones', 'full', 'eye', 'identity',
    'deg2rad', 'rad2deg', 'degrees', 'radians', 'add', 'subtract', 'multiply', 'divide',
    'arange', 'linspace', 'concatenate', 'stack', 'hstack', 'vstack', 'column_stack', 'clip',
    'minimum', 'maximum', 'abs', 'absolute', 'sqrt', 'hypot', 'sin', 'cos', 'tan', 'arctan2', 'arccos',
    'arcsin', 'exp', 'log', 'log10', 'power', 'dot', 'cross', 'matmul', 'sum', 'mean', 'min',
    'max', 'all', 'any', 'isfinite', 'isnan', 'isclose', 'allclose', 'where', 'diag', 'outer',
    'diff', 'repeat', 'tile', 'shape', 'size', 'ndim', 'reshape', 'transpose', 'ravel',
    'copy', 'array_equal', 'round', 'ceil', 'floor', 'append', 'pi',
    'inf', 'nan', 'float64', 'float32', 'int64', 'int32', 'bool_', 'newaxis', 'linalg'))
SAFE_ATTRIBUTES = frozenset(('call', 'observe', 'get', 'items', 'keys', 'values', 'update',
    'setdefault', 'pop', 'append', 'extend', 'insert', 'remove', 'count', 'index', 'sort',
    'reverse', 'clear', 'copy', 'strip', 'split', 'join', 'lower', 'upper', 'startswith',
    'endswith', 'replace', 'tolist', 'astype', 'reshape', 'ravel', 'flatten', 'transpose',
    'shape', 'size', 'ndim', 'T', 'sum', 'mean', 'min', 'max', 'all', 'any', 'dot', 'round',
    'norm', 'inv', 'pinv', 'solve', 'lstsq', 'svd', 'det', 'eig', 'eigh', 'cross',
    'from_quat', 'from_euler', 'from_matrix', 'from_rotvec', 'as_quat', 'as_euler',
    'as_matrix', 'as_rotvec', 'magnitude', 'apply', 'identity', 'concatenate',
    'run_stage', 'run_cell', 'stage_ids', 'fail', 'request_decision', 'request_view_adjustment'))


def submitted_line(code, lineno):
    """Only quote submitted text. Hide the phase wrapper and any host paths."""
    from .video_demo.window import PHASE_SETUP
    if code.startswith(PHASE_SETUP):
        code = code[len(PHASE_SETUP):]
        lineno -= PHASE_SETUP.count('\n')
    lines = code.splitlines()
    if 1 <= lineno <= len(lines):
        return f'code line {lineno}: ' + public_view(lines[lineno-1].strip())[:200]
    return ''


def audit_code(code):
    try:
        tree = ast.parse(code)
    except SyntaxError as exc:
        location = submitted_line(code, exc.lineno or 0)
        raise ValueError(f'SyntaxError: {exc.msg}. {location}') from None
    numpy_aliases = {'np', 'numpy'}
    math_aliases = {'math'}
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            for name in node.names:
                if name.name not in ('math', 'numpy'):
                    raise ValueError('Only math/numpy imports and scipy Rotation/Slerp are allowed')
                (numpy_aliases if name.name == 'numpy' else math_aliases).add(name.asname or name.name)
        if isinstance(node, ast.ImportFrom):
            if node.level or node.module not in ('math', 'numpy', 'scipy.spatial.transform'):
                raise ValueError('Import outside pure computation capability')
            allowed = (SAFE_NUMPY - {'empty', 'linalg'} if node.module == 'numpy' else
                       {'Rotation', 'Slerp'} if node.module == 'scipy.spatial.transform' else None)
            if any(n.name.startswith('_') or n.name == '*' or (allowed is not None and n.name not in allowed)
                   for n in node.names):
                raise ValueError('Imported name outside computation capability')
        if isinstance(node, (ast.ClassDef, ast.AsyncFunctionDef, ast.Await, ast.With, ast.AsyncWith,
                             ast.Global, ast.Nonlocal)):
            raise ValueError(f'Unsupported statement in restricted experiment code: '
                             f'{type(node).__name__} (line {node.lineno}). '
                             'Use local synchronous functions with explicit arguments and ctx for retained values.')
        # A single throwaway target in a loop or tuple unpacking only writes
        # to the cell. Keep private reads and attribute access unavailable.
        if isinstance(node, ast.Name) and node.id == '_' and isinstance(node.ctx, ast.Store):
            continue
        if isinstance(node, ast.Name) and node.id.startswith('_'):
            raise ValueError(f'Name outside experiment capability: {node.id} (line {node.lineno}). '
                             'Use names starting with a letter for local functions and variables. '
                             'A single _ is write-only for discarded values.')
        if isinstance(node, ast.Name) and node.id in BLOCKED_NAMES:
            if node.id in ('locals', 'globals', 'vars', 'dir'):
                raise ValueError(f'Name outside experiment capability: {node.id} (line {node.lineno}). '
                                 "Initialize optional variables before branching (result = {}), "
                                 "or use ctx.get('key') for retained values.")
            raise ValueError('Name outside experiment capability: ' + node.id)
        if isinstance(node, ast.Attribute):
            if node.attr.startswith('_') or isinstance(node.ctx, (ast.Store, ast.Del)):
                hint = ' Use len(value) for length.' if node.attr == '__len__' else ''
                raise ValueError('Private attributes and attribute mutation are forbidden.'
                                 + hint + ' ' + submitted_line(code, node.lineno))
            if isinstance(node.value, ast.Name) and node.value.id in numpy_aliases:
                allowed = node.attr in SAFE_NUMPY
            elif isinstance(node.value, ast.Name) and node.value.id in math_aliases:
                import math
                allowed = node.attr in vars(math) and not node.attr.startswith('_')
            elif isinstance(node.value, ast.Name) and node.value.id == 'robo':
                allowed = node.attr in CELL_METHODS or node.attr in ('call', 'observe', 'pursue', 'pose_matrix')
            else:
                allowed = node.attr in SAFE_ATTRIBUTES
            if not allowed:
                raise ValueError(f'Attribute outside experiment capability: {node.attr}. '
                                 + submitted_line(code, node.lineno))
    return True


def audit_document(value):
    if isinstance(value, dict):
        for key, child in value.items():
            if key == 'code' and isinstance(child, str):
                audit_code(child)
            elif key not in ('dependencies', 'source_files'):
                audit_document(child)
    elif isinstance(value, list):
        for child in value:
            audit_document(child)


class PublicProgramAPI:
    def __init__(self, api):
        self._api = api

    def __getattr__(self, name):
        value = getattr(self._api, name)
        if callable(value):
            def invoke(*args, **kwargs):
                return public_view(value(*args, **kwargs))
            return invoke
        return public_view(value)


def planner_tool_misuse(name, api):
    """Separate planner operations from robot calls before creating an intent.

    Some names (for example check_navigation_clearance) exist on both
    surfaces. A registered atomic operation always takes precedence.
    """
    if isinstance(name, str) and name in TOOLS and name not in api:
        return (f"{name} not dispatched: 这是 Agent 工具。若需要，用独立的工具请求调用，"
                "不要写在 robo.call 里。")
    return None


class PublicRobot(CellHelpers):
    """Sanitize cell inputs before Python can stringify or transform private fields.

    Host-only runtime bookkeeping still reaches the original ledger and context.
    Model code cannot access underscore attributes through admission.
    """
    def __init__(self, robot, observation=None):
        from .public_contract import active_hand_keys
        object.__setattr__(self, '_robot', robot)
        object.__setattr__(self, '_active_hand_keys', active_hand_keys(observation))
        self._init_helpers()
        self._remember_public(observation)

    def __getattr__(self, name):
        return getattr(self._robot, name)

    def __setattr__(self, name, value):
        setattr(self._robot, name, value)

    def observe(self):
        obs = public_view(self._robot.observe())
        self._remember_public(obs)
        return obs

    @staticmethod
    def pose_matrix(position_m, *, orientation_xyzw=None, quat_wxyz=None, yaw_rad=None):
        """Form a 4x4 pose locally without a worker call or optional dependencies."""
        import math
        from numbers import Real

        def vector(name, values, count):
            try:
                if not isinstance(values, (dict, set, str, bytes)) and len(values) == count and all(
                        isinstance(x, Real) and not isinstance(x, bool) and math.isfinite(x)
                        for x in values):
                    return [float(x) for x in values]
            except (TypeError, OverflowError):
                pass
            raise ValueError(f'{name} requires {count} finite real numbers')

        if sum(v is not None for v in (orientation_xyzw, quat_wxyz, yaw_rad)) != 1:
            raise ValueError('Choose exactly one of orientation_xyzw, quat_wxyz or yaw_rad')
        xyz = vector('position_m', position_m, 3)

        if yaw_rad is not None:
            half = vector('yaw_rad', [yaw_rad], 1)[0] * 0.5
            x, y, z, w = 0.0, 0.0, math.sin(half), math.cos(half)
        else:
            if orientation_xyzw is not None:
                x, y, z, w = vector('orientation_xyzw', orientation_xyzw, 4)
            else:
                w, x, y, z = vector('quat_wxyz', quat_wxyz, 4)
            # Match the pinned host's scaled quaternion normalization, including
            # finite quaternions whose unscaled squared norm overflows or vanishes.
            scale = max(abs(x), abs(y), abs(z), abs(w))
            if not scale:
                raise ValueError('Quaternion must be nonzero')
            x, y, z, w = (v / scale for v in (x, y, z, w))
            norm = math.sqrt(x*x + y*y + z*z + w*w)
            x, y, z, w = (v / norm for v in (x, y, z, w))
        return [
            [x*x - y*y - z*z + w*w, 2*(x*y - z*w), 2*(x*z + y*w), xyz[0]],
            [2*(x*y + z*w), -x*x + y*y - z*z + w*w, 2*(y*z - x*w), xyz[1]],
            [2*(x*z - y*w), 2*(y*z + x*w), -x*x - y*y + z*z + w*w, xyz[2]],
            [0.0, 0.0, 0.0, 1.0],
        ]

    def pursue(self, name, arguments, remaining, *, tolerance, min_progress, max_calls, point_frames=None):
        """Follow one absolute endpoint until reached or a local recovery is needed."""
        from .motion_goal import pursue
        if getattr(self._robot, '_reading_motion_goal', False) is True:
            raise ValueError('A goal measurement cannot dispatch motion')
        return pursue(self, name, arguments, remaining, tolerance=tolerance, min_progress=min_progress,
                      max_calls=max_calls, point_frames=point_frames)

    def _check_call(self, name, arguments, *, strict=False):
        # Use the same merged catalog as Robot._call, including host skills.
        # An invalid call must never open a physical intent. Once dispatched
        # no exception can be reclassified as a local validation failure.
        if getattr(self._robot, '_reading_motion_goal', False) is True and name != 'build_move_reference':
            raise ValueError('Only observation and build_move_reference are available inside goal measurements')
        from jsonschema import Draft202012Validator
        api = self._helper_api()
        if name == 'move_sparse' and getattr(self._robot._backend, 'sparse_enabled', None) is False:
            raise ValueError('Skill unavailable in this run')
        if name in CELL_METHODS and name not in api:
            raise ValueError(f"Use robo.{name}(...) in this cell, not robo.call")
        if strict:
            if name not in api or not api[name].get('parameters'):
                raise ValueError("unpublished_skill_or_schema")
            errors = arguments.get('handle_errors', [])
            if not isinstance(errors, list) or any(not isinstance(x, str) or not x for x in errors):
                raise ValueError("handle_errors must be a list of explicit receipt codes")
            if 'replace_reason' in arguments and getattr(self._robot, 'phase_motion', None):
                reason = arguments['replace_reason']
                if not isinstance(reason, str) or not reason.strip():
                    raise ValueError("replace_reason must describe the observed reason to change the target")
        problem = planner_tool_misuse(name, api)
        if problem:
            raise ValueError(problem)
        schema = api.get(name, {}).get('parameters')
        if isinstance(schema, dict) and schema:
            params = {k:v for k,v in arguments.items() if k != 'handle_errors'
                      and not (k == 'replace_reason' and getattr(self._robot, 'phase_motion', None))}
            if name == 'grasp_object' and params.get('action') == 'place':
                from .public_contract import validate_entry
                validate_entry(params.get('placement'))
            if name == 'approach_grasp':
                from .grasp_approach import validate_preparation
                validate_preparation(params.get('preparation'))
            if (name in ('check_navigation_clearance','move_base')
                    and 'carry_setdown_offset_world_m' in params
                    and 'carry_setdown_offset_world_m' in schema.get('properties', {})):
                from .setdown import validate_offset
                validate_offset(params['carry_setdown_offset_world_m'])
                if name == 'check_navigation_clearance' and params.get('followup'):
                    raise ValueError('Check each setdown leg separately, without followup')
            # Validate the JSON wire shape (e.g. tuple -> array).
            error = next(Draft202012Validator(schema).iter_errors(
                json.loads(json.dumps(params, allow_nan=False))), None)
            if error:
                path = '.'.join(map(str, error.absolute_path)) or 'arguments'
                # A conditional propertyNames constraint overrides the
                # top-level list. Showing the latter would suggest the
                # rejected key itself, even on a retry with **kwargs.
                if error.validator == 'enum' and 'propertyNames' in error.absolute_schema_path:
                    location = f"{path}.{error.instance}"
                    raise ValueError(
                        f"{name} not dispatched: {location} is not valid in this branch; "
                        f"allowed fields={error.validator_value} (describe_skill for full contract)")
                allowed = list(schema.get('properties', {}))
                hint = ('; carry_hand belongs to move_base' if name == 'check_navigation_clearance'
                        and 'carry_hand' in params else '')
                raise ValueError(f"{name} not dispatched: {path} {error.message[:350]}{hint}; "
                                 f"fields={allowed} (describe_skill for full contract)")
            if name in ('execute_hand_trajectory', 'set_hand_joints'):
                from .public_contract import validate_hand_keys
                validate_hand_keys(name, params, self._active_hand_keys)

    def call(self, name, **arguments):
        if (getattr(self._robot, 'unified_runtime', False) is True or
                getattr(self._robot, 'agent_control', False) is True):
            self._check_call(name, arguments)
        elif getattr(self._robot, '_reading_motion_goal', False) is True and name != 'build_move_reference':
            raise ValueError('Only observation and build_move_reference are available inside goal measurements')
        if getattr(self._robot, 'unified_runtime', False) is True and self._robot.goal_latched():
            # A bounded passive dwell can be part of the *current* program's
            # final verification. Opt in only for a simulator with an explicit
            # hold contract. All state changes and safety checks run as usual.
            # Never report a requested dwell as completed without executing it.
            backend = getattr(self._robot, '_backend', None)
            if not (name == 'hold' and getattr(backend, 'passive_terminal_hold', False) is True
                    and set(arguments) == {'seconds'}
                    and type(arguments['seconds']) in (int, float) and 0 < arguments['seconds'] <= 6
                    and backend.task_success() is True):
                raise ValueError('Task verified before next skill. Further physical actions stopped.')
        # A circuit refusal before any dispatch keeps the last sample. Failed
        # RPCs, including real children of a composite, must still expire it.
        circuit = getattr(self._robot, '_execution_circuit', None)
        count = circuit.calls if circuit is not None else None
        try:
            reply = self._robot.call(name, **arguments)
        except BaseException as exc:
            if not isinstance(exc, CircuitOpen) or circuit is None or circuit.calls != count:
                self._remember_public(None)
            raise
        self._remember_public(reply.get('observation') if isinstance(reply, dict) else None)
        if getattr(self._robot, 'unified_runtime', False) is True:
            self._robot.after_skill(name, arguments, reply)
        return public_view(reply)


class GuardedExecutor:
    def __init__(self, delegate):
        self.delegate = delegate
        self.name = delegate.name

    def run(self, code, robo, observation, context):
        try:
            audit_code(code)
        except (ValueError, SyntaxError) as exc:
            return {'exception': 'ExperimentAccessDenied: ' + str(exc), 'context': context,
                    'branch': None, 'stdout': '', 'execution_policy': POLICY}
        initial = public_view(observation)
        public = PublicRobot(robo, initial)
        try:
            return self.delegate.run(code, public, initial, public_view(context))
        finally:
            public._flush_helpers()

    def cancel(self):
        cancel = getattr(self.delegate, 'cancel', None)
        if cancel:
            cancel()


def guard_executor(executor):
    if isinstance(executor, GuardedExecutor):
        return executor
    if hasattr(executor, 'delegate') and hasattr(executor, 'factory'):
        executor.delegate = guard_executor(executor.delegate)
        factory = executor.factory
        executor.factory = lambda path: guard_executor(factory(path))
        return executor
    return GuardedExecutor(executor)


def circuit_terminal(toolkit):
    """Use the same terminal receipt before the first decision and between tools."""
    runner = toolkit.runner
    circuit = getattr(runner, 'execution_circuit', None)
    if circuit is None:
        return None
    try:
        circuit.check()
    except CircuitOpen:
        usage = circuit.snapshot()
        # Initial observation and inter-turn expiry have no progress update
        # from a submitted stage. Keep the last attempt's evidence intact.
        progress = getattr(runner, 'progress', None)
        if progress is not None and not progress.current.get('execution_circuit'):
            attempt = (toolkit.last_report or {}).get('attempt_id')
            progress.record(runner.store, dict(progress.current, attempt=attempt), usage)
        return dict(_finish=True, status="execution_circuit_open", error="execution_circuit_open",
                    reason=circuit.stopped, execution_circuit=usage, program_sealed=False)


class _PendingCompletion:
    """Join both verified announcements and the final attempt before publication."""

    def __init__(self, toolkit):
        self.toolkit = toolkit
        self.runner = SimpleNamespace(backend=toolkit.runner.backend, store=self)
        self.events = []
        self.candidate = self.result = None

    @property
    def last_report(self):
        return self.candidate or self.toolkit.last_report

    def event(self, kind, **fields):
        # The first announcement follows task_success and precedes complete_plan.
        self.toolkit.runner.execution_circuit.check()
        if self.result is not None:
            # The successful seal already published the whole batch. Ensure
            # the returning verifier confirms the same receipt, exactly once.
            if kind != "exploration_complete" or fields != self.result:
                raise RuntimeError("Seal differs from the verified completion")
            return
        self.events.append((kind, fields))

    def complete_plan(self, summary):
        return self.toolkit.complete_plan(summary)

    def for_attempt(self, report):
        # Auto-sealing has already queued physical_goal_verified. An explicit
        # complete_plan or full program reaches the final attempt first.
        artifact = digest(report)
        if self.events:
            # Both final fields are known now. Include the second announcement
            # in the same admission as the first, before returning to the agent.
            (_, verified), = self.events
            self.result = dict(verified, program_sealed=True, program_report=artifact)
            self.events.append(("exploration_complete", self.result))
        else:
            from .live_plan import finish_verified
            self.candidate = dict(report, artifact=artifact)
            self.result = finish_verified(self)
        return self.events


class ExperimentAccess:
    def __init__(self, toolkit):
        from .harness import Feedback
        from .decision_contract import DecisionHistory
        import threading
        self.history = DecisionHistory()
        self.lock = threading.RLock()
        self.terminal = None
        self.feedback = Feedback()
        self.inner = toolkit
        self.runner = toolkit.runner
        self._control_pages = {}
        self.runner.capability_exposure = capability_exposure(self.runner)
        self.runner.executor = guard_executor(self.runner.executor)
        self.runner.agent_control = True
        self.runner.unified_runtime = True
        if getattr(self.runner, 'progress', None) is not None:
            self.runner.progress.agent_control = True
        if toolkit.active_document:
            toolkit.active_document['execution_policy'] = POLICY

    @property
    def video_phases(self):
        return getattr(getattr(self.inner, 'video_demo', None), 'phases', None)

    def _allowed(self, name):
        if capability_exposure(self.runner) == 'off' and name in CAPABILITY_TOOLS:
            return False
        phases = self.video_phases
        if phases and name in ('submit_stage', 'submit_program'):
            return False
        return name in TOOLS

    def list_tools(self):
        from .harness import recovery
        unavailable = recovery(self).get('submission_unavailable')
        off = capability_exposure(self.runner) == 'off'
        return tuple(_without_exploration(t) if off and t.name == 'submit_stage' else t
                     for t in self.inner.list_tools() if self._allowed(t.name)
                     and not (unavailable and t.name == 'submit_action'))

    def _visible(self, value):
        exam = getattr(self.runner, 'capability_exam', None)
        if not exam or exam['sparse_enabled']:
            return value
        view = control_view(value)
        context = view.get('capability_context') or view
        # Remap the entire public artifact before JSON Pointer selection or text
        # pagination. Redacting individual text chunks would leak split names.
        key = context.get('full_result')
        if (key and context.get('snapshot_sha256') == exam['snapshot_sha256']
                and isinstance(key, str) and re.fullmatch('[a-f0-9]{64}', key)):
            if key not in self._control_pages:
                store = self.runner.store
                self._control_pages[key] = store.put(control_view(public_view(store.get(key))))
            context['full_result'] = self._control_pages[key]
        return view

    def grounding(self):
        from .public_contract import dependencies, manipulation_options
        grounding = public_view(self.inner.grounding())
        if capability_exposure(self.runner) == 'off':
            grounding = _without_capabilities(grounding)
        elif getattr(self.inner, 'live_capability_lookup', True) is not False:
            if not grounding.get('capability_context'):
                grounding['capability_context'] = dict(version=None, status='unknown', planning_status='unknown',
                                                        by_goal={}, points=[], unknown_conditions=[])
        if isinstance(grounding.get('task'), dict):
            api = self.runner.backend.api()
            grounding['task'] = dependencies(grounding['task'], api)
            options = manipulation_options(grounding['task'], grounding.get('observation') or {}, api)
            if options:
                grounding['hand_options'] = options
        demo = getattr(self.inner, 'video_demo', None)
        if self.video_phases:
            grounding['demo_execution'] = self.video_phases.view(self.inner)
        pending = getattr(demo, 'pending_motion', None)
        if pending:
            grounding['demo_motion'] = public_view(pending)
        registration = getattr(demo, 'registration', None)
        truth = getattr(self.runner.backend, 'scene_truth', None)
        if (registration is not None and getattr(truth, 'full', False) is True
                and truth.sha == registration.model_sha256):
            # SceneTruth.brief already decoded this observation. Reuse its pose
            # at this checkpoint and never retain live positions in a demo.
            observation = grounding['observation']
            current = truth.current(observation)
            if current['time_s'] == observation['time_s']:
                grounding['object_ego'] = registration.live(current)
        return self._visible(grounding)

    def initial_feedback_images(self):
        return self.inner.initial_feedback_images()

    supports_read_image = False

    def resume_calls(self):
        return self.inner.resume_calls()

    def execute_tool(self, name, arguments):
        from rpent.tools.base import ToolResult
        with self.lock:
            if self.terminal is not None:
                return ToolResult(dict(self.terminal))
            return self._dispatch(name, arguments)

    def _dispatch(self, name, arguments):
        if getattr(self, 'journal', None) is not None:
            return self.journal.execute(self._record, name, arguments)
        return self._record(name, arguments)

    def _budget_terminal(self):
        clock = getattr(self.runner, 'execution_budget', None)
        if clock is not None and clock.stopped:
            return dict(_finish=True, status="execution_budget_exhausted",
                        reason=clock.stopped, execution_time=clock.snapshot(), program_sealed=False)
        return circuit_terminal(self.inner)

    def _finish_verified(self, pending):
        from .live_plan import finish_verified
        from .orchestration import publish_completion
        if pending is None:
            return finish_verified(self.inner)
        try:
            result = pending.result if pending.candidate is not None else finish_verified(pending)
            if stopped := self._budget_terminal():
                return stopped
            if pending.events:
                # A verified physical goal may have no sealable attempt.
                publish_completion(self.runner.store, self.runner.execution_circuit, pending.events)
            return result
        except CircuitOpen:
            if not self.runner.execution_circuit.stopped:
                raise
            return self._budget_terminal()

    def _record(self, name, arguments):
        if stopped := self._budget_terminal():
            # The wall limit may have elapsed between model turns. Do not
            # enter a tool (especially restore_checkpoint) after that point.
            from rpent.tools.base import ToolResult
            self.terminal = stopped
            return ToolResult(dict(self.terminal))
        automatic = (getattr(self.runner, 'auto_complete', False) is True and name in (
            'submit_action', 'submit_stage', 'submit_program', 'complete_plan', 'restore_checkpoint'))
        circuit = getattr(self.runner, 'execution_circuit', None)
        if not automatic or circuit is None or not circuit.enabled:
            return self._record_tool(name, arguments, automatic)
        # execute_tool serializes the entire submission including receipt caching.
        # The circuit's own lock is independent, so polls can still win in a callback.
        pending = self.runner._pending_completion = _PendingCompletion(self.inner)
        try:
            return self._record_tool(name, arguments, automatic, pending)
        finally:
            del self.runner._pending_completion

    def _record_tool(self, name, arguments, automatic, pending=None):
        from .harness import recovery
        demo = getattr(self.inner, 'video_demo', None)
        if demo is not None:
            demo.pending_motion = None
        before = getattr(self.runner, 'context_epoch', 0)
        self.runner.revision_options = None
        self._would_truncate = None
        result = self._execute(name, arguments)
        data = result.data
        if stopped := self._budget_terminal():
            self.terminal = stopped
            data.update(self.terminal)
        elif name == "finish" and data.get("_finish") and data.get("status") == "success":
            circuit = getattr(self.runner, "execution_circuit", None)
            if circuit is not None and circuit.enabled:
                try:
                    circuit.commit_success()
                    self.terminal = dict(data)
                except CircuitOpen:
                    self.terminal = self._budget_terminal()
                    data.update(self.terminal)
        options = self.runner.revision_options
        if data.get('status') != 'execution_circuit_open' and name in ('submit_action','submit_stage','submit_program'):
            revision = recovery(self)
            if options is not None:
                from .helpers.boundary import explain_rejection
                revision = explain_rejection(self, revision, data, options)
            if revision:
                data['revision'] = revision
        if automatic and data.get('status') in ('awaiting_stage', 'passed'):
            self.terminal = self._finish_verified(pending)
            if self.terminal:
                if self.terminal.get("status") == "execution_circuit_open":
                    data.pop('revision', None)
                data.update(self.terminal)
        if getattr(self.runner, 'capability_exam', None) and not self.runner.capability_exam['sparse_enabled']:
            projected = control_view(data)
            data.clear()
            data.update(projected)
        self.history.record(self.runner, before, name, arguments, data)
        self.feedback.record(getattr(self.runner,'context_epoch',0), name, arguments, data,
                             previous_epoch=before, report=getattr(self.inner,'last_report',None))
        from .evolution import record
        record(self, name, data)
        if getattr(self.runner, 'capability_exam', None):
            status = data.get('status')
            summary = dict(tool=name if name in TOOLS else 'unavailable', error=bool(data.get('error')),
                           original_sdk_would_truncate=self._would_truncate,
                           projected_sdk_would_truncate=_sdk_would_truncate(result),
                           status=status if status in ('awaiting_stage', 'failed', 'passed', 'rejected',
                                                       'success', 'stuck', 'unsealed') else None)
            report = getattr(self.inner, 'last_report', None) or {}
            if data.get('report') and data['report'] == report.get('artifact'):
                summary.update({k: report[k] for k in ('goal_verified', 'environment_success', 'method_verified')
                                if isinstance(report.get(k), bool)})
            try:
                self.runner.store.event('capability_tool_result', result=summary)
            except OSError:
                self.runner.capability_audit_incomplete = True
        return result

    def _execute(self, name, arguments):
        from rpent.tools.base import ToolResult
        try:
            if not self._allowed(name):
                raise ValueError('Tool outside experiment capability')
            arguments = dict(arguments)
            if name == 'read_evidence' and isinstance(arguments.get('artifact'), str):
                key = arguments['artifact']
                arguments['artifact'] = self._control_pages.get(key, key)
            off = capability_exposure(self.runner) == 'off'
            if off and name == 'submit_stage' and 'exploration' in arguments:
                raise ValueError('Unsupported submit_stage argument')
            field = 'stage_json' if name == 'submit_stage' else 'program_json' if name == 'submit_program' else None
            if name == 'submit_stage' and isinstance(arguments.get(field), dict):
                arguments[field] = json.dumps(arguments[field], ensure_ascii=False)
            if field or name == 'submit_action':
                from .stage_admission import action_stage, check_stage
                from .harness import api_for, check_literals
                value = action_stage(arguments['code']) if not field else json.loads(arguments[field])
                if not isinstance(value, dict):
                    raise ValueError('Expected a stage or program object')
                audit_document(value)
                report = getattr(self.inner, 'last_report', None) or {}
                stages = value.get('stages', []) if field == 'program_json' else [value]
                api = api_for(self)
                for stage in stages:
                    if not isinstance(stage, dict):
                        raise ValueError('Expected a stage object')
                    if field != 'program_json' or value.get('schema_version') == 2:
                        problem = check_stage(stage, report.get('context') or {})
                        if problem:
                            return ToolResult(problem)
                    problem = check_literals(stage, api)
                    if problem:
                        return ToolResult(problem)
                if field == 'program_json':
                    value['execution_policy'] = POLICY
                    arguments[field] = json.dumps(value, ensure_ascii=False)
            # Only a level supplied by the planner authorizes a rewind.
            level = arguments.get('recovery_level') if field or name == 'submit_action' else None
            self.runner.requested_rollback = level
            try:
                result = self.inner.execute_tool(name, arguments)
            finally:
                self.runner.requested_rollback = None
            if getattr(self.runner, 'capability_exam', None):
                self._would_truncate = _sdk_would_truncate(result)
            data = self._visible(public_view(result.to_dict()))
            if off:
                data = _without_capabilities(data)
            elif 'capability_context' in data:
                from .harness import capability_page
                # The SDK truncates very long tool results at the tail.
                context = capability_page(data.pop('capability_context'), self.runner.store.put)
                data = {'capability_context': context, **data}
            if name == 'program_contract' and self.video_phases and 'error' not in data:
                from .video_demo.phase import PROMPT
                schema = next(t.input_schema for t in self.list_tools() if t.name == 'submit_action')
                data = {k: data[k] for k in ('schema_version', 'task_id', 'task', 'limits') if k in data}
                data.update(submit_action=public_view(schema), demo_execution=self.video_phases.view(self.inner),
                            instructions=PROMPT, recovery=['list_checkpoints', 'restore_checkpoint'])
            return ToolResult(data, images=result.images)
        except (ValueError, TypeError, KeyError, SyntaxError) as exc:
            return ToolResult({'error': 'ExperimentAccessDenied: ' + str(exc), 'physical_execution': False})

    def cancel_active_and_wait(self):
        return self.inner.cancel_active_and_wait()
