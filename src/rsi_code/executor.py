"""Cell execution backends. RPent is imported only when explicitly selected."""

import ast
import contextlib
import io
import math
import re
import traceback

from .contracts import clone


def cell_source(code, exception, setup=''):
    """Locate the innermost cell frame without exposing host traceback lines."""
    from .experiment_access import submitted_line
    if not isinstance(exception, str) or not exception.startswith('Traceback (most recent call last):'):
        return ''
    frames = re.findall(r'^  File "<(?:cell [0-9]+|task-cell)>", line ([0-9]{1,7})\b',
                        exception, re.MULTILINE)
    if not frames:
        return ''
    return submitted_line(code, int(frames[-1])-setup.count('\n'))


def explicit_phase_exit(code, result):
    """A deliberate zero exit after recording a phase result ends this cell only.

    RPent reports an exit as text. Require literal integer-zero raises in
    the original source as well, so a dynamic exit code, a string '0' or a
    failure from the backend cannot be accepted on the text alone.
    """
    if (result.get('exception') != 'SystemExit: 0' or result.get('episode_finished')
            or result.get('serialization_error') or result.get('branch') is not None):
        return False
    context = result.get('context')
    if not isinstance(context, dict) or type(context.get('phase_done')) is not bool:
        return False
    if not context['phase_done'] and not context.get('phase_blocker'):
        return False
    tree = ast.parse(code)
    raised = {node.exc.func for node in ast.walk(tree)
              if isinstance(node, ast.Raise) and isinstance(node.exc, ast.Call)
              and isinstance(node.exc.func, ast.Name) and node.exc.func.id == 'SystemExit'
              and not node.exc.keywords and len(node.exc.args) == 1
              and isinstance(node.exc.args[0], ast.Constant)
              and type(node.exc.args[0].value) is int and node.exc.args[0].value == 0}
    uses = {node for node in ast.walk(tree) if isinstance(node, ast.Name) and node.id == 'SystemExit'}
    return bool(raised) and uses == raised


def _invalid_output(value, path, parents):
    """Locate a non-JSON value after serialization fails, without dumping data."""
    if isinstance(value, float):
        return None if math.isfinite(value) else f"{path} is non-finite"
    if value is None or isinstance(value, (str, int)):
        return None
    if not isinstance(value, (dict, list, tuple)):
        return f"{path} contains {type(value).__name__}"
    if id(value) in parents:
        return f"{path} is circular"
    if len(parents) >= 48:
        return None
    parents = parents | {id(value)}
    for key, child in (value.items() if isinstance(value, dict) else enumerate(value)):
        if not isinstance(key, (str, int, float, type(None))):
            return f"{path} has a {type(key).__name__} key"
        error = _invalid_output(child, f"{path}[{str(key)[:64]!r}]" if isinstance(key, str)
                                else f"{path}[{key}]", parents)
        if error:
            return error
    return None


def serialized_outputs(context, branch):
    try:
        return clone({"context": context, "branch": branch})
    except (TypeError, ValueError, RecursionError) as exc:
        msg = type(exc).__name__ + ": " + str(exc)
        where = _invalid_output(context, 'ctx', set()) or _invalid_output(branch, 'branch', set())
        if where:
            msg += " (" + where[:320] + ")"
        return {"context": None, "branch": None, "serialization_error": msg}


class OfflineExecutor:
    """Only for contract tests. This is neither RSI nor a physical Agent acceptance."""
    name = "offline_python"

    def run(self, code, robo, observation, context):
        namespace = {"robo": robo, "obs": clone(observation), "ctx": context, "math": math, "branch": None}
        robo._context = lambda: namespace["ctx"]
        output = io.StringIO()
        error = None
        with contextlib.redirect_stdout(output), contextlib.redirect_stderr(output):
            try:
                exec(compile(code, "<task-cell>", "exec"), namespace)
                clone(namespace["ctx"])
            except SystemExit as exc:
                # Match RPent. A cell cannot terminate the host process.
                error = f"SystemExit: {exc}"
            except Exception:
                error = traceback.format_exc()
        values = serialized_outputs(namespace["ctx"], namespace.get("branch"))
        if values.get("serialization_error"):
            error = (error or "") + "\nNon-JSON cell output: " + values["serialization_error"]
        if where := cell_source(code, error):
            values['submitted_source'] = where
        return {"exception": error, "stdout": output.getvalue(), **values}


class RpentExecutor:
    """Fresh actual RPent runtime per complete cell; durable ctx is explicit JSON.

    The controller and final evaluator stay outside this Python namespace.
    RPent audit restrictions are execution discipline, not a security sandbox.
    """
    name = "rpent_python_cells"

    def __init__(self, output):
        from pathlib import Path
        self.output = Path(output)
        self.counter = 0
        self.active = None

    def cancel(self):
        if self.active is not None:
            self.active.cancel()

    def run(self, code, robo, observation, context):
        from rpent.code_arm.runtime import CellRuntime
        from rpent.code_arm.ledger import Ledger
        from rpent.code_arm.feedback import build_feedback

        self.counter += 1
        ledger = Ledger()
        ledger.enable_journal(self.output / f"cell-{self.counter:06d}" / "calls.jsonl")
        robo._ledger = ledger
        runtime_type = CellRuntime
        budget = getattr(robo, "_execution_budget", None)
        circuit = getattr(robo, "_execution_circuit", None)
        clocks = [budget] if budget is not None else []
        if circuit is not None and circuit.enabled:
            clocks.append(circuit)
        if clocks:
            # Use RPent's cooperative policy trace. Never inject an exception
            # into a native RPC, actuator update, or host receipt journal.
            class TimedRuntime(CellRuntime):
                _until_check = 0

                def raise_if_cancelled(self):
                    super().raise_if_cancelled()
                    self._until_check -= 1
                    if self._until_check <= 0:
                        for clock in clocks:
                            clock.check()
                        self._until_check = 256

                def _sleep(self, seconds):
                    if not math.isfinite(seconds) or seconds < 0:
                        raise ValueError("Invalid policy sleep")
                    super()._sleep(min(seconds, max(0., min(clock.remaining() for clock in clocks))))
                    for clock in clocks:
                        clock.check()

            runtime_type = TimedRuntime
        runtime = runtime_type(robo=robo, ledger=ledger, workspace=self.output / f"cell-{self.counter:06d}", max_cells=None)
        self.active = runtime
        # JSON literals are parsed in the cell, never interpolated as Python expressions.
        import json
        setup = "import json\nctx = json.loads(" + repr(json.dumps(context)) + ")\nobs = json.loads(" + repr(json.dumps(observation)) + ")\nbranch = None\n"
        robo._context = lambda: runtime.globals.get("ctx", context)
        try:
            execution = runtime.run(setup + code)
            feedback = build_feedback(execution, robo=robo, ledger=ledger, feedback="pure", images="none")
            data = clone(feedback.data)
            if where := cell_source(code, data.get('exception'), setup):
                data['submitted_source'] = where
            values = serialized_outputs(runtime.globals.get("ctx", context), runtime.globals.get("branch"))
            if values.get("serialization_error"):
                data["exception"] = str(data.get("exception") or "") + "\nNon-JSON cell output: " + values["serialization_error"]
            return {**data, **values}
        finally:
            runtime.close()
            self.active = None
