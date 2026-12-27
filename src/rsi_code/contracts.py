"""Immutable JSON program contracts and three-valued, read-only predicates."""

from __future__ import annotations

import ast
import copy
import hashlib
import json
import math
from typing import Any


def canonical(value: Any) -> str:
    return json.dumps(value, ensure_ascii=False, sort_keys=True, separators=(",", ":"), allow_nan=False)


def clone(value: Any) -> Any:
    return json.loads(canonical(value))


def digest(value: Any) -> str:
    return hashlib.sha256(canonical(value).encode()).hexdigest()


class ContractError(ValueError):
    pass


class Program:
    """Versioned source bundle: Python orchestration (v2), or historical v1 DSL.

    Cell code receives robo, obs and ctx, and may set branch and JSON ctx values.
    Every invocation starts a fresh namespace. Runtime does not persist the stack.
    """

    def __init__(self, document: dict):
        self._doc = clone(document)
        d = self._doc
        if d.get("schema_version") not in (1, 2) or not isinstance(d.get("task_id"), str):
            raise ContractError("Expected schema_version=1 or 2 and task_id")
        if d["schema_version"] == 2:
            validate_orchestration(d.get("code"))
        if "navigation_clearance" in d and (d["schema_version"] != 2 or type(d["navigation_clearance"]) is not bool):
            raise ContractError("navigation_clearance is a boolean for schema_version=2")
        if "planning" in d:
            from .planning import STAGEWISE_CODE
            planning = d["planning"]
            if (d["schema_version"] != 2 or not isinstance(planning, dict)
                    or planning.get("mode") != "stagewise" or type(planning.get("complete")) is not bool
                    or not isinstance(planning.get("overall_intent"), str)
                    or d["code"] != STAGEWISE_CODE):
                raise ContractError("Stagewise planning requires the fixed driver, overall_intent and complete boolean")
        if not isinstance(d.get("dependencies"), dict) or not d["dependencies"]:
            raise ContractError("Explicit backend/code dependencies are required")
        stages = d.get("stages")
        if not isinstance(stages, list) or not stages:
            raise ContractError("At least one stage is required")
        if d.get("initial_observation_required"):
            from .planning import initial_stage
            initial = initial_stage(d["dependencies"].get("simulation_space") == "full_truth")
            if stages[0] != initial:
                raise ContractError("Initial RGB stage must be retained unchanged as the first stage")
            if not d.get("planning") and not d["code"].startswith(f"task.run_stage({initial['id']!r})\n"):
                raise ContractError("Full task source must execute the initial RGB stage first")
        stage_ids = set()
        for stage in stages:
            self._unit(stage)
            if d["schema_version"] == 2:
                validate_orchestration(stage.get("code"))
            if stage["id"] in stage_ids:
                raise ContractError("Duplicate stage id")
            stage_ids.add(stage["id"])
            cells = stage.get("cells")
            if not isinstance(cells, list) or not cells:
                raise ContractError("A stage must contain cells")
            ids = set()
            for cell in cells:
                self._unit(cell)
                if cell["id"] in ids:
                    raise ContractError("Duplicate cell id within stage")
                ids.add(cell["id"])
                if not isinstance(cell.get("code"), str) or not cell["code"].strip():
                    raise ContractError("Executable Python cell source required")
                ast.parse(cell["code"])
                if d["schema_version"] == 2 and cell.get("branches"):
                    raise ContractError("v2 branches belong in stage Python; use the cell's returned branch value")
            for cell in cells:
                branches = cell.get("branches", {})
                if not isinstance(branches, dict) or any(v not in ids and v != "$end" for v in branches.values()):
                    raise ContractError("Branch target must be a cell in this stage or $end")
        self.version = digest(d)

    @property
    def schema_version(self):
        return self._doc["schema_version"]

    @staticmethod
    def _unit(unit):
        if not isinstance(unit.get("id"), str) or not unit["id"] or "/" in unit["id"]:
            raise ContractError("Unit id must be a nonempty name without /")
        for key in ("pre", "post"):
            if key not in unit:
                raise ContractError("Both entry and completion predicates are required")
            validate_predicate(unit[key])
        validate_predicate(unit.get("invariant", {"const": True}))

    @property
    def document(self):
        return clone(self._doc)

    @property
    def dependencies(self):
        return clone(self._doc["dependencies"])

    @property
    def stages(self):
        return copy.deepcopy(self._doc["stages"])

    def unit_version(self, stage_id: str, cell_id: str | None = None):
        stage = next(s for s in self._doc["stages"] if s["id"] == stage_id)
        unit = stage if cell_id is None else next(c for c in stage["cells"] if c["id"] == cell_id)
        value = {"unit": unit, "dependencies": self.dependencies}
        if self.schema_version == 2:
            value["execution_protocol"] = "python-orchestration/2"
            if self._doc.get("navigation_clearance"):
                value["navigation_clearance"] = True
            if cell_id is not None:
                # A cell is checked under its containing stage's contracts.
                value["stage_contract"] = {k: stage[k] for k in ("pre", "post", "invariant") if k in stage}
        return digest(value)


def validate_orchestration(code):
    """Keep upper Python deterministic and effect-free except recorded host calls.

    This is an API discipline for trusted generated code, not a security sandbox.
    Physical effects are available exclusively inside cells via the normal facade.
    """
    if not isinstance(code, str) or not code.strip():
        raise ContractError("Executable Python task/stage source required for schema v2")
    tree = ast.parse(code)
    for node in ast.walk(tree):
        if isinstance(node, (ast.Import, ast.ImportFrom, ast.AsyncFunctionDef, ast.Await,
                             ast.AsyncFor, ast.AsyncWith, ast.ClassDef, ast.Global, ast.Nonlocal)):
            raise ContractError("Upper Python uses pure functions/if/for/while and the supplied task/stage API; imports and external effects are unavailable")
        if isinstance(node, ast.Attribute) and (node.attr.startswith("_") or isinstance(node.ctx, (ast.Store, ast.Del))):
            raise ContractError("Private attributes and attribute mutation are unavailable in upper Python")
        if isinstance(node, ast.Name) and (node.id.startswith("__") or (node.id in ("ctx", "task", "stage") and isinstance(node.ctx, (ast.Store, ast.Del)))):
            raise ContractError("Mutate ctx entries; do not replace ctx/task/stage or access private runtime names")
        if isinstance(node, ast.ExceptHandler) and node.type is None:
            raise ContractError("Bare except is unavailable; execution failures must reach the runner")


def validate_predicate(p):
    if not isinstance(p, dict) or len(p) != 1:
        raise ContractError("A predicate must contain exactly one operator")
    op, arg = next(iter(p.items()))
    if op == "const" and (arg is True or arg is False or arg is None):
        return
    if op in ("all", "any") and isinstance(arg, list) and arg:
        for child in arg:
            validate_predicate(child)
        return
    if op == "not":
        validate_predicate(arg)
        return
    if op in ("eq", "ne", "lt", "le", "gt", "ge", "distance_le") and isinstance(arg, list) and len(arg) == (3 if op == "distance_le" else 2):
        for value in arg:
            if isinstance(value, dict) and (set(value) != {"path"} or not isinstance(value["path"], str)):
                raise ContractError("Predicate references use {path: obs.x or ctx.x}")
        return
    raise ContractError("Invalid predicate: " + str(op))


def evaluate(p: dict, observation: dict, context: dict) -> bool | None:
    """Missing measurements remain unknown; they cannot become success via negation."""
    op, arg = next(iter(p.items()))
    if op == "const":
        return arg
    if op in ("all", "any"):
        values = [evaluate(c, observation, context) for c in arg]
        if op == "all":
            return False if False in values else None if None in values else True
        return True if True in values else None if None in values else False
    if op == "not":
        value = evaluate(arg, observation, context)
        return None if value is None else not value

    def resolve(value):
        if not isinstance(value, dict):
            return value
        parts = value["path"].split(".")
        current = {"obs": observation, "ctx": context}
        for part in parts:
            current = current[int(part)] if isinstance(current, list) else current[part]
        return current

    try:
        values = [resolve(v) for v in arg]
        if op not in ("eq", "ne") and any(v is None for v in values):
            return None
        a, b = values[:2]
        if op == "distance_le":
            if len(a) != len(b) or not a:
                return None
            return math.dist(a, b) <= values[2]
        return {"eq": lambda: a == b, "ne": lambda: a != b,
                "lt": lambda: a < b, "le": lambda: a <= b,
                "gt": lambda: a > b, "ge": lambda: a >= b}[op]()
    except (KeyError, IndexError, TypeError, ValueError):
        return None
