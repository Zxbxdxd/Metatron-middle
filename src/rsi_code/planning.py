"""Small, evidence-linked planning context; no semantic or geometric inference."""

from .contracts import clone
from .observation_feedback import instance_query


STAGEWISE_CODE = "for stage_id in task.stage_ids():\n    task.run_stage(stage_id)"
INITIAL_STAGE_ID = "__initial_rgb"


def initial_stage(full_truth=False):
    if full_truth:
        ready = {"eq": [{"path": "ctx.initial_truth_status"}, "scene_truth_measured"]}
        return {"id": "__initial_truth", "pre": {"const": True}, "post": ready,
                "code": "stage.run_cell('measure')", "cells": [
                    {"id": "measure", "pre": {"const": True}, "post": ready,
                     "code": "ctx['initial_truth_status'] = robo.call('scene_truth')['status']"}]}
    ready = {"eq": [{"path": "ctx.initial_rgb.status"}, "captured"]}
    return {"id": INITIAL_STAGE_ID, "pre": {"const": True}, "post": ready,
            "code": "stage.run_cell('capture')", "cells": [
                {"id": "capture", "pre": {"const": True}, "post": ready,
                 "code": "result = robo.call('observe', mode='capture')\n"
                         "ctx['initial_rgb'] = result['observation']['vision']"}]}


class PlanningContext:
    """Agent-authored semantics are separate from executable cell ctx.

    Evidence and annotations travel with physical checkpoints. Frozen execution
    starts empty and collects new evidence, never importing exploration annotations.
    """
    categories = ("objects", "relations", "states", "unknowns")

    def __init__(self):
        self.restore(None)

    def restore(self, value):
        # A content-addressed snapshot sorts IDs and coalesces identical calls.
        # Keep current execution order separately, never across recovery.
        self.atomic_order = []
        self.value = clone(value) if value else {
            "schema_version": 1, **{k: {} for k in self.categories}, "evidence": {}}

    def snapshot(self):
        return clone(self.value)

    def record(self, store, source, value, *, attempt=None):
        payload = {"source": source, "attempt_id": attempt, "value": clone(value)}
        ident = store.put(payload)
        if source.startswith("atomic:") and attempt is not None:
            self.atomic_order.append(ident)
        references = {"frame_id": [], "observation_id": [], "time_s": []}

        def visit(item):
            if isinstance(item, dict):
                for key, child in item.items():
                    if key in references and isinstance(child, (str, int, float)) and child not in references[key]:
                        references[key].append(child)
                    visit(child)
            elif isinstance(item, list):
                for child in item:
                    visit(child)
        visit(value)
        self.value["evidence"][ident] = {"artifact": ident, "source": source,
                                            "attempt_id": attempt, **references}
        if source == "atomic:prepare_grasp":
            self.value["evidence"][ident]["candidate_ids"] = [
                row["candidate_id"] for row in (value.get("assessments") or [])
                if isinstance(row, dict) and isinstance(row.get("candidate_id"), str)]
        if source == "atomic:plan_grasp_approach" and isinstance(value.get("candidate_id"), str):
            self.value["evidence"][ident]["candidate_id"] = value["candidate_id"]
        if source == "atomic:observe" and value.get("object_id"):
            query = instance_query(value, (value.get("observation") or {}).get("objects", {}))
            if query:
                self.value.setdefault("last_object_queries", {})[value["object_id"]] = {
                    **query, "evidence_id": ident}
        return ident

    def update(self, patch):
        """Upsert labelled claims; an empty detection never creates absence facts."""
        if not isinstance(patch, dict) or set(patch) - set(self.categories):
            raise ValueError("Context updates use objects, relations, states and unknowns only")
        candidate = self.snapshot()
        for category, entries in patch.items():
            if not isinstance(entries, list):
                raise ValueError("Each context category is a list of records")
            for entry in entries:
                if not isinstance(entry, dict) or not isinstance(entry.get("id"), str) or not entry["id"]:
                    raise ValueError("Each record requires a stable id")
                if not isinstance(entry.get("statement"), str) or not entry["statement"].strip():
                    raise ValueError("Each record requires a statement")
                label = entry.get("epistemic")
                if label not in ("observed", "inferred", "unknown") or (category == "unknowns" and label != "unknown"):
                    raise ValueError("Use observed/inferred/unknown; unknowns must remain unknown")
                evidence = entry.get("evidence", [])
                if not isinstance(evidence, list) or any(not isinstance(e, str) or e not in candidate["evidence"] for e in evidence):
                    raise ValueError("Evidence must reference this checkpoint's available evidence IDs")
                if label != "unknown" and not evidence:
                    raise ValueError("Observed and inferred claims require evidence")
                if label == "inferred" and not entry.get("reason"):
                    raise ValueError("Inferences require a reason, not an observation label")
                candidate[category][entry["id"]] = clone(entry)
        self.value = candidate
        return self.snapshot()
