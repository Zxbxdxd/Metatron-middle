"""An opt-in condition on early search termination for a loaded task.

Never label the physical outcome. Cases without valid support for the estimate,
including unobserved contact patches, use the full ordinary geometric ranking.
"""

import math

from .anytime import KEY
from .anytime import enough as geometric_count
from .anytime import report as count_report
from .common import require

THRESHOLD = "stop_min_capacity"
SCHEMA = {
    "type": "number",
    "minimum": 1.0,
    "maximum": 100.0,
    "description": (
        "Optional condition on stop_after_valid. The top ranked plan must have no "
        "masked contact and a complete input model whose conservative estimated "
        "capacity relative to the requested task wrench reaches this threshold. "
        "This is an early return preference only. If unmet, return the ordinary "
        "full-budget ranking, flagging the unmet preference. Never proves execution."
    ),
}


def validate(budget):
    if THRESHOLD in budget:
        v = budget[THRESHOLD]
        require(
            KEY in budget and type(v) in (int, float) and 1.0 <= v <= 100.0,
            "invalid_capacity_early_stop",
            adjustable=["budget.stop_after_valid", "budget.stop_min_capacity"],
        )


def condition(candidate, threshold):
    """No confidence conversion from a force vector, contact or pose."""
    if not candidate:
        return "no_candidate"
    p = candidate["preview"]
    if p.get("occluded_contact_digits") != []:
        return "occlusion_or_visibility_unknown"
    load = p.get("estimated_load") or {}
    if load.get("unknown") != []:
        return "incomplete_load_inputs"
    cap = load.get("relative_capacity")
    low = load.get("low") or {}
    residual = low.get("equilibrium_residual")
    if (
        type(cap) not in (int, float)
        or not math.isfinite(cap)
        or cap < 0.0
        or low.get("capacity") != cap
        or type(residual) not in (int, float)
        or not 0.0 <= residual <= 1.0e-6
    ):
        return "capacity_unavailable"
    return (
        "estimated_threshold_met" if cap >= threshold else "estimated_threshold_not_met"
    )


def top(plans):
    return max(plans, key=lambda p: p["preview"]["rank_score"], default=None)


def enough(plans, budget, duplicate):
    if not geometric_count(plans, budget, duplicate):
        return False
    threshold = budget.get(THRESHOLD)
    return (
        threshold is None
        or condition(top(plans), threshold) == "estimated_threshold_met"
    )


def report(plans, budget, tried, reached, timeout, duplicate):
    details = count_report(budget, tried, reached, timeout)
    if THRESHOLD in budget:
        summary = details["search"]
        summary["valid_count_reached"] = geometric_count(plans, budget, duplicate)
        summary["requested_minimum_capacity"] = budget[THRESHOLD]
        summary["top_capacity_condition"] = condition(top(plans), budget[THRESHOLD])
        if reached:
            summary["stop_reason"] = "valid_count_and_estimated_capacity"
    return details
