"""Optional short-circuit for callers prioritising time to a valid grasp.

Full-budget search remains the default. Only complete candidates that have
passed the ordinary pose, contact and sweep checks enter the ranked prefix.
No load, whole-body or physical success is inferred from finding a plan.
"""

from .common import require

KEY = "stop_after_valid"
DESCRIPTION = (
    "Optional count of distinct geometric candidates. End the search once this "
    "many fully checked plans are available, at most min(starts, max_candidates). "
    "Omit to rank the complete budget. An early plan can have lower quality. "
    "The count does not assert load capacity, reachability or measured contact."
)


def validate_search(budget):
    if KEY in budget:
        n = budget[KEY]
        require(
            type(n) is int
            and 1 <= n <= min(budget["starts"], budget["max_candidates"]),
            "invalid_early_stop_count",
            adjustable=[
                "budget.stop_after_valid",
                "budget.max_candidates",
                "budget.starts",
            ],
        )


def enough(plans, budget, duplicate):
    count = budget.get(KEY)
    if count is None or len(plans) < count:
        return False
    if count == 1:
        return True
    # Match final rank order before applying the same non-transitive duplicate
    # predicate. A newly found better candidate can suppress earlier neighbours.
    selected = []
    for row in sorted(plans, key=lambda p: -p["preview"]["rank_score"]):
        if any(duplicate(row, s) for s in selected):
            continue
        selected.append(row)
        if len(selected) == count:
            return True
    return False


def report(budget, tried, reached, timeout):
    if KEY not in budget:
        return {}
    return {
        "search": {
            "requested_count": budget[KEY],
            "valid_count_reached": reached,
            "early_stop": reached and tried < budget["starts"],
            "starts_evaluated": tried,
            "starts_limit": budget["starts"],
            "stop_reason": "time_limit"
            if timeout
            else ("valid_count" if reached else "available_starts"),
            "ranking_scope": "evaluated_prefix",
            "load_verified": False,
            "execution_verified": False,
        }
    }
