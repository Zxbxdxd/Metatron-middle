"""Read-only checks on mock post-task evidence. No owner, action or authorization API."""
from rsi_code.contracts import digest
from bridge3.contracts import require


def reconcile(session, records=()):
    """A stopped simulation is not a field hold. Only check side-channel fixture receipts.

    Neither a successful reconciliation nor an empty list can reopen Session.
    These records are normalized test data, not a field wire format or credentials.
    """
    require(session.finished, "task_still_active")
    status = session.custody()
    result = dict(source="no_followup" if not records else "fixture_only",
                  matched_hold=False, matched_exit=None, locked=status["locked"],
                  robot_evidence=False, dispatch_enabled=False, device_commands=0)
    if not records:
        return result
    require(status["phase"]=="grip" and not status["uncertain"] and not status["locked"],
            "unresolved_terminal")
    event = session.journal[-1]
    require(event["tool"]=="move_bimanual" and event["confirmed"], "missing_final_action")
    last = event["end_ns"]
    for entry in records:
        require(result["matched_exit"] is None and entry["session"] == session.session
                and entry["lease"] == session.ready.lease and entry["terminal"] == event["response_digest"]
                and entry["body_owner"] == "Metatron" and entry["hand_owner"] == "Revo2"
                and type(entry["time_ns"]) is int and entry["time_ns"] > last, "unpaired_owner_receipt")
        require(entry["fresh"] is entry["paired"] is entry["exclusive"] is True
                and entry["protection"] is False and entry["acknowledged"] is True,
                "owner_confirmation_unknown")
        operation = entry["operation"]
        if operation == "holding":
            require(entry["both_hands"] is True and entry["body_stream"] is True
                    and entry["finger_stream"] is True, "incomplete_hold")
            result["matched_hold"] = True
        else:
            require(operation in ("handback","damping_exit"), "unknown_exit")
            permission = entry["authorization"]
            require(permission["independent"] is True and permission["operation"] == operation
                    and permission["session"] == session.session and permission["lease"] == session.ready.lease
                    and permission["terminal"] == event["response_digest"]
                    and digest(permission) != digest(event["approval_scope"])
                    and last <= permission["issued_ns"] <= entry["time_ns"] < permission["expires_ns"],
                    "exit_not_separately_confirmed")
            result["matched_exit"] = operation
        last = entry["time_ns"]
    return result
