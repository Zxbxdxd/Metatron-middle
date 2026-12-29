"""Separate dependency checks from timing, field ownership and physical acceptance."""
from __future__ import annotations

import math
from bisect import bisect_right

STATES = ("rt/lowstate", "rt/brainco/left/state", "rt/brainco/right/state")
COMMANDS = ("rt/lowcmd", "rt/brainco/left/cmd", "rt/brainco/right/cmd")
HAND_LIMIT = 40_000_000
POSE_LIMIT = 120_000_000
GAP = 80_000_000
BODY_PERIOD = 2_500_000
GPU4 = "GPU-0963d349-c85e-a0e5-3615-a16a7b2513f7"
VIO_LAUNCHER = "1cdee018c4e24eada403e066ff8591d61aad86c2947d902892a37e841ecc325b"


def ensure(ok, message):
    if not ok:
        raise ValueError(message)


def endpoints(lines):
    result = {}
    for line in lines:
        name, *fields = line.split()
        ensure(name in STATES + COMMANDS and name not in result and len(fields) == 4, "endpoint_layout")
        wp, rp, ws, rs = map(int, fields)
        ensure(0 <= wp <= ws and 0 <= rp <= rs, "endpoint_counts")
        result[name] = dict(publishers=wp, subscribers=rp, writers_seen=ws, readers_seen=rs)
    ensure(set(result) == set(STATES + COMMANDS), "endpoint_inventory")
    return result


def mode(rc, output):
    line = output.strip().splitlines()
    if rc != 0 or len(line) != 1 or line[0] not in {"CHECK 0 idle", "CHECK 0 occupied"}:
        return "unknown"
    return line[0].split()[-1]


def gpu(result):
    lines = result.strip().splitlines()
    uuid, free, busy = (s.strip() for s in lines[0].split(","))
    ensure(uuid == GPU4 and 0 <= int(busy) <= 100 and int(free) >= 0, "A4_GPU4_identity_or_data")
    return dict(index=4, uuid=uuid, free_mib=int(free), utilization=int(busy),
                active_compute_rows=len(lines)-1, available=len(lines) == 1 and int(free) >= 14336 and int(busy) <= 10)


def poses(rows, failure):
    """Use actual local receive times, never future frames or wall-clock differences between machines."""
    accepted = []
    source_gaps, arrivals, ages = [], [], []
    offset = best = previous = None
    same = 0
    issues = set()
    for t, line in rows:
        fields = line.split()
        ensure(len(fields) == 11 and fields[0] == "V1", "pose_layout")
        ns, wall, sent = map(int, fields[1:4])
        xyzq = tuple(map(float, fields[4:]))
        ensure(min(ns, wall, sent, t) > 0 and 0 <= wall-ns < 1_000_000_000, "pose_clock")
        ensure(all(math.isfinite(x) for x in xyzq) and abs(sum(x*x for x in xyzq[-4:])-1) < .02,
               "pose_quaternion_or_data")
        if previous:
            old, old_sent, old_t, old_values = previous
            ensure(ns >= old and sent > old_sent and t >= old_t and abs(wall-sent-offset) < 5_000_000,
                   "pose_clock_regression_or_jump")
            if ns == old:
                ensure(xyzq == old_values, "pose_duplicate_changed")
                same += 1
                continue
            source_gaps.append(ns - old)
            arrivals.append(t - old_t)
        else:
            offset = wall-sent
        previous = (ns, sent, t, xyzq)
        best = min(t-sent, best) if best is not None else t-sent
        mapped = sent + best - (wall-ns)
        if accepted and mapped <= accepted[-1][1]:
            issues.add("nonadvancing_mapped_time")
            continue
        accepted.append((t, mapped))
        ages.append(t-mapped)
    if failure:
        issues.add(failure)
    if not rows:
        issues.add("no_frames")
    if len(accepted) < 5 or accepted[-1][0] - accepted[0][0] < 1_000_000_000:
        issues.add("short_stream")
    if max(source_gaps, default=0) > GAP or max(arrivals, default=0) > GAP:
        issues.add("gap")
    if max(ages, default=0) > POSE_LIMIT:
        issues.add("stale")
    stat = dict(frames=len(accepted), repeated=same,
                max_source_gap_ms=max(source_gaps, default=0)/1e6,
                max_receive_gap_ms=max(arrivals, default=0)/1e6,
                max_age_lower_bound_ms=max(ages, default=0)/1e6, issues=sorted(issues))
    return stat, accepted


def hand_times(rows):
    best = None
    times = []
    for row in rows:
        t, s = map(int, row[1:3])
        best = min(best, t-s) if best is not None else t-s
        times.append((t, s+best))
    return times


def coverage(lanes, complete, counter_window):
    """Check process and stream boundaries as well as inter-message gaps.
    The native reader waits 5 s for discovery or 6.1 s after the third lane.
    This check concerns the local observation interval, not a control deadline.
    """
    edges={name:(int(rows[0][1]),int(rows[-1][1])) for name,rows in lanes.items() if rows}
    if "B" not in edges:
        return dict(issues=["body_absent"],span_s={},overlap_s=0)
    issues=[]
    end=max(last for _,last in edges.values())
    minimum=6_000_000_000 if complete else 4_000_000_000
    for tag,(a,b) in edges.items():
        if b-a<minimum or end-b>HAND_LIMIT:
            issues.append("truncated_"+tag)
    a,b=edges["B"]
    overlap=0
    if counter_window:
        first, last=counter_window["start_ns"],counter_window["end_ns"]
        overlap=max(0,min(b,last)-max(a,first))
        if counter_window.get("duration_s")!=5 or last-first<5_000_000_000:
            issues.append("counter_duration")
    if overlap<4_000_000_000:
        issues.append("counter_not_concurrent")
    return dict(span_s={tag:(b-a)/1e9 for tag,(a,b) in edges.items()},
                overlap_s=overlap/1e9,issues=issues)


def pairing(lanes, pose):
    """Join only previous arrivals. Compute availability, never a clearance for motor output."""
    history = [hand_times(lanes[k]) for k in ("L", "R")] + [pose]
    times = [[r[0] for r in stream] for stream in history]
    limits = [HAND_LIMIT, HAND_LIMIT, POSE_LIMIT]
    misses = [0, 0, 0]
    peak = [0, 0, 0]
    matched = examined = 0
    last = start = end = None
    for row in lanes["B"]:
        tick = int(row[5])
        if row[8] != row[9] or (last is not None and (tick-last) % 2**32 not in range(1, 2**31)):
            continue
        last = tick
        t = int(row[1])
        if start is None and (not all(times[:2]) or len(pose) < 5 or
                              t < max(times[0][0], times[1][0], pose[4][0])):
            continue
        start = start or t
        end = t
        examined += 1
        valid = True
        for j, seq in enumerate(times):
            i = bisect_right(seq, t)-1
            age = t-history[j][i][1]
            peak[j] = max(peak[j], age)
            if age > limits[j] or age < 0:
                valid = False
                misses[j] += 1
        matched += int(valid)
    return dict(checked_body_ticks=examined, matched=matched, stale=dict(zip(("left", "right", "vio"), misses)),
                peak_age_lower_bound_ms=dict(zip(("left", "right", "vio"), [v/1e6 for v in peak])),
                span_s=(end-start)/1e9 if examined else 0, full=examined > 0 and examined == matched
                and end-start >= 1_000_000_000)


def command_check(ep, counts):
    """Registered publishers can be idle. A quiet probe cannot grant ownership."""
    issues, registered = [], []
    for side, name in zip(("body","left","right"), COMMANDS):
        link = ep[name]
        row = (counts or {}).get(side)
        if link["writers_seen"]:
            registered.append(side)
        if link["writers_seen"] > 1:
            issues.append("multiple_command_writers_"+side)
        if not row:
            issues.append("command_activity_unverified_"+side)
        elif row["samples"] > 0:
            issues.append("external_command_"+side)
        elif (row["lost"] or row["rejected"] or row["incompatible"] or
              row["matches"] != link["writers_seen"] or row["matched_at_end"] != link["publishers"] or
              row["matched_at_end"] != row["matches"] or
              (not row["matches"] and row["first_match_us"] != -1) or
              (row["matches"] and not 0 <= row["first_match_us"] <= 4_000_000)):
            issues.append("command_coverage_incomplete_"+side)
    return issues, registered


def vio_absent(pose, h):
    status=h.get("vio_status")
    if status is not None:
        age=status.get("age_s")
        if type(age) not in (int,float) or not math.isfinite(age) or age < 0 or (
                status.get("ready") is True and age<=5):
            return False
    return (pose.get("frames")==0 and
            set(pose.get("issues",()))=={"no_publisher","short_stream","no_frames"}
            and h.get("vio_launcher_present") is True and h.get("vio_launcher_sha256")==VIO_LAUNCHER)


VIO_ABSENT_ISSUES = {"no_publisher", "short_stream", "no_frames"}
VIO_DEGRADED_ISSUES = {"gap", "stale", "short_stream", "VIO_end_gap", "nonadvancing_mapped_time"}


def vio_restartable(pose, h):
    """Pure VIO is a passive data service. A verified launcher may be restarted
    once when the actual pose stream is absent or degraded, regardless of a
    stale/optimistic status file. Keep reader/parser faults and identity drift
    out of automatic repair."""
    if not (h.get("vio_launcher_present") is True and
            h.get("vio_launcher_sha256") == VIO_LAUNCHER):
        return False
    issues = set(pose.get("issues", ()))
    frames = pose.get("frames", 0)
    if frames == 0:
        return bool(issues) and issues <= VIO_ABSENT_ISSUES
    return bool(issues) and issues <= VIO_DEGRADED_ISSUES


def decide(snapshot):
    """A missing writer is distinct from a live writer with stale readings. No repairs on ambiguous failures."""
    errors = list(snapshot.get("errors", {}))
    coverage_result = snapshot.get("coverage")
    if not coverage_result:
        errors.append("feedback_window_unverified")
    else:
        errors.extend("feedback_"+k for k in coverage_result["issues"])
    notes = []
    repairs = []
    if snapshot.get("mode") != "idle":
        errors.append("mode_"+snapshot.get("mode", "unknown"))
    if not (snapshot.get("gpu") or {}).get("available"):
        errors.append("A4_GPU4_unavailable")
    ep = snapshot.get("endpoints") or {}
    h = snapshot.get("onboard") or {}
    body = snapshot.get("streams", {}).get("body", {})
    state = h.get("service", {})
    if not h.get("stable"):
        errors.append("service_generation_unverified")
    if set(ep) != set(STATES + COMMANDS):
        errors.append("missing_endpoint_inventory")
    else:
        conflicts, registered = command_check(ep, snapshot.get("activity"))
        errors.extend(conflicts)
        notes.extend("command_publisher_registered_"+side for side in registered)
        if ep[COMMANDS[0]]["subscribers"] < 1:
            errors.append("lowcmd_no_subscriber")
        if ep[STATES[0]]["publishers"] != 1:
            errors.append("lowstate_source")
        if any(ep[t]["writers_seen"] > 1 for t in STATES):
            errors.append("multiple_state_sources")
        if any(ep[t]["readers_seen"] != ep[t]["subscribers"] for t in COMMANDS):
            errors.append("command_subscribers_changed")
    if not body.get("rows"):
        errors.append("body_absent")
    else:
        if "imu_norm_range" in body and any(abs(v-1) > .01 for v in body["imu_norm_range"]):
            errors.append("body_imu_invalid")
        for issue in body["issues"]:
            if issue == "dequeue_gap_over_2.5ms_reference":
                notes.append("body_400Hz_dequeue_gaps")
            elif issue == "tick_gap":
                # A non-unit increment alone does not prove transport loss. Keep
                # this as an unresolved continuity issue, never approve control.
                notes.append("body_tick_gap_unresolved")
            else:
                errors.append("body_"+issue)
    if state.get("LoadState") != "loaded":
        errors.append("hand_service_unavailable")
    if len(h.get("usb", [])) < 2:
        errors.append("hand_USB_missing")
    adapters = h.get("hand_adapter") or {}
    verified_adapter = (len(adapters)>=2 and set(adapters).issubset(h.get("usb",[]))
                        and len(set(adapters.values()))==1 and all(adapters.values()))
    if not verified_adapter:
        errors.append("hand_USB_identity_unverified")
    if set(ep) == set(STATES+COMMANDS) and len(h.get("usb", [])) >= 2 and state.get("LoadState") == "loaded":
        down = state.get("ActiveState") in ("inactive", "failed")
        running = state.get("ActiveState") == "active" and state.get("SubState") == "running"
        pid = state.get("MainPID","")
        if not pid.isdecimal() or (running and int(pid)==0) or (down and int(pid)!=0):
            errors.append("hand_service_PID")
        if not down and not running:
            errors.append("hand_service_transition")
        absent = []
        for i, side in enumerate(("left","right"), 1):
            r = snapshot["streams"].get(side, {})
            if not r.get("rows") and not ep[STATES[i]]["writers_seen"] and not ep[COMMANDS[i]]["subscribers"]:
                absent.append(side)
                errors.append("missing_hand_"+side)
            elif not running or r.get("issues") or not r.get("rows") or ep[STATES[i]]["publishers"] != 1 \
                    or ep[COMMANDS[i]]["subscribers"] < 1:
                errors.append("hand_stream_or_endpoint_"+side)
            if side in h["bound"] and (h["bound"][side] not in adapters or side in absent):
                errors.append("binding_contradiction_"+side)
            if side not in h["bound"] and side not in absent:
                notes.append("binding_log_unavailable_"+side)
        if len(set(h["bound"].values())) != len(h["bound"]):
            errors.append("same_hand_port")
        if absent and set(adapters)!=set(h["usb"]):
            errors.append("hand_USB_unrelated_ports")
        if absent and ((running and h.get("logs_accessible") and all(s not in h["workers"] for s in absent)
                        and all(s in h["bound"] and s in h["workers"] for s in ("left","right") if s not in absent))
                       or (down and len(absent) == 2 and not h["workers"])):
            repairs.append("hands")
    pose = snapshot.get("vio") or {}
    if pose.get("issues") or not pose.get("frames"):
        errors.append("vio_unavailable")
        if vio_restartable(pose,h):
            repairs.append("vio")
    if not (snapshot.get("pairing") or {}).get("full"):
        errors.append("feedback_pairing_unverified")
    repairable = {"feedback_pairing_unverified"}
    if "hands" in repairs:
        repairable.update({"missing_hand_left", "missing_hand_right"})
    if "vio" in repairs:
        repairable.add("vio_unavailable")
    if set(errors)-repairable:
        repairs = []
    return dict(dependencies_ok=not errors, blockers=sorted(set(errors)), diagnostic=notes,
                timing_qualified=False, timing_gaps_observed=bool(body.get("issues")),
                command_monitor_required_during_control=True, ownership_acquired=False,
                eligible_repairs=repairs, hardware_ready=False, physical_acceptance=None,
                owner_bound=False, field_submission_allowed=False)
