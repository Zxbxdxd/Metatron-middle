"""Offline evidence only. Read pinned, closed files, never create a DDS participant."""
from __future__ import annotations

from datetime import datetime, timedelta, timezone
import hashlib
import json
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[3]
sys.path.insert(0, str(ROOT / "hardware/chair_onecode/phase1/rx400"))
import phase_bound  # existing exact integer-phase sweep and 300 independent brute-force tests

WINDOWS = {
    "chair3-read-ar8a4s10": "5dfe970aa2312e61a01095b0fffe3dc04fea658d606b7bebd16d5235ee302815",
    "chair3-read-q93c96ls": "6aad384db29a5ef62dd2ab11b9d39163fecf1900b43341b2c9144c60327f98cd",
    "chair3-read-ipsnrj5h": "01d0cf3512523d6ef53cf09b08c99184bda86ca894174a42d4982696f0bfaf65",
    "chair3-read-79bmdlmx": "d7321c01cc776abb673c99f8f9200a6c74c72a3b3adbe19f45265d5c30e5802c",
}
SIDE = {"B": "body", "L": "left", "R": "right"}
PERIOD = 2_500_000
HAND = 40_000_000
LEGACY_R2 = 8_000_000


def need(ok, reason):
    if not ok:
        raise ValueError(reason)


def sha(data):
    return hashlib.sha256(data).hexdigest()


def encode(data):
    def convert(x):
        if isinstance(x, np.generic):
            return x.item()
        if isinstance(x, np.ndarray):
            return x.tolist()
        raise TypeError(type(x))
    return json.dumps(data, ensure_ascii=False, allow_nan=False, indent=2, sort_keys=True, default=convert) + "\n"


def taipei(ns):
    d = datetime.fromtimestamp(ns // 10**9, timezone(timedelta(hours=8)))
    return d.strftime("%Y-%m-%dT%H:%M:%S.") + ("%09d" % (ns % 10**9)) + "+08:00"


def parse(data, begin, end):
    lanes = {k: [] for k in SIDE}
    last = begin
    for row in data.decode("ascii").splitlines():
        t = row.split()
        need(len(t) >= 5 and t[0] in lanes, "row format")
        lane = t[0]
        a, s, conflict, size = map(int, t[1:5])
        need(last <= a <= end and 0 < s < 2**63, "clock bounds or ordering")
        last = a
        need(conflict in (0, 1), "conflict flag")
        count, first = (29, 17) if lane == "B" else (6, 5)
        need(size == count and len(t) == first + count * 4, "channel layout")
        if lane == "B":
            need(all(0 <= int(v) <= 0xffffffff for v in t[5:10]), "body counters")
        need(all(0 <= int(v) <= 0xffffffff for v in t[first+3::4]), "device flags")
        lanes[lane].append(t)
    return lanes


def intervals(t, limit):
    dt = np.diff(t)
    if not len(dt):
        return dict(pairs=0)
    peak = int(np.argmax(dt))
    return dict(pairs=len(dt), equal=int(sum(dt == 0)), backwards=int(sum(dt < 0)),
                above_limit=int(sum(dt > limit)), limit_ms=limit / 1e6,
                p99_ms=float(np.quantile(dt, .99) / 1e6), max_ms=int(dt[peak]) / 1e6,
                max_after_row_zero_based=peak, first_to_last_ms=int(t[-1]-t[0]) / 1e6)


def phase(t):
    # Discard both incomplete edges. A sample becomes available at local batch dequeue.
    # Even reuse, zero transit time and zero compute are allowed for this optimistic bound.
    count = int((t[-1] - t[0]) // PERIOD - 2)
    if count <= 0:
        return None
    return phase_bound.sweep(t, t + PERIOD, int(t[0]) + PERIOD, 0, count, PERIOD)


def analyze(lane, rows):
    if not rows:
        return dict(rows=0, measured=False, issues=["no_samples"])
    body = lane == "B"
    limit = PERIOD if body else HAND
    issues = []
    if len(rows) < 2:
        issues.append("no_interval")
    a, s, conflict = np.array([r[1:4] for r in rows], dtype=np.int64).T
    if conflict.any():
        issues.append("publisher_changed")
    if np.any(np.diff(s) <= 0):
        issues.append("source_not_advancing")
    if np.any(np.diff(a) > limit):
        issues.append("dequeue_gap_over_2.5ms_reference" if body else "dequeue_gap_over_40ms_reference")
    if np.any(np.diff(s) > limit):
        issues.append("source_gap_over_reference")
    first = 17 if body else 5
    v = np.array([r[first:] for r in rows], dtype=float).reshape(len(rows), -1, 4)
    need(np.isfinite(v).all(), "nonfinite state")
    if v[:, :, 3].any():
        issues.append("device_flag")
    # Only subtract a running minimum within this lane. Never subtract timestamps across devices.
    delta = a - s
    out = dict(rows=len(rows), measured=True, issues=issues, channels=v.shape[1],
               dequeue=intervals(a, limit), source=intervals(s, limit),
               publisher_conflict_rows=int(np.count_nonzero(conflict)),
               flagged_rows=int(np.count_nonzero(v[:, :, 3].any(axis=1))),
               q_span_max=float(np.ptp(v[:, :, 0], axis=0).max()),
               dq_abs_max=float(np.abs(v[:, :, 1]).max()), q_all_zero=not v[:, :, 0].any(),
               relative_delay_peak_ms=None if conflict.any() or np.any(np.diff(s) <= 0)
               else int((delta - np.minimum.accumulate(delta)).max()) / 1e6)
    if not body:
        if np.any((v[:,:,0] < 0) | (v[:,:,0] > 1)):
            issues.append("normalized_position_out_of_range")
        out.update(q_min=v[:, :, 0].min(axis=0), q_max=v[:, :, 0].max(axis=0),
                   dq_all_zero=not v[:, :, 1].any(),
                   tau_est_min=v[:, :, 2].min(axis=0), tau_est_max=v[:, :, 2].max(axis=0))
        return out

    tick, machine, pr, recorded, computed = np.array([r[5:10] for r in rows], dtype=np.int64).T
    imu = np.array([r[10:17] for r in rows], dtype=float)
    need(np.isfinite(imu).all(), "nonfinite imu")
    norm = np.linalg.norm(imu[:, :4], axis=1)
    dr = (np.diff(tick) + 2**31) % 2**32 - 2**31
    bad = recorded != computed
    if bad.any():
        issues.append("crc")
    if np.any(dr < 0):
        issues.append("tick_regression")
    if np.any(dr > 1):
        issues.append("tick_gap")
    if len(set(machine)) != 1 or np.any(pr != 0):
        issues.append("mode_change_or_nonzero_pr")
    out.update(crc_match=int(sum(~bad)), machine=sorted(set(machine)), pr=sorted(set(pr)),
               first_tick=tick[0], last_tick=tick[-1], repeated_tick_pairs=int(sum(dr == 0)),
               repeated_tick_but_crc_changed=int(sum((dr == 0) & (np.diff(recorded) != 0))),
               regressions=int(sum(dr < 0)), skipped_ticks=int(np.maximum(0, dr-1).sum()),
               imu_norm_range=[norm.min(), norm.max()], gyro_norm_peak=np.linalg.norm(imu[:, 4:], axis=1).max(),
               leg_tau_est_abs_peak=float(np.abs(v[:, :12, 2]).max()),
               gaps_over_legacy_r2_8ms=int(sum(np.diff(a) > LEGACY_R2)))
    if not (bad.any() or conflict.any() or np.any(dr < 0) or np.any(np.diff(s) <= 0)):
        distinct = np.r_[True, dr > 0]
        out.update(advancing_ticks=int(sum(distinct)), advancing_dequeue=intervals(a[distinct], PERIOD),
                   advancing_source=intervals(s[distinct], PERIOD),
                   optimistic_all_rows=phase(a), optimistic_advancing_ticks=phase(a[distinct]))
    return out


def validate_receipt(receipt, raw, stderr):
    need(receipt["schema"] == "stationary-dds-receipt/1" and receipt["raw_sha256"] == sha(raw),
         "unbound data")
    need(all(receipt[k] == 0 for k in ("physical_commands", "captures", "mode_changes", "retries"))
         and all(receipt[k] is False for k in ("control_acquired", "vio_observed", "motion_authorized",
                                                "hardware_ready")), "scope")
    failed = (receipt["exit"] == 1 and receipt.get("fault") == "state window incomplete"
              and stderr == b"incomplete stream discovery\n")
    completed = receipt["exit"] == 0 and "fault" not in receipt and not stderr
    need(failed or completed, "unexpected terminal condition")
    need(receipt["reader"] == sha((HERE / "field_read.py").read_bytes()), "reader mismatch")
    for path, pin in receipt["pins"].items():
        f = ROOT / path
        need(f.resolve() == f and ROOT in f.parents and sha(f.read_bytes()) == pin, "changed reader input")


def summarize(folder, receipt_sha):
    source = (folder / "receipt.json").read_bytes()
    need(sha(source) == receipt_sha, "receipt changed")
    receipt = json.loads(source)
    raw, stderr = (folder / "states.txt").read_bytes(), (folder / "stderr.log").read_bytes()
    validate_receipt(receipt, raw, stderr)
    lanes = parse(raw, receipt["started_ns"], receipt["ended_ns"])
    missing = [SIDE[k] for k in lanes if not lanes[k]]
    need(bool(missing) == (receipt["exit"] != 0), "discovery result does not match observations")
    overlap = None
    if not missing:
        start = max(int(rows[0][1]) for rows in lanes.values())
        end = min(int(rows[-1][1]) for rows in lanes.values())
        overlap = max(end-start, 0) / 1e6
    return dict(folder=str(folder.relative_to(ROOT)), receipt_sha256=receipt_sha,
                raw_sha256=sha(raw), stderr_sha256=sha(stderr), exit=receipt["exit"],
                started=taipei(receipt["started_wall_ns"]), ended=taipei(receipt["ended_wall_ns"]),
                process_elapsed_s=(receipt["ended_ns"]-receipt["started_ns"])/1e9,
                streams={SIDE[k]: analyze(k, v) for k, v in lanes.items()},
                missing=missing, overlap_ms=overlap, hardware_ready=False,
                result="incomplete_stream_discovery" if missing else "three_streams_recorded_only",
                physical_commands=0, captures=0, mode_changes=0, vio_observed=False, retries=0,
                control_acquired=False)


def review():
    phase_bound.test()
    return dict(schema="stationary-passive-review/1", interpretation="historical numeric files only",
                windows=[summarize(ROOT / "data/hardware" / name, pin) for name, pin in WINDOWS.items()],
                body_reference_ns=PERIOD, hand_reference_ns=HAND, legacy_r2_body_freshness_ns=LEGACY_R2,
                phase_sweep_bruteforce_checks=300, controlled_stand_attempts=0, grip_attempts=0,
                observed_grip=None, field_interruption_rate=None, hardware_ready=False)


if __name__ == "__main__":
    sys.stdout.write(encode(review()))
