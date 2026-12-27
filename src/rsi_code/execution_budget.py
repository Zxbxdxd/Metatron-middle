"""Host admission limits for exploration and the separate demonstrated-task clock."""

from __future__ import annotations

from dataclasses import dataclass
import json
import math
import os
import re
import sys
from threading import RLock
import time


VERSION = "rsi-execution-time/1"
FRAME_POLICY = "single_exposure_per_action_state"
# Simulation admission guard, not a modifiable trajectory parameter or an arm speed.
MAX_DISPATCH_HZ = 50
MAX_PHASES = 8  # limit already enforced by align_demo_motion
MOVES = frozenset(
    {
        "move_base",
        "move_hand",
        "grasp_object",
        "lift_grasp",
        "recover_grasp",
        "release_object",
        "fill_kettle",
        "push_object",
        "manipulate_articulation",
        "execute_hand_trajectory",
        "set_hand_joints",
        "place_held_object",
        "approach_grasp",
        "push_segment",
    }
)


class BudgetExceeded(RuntimeError):
    """A terminal experiment condition. Do not undo or repeat an uncertain call."""


class RequestRefused(ValueError):
    """No dispatch. The caller can still use existing evidence and time."""


def number(v):
    return type(v) in (float, int) and math.isfinite(v)


class CircuitOpen(RuntimeError):
    """The exploration task has ended. No new dispatch or automatic recovery."""


# Provisional resource limits, independent of the demonstrated task's acceptance.
# Baseline 1.0 I group, 13 online successes: at most 89 RPent starts (including
# wrappers), 16 preparations, 32 move_hand and 3554 s wall. The i201/ref and
# i204/blind loops cost 2115.44/25 vs 1675.90/312 s per skill on average.
# Other search/preview weights are conservative proxies, not measured timings.
DEFAULT_EXECUTION_LIMITS = {
    "enabled": True,
    "max_calls": 192,
    "max_cost": 512,
    "max_wall_s": 5400,
    "default_weight": 1,
    "weights": dict.fromkeys((
        "prepare_grasp", "synthesize_grasps", "plan_grasp_approach",
        "preview", "preview_bimanual", "preview_held_placement",
        "plan_bimanual", "hand_pair_candidates",
    ), 16),
    "per_skill": {
        "prepare_grasp": 20, "synthesize_grasps": 20, "plan_grasp_approach": 24,
        "preview": 24, "preview_bimanual": 24, "preview_held_placement": 24,
        "move_hand": 96,
    },
}


class ExecutionCircuitBreaker:
    """One serial explore runner, across cells, revisions and model turn gaps.

    Count host leaf dispatches, including failed/uncertain attempts. Skip replay,
    composite wrappers, telemetry and implicit host checks. Explicit capture via
    call('observe') is a skill. Never restore this state from a checkpoint.
    """

    def __init__(self, overrides=None, *, now=None):
        if overrides is None:
            overrides = {}
        if not isinstance(overrides, dict) or overrides.keys() - DEFAULT_EXECUTION_LIMITS.keys():
            raise ValueError("Unknown or invalid execution limits")
        limits = {**DEFAULT_EXECUTION_LIMITS, **overrides}
        if type(limits["enabled"]) is not bool:
            raise ValueError("enabled must be boolean")
        for field in ("max_calls", "max_cost", "default_weight"):
            if type(limits[field]) is not int or limits[field] < 1:
                raise ValueError(f"{field} must be a positive integer")
        wall = limits["max_wall_s"]
        if type(wall) not in (int, float) or not 0 < wall <= sys.float_info.max:
            raise ValueError("max_wall_s must be positive and finite")
        for field in ("weights", "per_skill"):
            entries = limits[field]
            minimum = 1 if field == "weights" else 0
            if not isinstance(entries, dict) or any(
                not isinstance(k, str) or not k.strip() or type(v) is not int or v < minimum
                for k, v in entries.items()
            ):
                raise ValueError(f"{field} requires skill names and integers >= {minimum}")
            limits[field] = {**DEFAULT_EXECUTION_LIMITS[field], **entries}
        self._limits = limits
        self.clock = time.monotonic if now is None else now
        self.start = self._final_elapsed = None
        self.calls = self.cost = 0
        self.by_skill = {}
        self.stopped = self.trigger = None
        self._lock = RLock()

    @classmethod
    def from_options(cls, text=None, *, preview_bimanual_limit=None):
        """Only the host CLI or environment may override the defaults."""
        if text is None:
            text = os.environ.get("RSI_EXECUTION_LIMITS", "{}")
        options = json.loads(text)
        if not isinstance(options, dict):
            raise ValueError("Expected a JSON object for execution limits")
        if preview_bimanual_limit is not None:
            # The A4 demo worker has a larger preview allowance. Keep the same
            # per-preview cost and non-preview headroom. Explicit host limits win.
            defaults = DEFAULT_EXECUTION_LIMITS
            extra = preview_bimanual_limit - defaults["per_skill"]["preview_bimanual"]
            options.setdefault("max_cost", defaults["max_cost"] + extra * defaults["weights"]["preview_bimanual"])
            per_skill = options.setdefault("per_skill", {})
            if isinstance(per_skill, dict):
                per_skill.setdefault("preview_bimanual", preview_bimanual_limit)
        return cls(options)

    @property
    def enabled(self):
        return self._limits["enabled"]

    def describe(self):
        return dict(self._limits, protocol="rsi-execution-circuit/1",
                    weights=dict(self._limits["weights"]), per_skill=dict(self._limits["per_skill"]))

    def begin(self):
        if self.start is None:
            self.start = self.clock()

    def elapsed(self):
        if self._final_elapsed is not None:
            return self._final_elapsed
        return 0.0 if self.start is None else self.clock() - self.start

    def check(self, skill=None):
        with self._lock:
            if self.stopped:
                raise CircuitOpen(self.stopped)
            if self.enabled:
                elapsed = self.elapsed()
                if elapsed >= self._limits["max_wall_s"]:
                    self._stop("max_wall_s", skill, elapsed, 0, self._limits["max_wall_s"])
                return elapsed

    def before(self, name, *, composite=False):
        """Preflight before exposure, demo counters, intents or ledger mutation."""
        self.begin()  # Also cover direct Robot dispatch outside a Runner.
        self.check(name)
        if self._final_elapsed is not None:
            raise RequestRefused("Exploration already finished")
        limits = self._limits
        weight = limits["weights"].get(name, limits["default_weight"])
        if self.enabled:
            if self.calls >= limits["max_calls"]:
                self._stop("max_calls", name, self.calls, 1, limits["max_calls"])
            limit = limits["per_skill"].get(name)
            used = self.by_skill.get(name, 0)
            if not composite and limit is not None and used >= limit:
                self._stop("per_skill", name, used, 1, limit)
            # The next child is data-dependent. Reject a wrapper only when
            # there is no room for even one unit, then check every real child.
            increment = 1 if composite else weight
            if self.cost + increment > limits["max_cost"]:
                self._stop("max_cost", name, self.cost, increment, limits["max_cost"])
        return 0 if composite else weight

    def charge(self, name, weight):
        """Commit only after all other guards accepted the synchronous dispatch."""
        if weight:
            self.by_skill[name] = self.by_skill.get(name, 0) + 1
            self.calls += 1
            self.cost += weight

    def snapshot(self):
        with self._lock:
            elapsed = self.elapsed()
            return dict(config=self.describe(), calls=self.calls, cost=self.cost,
                        by_skill=dict(self.by_skill), elapsed_wall_s=elapsed,
                        stopped=self.stopped, trigger=dict(self.trigger) if self.trigger else None)

    def remaining(self):
        return self._limits["max_wall_s"] - self.elapsed()

    def _stop(self, reason, skill, used, increment, limit):
        with self._lock:
            if self._final_elapsed is None:
                self._final_elapsed = used if reason == "max_wall_s" else self.elapsed()
                self.trigger = dict(skill=skill, used=used, increment=increment, limit=limit)
                self.stopped = reason
            raise CircuitOpen(self.stopped)

    def commit_success(self):
        """Close the task clock at the same decision point as a concurrent poll.

        Only the clock and the latch belong under this lock. Evaluators, store
        callbacks and publication must all run outside it.
        """
        with self._lock:
            self._final_elapsed = self.check()


def interval(bounds):
    if not isinstance(bounds, (tuple, list)) or len(bounds) != 2 or not all(map(number, bounds)):
        raise ValueError("Need two finite video timestamps")
    a, b = bounds
    if not 0 <= a < b:
        raise ValueError("Nonpositive video interval")
    return float(a), float(b)


@dataclass(frozen=True)
class Schedule:
    """Immutable phase targets. An overlap never buys extra whole-task time."""

    clip: tuple
    phases: tuple = ()
    video_sha256: str = ""

    def __post_init__(self):
        start, end = interval(self.clip)
        object.__setattr__(self, "clip", (start, end))
        if not isinstance(self.phases, (tuple, list)) or len(self.phases) > MAX_PHASES:
            raise ValueError("Invalid video phases")
        phases = tuple(interval(pair) for pair in self.phases)
        last = start
        for lo, hi in phases:
            if lo < last - 1e-9 or hi > end + 1e-9:
                raise ValueError("Phases must be in order and inside the recorded video")
            last = lo
        object.__setattr__(self, "phases", phases)

    def phase(self, index):
        if type(index) is not int or index < 1 or index > (len(self.phases) or 1):
            raise ValueError("Unknown video phase")
        return self.phases[index - 1] if self.phases else self.clip

    @property
    def duration(self):
        return self.clip[1] - self.clip[0]

    @classmethod
    def from_demo(cls, demo, interval_s=None):
        lo, hi = interval(demo.summary["time_s"])
        if interval_s is not None:
            a, b = interval(interval_s)
            lo, hi = max(lo, a), min(hi, b)
        return cls((lo, hi), video_sha256=demo.digest)

    @property
    def capture_limit(self):
        # Initial overview and up to two endpoint acquisitions per demonstrated
        # segment, pooled to allow more views during a difficult manipulation.
        # A continuous low-level camera stream is not a loop of Agent RPCs.
        return 1 + 2 * (len(self.phases) or MAX_PHASES)

    def describe(self):
        return dict(
            protocol=VERSION,
            clip_s=list(self.clip),
            phases_s=list(map(list, self.phases)),
            target_s=self.duration,
            source_sha256=self.video_sha256,
            max_dispatches=max(1, math.ceil(MAX_DISPATCH_HZ * self.duration)),
            max_explicit_captures=self.capture_limit,
            frame_policy=FRAME_POLICY,
            accounting="serial_sum_of_max_elapsed_wall_and_physics_per_service_plus_gaps",
        )

    @classmethod
    def restore(cls, document):
        """Load the host's schedule, not a number supplied in a cell."""
        if not isinstance(document, dict):
            raise ValueError("Invalid frozen time policy")
        plan = cls(document.get("clip_s"), document.get("phases_s", []), document.get("source_sha256", ""))
        if (
            not isinstance(plan.video_sha256, str)
            or not re.fullmatch("[a-f0-9]{64}", plan.video_sha256)
            or plan.describe() != document
        ):
            raise ValueError("Incompatible frozen time policy")
        return plan


class ExposureGuard:
    """Shared by all new observation runs, including those with no video clock.

    Record acquisitions, not reads of telemetry or access to the same RGB-D
    image. This ledger belongs to the host and is never part of a checkpoint.
    """

    policy = FRAME_POLICY

    def __init__(self):
        self.used = False
        self.located = set()
        self.captures = 0
        self.time_s = None

    def before(self, name, args, limit=None):
        if name == "observe" and args.get("frame_id") is None:
            if self.used:
                raise RequestRefused("repeated_static_capture")
            if limit is not None and self.captures >= limit:
                raise RequestRefused("video_capture_limit")
            self.used = True
            self.captures += 1
        if name == "locate_visible_object" or (name == "observe" and args.get("mode") == "pose"):
            target = (args.get("frame_id"), args.get("object_id"))
            if all(isinstance(x, str) for x in target):
                if target in self.located:
                    raise RequestRefused("duplicate_localization")
                return target
        return None

    def after(self, name, response, target):
        if target is not None and response.get("completed") is True:
            self.located.add(target)
        state = response.get("observation")
        if not isinstance(state, dict):
            state = {}
        new = state.get("time_s", response.get("time_s"))
        changed = response.get("physical_state_changed") is True
        advanced = (
            new > self.time_s
            if number(new) and number(self.time_s)
            else response.get("physics_advanced") is True
        )
        if name in ('move_bimanual','change_stance') and advanced and changed:
            self.used=False
        if name in MOVES and advanced and (response.get("completed") is True or changed):
            self.used = False
        if number(new):
            self.time_s = new
        return new


class OperationBudget:
    """One per task, outside the code cell and the saved physics state.

    The clock is monotonic. For a synchronous service, concurrent compute and
    physics cost max(wall, simulated advance). Serial non-moving jobs (including
    image processing and planning) are charged in full. This is an envelope;
    uninstrumented RPC internals cannot prove latency robustness on hardware.
    """

    def __init__(self, schedule, *, validation, now=time.monotonic):
        self.plan = schedule
        self.validation = validation
        self.clock = now
        self.start = None
        self.index = 1
        self.stopped = None
        self.extra_s = 0.0
        self.physical_s = 0.0
        self.dispatches = 0
        self.rows = []
        self.totals = {}
        self._current = None
        self._segment = None
        self._sim = None
        self._frames = ExposureGuard()
        self._pending_location = None
        self._program_start = None
        self._program_cost = 0.0
        self.unobserved_time = 0
        self.incomplete_calls = 0
        self.refusals = 0

    def align(self, rows):
        if self.plan.phases or self.index != 1 or self._current is not None:
            raise ValueError("Video clock is already assigned")
        if not rows or len(rows) > MAX_PHASES:
            raise ValueError("Need 1 to 8 aligned phases")
        self.plan = Schedule(self.plan.clip, tuple(r["time_s"] for r in rows), self.plan.video_sha256)

    def _stop(self, reason):
        self.stopped = self.stopped or reason
        raise BudgetExceeded(self.stopped)

    def _phase(self):
        return self.totals.setdefault(self.index, dict(active_s=0.0, simulated_s=0.0, calls=0, captures=0))

    def _spent(self, t):
        if self.start is None:
            return 0.0
        return t - self.start + self.extra_s

    def begin(self):
        if self._program_start is not None:
            raise RuntimeError("An execution is already active")
        self._program_start = self.clock()
        if self.start is None:
            self.start = self._program_start

    def finish(self):
        if self._program_start is None:
            raise RuntimeError("No active program")
        self._program_cost += self.clock() - self._program_start
        self._program_start = None
        if self.remaining() < -1e-9:
            self.stopped = self.stopped or "task_time_budget"

    @property
    def captures(self):
        return self._frames.captures

    def _active(self, t):
        # Charge task/stage Python, preflight, journal and checkpoint processing
        # even when they never enter a robot cell. Exclude only inter-run gaps.
        program = self._program_cost + self.extra_s
        if self._program_start is not None:
            program += t - self._program_start
        cells = sum(v["active_s"] for v in self.totals.values()) + (
            t - self._segment if self._segment is not None else 0.0
        )
        return max(cells, program)

    def remaining(self):
        now = self.clock()
        return self.plan.duration - (self._spent(now) if self.validation else self._active(now))

    def check(self, *, dispatch=False):
        if self.stopped:
            raise BudgetExceeded(self.stopped)
        # Exploration also records all online deliberation in elapsed_s. Do
        # not cancel research because a human/model was writing a new cell.
        if self.remaining() < -1e-9:
            self._stop("task_time_budget")
        if dispatch:
            if self._segment is None or self._current is not None:
                raise RuntimeError("Dispatch outside an active cell or overlapping calls")
            reason = self.preflight()
            if reason:
                self._stop(reason)

    def enter(self, stage_id, observation):
        if self._current is not None or self._segment is not None:
            raise RuntimeError("A previous timed cell is still active")
        match = re.fullmatch(r"video_phase_(\d+)(?:_\d+)?", stage_id)
        index = int(match[1]) if match and self.plan.phases else 1
        self.plan.phase(index)
        self.index = index
        self.check()
        t = self.clock()
        if self.start is None:
            self.start = t
        self._segment = t
        self._sim = observation.get("time_s")
        self._frames.time_s = self._sim
        self._phase()

    def leave(self):
        if self._segment is None:
            raise RuntimeError("No active execution")
        t = self.clock()
        self._phase()["active_s"] += t - self._segment
        self._segment = None
        if self._current is not None:
            self.abort_call()
        self.check()

    def preflight(self):
        """Read the active cell's next dispatch limit without changing any state."""
        if self.stopped:
            return self.stopped
        if self.remaining() <= 1e-9:
            return "task_time_budget"
        row = self.totals[self.index]  # enter() already opened this phase.
        lo, hi = self.plan.phase(self.index)
        if self.dispatches >= math.ceil(MAX_DISPATCH_HZ * self.plan.duration) or row["calls"] >= math.ceil(
            MAX_DISPATCH_HZ * (hi - lo)
        ):
            return "skill_call_budget"
        return None

    def before(self, name, args):
        """Run before a native dispatch. Cached reads have no acquisition side effect."""
        self.check(dispatch=True)
        row = self.totals[self.index]
        row["calls"] += 1
        self.dispatches += 1
        duration = args.get("duration_s")
        if (name in MOVES or name == "wait") and number(duration) and duration > self.remaining() + 1.0e-9:
            self._refuse(name, "duration_exceeds_remaining_budget")
        count = self.captures
        try:
            self._pending_location = self._frames.before(name, args, self.plan.capture_limit)
        except RequestRefused as exc:
            self._refuse(name, str(exc))
        row["captures"] += self.captures - count
        self._current = (name, self.clock())

    def _refuse(self, name, reason):
        self.refusals += 1
        self.rows.append(dict(phase=self.index, skill=name, outcome="not_dispatched", reason=reason))
        raise RequestRefused(reason)

    def abort_call(self):
        if self._current is not None:
            name, start = self._current
            self.incomplete_calls += 1
            self._pending_location = None
            self.rows.append(
                dict(phase=self.index, skill=name, wall_s=self.clock() - start, outcome="unresolved")
            )
            self._current = None

    def after(self, response):
        name, start = self._current
        self._current = None
        new = self._frames.after(name, response, self._pending_location)
        self._pending_location = None
        now = self.clock()
        wall = now - start
        delta = None
        if number(new) and number(self._sim) and new >= self._sim:
            delta = new - self._sim
        elif new is None and response.get("physics_advanced") is False:
            delta = 0.0
        if delta is None and (name in MOVES or response.get("physics_advanced") or name == "wait"):
            self.unobserved_time += 1
            self._sim = None
        if number(new):
            self._sim = new
        physics = delta or 0.0
        extra = max(0.0, physics - wall)
        row = self._phase()
        self.physical_s += physics
        self.extra_s += extra
        row["simulated_s"] += physics
        row["active_s"] += extra
        self.rows.append(
            dict(
                phase=self.index,
                skill=name,
                wall_s=wall,
                physics_s=delta,
                charge_s=wall + extra,
                elapsed_s=self._spent(now),
            )
        )
        # Only reject the next command. The caller must first journal the
        # previous physical receipt; it must not look like a failed RPC.

    def snapshot(self):
        t = self.clock()
        elapsed = self._spent(t)
        targets = []
        for i in range(1, (len(self.plan.phases) or 1) + 1):
            lo, hi = self.plan.phase(i)
            p = dict(self.totals.get(i, {}))
            if self._segment is not None and self.index == i:
                p["active_s"] += t - self._segment
            active = p.get("active_s")
            targets.append(
                dict(p, number=i, target_s=hi - lo, met=active is not None and active <= hi - lo + 1e-9)
            )
        enough = (
            self.validation
            and not self.stopped
            and self._segment is None
            and self.start is not None
            and self._current is None
            and not self.incomplete_calls
            and not self.unobserved_time
            and elapsed <= self.plan.duration + 1e-9
            and all(s["met"] for s in targets)
            and self.physical_s > 0.0
        )
        return dict(
            **self.plan.describe(),
            mode="validation" if self.validation else "exploration",
            phases=targets,
            elapsed_s=elapsed,
            physics_s=self.physical_s,
            active_s=self._active(t),
            remaining_active_s=max(0.0, self.plan.duration - self._active(t)),
            calls=self.dispatches,
            refused_calls=self.refusals,
            captures=self.captures,
            unobserved_time=self.unobserved_time,
            unresolved=self.incomplete_calls,
            stopped=self.stopped,
            timing_met=bool(enough),
        )

    def run_cell(self, stage, observation, fn):
        self.enter(stage, observation)
        try:
            result = fn()
        except BaseException:
            try:
                self.leave()
            except BudgetExceeded:
                pass  # Never hide an uncertain dispatch or a controller fault.
            raise
        self.leave()
        return result
