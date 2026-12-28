"""The input to a slow call is sealed before this clock is started.

Only the physics owner may mutate the live plant until join(). Rendering and
inference stay on the caller's thread (including its EGL context). The step
callback consumes pending reference samples, if any, then runs normal hold.
"""
from __future__ import annotations

from dataclasses import dataclass
from threading import Event, Thread, get_ident
from time import monotonic_ns


@dataclass(frozen=True)
class Interval:
    operation: str
    start_ns: int
    result_ns: int
    wall_ns: int
    advanced_ns: int
    ticks: int
    completed_before_return: int
    settle_host_ns: int
    remainder_ns: int
    error: str | None


class LiveClock:
    def __init__(self, step, physics_ns, period_ns=20_000_000, now=monotonic_ns):
        if type(period_ns) is not int or period_ns <= 0:
            raise ValueError("positive integer period in ns required")
        self.step, self.time, self.period, self.now = step, physics_ns, period_ns, now
        self.owner = get_ident()
        self.busy = self.failed = False
        self.credit = 0
        self.log = []

    def during(self, operation, compute):
        if self.busy or self.failed or self.owner != get_ident():
            raise RuntimeError("overlap, reused failed clock or wrong caller")
        self.busy = True
        ready, active, done = Event(), Event(), Event()
        faults = []
        ticks = in_flight = 0
        first = self.time()
        initial_credit = self.credit

        def advance():
            nonlocal ticks, in_flight
            before = self.time()
            self.step()
            if self.time() - before != self.period:
                raise RuntimeError("physical clock paused, advanced twice or reset")
            ticks += 1
            if not done.is_set():
                in_flight += 1

        def pump():
            ready.set()
            active.wait()
            try:
                # The result timestamp closes this interval. A host too slow
                # for real time must finish outstanding ticks without billing
                # the simulation cost as another perception request.
                while not done.is_set():
                    due = start + initial_credit + (ticks + 1) * self.period
                    left = due - self.now()
                    if left > 0:
                        done.wait(left * 1e-9)
                    elif not done.is_set():
                        advance()
                budget = finish - start - initial_credit
                while ticks * self.period < budget:
                    advance()
            except BaseException as exc:
                faults.append(exc)

        worker = Thread(target=pump, name="onecode-physics")
        worker.start()
        ready.wait()
        start = self.now()
        active.set()
        error = None
        try:
            return compute()
        except BaseException as exc:
            error = type(exc).__name__
            raise
        finally:
            finish = self.now()
            done.set()
            worker.join()
            self.busy = False
            elapsed = finish - start
            advanced = self.time() - first
            self.credit = initial_credit + advanced - elapsed
            if not faults and (not 0 <= self.credit < self.period or elapsed < 0):
                faults.append(RuntimeError("non-monotone source or extra physics owner"))
            self.failed = bool(faults)
            if faults:
                error = type(faults[0]).__name__
            self.log.append(Interval(operation, first, self.time(), elapsed, advanced,
                                     ticks, in_flight, self.now() - finish, self.credit, error))
            if faults:
                raise faults[0]

