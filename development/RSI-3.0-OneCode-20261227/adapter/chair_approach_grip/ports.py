"""Four-tool boundary. Only an exact archived prefix or an in-memory test double."""
from __future__ import annotations

from dataclasses import dataclass
from rsi_code.contracts import canonical, clone, digest
from bridge3.contracts import require
from bridge3.ports import Divergence
from .binding import TASK, Trial

METHODS = {
    "observe": ("vision.capture", ()),
    "change_stance": ("owner.change_stance", ("xy_m", "yaw_rad")),
    "preview_bimanual": ("chair.grip.preview", ("observation_id",)),
    "move_bimanual": ("chair.grip.move", ("plan_id",)),
}
MOTION = frozenset(("change_stance", "move_bimanual"))


@dataclass(frozen=True)
class Request:
    route: str
    service: str
    positional: tuple
    keywords: dict

    @classmethod
    def translate(cls, tool, args, state):
        service, names = METHODS[tool]
        args = clone(args)
        kw = args if tool == "observe" else {}
        if tool == "preview_bimanual":
            kw.update(view=clone(state["vision"]), robot_state=clone(state["robot"]))
        request = cls(TASK, service, tuple(args[name] for name in names), kw)
        require(request.tool == tool and canonical(request.arguments) == canonical(args), "argument loss")
        return request

    @property
    def tool(self):
        require(self.route == TASK, "wrong task")
        return next(tool for tool, (service, _) in METHODS.items() if service == self.service)

    @property
    def arguments(self):
        tool = self.tool
        if tool == "preview_bimanual":
            require(set(self.keywords) == {"view", "robot_state"}
                    and self.keywords["view"]["frame_id"] == self.positional[0]
                    and self.keywords["robot_state"]["control_phase"] == "free", "preview context")
        elif tool == "observe":
            require(not self.positional, "camera arguments")
            return clone(self.keywords)
        else:
            require(not self.keywords, "unexpected native arguments")
        return clone(dict(zip(METHODS[tool][1], self.positional, strict=True)))


def project(raw, tool, frames):
    """Restore the public reply at return time. Never edit the archived alias."""
    reply = clone(raw)
    if tool == "observe" and reply["status"] == "completed":
        view = reply["observation"]["vision"]
        frame = view["frame_id"]
        require(frame in frames and view["frame_time_s"] == frames[frame], "missing frame evidence")
        require(reply["view"]["frame_id"] == frame, "capture alias frame")
        reply["view"]["stale"] = view["stale"]
        view["camera"] = {"id": "Insight9", "time_s": frames[frame]}
    return reply


class Recording:
    source = "recorded_simulation"

    def __init__(self, trial: Trial):
        self.program = trial.program.version
        self._frames = clone(trial.frames)
        self._rows = clone(trial.rows)
        self._pins = [digest(row) for row in self._rows]
        self.requests = []

    def exchange(self, request):
        index = len(self.requests)
        actual = dict(skill=request.tool, args=request.arguments)
        expected = None
        if index < len(self._rows):
            row = self._rows[index]
            require(digest(row) == self._pins[index], "recording changed")
            expected = dict(skill=row["skill"], args=row["args"])
        if canonical(expected) != canonical(actual):
            raise Divergence(index, expected, actual)
        self.requests.append(clone(actual))
        raw = clone(row["output"])
        return raw, project(raw, request.tool, self._frames)


class Fixture:
    """A finite list of synthetic public returns. There is no driver fallback."""
    source = "fixture"

    def __init__(self, program, rows):
        self.program = program.version
        self.rows = clone(rows)
        self.requests = []

    def exchange(self, request):
        row = self.rows[len(self.requests)]
        actual = dict(skill=request.tool, args=request.arguments)
        require(actual["skill"] == row["skill"] and digest(actual["args"]) == digest(row["args"]),
                "fixture request mismatch")
        self.requests.append(actual)
        reply = clone(row["output"])
        return reply, clone(reply)
