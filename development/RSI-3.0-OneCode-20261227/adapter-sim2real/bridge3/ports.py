"""Local native-service boundary. A recording can answer only its exact next RPC.

Separate the public observation snapshot from the service payload. This makes
robo.observe() a cache read even if the port changes after the response.
"""
from __future__ import annotations

from dataclasses import dataclass, field

from rsi_code.contracts import canonical, clone, digest
from .contracts import CHAIR, OVEN, CONFIRMED, require


# r08 uses positional methods. sim25w accepts the published keyword arguments.
# One vision RPC stands for a single capture and interpretation, never a cache read.
R08 = {"change_stance": ("xy_m", "yaw_rad"), "hold": ("seconds",),
       "move_bimanual": ("plan_id",), "preview_bimanual": ("observation_id",),
       "push_bimanual": ("xy_m", "yaw_rad"), "fine_translation": ("xy_m",),
       "release_bimanual": ("withdraw_m", "raise_m")}
COMMON = {"vision.capture": "observe", "owner.change_stance": "change_stance",
          "owner.hold": "hold"}
METHODS = {
    CHAIR: {**COMMON, "chair.grip.preview": "preview_bimanual", "chair.grip.move": "move_bimanual",
            "owner.release_bimanual": "release_bimanual", "owner.fine_translation": "fine_translation",
            "owner.push_bimanual": "push_bimanual"},
    OVEN: {**COMMON, "oven.segments.preview": "preview_bimanual", "oven.segments.move": "move_bimanual",
           "geometry.generate_grasps": "generate_grasps", "geometry.rigid_hand_path": "rigid_hand_path",
           "geometry.palm_contact_pose": "palm_contact_pose",
           "geometry.register_support_surface": "register_support_surface"},
}


@dataclass(frozen=True)
class Request:
    route: str
    service: str
    positional: tuple
    keywords: dict

    @classmethod
    def translate(cls, route, tool, args, cache):
        service = service_for(route, tool)
        if route == CHAIR and tool in R08:
            positional = tuple(clone(args[k]) for k in R08[tool])
            kwargs = (dict(view=clone(cache["vision"]), robot_state=clone(cache["robot"]))
                      if tool == "preview_bimanual" else {})
        else:
            positional, kwargs = (), clone(args)
        return cls(route, service, positional, kwargs)

    @property
    def tool(self):
        return METHODS[self.route][self.service]

    @property
    def arguments(self):
        # Decode the method as received by an in-memory or recorded endpoint.
        if self.route == CHAIR and self.tool in R08:
            if self.tool == "preview_bimanual":
                require(self.keywords["view"]["frame_id"] == self.positional[0] and
                        self.keywords["robot_state"]["control_phase"] == "free",
                        "native_preview_context_mismatch")
            return dict(zip(R08[self.tool], self.positional, strict=True))
        return clone(self.keywords)


@dataclass
class Receipt:
    payload: dict
    observation: dict | None
    evidence: dict = field(default_factory=dict)

    @classmethod
    def split(cls, raw, **evidence):
        payload = clone(raw)
        return cls(payload, payload.pop("observation", None), evidence)


class Divergence(Exception):
    """A replay boundary is not a refusal by a motion backend."""

    def __init__(self, index, expected, actual):
        self.details = dict(index=index, expected=expected, actual=actual)
        super().__init__("new request at archived index " + str(index))


def service_for(name, tool):
    if tool == "observe":
        return "vision.capture"
    if tool in ("generate_grasps", "rigid_hand_path", "palm_contact_pose", "register_support_surface"):
        return "geometry." + tool
    if tool in ("preview_bimanual", "move_bimanual"):
        return ("chair.grip." if name == CHAIR else "oven.segments.") + tool.split("_")[0]
    return "owner." + tool


class Recording:
    kind = "recorded_simulation"

    def __init__(self, spec, rows, program_version=None, *, rgb_frames=None, ack_limit=None):
        self.spec, self.rows = spec, rows
        self.program_version = program_version
        self.ack_limit = ack_limit
        self.public_view = None
        if rgb_frames is not None:
            from .public_view import PublicView
            self.public_view = PublicView(spec.name, rgb_frames)
        self.index = 0
        self.requests = []

    def initial(self):
        return {"task": {"id": self.spec.task, "success": False}, "robot": {},
                "vision": {"status": "not_captured"}, "time_s": 0.0}

    def exchange(self, request):
        i = self.index
        require(request.route == self.spec.name, "service_route_mismatch")
        actual = dict(skill=request.tool, args=request.arguments)
        expected = None
        if i < len(self.rows):
            row = self.rows[i]
            expected = dict(skill=row["skill"], args=row["args"])
        if canonical(expected) != canonical(actual):
            raise Divergence(i, expected, actual)
        self.requests.append(clone(actual))
        self.index += 1
        raw = row["output"]
        # Preserve the exact worker response. A public result is not a native
        # sequence ACK. There is no new physical dispatch or exposure here.
        return Receipt.split(raw, source_index=i, source_sha256=digest(row),
                             start_s=row["start_s"], end_s=row["end_s"],
                             rpc_ack=None if self.ack_limit is None else i < self.ack_limit,
                             native_ack=None, capture="recorded" if request.tool == "observe" else "none")


class Memory:
    """In-process service double. Deliberately has no device or live fallback."""
    kind = "synthetic"
    public_view = None

    def __init__(self, initial, respond, *, preflight=None):
        self._initial, self._respond = clone(initial), respond
        self.requests = []
        self.preflight = preflight
        self.motion_entries = []

    def initial(self):
        return clone(self._initial)

    def exchange(self, request):
        self.requests.append(dict(skill=request.tool, args=clone(request.arguments)))
        # A mock owner gate is independent of the declared tool result. Only
        # a preflight refusal before _respond can prove zero motion entries.
        if request.tool in CONFIRMED:
            count = len(self.motion_entries)
            refused = self.preflight(request) if self.preflight else None
            if refused is not None:
                require(len(self.motion_entries) == count, "preflight_wrote_motion")
                return Receipt.split(refused, owner_gate=dict(
                    service=request.service, call=len(self.requests), args_sha256=digest(request.arguments),
                    before=count, after=len(self.motion_entries), source="synthetic_owner_counter"))
            self.motion_entries.append(len(self.requests))
        reply = self._respond(request)
        if isinstance(reply, Receipt):
            require("owner_gate" not in reply.evidence, "untrusted_gate")
            return reply
        return Receipt.split(reply)

