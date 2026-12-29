"""Rebuild A4's public view without mutating the verified worker recording.

The upstream assembler already imports these three pure host-side helpers.
No worker, remote connection or service instance is created here. A different
request cannot advance this state. The Runner's own exception policy stays
outside this layer.
"""
from types import SimpleNamespace

from rsi_code.contracts import clone, digest
from rsi_onepass_a4 import experiment

from .contracts import CHAIR, require


class PublicView:
    def __init__(self, route, rgb_frames):
        self.route = route
        self.rgb_frames = rgb_frames
        self.state = SimpleNamespace(sequence=0)
        self.misses = {}
        self.rpc_digest = None

    def project(self, tool, args, before, raw):
        r = clone(raw)
        self.state.sequence += 1
        if tool == "observe" and r["status"] == "completed":
            v = r["observation"]["vision"]
            require(self.rgb_frames.get(v["frame_id"]) == v["frame_time_s"], "missing_camera_evidence")
            v["camera"] = dict(id="Insight9", time_s=v["frame_time_s"])
            if self.route == CHAIR and "view" in r:
                # In the legacy trace this alias was serialized after a later
                # motion. Use 'stale' at capture return in the contemporaneous
                # observation. The source alias stays intact in journal.raw.
                require(r["view"]["frame_id"] == v["frame_id"], "capture_alias_frame")
                r["view"]["stale"] = v["stale"]
        self.rpc_digest = digest(r)  # A4 acknowledges before adding host diagnostics.
        if self.route == CHAIR:
            return r
        if r.get("physical_state_changed") or (tool == "change_stance" and r["status"] == "completed"):
            self.misses.clear()
        r = experiment._retreat_feedback(self.state, tool, before, r)
        if tool in ("preview_bimanual", "move_bimanual"):
            r = experiment._motion_reply({"skill": tool}, r, args)
        if tool == "generate_grasps":
            guide = experiment._grasp_guidance(r, args, self.misses, start=before)
            r = dict(r, grasp_guidance=guide)
        return r
