"""Verify old, multi-program transcripts. This scanner has no public call method.

Prior agent attempts in one worker sometimes shared plans across versions and
continued after host interruptions. A historical comparison may inspect those
facts, but must never turn them into current permissions or unlock a Session.
"""
from dataclasses import asdict
from time import monotonic_ns

from rsi_code.contracts import digest

from bridge3.contracts import CHAIR, CONFIRMED, require
from bridge3.ports import Recording, Request
from bridge3.routes import Chair, Oven, held_record
from bridge3.session import classify, frame_identity


class Transcript:
    def __init__(self, c, rows, frames, ledger):
        self.version = "transcript:" + c.spec.archive
        self.port = Recording(c.spec,rows,rgb_frames=frames)
        self.journal = []
        self.seen = set()
        self.remaining = c.spec.budgets
        before = self.port.initial()
        route = Chair() if c.spec.name == CHAIR else Oven()
        epoch = 0
        frame, plan = None, None
        for i, r in enumerate(rows):
            at = monotonic_ns()
            tool = r["skill"]
            args = c.validate(tool,r["args"])
            request = Request.translate(c.spec.name, tool, args, before)
            stage, cell = ledger.locations[i].split("/",1)
            bound = dict(program=ledger.programs[i], task=c.spec.task, action_epoch=epoch,
                         phase=route.phase, frame=frame, contract=c.spec.tool_contract,
                         registration=frame_identity(before["vision"]), session=self.version)
            route.check(tool,args,before["vision"])
            used = plan if tool == "move_bimanual" else None
            if used:
                require(route.key(args) == used.argument, "historical plan contents differ")
            if tool == "move_bimanual":
                require(used, "missing historical plan")
            if tool in CONFIRMED | {"observe","preview_bimanual"}:
                plan = None
            receipt = self.port.exchange(request)
            raw = dict(receipt.payload, observation=receipt.observation)
            require(digest(raw) == digest(r["output"]), "changed raw recording")
            public = self.port.public_view.project(tool,args,before,raw)
            kind, reason = classify(tool,public)
            after = public["observation"]
            if tool in self.remaining:
                self.remaining[tool] -= 1
                require(self.remaining[tool] >= 0, "historical budget")
            if kind == "captured":
                frame = after["vision"]["frame_id"]
                require(frame not in self.seen, "duplicate recording")
                self.seen.add(frame)
            prefix = None
            if kind == "obstructed":
                route.endpoint(args,public,used,obstructed=True)
                stop = public.get("obstruction",{})
                prefix = dict(stalled_segment=stop.get("segment"),stalled_tick=stop.get("tick"),
                              confirmed_segments=public.get("completed_segments"),
                              readbacks=len(public["hand_readbacks"]))
            elif kind != "declined":
                result = route.accept(tool,args,public,after["vision"],i+1,digest(bound),used)
                if tool == "preview_bimanual":
                    plan = result
                if tool == "move_bimanual" and "segments" in args:
                    prefix = dict(confirmed_segments=len(args["segments"]),readbacks=len(public["hand_readbacks"]))
            if raw["physical_state_changed"]:
                epoch += 1
                route.invalidate()
            self.journal.append(dict(sequence=i+1, source="immutable_archive_scan", route=c.spec.name,
                original_program=ledger.programs[i], stage=stage, cell=cell, binding=bound,
                tool=tool, service=request.service, service_request=digest(asdict(request)),
                request=args, request_digest=digest(args), kind=kind, reason=reason, prefix=prefix,
                capture="recorded" if kind=="captured" else "none", action_epoch_after=epoch,
                frame_after=frame, remaining=dict(self.remaining), historical_plan=asdict(used) if used else None,
                preview=asdict(plan) if plan else None,
                same_original_version=(ledger.programs[used.sequence-1] == ledger.programs[i]) if used else None,
                service_evidence=receipt.evidence, raw=raw, reply=public, response_digest=digest(public),
                held_evidence=held_record(args, public) if isinstance(route, Oven) and tool in CONFIRMED else None,
                worker_digest=digest(raw), rpc_digest=self.port.public_view.rpc_digest, confirmed=None,
                dispatch={"executed":"complete","obstructed":"partial","declined":"unverified",
                          "held":"hold"}.get(kind,"none"), dispatch_basis="recorded_public_result_only",
                called=False, scoped_service_entered=False, native_ack=None, physical_commands=0,
                device_connected=False, t_ns=at, end_ns=monotonic_ns()))
            before = after
