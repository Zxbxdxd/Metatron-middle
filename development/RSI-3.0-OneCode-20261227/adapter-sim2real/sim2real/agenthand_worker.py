"""Isolated AgentHand solver subprocess (universal CAD support: chair, door, cup, future objects).

Runs CPU-intensive AgentHand grasp synthesis in a short-lived child process so
Process 2's 50 Hz `sim2real-ref-server` thread (running `FeedbackAtSlot` and
prompt encoding) experiences zero Python GIL contention during Hold.
"""
from __future__ import annotations

import json
from pathlib import Path
import sys

from .config import SITE_VISION_DIR, WS_ROOT, plain, sha256_file


def _resolve_cad_path(cad_name: str, search_dirs: list[str]) -> Path:
    """Resolve `<cad>.obj` dynamically across case assets, site_vision, and allowlist."""
    allowlist = WS_ROOT / "data" / "validation" / "compact-grip-20261224" / "deploy" / "allowlist"
    candidates = [Path(d) / "vision" / f"{cad_name}.obj" for d in search_dirs if d]
    candidates.extend(
        [
            SITE_VISION_DIR / "door_assets" / "vision" / f"{cad_name}.obj",
            allowlist / "vision" / f"{cad_name}.obj",
        ]
    )
    for p in candidates:
        if p.is_file():
            return p
    raise FileNotFoundError(f"missing_cad_mesh_{cad_name}.obj")


def _solve_chair(payload: dict) -> dict:
    from rsi_agent_hand.geometry import Scene, Surface
    from rsi_agent_hand.intent import normalized
    from rsi_agent_hand.provider import AgentHand
    from rsi_vision.grasp_regions import resolve_region

    allowlist = WS_ROOT / "data" / "validation" / "compact-grip-20261224" / "deploy" / "allowlist"
    geom_cfg = json.loads((allowlist / "config" / "geometry.json").read_bytes())
    patch = resolve_region(geom_cfg["grasp_registry"]["chair_upper"])
    part = Surface.read(allowlist / "vision" / "chair.obj", patch["mesh_sha256"], regions={patch["name"]: patch})
    solver = AgentHand(allowlist / "hands", Path(payload["candidates_dir"]))

    seat = payload["seat"]
    frame_id = payload["frame_id"]
    seen = payload["seen"]
    out_items = []
    for item in payload["requests"]:
        side = item["side"]
        bind = dict(
            side=side,
            identity=dict(frame_id=frame_id, instance_id="seat", object_id="chair_upper", mesh_sha256=part.sha),
            source="sam3_wapr_rgbd_noisy",
            world_T_object=seat,
            observation_id=frame_id,
            support_observations={},
            supports={},
        )
        model = Scene(
            part,
            bind,
            seen["shoulders"][side],
            seen["palms"][side],
            solver.hands[side].named(seen["commands"][side]),
            support_planes=[],
            frame_time_s=float(seen["time_s"]),
        )
        contact = dict(role=item["role"], loads=item["loads"])
        if item.get("reserve_for"):
            contact["reserve_for"] = item["reserve_for"]
        req = normalized(
            dict(
                object_id="chair_upper",
                observation_id=frame_id,
                side=side,
                object_region=patch["name"],
                grasp_type=item["grasp_type"],
                intent=item["intent"],
                contact_intent=contact,
                seed=item["seed"],
                budget=dict(starts=10, iterations=46, max_candidates=6, timeout_ms=16000),
                grip_reference=dict(item["reference"], frame="object"),
            ),
            bind,
            model.surface.regions,
        )
        response = solver.generate(req, model)
        out_items.append(dict(side=side, item=item, response=response))
    return dict(items=out_items)


def _solve_generic(payload: dict) -> dict:
    """Universal CAD grasp synthesis (door handle, cup, bowl, or any registered `<cad>.obj`)."""
    from rsi_agent_hand.geometry import Scene, Surface
    from rsi_agent_hand.intent import normalized
    from rsi_agent_hand.provider import AgentHand

    allowlist = WS_ROOT / "data" / "validation" / "compact-grip-20261224" / "deploy" / "allowlist"
    cad_mesh = payload["cad_mesh"]
    cad_path = _resolve_cad_path(cad_mesh, payload.get("asset_dirs") or [])
    regions = payload["regions"]
    part = Surface.read(cad_path, sha256_file(cad_path), regions=regions)
    solver = AgentHand(allowlist / "hands", Path(payload["candidates_dir"]))

    side = payload["side"]
    obj_id = payload["object_id"]
    frame_id = payload["frame_id"]
    seen = payload["seen"]
    prov = payload["prov"]
    args = payload["args"]
    support_planes = payload.get("support_planes") or []
    bind = dict(
        prov,
        side=side,
        identity=dict(frame_id=frame_id, instance_id=payload["instance_id"], object_id=obj_id, mesh_sha256=part.sha),
        world_T_object=payload["object_pose"],
        support_observations=payload.get("support_observations") or {},
        supports=payload.get("supports") or {},
    )
    model = Scene(
        part,
        bind,
        seen["shoulders"][side],
        seen["palms"][side],
        solver.hands[side].named(seen["commands"][side]),
        support_planes=support_planes,
        pelvis_yaw=float(payload["pelvis_yaw"]),
        frame_time_s=float(payload["frame_time_s"]),
    )
    req_opts = dict(
        object_id=obj_id,
        observation_id=frame_id,
        side=side,
        grasp_type=args["grasp_type"],
        intent=payload.get("intent", "grasp"),
        budget=payload.get("budget") or dict(starts=16, iterations=42, max_candidates=5, timeout_ms=10000),
    )
    if args.get("object_region") is not None:
        req_opts["object_region"] = args["object_region"]
    if args.get("grip_reference") is not None:
        req_opts["grip_reference"] = dict(args["grip_reference"], frame=args["grip_reference"].get("frame", "object"))
    if args.get("contact_intent") is not None:
        req_opts["contact_intent"] = args["contact_intent"]
    if args.get("seed") is not None:
        req_opts["seed"] = int(args["seed"])
    req = normalized(req_opts, bind, model.surface.regions)
    response = solver.generate(req, model)
    for c in response.get("candidates", []):
        solver.verify(c, bind, request=req)
    return dict(req=req, response=response)


def _solve_chair_push(payload: dict) -> dict:
    """B74 left+right chair_upper grasp synthesis matching chair_scene.grips() + Plant.propose()."""
    import numpy as np
    from rsi_agent_hand.common import digest as ah_digest
    from rsi_agent_hand.geometry import Scene, Surface
    from rsi_agent_hand.intent import normalized
    from rsi_agent_hand.provider import AgentHand
    from rsi_vision.grasp_regions import resolve_region

    allowlist = WS_ROOT / "data" / "validation" / "compact-grip-20261224" / "deploy" / "allowlist"
    geom_cfg = json.loads((allowlist / "config" / "geometry.json").read_bytes())
    opts = json.loads((allowlist / "config" / "parameters.json").read_bytes())
    patch = resolve_region(geom_cfg["grasp_registry"]["chair_upper"])
    part = Surface.read(allowlist / "vision" / "chair.obj", patch["mesh_sha256"], regions={patch["name"]: patch})
    out_dir = Path(payload["out_dir"])
    out_dir.mkdir(parents=True, exist_ok=True)
    solver = AgentHand(allowlist / "hands", Path(payload["candidates_dir"]))

    coords = np.asarray(payload["seat"], dtype=float)
    frame_id = payload["frame_id"]
    seen = payload["seen"]
    oid = ah_digest([frame_id, coords.tolist(), part.sha])[:22]
    picked_raw = {}
    proposal = {}
    for side in ("left", "right"):
        other = "right" if side == "left" else "left"
        key = dict(frame_id=oid, instance_id="seat", object_id="chair_upper", mesh_sha256=part.sha)
        bind = dict(
            side=side,
            identity=key,
            source="sam3_wapr_insight9_rgbd_noisy",
            world_T_object=coords.tolist(),
            observation_id=oid,
            support_observations={},
            supports={},
        )
        scene = Scene(
            part,
            bind,
            seen["shoulders"][side],
            seen["palms"][side],
            solver.hands[side].named(seen["commands"][side]),
            support_planes=[],
            frame_time_s=float(seen["time_s"]),
        )
        args = dict(
            object_id="chair_upper",
            observation_id=oid,
            side=side,
            object_region=patch["name"],
            grasp_type="power_wrap",
            intent="grasp_and_push",
            contact_intent=dict(role="push", loads=["push"], reserve_for=other),
            seed=0,
            budget=dict(starts=opts.get("starts", 10), iterations=opts.get("iterations", 46), max_candidates=6, timeout_ms=16000),
            grip_reference=dict(frame="object", palm_normal=[0.0, -1.0, 0.0], wrist_to_knuckles=[0.0, 0.0, 1.0]),
        )
        request = normalized(args, bind, scene.surface.regions)
        result = solver.generate(request, scene)
        (out_dir / f"{side}.json").write_text(json.dumps(result, default=plain, allow_nan=False))
        cand_list = result.get("candidates") or []
        for c in cand_list:
            ver = solver.verify(c, bind, request=request)
            if ver.get("status") != "verified":
                raise ValueError(f"agenthand_verify_failed_{side}")
        if not cand_list:
            raise ValueError(f"no_candidate_for_{side}")
        chosen = next((c for c in cand_list if c.get("evidence", {}).get("start") == opts.get(f"{side}_start", 0)), cand_list[0])
        h_prof = solver.hands[side].profile
        op = h_prof.vector(chosen["pregrasp"][-1]["joints_rad"])
        full = h_prof.vector(chosen["squeeze"][-1]["joints_rad"])
        close = full + np.r_[0.0, float(opts.get("thumb", 0.0)), np.full(4, float(opts.get("curl", 0.0)))]
        proposal[side] = dict(
            id=chosen["id"],
            open=op.tolist(),
            closed=np.clip(close, h_prof.lower, h_prof.upper).tolist(),
        )
        picked_raw[side] = chosen
    recipe = {
        k: opts.get(k, v)
        for k, v in dict(raise_back=0.095, raise_up=0.114, dx=0.0, dz=0.0, portion=0.15).items()
    }
    proposal["available"] = len(picked_raw) == 2
    proposal["grip_recipe"] = recipe
    return dict(oid=oid, proposal=proposal, candidates=picked_raw)


def main() -> int:
    payload = json.loads(sys.stdin.read())
    mode = payload["mode"]
    if mode == "chair":
        out = _solve_chair(payload)
    elif mode == "chair_push":
        out = _solve_chair_push(payload)
    elif mode in ("generic", "door"):
        out = _solve_generic(payload)
    else:
        raise ValueError(f"unknown_agenthand_mode_{mode}")
    sys.stdout.write(json.dumps(out, default=plain, allow_nan=False))
    sys.stdout.flush()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
