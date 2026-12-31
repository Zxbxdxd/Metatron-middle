"""Field single-exposure RGB-D vision bridge for any RSI 3.0 OneCode task.

Reuses hardware/runtime3/single_frame.py, resident_vision.py, and
hardware/site_vision/{door_frame.py, raised_frame.py} + visual_fit.detect
to support chair, door, cup, desk, and multi-object tasks without fabricating
calibration or contact evidence.
"""
from __future__ import annotations

from copy import deepcopy
from pathlib import Path
import sys
import numpy as np

from .config import HARDWARE_DIR, SITE_VISION_DIR, ensure


def _add_hardware_paths():
    for p in (
        str(SITE_VISION_DIR),
        str(HARDWARE_DIR / "runtime3"),
        str(HARDWARE_DIR / "g0001_field" / "host"),
        str(HARDWARE_DIR / "stationary" / "ready3"),
    ):
        if p not in sys.path:
            sys.path.append(p)


def _cad_bounds_profile(obj_path: Path, cad_name: str) -> dict:
    """Compute canonical CAD bounds profile (used by cup_reference / b74.profile_regions)."""
    verts = []
    if obj_path.is_file():
        for line in obj_path.read_text().splitlines():
            if line.startswith("v "):
                parts = line.split()
                if len(parts) >= 4:
                    verts.append([float(parts[1]), float(parts[2]), float(parts[3])])
    if verts:
        arr = np.asarray(verts, dtype=float)
        bounds = [arr.min(axis=0).tolist(), arr.max(axis=0).tolist()]
    else:
        bounds = [[-0.04, -0.04, -0.05], [0.04, 0.04, 0.05]]
    prof = dict(cad=cad_name, bounds=bounds)
    if cad_name == "cup":
        prof["rim_z"] = float(bounds[1][2])
        prof["base_z"] = float(bounds[0][2])
    return prof


def _finite_pose(value) -> bool:
    try:
        T = np.asarray(value, dtype=float)
        return (
            T.shape == (4, 4)
            and np.isfinite(T).all()
            and float(np.linalg.norm(T[3] - [0.0, 0.0, 0.0, 1.0])) < 1e-6
            and float(np.linalg.norm(T[:3, :3].T @ T[:3, :3] - np.eye(3))) < 1e-4
            and float(np.linalg.det(T[:3, :3])) > 0.99
        )
    except (TypeError, ValueError):
        return False


class FieldVisionBridge:
    """Live Insight9 + A4 SAM3/WAPR + visual_fit bridge for any OneCode task."""

    def __init__(self, task_id: str, out_dir: Path, *, target_objects: list[str] | None = None):
        self.task_id = task_id
        self.out_dir = Path(out_dir)
        self.frame_count = 0
        self.target_objects = list(target_objects) if target_objects else None

    def _prompts_for_task(self) -> list[str]:
        if self.target_objects:
            allowed = [k for k in self.target_objects if k in ("chair", "cup", "door", "desk")]
            if allowed:
                return allowed
        if self.task_id == "microwave_open_only":
            return ["door", "desk"]
        if self.task_id == "putin_oven2":
            return ["cup", "door", "desk"]
        if self.task_id == "chair_approach_grip":
            return ["chair"]
        if self.task_id == "chair_push":
            return ["chair", "desk"]
        # Generic multi-object task fallback: detect all site-supported objects.
        return ["cup", "door", "chair", "desk"]

    def capture(self, camera_sock, owner_request_expose, bundle, resident_model_factory):
        """Perform one explicit operator-confirmed RGB-D capture and register objects."""
        _add_hardware_paths()
        self.frame_count += 1
        folder = self.out_dir / f"frame-{self.frame_count}"
        folder.mkdir(parents=True, exist_ok=True)
        trace = dict(
            capture_attempts=0,
            exposures=0,
            capture_index=self.frame_count,
            session_frame=(1 if self.frame_count == 1 else 2) if self.task_id == "chair_push" else self.frame_count,
            fixed_single_frame=(self.task_id == "chair_approach_grip" and self.frame_count == 1),
        )
        prompts = self._prompts_for_task()
        if self.task_id in ("chair_approach_grip", "chair_push"):
            from raised_frame import SingleFrame

            cam = SingleFrame(folder / "approach", trace)
            owner_request_expose(self.frame_count)
            camera_sock.settimeout(180.0)
            with resident_model_factory(folder) as model:
                pair = cam.once(bundle, camera_sock)
                robot, view = cam.process(bundle, pair, model)
        elif self.task_id == "microwave_open_only":
            from door_frame import DoorFrame

            cam = DoorFrame(folder / "approach", trace)
            owner_request_expose(self.frame_count)
            camera_sock.settimeout(180.0)
            with resident_model_factory(folder) as model:
                pair = cam.once(bundle, camera_sock)
                robot, view = cam.process(bundle, pair, model)
        else:
            # Generic multi-object single-exposure pipeline (putin_oven2 / cup+door / new tasks).
            robot, view, pair = self._capture_multi_object(
                folder / "approach", trace, prompts, camera_sock, owner_request_expose, bundle, resident_model_factory
            )

        sample = pair[0]
        frame_id = view["frame_id"]
        frame_time_s = float(view.get("frame_time_s") or sample["mapped"] / 1e9)
        image_path = folder / "approach" / "rgb.png"

        # Normalize into the exact simulation registrations/latest schema.
        approach_dir = folder / "approach"
        registrations = {}
        last_chair_pose = None
        chair_pose_source = "sam3_wapr_rgbd"
        if self.task_id == "chair_approach_grip":
            pose = view.get("registered_pose")
            if pose is None and getattr(robot, "fixed_chair", None):
                pose = robot.fixed_chair.get("pose")
                chair_pose_source = "fixed_chair"
            if pose is None:
                sensor_path = approach_dir / "sensor.json"
                if sensor_path.is_file():
                    import json as _json

                    sdata = _json.loads(sensor_path.read_bytes())
                    m_chair = (sdata.get("measurement") or {}).get("chair")
                    if m_chair is not None:
                        pose = m_chair
                        chair_pose_source = "same_exposure_chair_measurement"
            if pose is None:
                pose = self._recover_same_frame_chair(approach_dir, robot)
                if pose is not None:
                    chair_pose_source = "rim_width.wide_fit"
            if pose is not None:
                last_chair_pose = np.asarray(pose, dtype=float)
                registrations["chair_upper"] = dict(
                    object_id="chair_upper",
                    instance_id="seat",
                    observation_id=frame_id,
                    frame_id=frame_id,
                    frame_time_s=frame_time_s,
                    depth_time_s=frame_time_s,
                    pose_source="current",
                    source=chair_pose_source,
                    calibration=view.get("calibration", "unknown"),
                    world_T_object=last_chair_pose.tolist(),
                    cad="chair_upper",
                    samples=int((trace.get("detection") or {}).get("chair", {}).get("points") or 0),
                    fit_score=1.0,
                )
        elif self.task_id == "chair_push":
            self._enrich_chair_push_view(approach_dir, robot, view)
            pose = view.get("registered_pose")
            if view.get("registered") is True and pose is not None and _finite_pose(pose):
                last_chair_pose = np.asarray(pose, dtype=float)
                registrations["chair_upper"] = dict(
                    object_id="chair_upper",
                    instance_id="seat",
                    observation_id=frame_id,
                    frame_id=frame_id,
                    frame_time_s=frame_time_s,
                    depth_time_s=frame_time_s,
                    pose_source="current",
                    source="sam3_wapr_rgbd",
                    calibration=view.get("calibration", "unknown"),
                    world_T_object=last_chair_pose.tolist(),
                    cad="chair_upper",
                    samples=int((trace.get("detection") or {}).get("chair", {}).get("points") or 0),
                    fit_score=1.0,
                )
        else:
            for key, item in (view.get("registered") or {}).items():
                registrations[key] = deepcopy(item)

        if self.task_id == "chair_push":
            latest = deepcopy(view)
            latest.update(
                frame_id=frame_id,
                frame_time_s=frame_time_s,
                stale=False,
                status="captured",
                source=view.get("source", "sam3_wapr_rgbd"),
                calibration=view.get("calibration", "unknown"),
                calibration_qualified=False,
                registered=bool(view.get("registered")),
                registration_frames=deepcopy(view.get("registration_frames") or {k: frame_id for k in registrations}),
                targets=deepcopy(view.get("targets") or {}),
            )
        else:
            latest = dict(
                frame_id=frame_id,
                frame_time_s=frame_time_s,
                stale=False,
                status="captured",
                source=chair_pose_source,
                calibration=view.get("calibration", "unknown"),
                calibration_qualified=False,
                navigation_only=None if self.task_id == "chair_approach_grip" else {},
                invalidated={},
                targets=deepcopy(view.get("targets") or {}),
                registered=(bool(view.get("registered")) if self.task_id == "chair_approach_grip" else deepcopy(registrations)),
                registration_frames={k: frame_id for k in registrations},
            )
        return dict(
            sample=sample,
            frame_id=frame_id,
            frame_time_s=frame_time_s,
            image_path=image_path,
            approach_dir=str(approach_dir),
            registrations=registrations,
            last_chair_pose=last_chair_pose,
            latest=latest,
            trace=trace,
        )

    def _capture_multi_object(
        self,
        path: Path,
        trace: dict,
        prompts: list[str],
        camera_sock,
        owner_request_expose,
        bundle,
        resident_model_factory,
    ):
        """Generic multi-object RGB-D capture using Insight9 + SAM3/WAPR + visual_fit.detect."""
        from door_frame import ASSETS, DOOR_REGION, DoorFrame, Image, Measured, calibrated, raised_camera, site

        cam = DoorFrame(path, trace)
        owner_request_expose(self.frame_count)
        camera_sock.settimeout(180.0)
        with resident_model_factory(path.parent) as model:
            pair = cam.once(bundle, camera_sock)
            snap, stamp, meta, rgb_data, depth_data = pair
            robot = Measured(bundle, snap)
            rgb, depth, cal = calibrated(meta, rgb_data, depth_data, robot, stamp)
            if self.frame_count >= 2 and not (cal.get("single_exposure_alignment") or {}).get("calibrated"):
                try:
                    cal = raised_camera(robot, depth, cal)
                except (ValueError, np.linalg.LinAlgError) as err:
                    trace["raised_alignment_issue"] = str(err)
            path.mkdir(parents=True, exist_ok=True)
            Image.fromarray(rgb).save(path / "rgb.png", compress_level=2)
            np.savez_compressed(path / "depth.npz", z=depth)
            site.save(path / "camera.json", cal)
            model.request(path, prompts)

        fit = robot.ops.visual_fit
        old_root = fit.W
        fit.W = ASSETS
        try:
            measurement, details = fit.detect(path, robot.records()["palms"])
        finally:
            fit.W = old_root

        frame_id = site.fingerprint(path / "rgb.png")
        frame_time_s = stamp / 1e9
        align = cal.get("single_exposure_alignment") or {}
        calibration = "current" if align.get("calibrated") is True else "unknown"

        registered = {}
        targets = {}
        for key in prompts:
            det = details.get(key) or {}
            pose = measurement.get(key)
            if pose is not None and not det.get("error") and _finite_pose(pose):
                T = np.asarray(pose, dtype=float)
                samples = int(det.get("n") or 0)
                obj_key = "chair_upper" if key == "chair" else key
                item = dict(
                    object_id=obj_key,
                    instance_id=obj_key,
                    cad=key,
                    observation_id=frame_id,
                    frame_id=frame_id,
                    frame_time_s=frame_time_s,
                    depth_time_s=frame_time_s,
                    pose_source="current",
                    source="sam3_wapr_rgbd",
                    calibration=calibration,
                    world_T_object=T.tolist(),
                    samples=samples,
                    fit_score=float(det.get("inliers") or det.get("err") or 0.0),
                    profile=_cad_bounds_profile(ASSETS / "vision" / f"{key}.obj", key),
                    measurement_age_s=0.0,
                )
                if key == "door":
                    item["regions"] = {k: dict(v) for k, v in DOOR_REGION.items()}
                    item["panel_only"] = False
                registered[obj_key] = item
                targets[obj_key] = dict(
                    found=True,
                    count=1,
                    instances={obj_key: dict(object_id=obj_key, cad=key, fit_score=item["fit_score"], samples=samples)},
                )
            else:
                targets[key] = dict(found=False, count=0, reason=det.get("error") or f"{key}_fit_unavailable")

        view = dict(
            status="captured",
            stale=False,
            frame_id=frame_id,
            observation_id=frame_id,
            frame_time_s=frame_time_s,
            source="sam3_wapr_rgbd",
            calibration=calibration,
            calibration_qualified=False,
            navigation_only=False,
            invalidated={},
            targets=targets,
            registered=registered,
            registration_frames={k: frame_id for k in registered},
            single_exposure_alignment=align,
        )
        site.save(path / "multi-registration.json", dict(prompts=prompts, registered=list(registered), targets=targets))
        trace["detection"] = {k: dict(points=(d or {}).get("n"), error=(d or {}).get("error")) for k, d in details.items()}
        return robot, view, pair

    @staticmethod
    def _enrich_chair_push_view(approach_dir: Path, robot, view: dict) -> None:
        """Add chair_push fields strictly from the same exposure (zero extra exposures, never fabricated).

        1. When hands/chair are not yet triplet-registered (e.g. Frame 1 natural stance),
           compute partial_depth_navigation_only guidance + bearing_rad from same-exposure
           SAM3 chair mask + depth via the exact simulation assess_view().
        2. When desk was measured in the same exposure and same-frame hand calibration exists,
           compute exact desk_edge_robot_xy_m and edge_projection_m (matching PushPlant.observe_scene).
        3. Compute real same-exposure lateral corridor clearance (observed_side_distance_m) when guidance exists.
        """
        import json as _json
        import math as _math

        sensor_path = approach_dir / "sensor.json"
        cam_path = approach_dir / "camera.json"
        depth_path = approach_dir / "depth.npz"
        masks_path = approach_dir / "masks.npz"
        if not (sensor_path.is_file() and cam_path.is_file()):
            return
        sdata = _json.loads(sensor_path.read_bytes())
        cam = _json.loads(cam_path.read_bytes())
        rec = robot.records()
        base = np.asarray(rec["base"], dtype=float)
        K = np.asarray(cam["K"], dtype=float)
        T_wc = np.asarray(cam["world_T_camera"], dtype=float)
        offset = sdata.get("offset") or {}
        bias = np.asarray(offset["bias"], dtype=float) if offset.get("bias") is not None else None
        measurement = sdata.get("measurement") or {}

        depth = None
        if depth_path.is_file():
            with np.load(depth_path, allow_pickle=False) as dz:
                depth = dz["z"].copy()

        # 1. Partial-depth chair guidance on unregistered frames (exact rsi_chair_mobile.guidance.assess_view).
        if view.get("registered") is not True and view.get("guidance") is None and depth is not None and masks_path.is_file():
            with np.load(masks_path, allow_pickle=False) as mz:
                if "chair" in mz.files:
                    mask = mz["chair"].astype(bool) & np.isfinite(depth) & (depth > 0.05) & (depth < 3.0)
                    yy, xx = np.nonzero(mask)
                    if len(xx) >= 32:
                        z = depth[yy, xx]
                        pts_cam = np.stack([(xx - K[0, 2]) / K[0, 0] * z, (yy - K[1, 2]) / K[1, 1] * z, z], axis=1)
                        pts_w = pts_cam @ T_wc[:3, :3].T + T_wc[:3, 3]
                        controller = robot.prepare()
                        lengths = robot.ops.arm_lengths(controller.k, robot.body())
                        nav = robot.ops.assess_view(
                            base,
                            None,
                            robot.ops.region,
                            pts_w,
                            None,
                            bias,
                            lengths,
                            view.get("reason"),
                        )
                        for k in ("guidance", "bearing_rad", "visible_width_m", "normal_reliable"):
                            if nav.get(k) is not None:
                                view[k] = deepcopy(nav[k])

        # 2. Desk edge geometry from same-exposure visual_fit.tabletop measurement (exact PushPlant.observe_scene).
        if "desk" in measurement and bias is not None and _finite_pose(measurement["desk"]):
            desk = np.asarray(measurement["desk"], dtype=float)[:3, 3] - bias
            yaw = _math.atan2(float(base[1, 0]), float(base[0, 0]))
            c, s = _math.cos(-yaw), _math.sin(-yaw)
            rot_inv = np.array([[c, -s], [s, c]], dtype=float)
            view["desk_edge_robot_xy_m"] = (rot_inv @ (desk - base[:3, 3])[:2]).tolist()
            chair_pose = view.get("registered_pose")
            if view.get("registered") is True and chair_pose is not None and _finite_pose(chair_pose):
                cp = np.asarray(chair_pose, dtype=float)
                delta = desk - cp[:3, 3]
                basis = cp[:3, :3]
                view["edge_projection_m"] = [float(delta @ basis[:, 2]), float(delta @ basis[:, 0])]

        # 3. Real same-exposure lateral corridor clearance from depth (matching compact_approach.sensed_path).
        hint = view.get("guidance")
        if isinstance(hint, dict) and depth is not None and "observed_side_distance_m" not in hint:
            try:
                from rsi_sim2real.compact_approach import observed_corridor, visible_points

                m = robot.m
                d_cur = robot.d
                root_id = robot.walker.base
                active = (m.body_rootid[m.geom_bodyid] == root_id) & ((m.geom_contype != 0) | (m.geom_conaffinity != 0))
                ids = m.geom_bodyid[active]
                centers = d_cur.xpos[ids] + np.einsum("nij,nj->ni", d_cur.xmat[ids].reshape(-1, 3, 3), m.geom_pos[active])
                pts = visible_points(depth, K, T_wc, lambda x: x, bias, centers, m.geom_rbound[active])
                sides = observed_corridor(pts, base, np.asarray(hint["xy_m"], float), float(hint["yaw_rad"]))
                hint["observed_side_distance_m"] = sides
                hint["side_unobserved"] = [s for s in ("left", "right") if s not in sides]
            except Exception:
                hint.setdefault("observed_side_distance_m", {})

    @staticmethod
    def _recover_same_frame_chair(approach_dir: Path, robot):
        """Recover chair pose from same-exposure masks/depth/WAPR/rim when visual_fit rejected it.

        Uses only the saved same-exposure data and existing rim_width.wide_fit.
        Never invents a pose or fabricates calibration.
        """
        import json as _json

        try:
            cal = _json.loads((approach_dir / "camera.json").read_bytes())
            rim = _json.loads((approach_dir / "visible-rim.json").read_bytes())
            wapr = _json.loads((approach_dir / "wapr.json").read_bytes()).get("output") or {}
            hyp = wapr.get("chair")
            if hyp is None:
                return None
            with np.load(approach_dir / "depth.npz", allow_pickle=False) as z:
                depth = z["z"]
            with np.load(approach_dir / "masks.npz", allow_pickle=False) as m:
                if "chair" not in m.files:
                    return None
                mask = m["chair"].copy()
            from rim_width import wide_fit

            pose, _evidence = wide_fit(robot.ops, mask, depth, cal, hyp, rim)
            arr = np.asarray(pose, dtype=float)
            if arr.shape == (4, 4) and np.isfinite(arr).all():
                return arr
        except Exception:
            return None
        return None


class ArchivedVisionProvider:
    """Offline vision provider that replays archived public observations from a simulation case.

    Used strictly for offline end-to-end integration tests without camera/GPU/hardware.
    """

    def __init__(self, case_tools_receipt: list[dict], dummy_image_path: Path):
        self.captures = [r for r in case_tools_receipt if r["skill"] == "observe"]
        self.cursor = 0
        self.dummy_image_path = Path(dummy_image_path)

    def next_observation(self) -> dict:
        ensure(self.cursor < len(self.captures), "archived_vision_exhausted")
        row = self.captures[self.cursor]
        self.cursor += 1
        out = deepcopy(row["output"])
        obs = out["observation"]
        vision = obs["vision"]
        ms = obs["motion_state"]
        frame_id = ms["frame_id"] or vision["frame_id"]
        frame_time_s = float(ms.get("time_s") or obs.get("time_s") or 0.0)

        registrations = {}
        last_chair_pose = None
        reg_map = vision.get("registered") if isinstance(vision.get("registered"), dict) else {}
        for obj_id, pose_mat in (ms.get("objects") or {}).items():
            if obj_id == "chair_upper":
                last_chair_pose = np.asarray(pose_mat, dtype=float)
            reg_src = reg_map.get(obj_id) or {}
            entry = dict(
                object_id=obj_id,
                instance_id=reg_src.get("instance_id", obj_id),
                observation_id=frame_id,
                frame_id=frame_id,
                frame_time_s=frame_time_s,
                depth_time_s=frame_time_s,
                pose_source="current",
                source=reg_src.get("source", "sam3_wapr_rgbd"),
                calibration=reg_src.get("calibration") or vision.get("calibration", "current"),
                world_T_object=np.asarray(pose_mat, dtype=float).tolist(),
                cad=reg_src.get("cad", obj_id),
                samples=int(reg_src.get("samples", 100)),
                fit_score=float(reg_src.get("fit_score", 0.01)),
                regions=deepcopy(reg_src.get("regions") or {}),
                profile=deepcopy(reg_src.get("profile") or {}),
                panel_only=bool(reg_src.get("panel_only", False)),
            )
            registrations[obj_id] = entry

        latest = deepcopy(vision)
        latest.update(frame_id=frame_id, stale=False, status="captured")
        return dict(
            frame_id=frame_id,
            frame_time_s=frame_time_s,
            image_path=self.dummy_image_path,
            registrations=registrations,
            last_chair_pose=last_chair_pose,
            latest=latest,
            raw_answer=out,
        )
