"""Read-only aligned-branch diagnostics from the shutter epoch. Never returns an action plan."""
import json
import math

from policy import SIDES, PHASES, ensure, np, site
from planning import acceptable, digest
from chair_approach_grip.guards import registered


def placement(view):
    """Display the published g0001 aligned() tests without changing the cell's decision."""
    guide = view.get("guidance") or {}
    ensure(guide.get("source")=="registered_region", "missing_chair_guidance")
    nx,ny = guide["normal_robot_xy"]
    distance,target,reach,side = [guide[k] for k in
        ("range_m","target_distance_m","max_extension_m","side_m")]
    ensure(all(type(v) in (int,float) and math.isfinite(v) for v in
           (nx,ny,distance,target,reach,side)) and min(distance,target,reach)>0 and
           abs(math.hypot(nx,ny)-1)<=.01, "invalid_reach_geometry")
    center_y = distance*ny+side*nx
    yaw = math.atan2(ny,nx)
    checks = dict(distance=abs(distance-target)<=.08, extension=distance<reach, lateral=abs(side)<=.050,
                  center=abs(center_y)<=.082, yaw=abs(yaw)<=.15)
    return dict(aligned=all(checks.values()), checks=checks, distance_m=distance,
                distance_error_m=distance-target, target_m=target, reach_m=reach,
                side_m=side, center_y_m=center_y, yaw_rad=yaw)


def projected(cal, xyz):
    w2c = np.linalg.inv(np.asarray(cal["world_T_camera"]))
    camera = np.asarray(xyz) @ w2c[:3,:3].T + w2c[:3,3]
    pixels = camera @ np.asarray(cal["K"]).T
    return [[round(u/z,1),round(v/z,1)] if z>0.01 else None for u,v,z in pixels]


def projection(plan, robot, cal):
    """Return display pixels of planned palm origins. No gain, joint or finger series."""
    _,mounts,_ = robot.walker.measured()
    overlays = []
    for segment, path in zip(plan["segments"], plan["paths"], strict=True):
        count = segment["sample_count"]
        ensure(count>0 and segment["label"]==path["label"], "phase_identity")
        xyz,rot = np.asarray(path["markers"]), np.asarray(path["rotations"])
        ensure(xyz.shape==(count+1,5,3) and rot.shape==(count+1,5,3,3) and
               np.isfinite(xyz).all() and np.isfinite(rot).all(), "invalid_marker_path")
        points = {}
        for j,side in enumerate(SIDES):
            palm = xyz[:,3+j]+rot[:,3+j] @ np.linalg.inv(mounts[side])[:3,3]
            points[side] = projected(cal,palm)
        overlays.append(dict(label=segment["label"], nominal_s=float(segment["duration"]),
                             samples=count, pixels=points))
    ensure([row["label"] for row in overlays]==list(PHASES[1:]), "phase_order")
    return overlays


def evaluate(robot, view, out, report):
    """Evaluate only the request that the original cell made for this exposure."""
    current = report["geometry"]
    frame = view["frame_id"]
    ensure(registered(view) and frame==robot.frame, view.get("reason") or "missing_current_triplet")
    sensor = json.loads((out/"approach/sensor.json").read_bytes())
    ensure(sensor["exposure_seq"]==robot.seq==report["synchronization"]["feedback_seq"] and
           sensor["registered_frame"]==frame and sensor["vision"]==view and
           all(site.fingerprint(out/"approach"/k)==v for k,v in sensor["hashes"].items()),
           "registration_or_frame_changed")
    cal = json.loads((out/"approach/camera.json").read_bytes())
    align = cal["single_exposure_alignment"]
    ensure(align["calibrated"] is True and align["static_mount"] is False and
           cal["calibration_qualified"] is False and cal["field_extrinsics_qualified"] is None,
           "same_frame_alignment_required")
    place = current["placement"]
    ensure(place==placement(view) and place["aligned"], "outside_aligned_branch")
    current.update(status="planning",frame_id=frame,clock_ns=robot.ns)
    epoch = digest(view)
    print("已对齐。基于本次曝光配对的实测姿态，开始双手候选生成与 IK 预演。",flush=True)
    public,plan = robot.preview(view,out/"geometry-only",native_start=robot.walker.measured()[0])
    ensure(digest(view)==epoch and public["observation_id"]==frame and
           public["preview"] is True and "plan_id" not in public, "preview_epoch_changed")
    assessment = public["assessment"]
    current.update(assessment=assessment, issues=assessment["issues"], nominal_s=public["duration_s"])
    print("预演评估",assessment,flush=True)
    if not acceptable(assessment):
        current["status"]="infeasible"
        return public,None
    ensure(plan is not None,"missing_five_phase_preview")
    ensure(plan["observation_id"]==frame and plan["preview_seq"]==robot.seq, "foreign_preview")
    from grip_lane import compile_plan
    paths = compile_plan(plan)
    ensure(len(paths)==5 and len(plan["segments"])==5, "incomplete_grip")
    # A result is display-only. Never pass it to a Cursor, owner or DDS endpoint.
    current.update(status="feasible", phases=projection(plan,robot,cal))
    print("五段双手参考",[(r["label"],r["samples"]) for r in current["phases"]])
    return public,digest(plan)

