"""Shared, optional Python cell methods. No planner RPC or policy decisions."""

import hashlib
import inspect
import json
from copy import deepcopy
from functools import lru_cache, wraps
from pathlib import Path

from . import facts

VERSION = "rsi-cell-helpers/1"
VISION = {"object_id", "frame_id", "box_xyxy_px"}


@lru_cache(maxsize=1)
def source_digest():
    """Digest only the frozen helper package, with deterministic path order."""
    code = {
        p.name: hashlib.sha256(p.read_bytes()).hexdigest()
        for p in sorted(Path(__file__).resolve().parent.glob("*.py"))
    }
    recovery = Path(__file__).resolve().parents[2] / "rsi_sim2real" / "recovery.py"
    if recovery.is_file():
        code["rsi_sim2real/recovery.py"] = hashlib.sha256(recovery.read_bytes()).hexdigest()
    return hashlib.sha256(json.dumps(code, sort_keys=True, separators=(",", ":")).encode()).hexdigest()


def _enabled(required, api):
    if not required:
        return True
    if required == "rgbd":
        spec = api.get("locate_visible_object", {}).get("parameters", {})
        return "observe" in api and "scene_truth" not in api and VISION <= set(spec.get("required", ()))
    return required in api


def expose(keys, *, needs=None, batch=False):
    """One declaration drives the AST allowlist, model guide and runtime."""

    def decorate(fn):
        @wraps(fn)
        def invoke(self, *args, **kwargs):
            from ..experiment_access import public_view

            if needs and not _enabled(needs, self._helper_api()):
                out = dict(available=False, reason="capability_unavailable")
            elif batch:
                # Dispatch errors must retain the ordinary runner semantics.
                out = fn(self, *args, **kwargs)
            else:
                try:
                    out = dict(available=True, source="public_inputs")
                    out.update(fn(self, *args, **kwargs))
                    # Return an independent JSON value, including for observations.
                    out = json.loads(json.dumps(out, ensure_ascii=False, allow_nan=False))
                except (
                    TypeError,
                    AttributeError,
                    KeyError,
                    ArithmeticError,
                    ValueError,
                    RecursionError,
                ) as exc:
                    out = dict(available=False, reason=str(exc)[:220] or "invalid_arguments")
                except ImportError:
                    out = dict(available=False, reason="numeric_runtime_unavailable")
            self._note_helper(fn.__name__, out)
            return public_view(out)

        sig = inspect.signature(fn)
        invoke._spec = dict(
            signature=fn.__name__ + str(sig.replace(parameters=list(sig.parameters.values())[1:])),
            returns=keys,
            meaning=fn.__doc__,
            needs=needs,
            effect="listed_localizations"
            if batch
            else ("current_capture" if needs == "rgbd" else "read_only"),
        )
        return invoke

    return decorate


class CellHelpers:
    def _init_helpers(self):
        object.__setattr__(self, "_usage", {})
        object.__setattr__(self, "_point_queries", 0)

    def _remember_public(self, observation):
        # The agent can edit its own obs dict. Never bind calibration, profile
        # or freshness checks to that mutable copy. No extra backend.observe().
        o = observation if isinstance(observation, dict) else {}
        robot, vision = o.get("robot"), o.get("vision")

        def pick(value, names):
            return {k: deepcopy(value[k]) for k in names if isinstance(value, dict) and k in value}

        hands = robot.get("hands") if isinstance(robot, dict) else None
        r = pick(robot, ("position_m", "yaw_rad"))
        if isinstance(hands, dict):
            r["hands"] = {
                side: pick(hand, ("side", "command_rad", "profile_sha256")) for side, hand in hands.items()
            }
        v = pick(vision, ("frame_id", "frame_time_s", "camera", "capture_base_xy", "capture_yaw_rad"))
        object.__setattr__(self, "_current", dict(time_s=o.get("time_s"), robot=r, vision=v))
        nav = getattr(self._robot, "_navigation", None) if v else None
        object.__setattr__(self, "_capture_epoch", getattr(nav, "_capture_epoch", None))

    def _helper_api(self):
        from .compat import public_catalog

        api = getattr(self._robot, "api", None)
        return public_catalog(api()) if callable(api) else {}

    def _note_helper(self, name, result):
        key = (
            "missing"
            if result.get("available") is False
            else (
                "diagnostic"
                if result.get("valid") is False
                or result.get("exceeds_speed") is True
                or result.get("interruption")
                or result.get("conflict") is True
                else "returned"
            )
        )
        counts = self._usage.setdefault(name, {})
        counts[key] = counts.get(key, 0) + 1

    def _flush_helpers(self):
        if not self._usage:
            return
        store = (
            getattr(self._robot, "_store", None)
            if "_store" in getattr(self._robot, "__dict__", {})
            else None
        )
        if store is not None and callable(getattr(store, "event", None)):
            try:
                store.event(
                    "cell_helpers",
                    attempt_id=self._robot._attempt,
                    version=VERSION,
                    source=source_digest(),
                    counts=deepcopy(self._usage),
                )
            except (AttributeError, OSError, ValueError, TypeError):
                # Optional counters cannot cause re-execution after a physical command.
                return

    @expose("version signatures | signature returns meaning effect")
    def helper_info(self, name=None):
        """当前能力内可用的同单元方法。缺项按 None，不自动调动作或恢复。"""
        available = specifications(self._helper_api())
        if name is None:
            return dict(version=VERSION, signatures=[r["signature"] for r in available.values()])
        if not isinstance(name, str) or name not in available:
            return dict(available=False, reason="helper_unavailable")
        return dict(version=VERSION, **available[name])

    @expose("state regions gap_m center_palm_m opposed closure_error co_motion drift_m held slipping lost record")
    def observe_interaction(self, sample, history=()):
        """同帧测量 side/object_id/reference/time_s/reference_T_palm/parts_m/center_m/surface_m/uncertainty_m，history 为同实例历次 record。仅估计，缺测未知，不取帧或执行。"""
        from .interaction import observe_interaction

        return observe_interaction(sample, history)

    @expose("state pixel margin offset_rad optical_depth_m")
    def assess_visibility(self, camera_world, intrinsics, size, point, *, radius=.035, occluders=()):
        """按相机位姿、内参和已测遮挡球估计视野。投影不能证明目标存在。"""
        from rsi_sim2real.recovery import assess_visibility
        return assess_visibility(camera_world, intrinsics, size, point, radius=radius, occluders=occluders)

    @expose("views_rad")
    def plan_viewpoint(self, bearing_rad=None, *, pitch_rad=0., previous=(), side=1):
        """给出与已用视角有明显差别的偏航、俯仰候选。不会移动或拍摄。"""
        from rsi_sim2real.recovery import plan_viewpoint
        return dict(views_rad=plan_viewpoint(bearing_rad=bearing_rad, pitch_rad=pitch_rad,
                                             previous=previous, side=side))

    @expose("target_m")
    def clear_occlusion(self, origin, target, hand, *, right=True, gap=.115):
        """计算让出视线的手部候选点。未验证可达性、净空或空手状态。"""
        from rsi_sim2real.recovery import clear_occlusion
        return dict(target_m=clear_occlusion(origin, target, hand, right=right, gap=gap))

    @expose("registration positions bias")
    def relocalize(self, points, anchors, *, calibration=None):
        """只配准当前帧。anchors 为同帧每个可见腕的视觉XYZ与编码器XYZ对，最多两组。"""
        from rsi_sim2real.recovery import relocalize
        if len(anchors)>2:
            raise ValueError("at most two same-frame wrist anchors")
        result = relocalize(points, anchors, calibration=calibration)
        return dict(registration=result["source"], positions=result["positions"], bias=result["bias"])

    @expose("state opposition confirmed")
    def assess_interaction(self, *, opposition=None, rise_m=None, relative_error_m=None, travel_m=.07):
        """用抬升量、相对偏差和指关节受阻量区分缺测、滑移和未提起。"""
        from rsi_sim2real.recovery import assess_interaction
        return assess_interaction(opposition=opposition, rise_m=rise_m,
                                  relative_error_m=relative_error_m, travel_m=travel_m)

    @expose("proposal")
    def plan_recovery(self, evidence):
        """只建议下一步，输入 visible、occluded、hand_seen、held、contact_lost、reachable、stable、achieved 等布尔字段。"""
        from rsi_sim2real.recovery import plan_recovery
        if (not isinstance(evidence, dict) or not evidence or
                not all(type(v) is bool or (k=="held" and v is None) for k,v in evidence.items())):
            raise ValueError("expected named boolean observations")
        return dict(proposal=plan_recovery(**evidence))

    @expose("reposition reason remaining_m progress_m travelled_m projected_m")
    def assess_adjustment(self, previous_xy_m, remaining_xy_m, measured_delta_xy_m, *,
                          stable, fresh, gained_landmark=False, resolution_m=.05, goal_uncertainty_m=.15):
        """同一水平系内比较移动前后偏差和实测位移。结合支撑、新证据及新见目标建议是否继续挪步。"""
        from rsi_sim2real.recovery import assess_adjustment
        return assess_adjustment(previous_xy_m,remaining_xy_m,measured_delta_xy_m,
                                 stable=stable,fresh=fresh,gained_landmark=gained_landmark,
                                 resolution_m=resolution_m,goal_uncertainty_m=goal_uncertainty_m)

    @expose("com_margin_m capture_margin_m capture_xy_m height_m")
    def support_margin(self, points_m, com_m, velocity_xy_m_s):
        """用承重足底点、质心和水平速度估计支撑余量。输入同一重力对齐坐标系，负数表示投影越界。"""
        from rsi_sim2real.recovery import support_margin
        return support_margin(points_m,com_m,velocity_xy_m_s)

    @expose("valid reason scope")
    def validate_call(self, name, arguments):
        """只核对公开入参。时效、签名、可达和物理效果仍由真实技能判断。"""
        try:
            if (
                not isinstance(name, str)
                or not isinstance(arguments, dict)
                or not all(isinstance(k, str) for k in arguments)
            ):
                raise ValueError("skill_name_and_arguments_required")
            self._check_call(name, arguments, strict=True)
        except (ValueError, TypeError, KeyError, OverflowError) as exc:
            return dict(valid=False, reason=str(exc)[:550], scope="public_parameters")
        return dict(valid=True, scope="public_parameters")

    @expose("bound id_matches occupied lost opposed_touch thumb_plus_other stable_hold conflict")
    def hand_facts(self, obs, side, object_id):
        """当前绑定和受力独立。旧 ID 或手指接触不能证明持稳。"""
        return facts.hand_facts(obs, side, object_id)

    @expose("ready matches next_skill present has_candidate")
    def grasp_facts(self, prep, *, side, object_id, observation_id):
        """逐字段核对准备回执，保留原参数包，不签发抓取权限。"""
        return facts.grasp_facts(prep, side=side, object_id=object_id, observation_id=observation_id)

    @expose(
        "released detached fully_opened supported stable inside_destination exact_pose_matched withdrawn failed_phase"
    )
    def placement_facts(self, receipt):
        """放置各分项来自同一回执。撤手失败不能推断物体未落稳。"""
        return facts.placement_facts(receipt)

    @expose(
        "check_completed observed_clear gate_present held_side_matches target_matches settled steering_ready"
    )
    def nav_facts(self, clearance, obs, *, carry_hand=None, target_xy_m=None, target_yaw_rad=None):
        """区分检查完成、通路、扫掠手侧和目标匹配。无运动授权。"""
        return facts.nav_facts(
            clearance, obs, carry_hand=carry_hand, target_xy_m=target_xy_m, target_yaw_rad=target_yaw_rad
        )

    @expose("delta_xy_m distance_m delta_yaw_rad settled steering_ready unmet")
    def settling_facts(self, obs, *, target_xy_m=None, target_yaw_rad=None):
        """从原目标减去实测值。停稳、就绪和到位分别判断。"""
        return facts.settling_facts(obs, target_xy_m=target_xy_m, target_yaw_rad=target_yaw_rad)

    @expose(
        "pivot_world_m opening_axis_world opening_rad opening_speed_rad_s current estimate free_stop_opening_rad"
    )
    def hinge_facts(self, obs, object_id):
        """读取物体的开度、正向轴与预测，先看 current。"""
        return facts.hinge_facts(obs, object_id)

    @expose(
        "exceeds_speed nominal_minimum_s segments[limiting_joints over_limit shortfall_s]",
        needs="execute_hand_trajectory",
    )
    def trajectory_timing(self, side, points):
        """按已绑定手型、当前指令和从动限速逐段预检，保留原关键帧与时间。"""
        from .timing import check

        return dict(check(self._current, side, points), source="command_and_coupled_limits")

    @expose("delta_rad")
    def yaw_delta(self, target, current):
        """最短有符号角差 target-current，弧度，[-π,π)。不表示指定的多圈旋转。"""
        from .geometry import yaw_delta

        return dict(delta_rad=yaw_delta(target, current))

    @expose("length_m direction_xy along_m lateral_m remaining_m zero_length")
    def progress(self, start_xy_m, target_xy_m, current_xy_m):
        """沿目标方向投影，左侧横差为正。零长度时方向及投影未知。"""
        from .geometry import progress

        return progress(start_xy_m, target_xy_m, current_xy_m)

    @expose("reference_T_object position_m orientation_xyzw")
    def relative_pose(self, world_T_reference, world_T_object):
        """两个同帧世界 4×4 刚体变换，返回参考系下的物体位姿。"""
        from .geometry import relative_pose

        return relative_pose(world_T_reference, world_T_object)

    @expose("point_m")
    def transform_point(self, point_m, target_T_source):
        """将源坐标系中一点按 4×4 刚体变换转到目标系。"""
        from .geometry import transform_point

        return transform_point(point_m, target_T_source)

    @expose("position_m orientation_xyzw")
    def held_wrist(self, obs, side, object_id, xyz_m, *, yaw_rad=None, orientation_xyzw=None):
        """同一时刻持物相对变换反推腕。给目标世界位置与一种绝对朝向，不做 IK。"""
        from .geometry import held_wrist

        p, q = held_wrist(obs, side, object_id, xyz_m, yaw_rad=yaw_rad, orientation_xyzw=orientation_xyzw)
        return dict(position_m=p, orientation_xyzw=q, time_s=obs["time_s"], source="rigid_offset_hypothesis")

    @expose("position_m orientation_xyzw")
    def orbit_pose(self, p_m, orientation_xyzw, pivot_m, axis_world, angle_rad, *, offset_world_m=(0, 0, 0)):
        """绕世界轴心和给定正轴旋转后平移，输入输出均为世界位姿。"""
        from .geometry import orbit_pose

        p, q = orbit_pose(
            p_m, orientation_xyzw, pivot_m, axis_world, angle_rad, offset_world_m=offset_world_m
        )
        return dict(position_m=p, orientation_xyzw=q)

    @expose("size_m center_m region_margins_m minimum_margin_m box_distance_m envelope_world_m")
    def bounds_geometry(self, bounds_m, *, frame, region_m=None, obstacle_m=None, world_T_frame=None):
        """各框均为 frame 下 [低点,高点]。可求入区余量、框距或世界包络，不判承托。"""
        from .geometry import bounds_geometry

        return bounds_geometry(
            bounds_m, frame=frame, region_m=region_m, obstacle_m=obstacle_m, world_T_frame=world_T_frame
        )

    @expose("arguments.points_world_m arguments.wrist_orientations_xyzw")
    def wrist_targets(self, obs, updates):
        """复制五点。updates 按 left/right 给 position_m 或 delta_world_m，可给 orientation_xyzw。"""
        from .geometry import wrist_targets

        return wrist_targets(obs, updates)

    @expose("point_world_m optical_z_m self_mask_checked", needs="rgbd")
    def depth_point(self, frame_id, uv):
        """当前原图整数 [u,v] 光轴深度表面点。无自身掩膜时显式标注。"""
        from .vision import measure

        return measure(self, "depth_point", frame_id, uv)

    @expose("point_world_m optical_z_m incidence_cos", needs="rgbd")
    def pixel_on_plane(self, frame_id, uv, point_m, normal):
        """原图像素射线与给定世界平面的交点，不能当作深度实测。"""
        from .vision import measure

        return measure(self, "pixel_on_plane", frame_id, uv, point_m, normal)

    @expose("pixel optical_z_m in_image", needs="rgbd")
    def project(self, frame_id, point_m):
        """把世界点投影到当前原图。落在图内不能证明可见。"""
        from .vision import measure

        return dict(measure(self, "project", frame_id, point_m), source="camera_projection")

    @expose("results dispatched interruption", needs="rgbd", batch=True)
    def locate_objects(self, frame_id, items):
        """1–8 个 {object_id,box_xyxy_px} 各执行一次原定位技能。逐项查看 binding_confirmed 和 observation_id。"""
        from .vision import locate

        return locate(self, frame_id, items)


_DECLARED = {name: fn._spec for name, fn in vars(CellHelpers).items() if hasattr(fn, "_spec")}
NAMES = frozenset(_DECLARED)


def specifications(api):
    return {name: deepcopy(spec) for name, spec in _DECLARED.items() if _enabled(spec["needs"], api)}


def guide(api, compact=False):
    """Same signed methods for every transport. Never a new planner tool."""
    visible = specifications(api)
    adaptation = (
        "移动获准时，可在同一程序内按实测进展继续调整站位。"
        "先查支撑和通路，目标不可见可换视角，够得到就继续，没进展换方法。"
        "每个新操作状态只取一帧，不在原位重拍。"
        if "move_base" in api and "scene_truth" not in api
        else ""
    )
    hints = []
    for name, spec in visible.items():
        if name == "helper_info":
            continue
        if compact:
            hints.append(name)
        else:
            hints.append(spec["signature"].replace(", ", ",") + "→" + spec["returns"].replace(" ", "/"))
    return (
        "同单元直接 robo.方法，不走 robo.call。可选，返回字典，先看 available，缺测 None，"
        "失败看 reason。robo.helper_info(name) 查签名。"
        + (
            "仅 locate_objects 会逐项执行定位和原有注册，items 每项为 object_id 与 box_xyxy_px。"
            if "locate_objects" in visible
            else ""
        )
        + "无自动动作或回滚。"
        + adaptation
        + " ".join(hints)
    )


def shorter_hints(packet):
    """Give up optional tutorial text before removing any live data or image.

    Work only on outer copies. A cached thread or another transport may be
    concurrently reading the original guides. Helper methods remain callable.
    """
    iface = packet.get("interface")
    if not isinstance(iface, dict) or "python_helpers" not in iface:
        return
    current = iface["python_helpers"]
    brief = "可在单元直接调用 robo.helper_info() 查可选方法。无自动恢复。"
    if isinstance(current, str) and len(current) > len(brief):
        yield dict(packet, interface=dict(iface, python_helpers=brief))
    yield dict(packet, interface={k: v for k, v in iface.items() if k != "python_helpers"})


def fit_hint(packet, render, count, limit):
    """The original no-helper prompt is always the last fallback."""
    text = render(packet)
    length = count(text)
    if length > limit:
        for smaller in shorter_hints(packet):
            text = render(smaller)
            length = count(text)
            if length <= limit:
                break
    return text, length


def declared_methods(document):
    """Read only the restricted public attribute syntax of actual program cells."""
    import ast

    used = set()
    for stage in document.get("stages", ()):
        for cell in stage.get("cells", ()):
            code = cell.get("code")
            if isinstance(code, str):
                try:
                    tree = ast.parse(code)
                except SyntaxError:
                    continue  # Existing cell admission owns syntax errors.
                used.update(
                    n.attr
                    for n in ast.walk(tree)
                    if isinstance(n, ast.Attribute)
                    and n.attr in NAMES
                    and isinstance(n.value, ast.Name)
                    and n.value.id == "robo"
                )
    return used


def bind_program(document, *, frozen):
    """Seal only helper-using programs. Old program digests stay valid."""
    used = declared_methods(document)
    if not used and "cell_helpers" not in document:
        return
    expected = {"version": VERSION, "source": source_digest()}
    if frozen or "cell_helpers" in document:
        if document.get("cell_helpers") != expected:
            raise ValueError("Program requires the exact cell helper version and source used when sealed")
    else:
        document["cell_helpers"] = expected
