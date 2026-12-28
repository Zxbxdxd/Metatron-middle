"""Owner-confirmed wrist adapters for this G1. Only loaded in R1 field processes."""
from copy import deepcopy
from functools import lru_cache

from common import HERE, bindings, digest, ensure, np, packages, platform


def profile():
    data = packages.strict((HERE / "profile.json").read_bytes())["field_hand_mount"]
    ensure(data["id"] == "revo2-site-20261225" and
           set(data["wrist_T_hand_wxyz"]) == {"left", "right"}, "unknown_revo2_site")
    return data


def handshake(data):
    return b"R1-R08/" + digest(data).encode("ascii")


def _configure(model, ops, data):
    import mujoco as mj

    cfg = deepcopy(ops.cfg)
    # Check both rigid attachments before touching the private model. The
    # packaged geometry remains the source for the translation and finger axes.
    replacements = []
    for side, sign in (("left", 1), ("right", -1)):
        item = cfg["mounts"][side]
        wrist = model.body(f"robot_1/{side}_wrist_yaw_link").id
        base = model.body(f"robot_1/revo2_{side}/{side}_hand_base_link").id
        ensure(model.body_parentid[base] == wrist and model.body_jntnum[base] == 0 and
               item["hand_prefix"] == f"revo2_{side}/" and
               item["source"] == "declared simulation wrist mount" and
               np.allclose(model.body_pos[base], item["position_m"], atol=1e-9, rtol=0) and
               np.allclose(model.body_quat[base], item["quaternion_wxyz"], atol=1e-9, rtol=0),
               "unexpected_original_wrist_mount_" + side)
        q = np.asarray(data["wrist_T_hand_wxyz"][side], dtype=float)
        ensure(q.shape == (4,) and abs(np.linalg.norm(q)-1) < 1e-9, "invalid_site_quaternion")
        rotation = np.empty(9)
        mj.mju_quat2Mat(rotation, q)
        # +X is the palm normal, +Z points down the fingers.
        ensure(np.allclose(rotation.reshape(3,3), [[0,0,1],[-sign,0,0],[0,-sign,0]],
                           atol=1e-9, rtol=0), "wrong_site_axes_" + side)
        item.update(quaternion_wxyz=q.tolist(), source=data["id"],
                    axes="Revo2 +Z -> wrist +X; Revo2 +X -> wrist " + ("-Y" if sign == 1 else "+Y"))
        replacements.append((side, wrist, base, q))

    for _, _, base, q in replacements:
        model.body_quat[base] = q
    tmp = mj.MjData(model)
    mj.mj_setConst(model, tmp)
    mj.mj_resetData(model, tmp)
    mj.mj_kinematics(model, tmp)
    for side, wrist, base, _ in replacements:
        expected = ops.scene.body(tmp, wrist) @ ops.scene.mount(cfg["mounts"], side)
        ensure(np.allclose(expected, ops.scene.body(tmp, base), atol=1e-7, rtol=0),
               "field_mount_fk_" + side)
    cfg["field_hand_mount"] = data
    return cfg


@lru_cache(maxsize=1)
def field_platform():
    """Select geometry once before starting workers, never at a posture test.

    assets.resolve() opens a fresh in-memory MJB. SingleFrame and Measured
    consult the same process-local planning.bindings() cache. Install a private
    config copy there only after validating both transforms and the layout.
    The simulator runs in a different process and never calls this factory.
    """
    import mujoco as mj

    runtime, model, layout, *rest = platform()
    ops = bindings()
    cfg = _configure(model, ops, profile())
    layout = type(layout)(model, mj.MjData(model))
    from collision_shell import coordinator
    ops.Coordinator = coordinator(ops.Coordinator)
    ops.cfg = cfg
    return runtime, model, layout, *rest


def installed():
    data = bindings().cfg.get("field_hand_mount")
    ensure(data is not None and data == profile(), "field_mount_not_installed")
    return data

