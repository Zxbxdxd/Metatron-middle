"""Paths, wire formats, Revo2 unit mapping, and site wrist mount helpers."""
from __future__ import annotations

import hashlib
import json
import os
import struct
import sys
import time
from pathlib import Path
import numpy as np

SIM2REAL_DIR = Path(__file__).resolve().parent
ADAPTER_ROOT = SIM2REAL_DIR.parent
PROJECT_ROOT = ADAPTER_ROOT.parent
REPO_ROOT = ADAPTER_ROOT.parents[2]
WS_ROOT = Path(os.environ.get("SIM2REAL_WS_ROOT", str(REPO_ROOT))).resolve()
HARDWARE_DIR = ADAPTER_ROOT
SITE_VISION_DIR = ADAPTER_ROOT / "site_vision"
NATIVE_DIR = ADAPTER_ROOT / "native"
NATIVE_OWNER = Path(os.environ.get("SIM2REAL_NATIVE_OWNER", str(NATIVE_DIR / "sim2real-owner")))
SIM_EXPORT_ROOT = Path(
    os.environ.get(
        "SIM2REAL_SIM_EXPORT_ROOT",
        str(WS_ROOT / "exports" / "RSI3-OneCode-to-Metatron-20261229"),
    )
)
_DEFAULT_PUREFIVE_EXPORT = WS_ROOT / "exports" / "RSI3-PureFive-Deploy-20261230"
_BUNDLED_PUREFIVE_DELIVERY = REPO_ROOT / "deliveries" / "d12-purefive-standing-grip"
PUREFIVE_EXPORT_ROOT = Path(
    os.environ.get(
        "SIM2REAL_PUREFIVE_ROOT",
        str(_DEFAULT_PUREFIVE_EXPORT if _DEFAULT_PUREFIVE_EXPORT.is_dir() else _BUNDLED_PUREFIVE_DELIVERY),
    )
)
PUREFIVE_DIR = ADAPTER_ROOT / "purefive"
PUREFIVE_PROTOCOL = "onecode-pure-five/1"


def _resolve_python_env() -> Path:
    if os.environ.get("SIM2REAL_PYTHON"):
        return Path(os.environ["SIM2REAL_PYTHON"])
    for cand in (
        WS_ROOT / "data" / "validation" / "rsi-compact-20261224" / "env" / "bin" / "python",
        REPO_ROOT / ".portable" / "env" / "bin" / "python",
        REPO_ROOT / ".venv" / "bin" / "python",
    ):
        if cand.is_file():
            return cand
    return Path(sys.executable)


PYTHON_ENV = _resolve_python_env()
SIM_DEPS_DIR = WS_ROOT / "data" / "validation" / "rsi-compact-20261224" / "sim-deps"
AGENT_DEPS_DIR = WS_ROOT / "data" / "validation" / "rsi-compact-20261224" / "agent-deps"
_pp_parts = [str(p) for p in (SIM_DEPS_DIR, AGENT_DEPS_DIR) if p.is_dir()]
_pp_parts.append(str(ADAPTER_ROOT))
SUBPROCESS_PYTHONPATH = ":".join(_pp_parts)
HARDWARE_STORE = Path(os.environ.get("SIM2REAL_HARDWARE_STORE", str(WS_ROOT / "data" / "hardware")))
SIM2REAL_PENDING = HARDWARE_STORE / "sim2real-owner-unreconciled"

# Wire constants matching native/sim2real_reference.hpp & sim2real_session.hpp
HOLD = 0
MOTION = 1
FREEZE = 4
SIGNAL = 5
EXPOSE = 6

FLAG_GAIT = 1
FLAG_TRACKING = 2
FLAG_WRITE_FINGERS = 4
FLAG_EARLY_STOP = 8
FLAG_ALIGNED_OBS = 16

HEAD = struct.Struct("<6q")
FRAME_BYTES = 1184
ANCHOR_BYTES = 5 * 4 * 4 * 8   # 640
HANDS_BYTES = 12 * 8           # 96
FEEDBACK_REQ_HDR = struct.Struct("<2q")
FEEDBACK_REQ_BYTES = FEEDBACK_REQ_HDR.size + 8 * 29 * 8  # 16 + 1856 = 1872
ALIGNED_OBS_BYTES = 8 + (29 + 29 + 3 + 3 + 7) * 8 + 8    # 8 + 568 + 8 = 584
PROMPT_BYTES = 10979
# Wire layout (naturally 8-byte aligned before raw prompt bytes):
#   HEAD(48) + ANCHOR(640) + HANDS(96) + ALIGNED_OBS(584) + PROMPT(10979) = 12347
REF_PACKET_BYTES = HEAD.size + ANCHOR_BYTES + HANDS_BYTES + ALIGNED_OBS_BYTES + PROMPT_BYTES
REF_REQ_V2_BYTES = HEAD.size + FRAME_BYTES + FEEDBACK_REQ_BYTES
SESSION_MSG_BYTES = HEAD.size + FRAME_BYTES + ANCHOR_BYTES + HANDS_BYTES  # 48+1184+640+96 = 1968

SIDES = ("left", "right")
REVO_ORDER = np.array([1, 0, 2, 3, 4, 5], dtype=int)
REVO_INV_ORDER = np.array([1, 0, 2, 3, 4, 5], dtype=int)  # self-inverse swap of 0<->1
DT = 0.020
AHEAD = np.array([3, 8, 15, 24, 35], dtype=int)
SLOTS = (16, 7, 13, 24, 32)
GRAPH_SHA256 = "8022fb53f9d73d35ec6f15d92d7d9f8046c30ff7e98a0df35ff38eb42e5b9344"

clock = time.monotonic_ns


def ensure(cond, reason: str):
    if not cond:
        raise ValueError(reason)


def plain(v):
    if isinstance(v, np.ndarray):
        return v.tolist()
    if isinstance(v, (np.integer, np.floating, np.bool_)):
        return v.item()
    if isinstance(v, (set, tuple)):
        return list(v)
    if isinstance(v, Path):
        return str(v)
    raise TypeError(type(v).__name__)


def dump_json(v) -> bytes:
    return json.dumps(v, default=plain, allow_nan=False, separators=(",", ":"), sort_keys=True).encode()


def digest(v) -> str:
    return hashlib.sha256(dump_json(v)).hexdigest()


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with Path(path).open("rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def revo_to_rad(profile, normalized_6) -> np.ndarray:
    """Convert Revo2 hardware normalized [0, 1] vector (6,) to simulation joint radians."""
    a = np.clip(np.asarray(normalized_6, dtype=float), 0.0, 1.0)
    ensure(a.shape == (6,) and np.isfinite(a).all(), "invalid_revo_normalized")
    return profile.lower + (profile.upper - profile.lower) * a[REVO_ORDER]


def rad_to_revo(profile, radians_6) -> np.ndarray:
    """Convert simulation joint radians (6,) to Revo2 hardware normalized [0, 1] vector."""
    r = np.asarray(radians_6, dtype=float)
    ensure(r.shape == (6,) and np.isfinite(r).all(), "invalid_revo_radians")
    span = np.maximum(profile.upper - profile.lower, 1e-9)
    norm = np.clip((r - profile.lower) / span, 0.0, 1.0)
    return norm[REVO_INV_ORDER]


def load_site_hand_mount() -> dict:
    """Load real-site Revo2 wrist mount rotation (revo2-site-20261225)."""
    prof = json.loads((SITE_VISION_DIR / "profile.json").read_bytes())
    data = prof["field_hand_mount"]
    ensure(
        data.get("id") == "revo2-site-20261225"
        and set(data.get("wrist_T_hand_wxyz", {})) == {"left", "right"},
        "unknown_field_hand_mount",
    )
    return data


def apply_site_hand_mount(model, mount_data: dict | None = None) -> dict:
    """Apply real G1 site Revo2 wrist-to-hand base quaternions to an in-memory MuJoCo model."""
    import mujoco as mj

    data = mount_data or load_site_hand_mount()
    for side in SIDES:
        base_id = model.body(f"robot_1/revo2_{side}/{side}_hand_base_link").id
        q = np.asarray(data["wrist_T_hand_wxyz"][side], dtype=float)
        ensure(q.shape == (4,) and abs(float(np.linalg.norm(q)) - 1.0) < 1e-6, "invalid_site_quat_" + side)
        model.body_quat[base_id] = q
    tmp = mj.MjData(model)
    mj.mj_setConst(model, tmp)
    return data


def decode_sample(raw: bytes) -> dict:
    """Decode the 1,184-byte C++ Sample struct from sim2real-owner (exact feedback.hpp layout)."""
    ensure(len(raw) == FRAME_BYTES, "invalid_sample_size")
    seq, tick, mode, arrival, stamp, mapped, ready, left, right, pose, pose_arrival, flags = struct.unpack_from("<12q", raw, 0)
    arr = np.frombuffer(raw, dtype="<f8", count=136, offset=96)
    ensure(np.isfinite(arr).all(), "nonfinite_sample_values")
    return dict(
        seq=seq,
        tick=tick,
        mode=mode,
        arrival=arrival,
        stamp=stamp,
        mapped=mapped,
        ready=ready,
        hand=(left, right),
        left_ns=left,
        right_ns=right,
        pose=pose,
        pose_ns=pose,
        pose_arrival=pose_arrival,
        flags=flags,
        q=arr[0:29].copy(),
        dq=arr[29:58].copy(),
        tau=arr[58:87].copy(),
        imu=arr[87:94].copy(),         # wxyz + gyro xyz
        root=arr[94:97].copy(),
        velocity=arr[97:100].copy(),
        fingers=arr[100:112].copy(),   # normalized [0,1], left[0:6], right[6:12]
        rates=arr[112:124].copy(),
        current=arr[124:136].copy(),
    )


def encode_sample(s: dict) -> bytes:
    """Encode a sample dict into the 1,184-byte C++ Sample struct (exact feedback.hpp layout)."""
    hand = s.get("hand", (s.get("left_ns", s["mapped"]), s.get("right_ns", s["mapped"])))
    pose = int(s.get("pose", s.get("pose_ns", s["mapped"])))
    hdr = struct.pack(
        "<12q",
        int(s["seq"]),
        int(s.get("tick", s["seq"])),
        int(s.get("mode", 1)),
        int(s.get("arrival", s["mapped"])),
        int(s.get("stamp", s["mapped"])),
        int(s["mapped"]),
        int(s.get("ready", s["mapped"])),
        int(hand[0]),
        int(hand[1]),
        pose,
        int(s.get("pose_arrival", pose)),
        int(s.get("flags", 8)),
    )
    arr = np.concatenate([
        np.asarray(s["q"], dtype="<f8").reshape(29),
        np.asarray(s["dq"], dtype="<f8").reshape(29),
        np.asarray(s.get("tau", np.zeros(29)), dtype="<f8").reshape(29),
        np.asarray(s["imu"], dtype="<f8").reshape(7),
        np.asarray(s["root"], dtype="<f8").reshape(3),
        np.asarray(s.get("velocity", np.zeros(3)), dtype="<f8").reshape(3),
        np.asarray(s.get("fingers", np.zeros(12)), dtype="<f8").reshape(12),
        np.asarray(s.get("rates", np.zeros(12)), dtype="<f8").reshape(12),
        np.asarray(s.get("current", np.zeros(12)), dtype="<f8").reshape(12),
    ])
    out = hdr + arr.tobytes()
    ensure(len(out) == FRAME_BYTES, "encoded_sample_size")
    return out


def encode_feedback_req(slot_start_ns: int, prev_kind: int, prev_slots_q: np.ndarray | None = None) -> bytes:
    """Encode 1,872-byte C++ FeedbackSlotInput (causal scheduling slot + accepted 8-slot ramp)."""
    q8 = np.zeros((8, 29), dtype="<f8") if prev_slots_q is None else np.asarray(prev_slots_q, dtype="<f8").reshape(8, 29)
    ensure(np.isfinite(q8).all(), "nonfinite_feedback_req")
    out = FEEDBACK_REQ_HDR.pack(int(slot_start_ns), int(prev_kind)) + q8.tobytes()
    ensure(len(out) == FEEDBACK_REQ_BYTES, "encoded_feedback_req_size")
    return out


def decode_feedback_req(raw: bytes) -> dict:
    """Decode 1,872-byte C++ FeedbackSlotInput."""
    ensure(len(raw) == FEEDBACK_REQ_BYTES, "invalid_feedback_req_size")
    slot_start_ns, prev_kind = FEEDBACK_REQ_HDR.unpack_from(raw, 0)
    prev_slots_q = np.frombuffer(raw, dtype="<f8", count=8 * 29, offset=FEEDBACK_REQ_HDR.size).reshape(8, 29).copy()
    ensure(prev_kind in (0, 1, 2) and np.isfinite(prev_slots_q).all(), "invalid_feedback_req_values")
    return dict(slot_start_ns=int(slot_start_ns), prev_kind=int(prev_kind), prev_slots_q=prev_slots_q)


def encode_aligned_obs(obs: dict | None) -> bytes:
    """Encode 584-byte C++ AlignedObs returned alongside the 18 prompt channels."""
    if not obs or not obs.get("valid"):
        return bytes(ALIGNED_OBS_BYTES)
    arr = np.concatenate([
        np.asarray(obs["q"], dtype="<f8").reshape(29),
        np.asarray(obs["dq"], dtype="<f8").reshape(29),
        np.asarray(obs["root"], dtype="<f8").reshape(3),
        np.asarray(obs["velocity"], dtype="<f8").reshape(3),
        np.asarray(obs["imu"], dtype="<f8").reshape(7),
    ])
    ensure(np.isfinite(arr).all(), "nonfinite_aligned_obs")
    out = struct.pack("<q", 1) + arr.tobytes() + struct.pack("<q", int(obs.get("dt_us", 0)))
    ensure(len(out) == ALIGNED_OBS_BYTES, "encoded_aligned_obs_size")
    return out


def decode_aligned_obs(raw: bytes) -> dict:
    """Decode 584-byte C++ AlignedObs."""
    ensure(len(raw) == ALIGNED_OBS_BYTES, "invalid_aligned_obs_size")
    (valid,) = struct.unpack_from("<q", raw, 0)
    arr = np.frombuffer(raw, dtype="<f8", count=71, offset=8)
    (dt_us,) = struct.unpack_from("<q", raw, 8 + 71 * 8)
    ensure(np.isfinite(arr).all(), "nonfinite_aligned_obs")
    return dict(
        valid=bool(valid),
        q=arr[0:29].copy(),
        dq=arr[29:58].copy(),
        root=arr[58:61].copy(),
        velocity=arr[61:64].copy(),
        imu=arr[64:71].copy(),
        dt_us=int(dt_us),
    )
