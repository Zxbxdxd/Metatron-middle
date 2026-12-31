"""Compare real-hardware `sim2real-s0-*` stationary chair-grip runs.

Reports side-by-side metrics aligned with `RSI3-PureFive-Deploy-20261230/proof/results.csv`:
  - Body jitter (>2 Hz high-pass RMS of measured 29-joint angles & torso inclination, deg)
  - Peak torso/pelvis tilt (deg) and native effort ratio
  - Hand arrival errors vs physical goals (`final_mm`, `final_deg` from `purefive_motion_*.json`)
  - Native 50 Hz acceptance / late count / stop reason / honest `physical_acceptance=null`

Usage:
  cd development/RSI-3.0-OneCode-20261227/adapter-sim2real
  python3 -B compare_grip_runs.py [run_dir ...]
"""
from __future__ import annotations

import json
import os
from pathlib import Path
import struct
import sys
import numpy as np
from scipy.signal import butter, filtfilt

HARDWARE_STORE = Path(
    os.environ.get(
        "SIM2REAL_HARDWARE_STORE",
        str(Path(__file__).resolve().parents[3] / "data" / "hardware"),
    )
)
TRACE_SIZE = 1208  # native/sim2real_station.cpp::Trace


def _read_writes(run_dir: Path) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Decode `writes.bin` policy-commit rows (`kind == 1`, ~50 Hz) -> (t_s, q_29, imu_wxyz)."""
    p = run_dir / "writes.bin"
    if not p.is_file():
        return np.zeros(0), np.zeros((0, 29)), np.zeros((0, 4))
    raw = p.read_bytes()
    n = len(raw) // TRACE_SIZE
    ts, qs, imus = [], [], []
    for i in range(n):
        off = i * TRACE_SIZE
        kind = struct.unpack_from("<q", raw, off)[0]
        if kind != 1:
            continue
        mapped = struct.unpack_from("<q", raw, off + 5 * 8)[0]
        q = np.frombuffer(raw, dtype="<f8", count=29, offset=off + 13 * 8)
        imu = np.frombuffer(raw, dtype="<f8", count=4, offset=off + 1152)
        ts.append(mapped * 1e-9)
        qs.append(q.copy())
        imus.append(imu.copy())
    if not ts:
        return np.zeros(0), np.zeros((0, 29)), np.zeros((0, 4))
    return np.asarray(ts), np.stack(qs), np.stack(imus)


def _hf_rms_deg(x_rad: np.ndarray, fs: float = 50.0, cutoff_hz: float = 2.0) -> float | None:
    if len(x_rad) < 30:
        return None
    b, a = butter(2, cutoff_hz / (0.5 * fs), btype="highpass")
    y = filtfilt(b, a, x_rad, axis=0)
    return float(np.degrees(np.sqrt(np.mean(y**2))))


def _tilt_from_quat_wxyz(quat: np.ndarray) -> np.ndarray:
    w, x, y, z = quat[:, 0], quat[:, 1], quat[:, 2], quat[:, 3]
    r22 = np.clip(1.0 - 2.0 * (x * x + y * y), -1.0, 1.0)
    return np.arccos(r22)


def summarize_run(run_dir: Path) -> dict:
    def _j(name):
        p = run_dir / name
        return json.loads(p.read_text()) if p.is_file() else {}

    rec = _j("receipt.json")
    nat = _j("native.json")
    oc = _j("onecode-result.json")
    ts, qs, imus = _read_writes(run_dir)
    tilt_rad = _tilt_from_quat_wxyz(imus) if len(imus) else np.zeros(0)

    motions = []
    for mp in sorted(run_dir.glob("purefive_motion_*.json")):
        doc = json.loads(mp.read_text())
        segs = doc.get("measured_segments") or []
        last_seg = segs[-1] if segs else {}
        motions.append(
            dict(
                id=(doc.get("motion") or {}).get("id"),
                ticks=(doc.get("motion") or {}).get("ticks"),
                planned=(doc.get("motion") or {}).get("planned_ticks"),
                separate_ref_palm=(doc.get("motion") or {}).get("physical_goals_separate"),
                last_label=last_seg.get("label"),
                left_final_mm=(last_seg.get("left") or {}).get("final_mm"),
                right_final_mm=(last_seg.get("right") or {}).get("final_mm"),
                left_final_deg=(last_seg.get("left") or {}).get("final_deg"),
                right_final_deg=(last_seg.get("right") or {}).get("final_deg"),
            )
        )

    return dict(
        run=run_dir.name,
        case=rec.get("case"),
        mode=rec.get("translation_mode"),
        observer_arms=rec.get("observer_arms"),
        reason=nat.get("reason"),
        accepted=nat.get("accepted"),
        late=nat.get("late"),
        peak_tilt_deg=round(float(nat["peak_tilt_deg"]), 2) if nat.get("peak_tilt_deg") is not None else None,
        peak_effort_ratio=round(float(nat["peak_effort_ratio"]), 3) if nat.get("peak_effort_ratio") is not None else None,
        measured_joint_hf_deg=round(_hf_rms_deg(qs), 4) if _hf_rms_deg(qs) is not None else None,
        pelvis_tilt_hf_deg=round(_hf_rms_deg(tilt_rad), 4) if _hf_rms_deg(tilt_rad) is not None else None,
        onecode_err=oc.get("error"),
        motions=motions,
        physical_acceptance=None,
    )


def main() -> int:
    if len(sys.argv) > 1:
        dirs = [Path(a) if Path(a).is_dir() else HARDWARE_STORE / a for a in sys.argv[1:]]
    else:
        dirs = sorted(HARDWARE_STORE.glob("sim2real-s0-*"), key=lambda p: p.stat().st_mtime, reverse=True)[:8]
    rows = [summarize_run(d) for d in dirs if d.is_dir()]
    print(json.dumps(rows, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
