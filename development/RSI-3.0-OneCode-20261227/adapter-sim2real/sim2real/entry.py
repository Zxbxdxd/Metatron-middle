"""Unified CLI entry for the isolated simulation-identical OneCode -> Metatron adapter."""
from __future__ import annotations

import argparse
from datetime import datetime
import json
import os
from pathlib import Path
import subprocess as sp
import sys

from .config import (
    ADAPTER_ROOT,
    HARDWARE_STORE,
    NATIVE_OWNER,
    PUREFIVE_DIR,
    PUREFIVE_EXPORT_ROOT,
    PUREFIVE_PROTOCOL,
    REPO_ROOT,
    SIM_EXPORT_ROOT,
    WS_ROOT,
    ensure,
    load_site_hand_mount,
    plain,
    sha256_file,
)
from .native_bridge import launch_live_session, verify_native_binary
from .package_loader import PASSED_PROGRAMS_DIR, resolve_case_or_package


def _verify_vendored_purefive() -> dict:
    ensure(PUREFIVE_DIR.is_dir(), f"missing_vendored_purefive_{PUREFIVE_DIR}")
    manifest = PUREFIVE_EXPORT_ROOT / "SHA256SUMS"
    checked = 0
    if manifest.is_file():
        for line in manifest.read_text().splitlines():
            digest_hex, rel = line.split("  ", 1)
            if not rel.startswith("purefive/"):
                continue
            target = ADAPTER_ROOT / rel
            ensure(target.is_file() and sha256_file(target) == digest_hex, f"vendored_purefive_sha_mismatch_{rel}")
            checked += 1
    return dict(protocol=PUREFIVE_PROTOCOL, vendored_dir=str(PUREFIVE_DIR), manifest=str(manifest), verified_files=checked)


def cmd_purefive_check() -> int:
    """Public, zero-hardware, zero-private-asset check runnable immediately after `git clone`."""
    import numpy as np
    from purefive import compile_move, prompt_signature
    from .prompt_engine import _load_layout_tensors

    purefive_info = _verify_vendored_purefive()
    ensure(purefive_info["verified_files"] >= 62, f"unexpected_purefive_count_{purefive_info['verified_files']}")
    arrays, prompt_keys = _load_layout_tensors()
    mount = load_site_hand_mount()

    ex_dir = PUREFIVE_EXPORT_ROOT / "example"
    ensure(ex_dir.is_dir(), f"missing_purefive_example_{ex_dir}")
    sums = {}
    manifest = PUREFIVE_EXPORT_ROOT / "SHA256SUMS"
    if manifest.is_file():
        for line in manifest.read_text().splitlines():
            h, rel = line.split("  ", 1)
            sums[rel] = h
    for rel in ("example/OneCode.json", "example/tools.json", "example/request-30.json", "example/state-30.json", "example/request-46.json", "example/state-46.json"):
        p = PUREFIVE_EXPORT_ROOT / rel
        ensure(p.is_file(), f"missing_{rel}")
        if rel in sums:
            ensure(sha256_file(p) == sums[rel], f"sha_mismatch_{rel}")

    compiled = {}
    for tag, sample_idx in (("30", 97), ("46", 111)):
        req = json.loads((ex_dir / f"request-{tag}.json").read_bytes())
        st = json.loads((ex_dir / f"state-{tag}.json").read_bytes())
        plan = compile_move(req, st)
        samp = plan.sample(sample_idx)
        ensure(set(samp.goals.keys()) == set(prompt_keys), f"prompt_keys_mismatch_{tag}")
        total_bytes = 0
        for k in prompt_keys:
            arr = np.asarray(samp.goals[k], dtype=arrays[k].dtype).reshape(arrays[k].shape)
            ensure(np.isfinite(arr).all(), f"nonfinite_goal_{tag}_{k}")
            total_bytes += arr.nbytes
        ensure(total_bytes == 10979, f"prompt_bytes_mismatch_{tag}_{total_bytes}")
        fingers_arr = np.asarray(samp.fingers_rad, dtype=float)
        ensure(fingers_arr.shape == (2, 6) and np.isfinite(fingers_arr).all(), f"bad_fingers_shape_{tag}_{fingers_arr.shape}")
        compiled[f"d12_move_{tag}"] = dict(
            frames=int(plan.frames),
            sample_tick=sample_idx,
            mode=samp.mode,
            prompt_bytes=total_bytes,
            prompt_sha256=prompt_signature(samp.goals).hex(),
            fingers_rad=dict(
                left=[round(float(v), 5) for v in fingers_arr[0]],
                right=[round(float(v), 5) for v in fingers_arr[1]],
            ),
        )

    c0020_dir = PASSED_PROGRAMS_DIR / "c0020-chair-push"
    c0020_ok = False
    if (c0020_dir / "manifest.json").is_file():
        m = json.loads((c0020_dir / "manifest.json").read_bytes())
        c0020_ok = (
            sha256_file(c0020_dir / "onecode.json") == m["program_file_sha256"]
            and sha256_file(c0020_dir / "tools.json") == m["tool_file_sha256"]
        )

    metatron_dir = WS_ROOT / "data" / "hardware" / "put_cup-20261217" / "metatron"
    sdk_dir = WS_ROOT / "data" / "unitree" / "sdk2"
    summary = dict(
        schema="rsi3-sim2real-purefive-check/1",
        repo_root=str(REPO_ROOT),
        ws_root=str(WS_ROOT),
        purefive=purefive_info,
        layout_inputs=len(arrays),
        prompt_channels=len(prompt_keys),
        prompt_bytes=10979,
        site_hand_mount=mount["id"],
        compiled_samples=compiled,
        bundled_c0020_verified=c0020_ok,
        readiness=dict(
            native_owner_built=NATIVE_OWNER.is_file(),
            sim_export_present=SIM_EXPORT_ROOT.is_dir(),
            unitree_sdk_present=(sdk_dir / "lib" / "libunitree_sdk2.a").is_file(),
            metatron_engines_present=(metatron_dir / "robot37.fp32.plan").is_file() and (metatron_dir / "fk.fp32.plan").is_file(),
        ),
        robot_contacted=False,
        remote_contacted=False,
        physical_acceptance=None,
    )
    print(json.dumps(summary, default=plain, ensure_ascii=False, indent=2))
    return 0


def cmd_check(case_name: str, package: Path | None, candidate: Path | None, tools: Path | None) -> int:
    ensure(SIM_EXPORT_ROOT.is_dir(), f"missing_sim_export_{SIM_EXPORT_ROOT}")
    purefive_info = _verify_vendored_purefive()
    resolved = resolve_case_or_package(case_name, package)
    binary = verify_native_binary(NATIVE_OWNER)
    mount = load_site_hand_mount()
    if candidate:
        ensure(candidate.is_file(), f"missing_candidate_{candidate}")
    if tools:
        ensure(tools.is_file(), f"missing_tools_{tools}")
    summary = dict(
        schema="rsi3-sim2real-check/1",
        adapter_root=str(ADAPTER_ROOT),
        sim_export_root=str(SIM_EXPORT_ROOT),
        purefive=purefive_info,
        case=case_name,
        resolved=resolved,
        candidate=str(candidate) if candidate else resolved["candidate_path"],
        tools=str(tools) if tools else resolved["tools_path"],
        native_owner=binary,
        site_hand_mount=mount["id"],
        robot_contacted=False,
        remote_contacted=False,
        physical_acceptance=None,
    )
    print(json.dumps(summary, default=plain, ensure_ascii=False, indent=2))
    return 0


def cmd_report(recent: int) -> int:
    dirs = sorted(HARDWARE_STORE.glob("sim2real-s0-*"), key=lambda p: p.stat().st_mtime, reverse=True)[:recent]
    if not dirs:
        print("尚无 sim2real-s0-* 现场回执目录。")
        return 0
    for d in dirs:
        ts = datetime.fromtimestamp(d.stat().st_mtime).strftime("%Y-%m-%d %H:%M:%S")
        def _read_opt(name):
            p = d / name
            if not p.is_file():
                return {}
            try:
                return json.loads(p.read_text())
            except Exception as exc:
                return {"_parse_error": str(exc)}
        rec = _read_opt("receipt.json")
        nat = _read_opt("native.json")
        task = _read_opt("task.json")
        oc = _read_opt("onecode-result.json")
        print(
            f"{ts} {d.name} case={rec.get('case')} mode={rec.get('translation_mode','legacy')} "
            f"obs_arms={rec.get('observer_arms')} native={nat.get('reason')} "
            f"accepted={nat.get('accepted')} late={nat.get('late')} "
            f"synced={nat.get('synced_obs_commits')} aligned={nat.get('aligned_obs_commits')} "
            f"clips={nat.get('target_tilt_clips')} "
            f"ramp={nat.get('ramp_spans_gt1')}(max={nat.get('max_ramp_span')}) "
            f"motions={task.get('total_motions')} ticks={task.get('total_motion_ticks')} "
            f"captures={task.get('total_captures')} angle_fault={task.get('angle_fault')} "
            f"onecode_err={oc.get('error')} err={rec.get('error')}"
        )
    return 0


def cmd_offline(case_name: str) -> int:
    test_script = ADAPTER_ROOT / "sim2real" / "tests" / "test_parity_and_bridge.py"
    from .config import SUBPROCESS_PYTHONPATH
    env = dict(os.environ, PYTHONPATH=SUBPROCESS_PYTHONPATH)
    args = [sys.executable, "-B", str(test_script), "--case", case_name]
    return sp.run(args, env=env).returncode


def main() -> int:
    ap = argparse.ArgumentParser(
        prog="sim2real-field.sh",
        description="完全隔离的仿真一致 OneCode → Metatron 真机测试入口",
    )
    mode = ap.add_mutually_exclusive_group(required=True)
    mode.add_argument("--purefive-check", action="store_true", help="公开零硬件自检：校验 vendored purefive 协议、10,979B 打包、D12 编译采样与私有资产就绪度")
    mode.add_argument("--check", action="store_true", help="离线核对二进制、仿真参考包、工具契约与现场腕部绑定")
    mode.add_argument("--offline", action="store_true", help="运行离线逐拍一致性回归与 D0449/D0454 端到端闭环测试（零硬件）")
    mode.add_argument("--report", action="store_true", help="离线汇总最近 sim2real-s0-* 现场回执（不因缺失文件中断）")
    mode.add_argument("--feet", action="store_true", help="真机现场运行入口（双脚承重/独立防跌，操作员逐键 S/V/G/H/X）")
    ap.add_argument(
        "--case",
        default="D12",
        help="OneCode 实例（默认 D12 纯五点原地握椅，可选 D0468/D0444/D0477/D0449/D0454/D0488/D0499/C0020 或 all[仅--offline]）",
    )
    ap.add_argument(
        "--package",
        type=Path,
        default=None,
        help="可选：直接指定交付的 OneCode ZIP 包（如 delivery/RSI3-D0468-StationaryGrip.zip）",
    )
    ap.add_argument("--candidate", type=Path, default=None, help="可选：覆盖执行的 OneCode v2 candidate.json")
    ap.add_argument("--tools", type=Path, default=None, help="可选：覆盖执行的 tools.json 契约")
    ap.add_argument("--hands-clear", action="store_true", help="仅 --feet：确认净空与承托，允许 S 前按需张手")
    ap.add_argument("--login", action="store_true", help="仅 --feet：现场登录检查")
    ap.add_argument(
        "--observer-arms",
        action="store_true",
        default=False,
        help="仅 --feet：独立对照开关——开启 purefive.feedback.FeedbackAtSlot (observer_arms) 预测（默认关闭，仅保留传感器时间同步）",
    )
    ap.add_argument("--recent", type=int, default=10, help="仅 --report：显示最近 N 轮")
    args = ap.parse_args()

    if args.purefive_check:
        return cmd_purefive_check()
    if args.check:
        return cmd_check(args.case, args.package, args.candidate, args.tools)
    if args.report:
        return cmd_report(args.recent)
    if args.offline:
        return cmd_offline(args.case)
    if args.feet:
        return launch_live_session(
            args.case,
            package_path=args.package,
            candidate_path=args.candidate,
            tools_path=args.tools,
            hands_clear=args.hands_clear,
            login=args.login,
            observer_arms=args.observer_arms,
        )
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
