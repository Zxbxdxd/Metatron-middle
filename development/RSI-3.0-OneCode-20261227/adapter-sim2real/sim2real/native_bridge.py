"""IPC bridge to native/sim2real-owner (plus an offline mock owner for tests).

Real-hardware safety boundaries preserved strictly:
  - Single native Metatron S0 write owner (native/sim2real-owner)
  - Shared physical OPERATOR_LOCK and GPU_LOCK honored so no two controllers
    can ever talk to the robot simultaneously
  - Isolated run directory prefix `sim2real-s0-*` and unreconciled marker
    `sim2real-owner-unreconciled` (zero interference with adapter-d0281)
  - Operator keys S/V/G/H/X owned exclusively by the native console
"""
from __future__ import annotations

import contextlib
import json
import os
from pathlib import Path
import secrets
import select
import socket
import struct
import subprocess as sp
import sys
import tempfile
import threading
import time
import numpy as np

from .config import (
    ALIGNED_OBS_BYTES,
    ANCHOR_BYTES,
    DT,
    EXPOSE,
    FEEDBACK_REQ_BYTES,
    FLAG_ALIGNED_OBS,
    FLAG_EARLY_STOP,
    FLAG_GAIT,
    FLAG_TRACKING,
    FLAG_WRITE_FINGERS,
    FRAME_BYTES,
    HANDS_BYTES,
    HARDWARE_DIR,
    HARDWARE_STORE,
    HEAD,
    HOLD,
    MOTION,
    NATIVE_OWNER,
    PROMPT_BYTES,
    REF_PACKET_BYTES,
    REF_REQ_V2_BYTES,
    SESSION_MSG_BYTES,
    SIGNAL,
    SIM2REAL_PENDING,
    SITE_VISION_DIR,
    clock,
    decode_aligned_obs,
    decode_feedback_req,
    decode_sample,
    encode_feedback_req,
    encode_sample,
    ensure,
    plain,
    sha256_file,
)

LOAD_NS = 5_000_000_000
CONFIRM_NS = 50_000_000_000


def verify_native_binary(binary: Path = NATIVE_OWNER) -> dict:
    """Offline verification of native/sim2real-owner symbols and linked libraries."""
    binary = Path(binary)
    ensure(binary.is_file() and binary.resolve() == binary, "missing_sim2real_owner_binary")
    env = dict(PATH="/usr/sbin:/usr/bin:/sbin:/bin")
    symbols = sp.check_output(["/usr/bin/nm", "-D", str(binary)], text=True, env=env)
    has_dds = any(k in symbols for k in ("dds_write", "DataWriter", "dds_create_writer"))
    ensure(has_dds and "MotionSwitcher" not in symbols, "invalid_native_symbols")
    links = sp.check_output(["/usr/bin/ldd", str(binary)], text=True, env=env)
    ensure(not any(k in links for k in ("not found", "ROBO_sim_ws", "live20")), "invalid_native_links")
    return dict(
        binary=str(binary),
        sha256=sha256_file(binary),
        dds_writer=has_dds,
        motion_switcher_absent=True,
    )


def _decode_session_msg(raw: bytes) -> tuple[tuple, dict, np.ndarray, np.ndarray]:
    ensure(len(raw) == SESSION_MSG_BYTES, f"bad_session_msg_size_{len(raw)}")
    header = HEAD.unpack_from(raw, 0)
    ensure(header[0] >= 0, f"owner_rejected_{header[2]}")
    sample = decode_sample(raw[HEAD.size : HEAD.size + FRAME_BYTES])
    pos = HEAD.size + FRAME_BYTES
    anchor = np.frombuffer(raw, dtype="<f8", count=80, offset=pos).reshape(5, 4, 4).copy()
    commands = np.frombuffer(raw, dtype="<f8", count=12, offset=pos + ANCHOR_BYTES).copy()
    ensure(header[3] == sample["seq"], "session_msg_seq_mismatch")
    return header, sample, anchor, commands


class LiveOwnerClient:
    """Two-socket client for native/sim2real-owner:
      - `peer`: control/query/expose/motion-offer/readback (SOCK_SEQPACKET)
      - `ref_sock`: 50 Hz prompt server thread (SOCK_SEQPACKET)
      - `camera_sock`: exposure association channel (SOCK_SEQPACKET)
    """

    def __init__(self, peer: socket.socket, camera_sock: socket.socket, ref_sock: socket.socket, proc: sp.Popen):
        self.peer = peer
        self.camera_sock = camera_sock
        self.ref_sock = ref_sock
        self.proc = proc
        self.committed_ticks = 0
        self._engine = None
        self._lock = threading.RLock()
        self.lock = self._lock
        self._stop = threading.Event()
        self._ref_thread = None
        self._ref_error = None

    def start_reference_server(self, engine):
        self._engine = engine

        def _loop():
            try:
                while not self._stop.is_set():
                    rlist, _, _ = select.select([self.ref_sock], [], [], 0.05)
                    if not rlist:
                        continue
                    msg = self.ref_sock.recv(REF_REQ_V2_BYTES + 1)
                    if not msg:
                        break
                    seq, ack, kind, token, step, version = HEAD.unpack_from(msg, 0)
                    ensure(version in (1, 2), "bad_ref_version")
                    sample = decode_sample(msg[HEAD.size : HEAD.size + FRAME_BYTES])
                    feedback_req = None
                    if version == 2:
                        feedback_req = decode_feedback_req(msg[HEAD.size + FRAME_BYTES :])
                    else:
                        ensure(len(msg) == HEAD.size + FRAME_BYTES, "bad_ref_v1_len")
                    ensure(seq == sample["seq"], "ref_seq_mismatch")
                    with self._lock:
                        packet, _ = self._engine.propose(sample, ack, kind, token, step, feedback_req=feedback_req)
                    ensure(self.ref_sock.send(packet) == len(packet), "short_ref_reply")
            except Exception as exc:
                self._ref_error = exc

        self._ref_thread = threading.Thread(target=_loop, name="sim2real-ref-server", daemon=True)
        self._ref_thread.start()

    def stop_reference_server(self):
        self._stop.set()
        if self._ref_thread is not None:
            self._ref_thread.join(timeout=2.0)

    def wait_initialization(self, timeout_s: float = 90.0) -> dict:
        self.peer.settimeout(timeout_s)
        while True:
            raw = self.peer.recv(SESSION_MSG_BYTES + 1)
            ensure(bool(raw), "owner_closed_before_init")
            if len(raw) == HEAD.size:
                tag, ver, prompt, seq, mapped, t = HEAD.unpack(raw)
                ensure((tag, ver) == (10, 1), "bad_wait_s_heartbeat")
                continue
            header, sample, anchor, commands = _decode_session_msg(raw)
            ensure(header[0] == 0 and header[4] >= 150, "bad_init_event")
            committed_ref_ack = int(header[1])
            ensure(committed_ref_ack > 0, "missing_init_ref_ack")
            if self._engine is not None:
                with self._lock:
                    self._engine.flush_ack(committed_ref_ack)
                    ensure(self._engine.live is not None, "uninitialized_live_anchor")
                    ensure(
                        np.allclose(self._engine.live.last, anchor, atol=1e-7),
                        "init_anchor_mismatch",
                    )
            self.committed_ticks = int(header[4])
            return dict(sample=sample, anchor=anchor, commands=commands, accepted=int(header[4]), ref_ack=committed_ref_ack)

    def query_current(self) -> dict:
        if self._ref_error is not None:
            raise RuntimeError(f"reference_server_failed: {self._ref_error}") from self._ref_error
        token = secrets.randbits(62) + 1
        self.peer.settimeout(5.0)
        self.peer.send(HEAD.pack(SIGNAL, token, 0, 0, 0, 0))
        raw = self.peer.recv(SESSION_MSG_BYTES + 1)
        header, sample, anchor, _ = _decode_session_msg(raw)
        ensure(header[0] == SIGNAL and header[1] == token, "bad_signal_reply")
        committed_ref_ack = int(header[2])
        if self._engine is not None and committed_ref_ack > 0:
            with self._lock:
                self._engine.flush_ack(committed_ref_ack)
                ensure(self._engine.live is not None, "uninitialized_live_anchor")
                ensure(
                    np.allclose(self._engine.live.last, anchor, atol=1e-7),
                    "signal_anchor_mismatch",
                )
        self.committed_ticks = int(header[4])
        return sample

    def request_expose(self, frame_index: int):
        self.peer.settimeout(180.0)
        self.peer.send(HEAD.pack(EXPOSE, 0, int(frame_index), 0, 0, 0))

    def next_token(self) -> int:
        return secrets.randbits(62) + 1

    def execute_motion(
        self,
        *,
        token: int,
        max_ticks: int,
        has_steps: bool,
        has_fingers: bool,
        engine,
        on_tick,
    ) -> list[dict]:
        info_flags = (1 if has_steps else 0) | (2 if has_fingers else 0)
        # deadline=0 requests an unlimited operator wait window before pressing G (H/X remain active).
        self.peer.send(HEAD.pack(MOTION, int(token), int(max_ticks), info_flags, 0, 0))

        readbacks = []
        for idx in range(max_ticks):
            if idx == 0:
                # Wait patiently for operator G without timing out, while surfacing ref-server errors promptly.
                while True:
                    if self._ref_error is not None:
                        raise RuntimeError(f"reference_server_failed: {self._ref_error}") from self._ref_error
                    rlist, _, _ = select.select([self.peer], [], [], 0.5)
                    if rlist:
                        break
                self.peer.settimeout(5.0)
            else:
                self.peer.settimeout(12.0)
            raw = self.peer.recv(SESSION_MSG_BYTES + 1)
            if not raw:
                raise RuntimeError("owner_channel_closed_during_motion")
            header, sample, anchor, commands = _decode_session_msg(raw)
            ensure(header[0] == MOTION and header[1] == token and header[2] == idx, "motion_readback_order")
            self.committed_ticks += 1
            readbacks.append(dict(step=idx, sample=sample, anchor=anchor, commands=commands, flags=header[5]))
            if engine.active_progress is not None:
                with self._lock:
                    on_tick(idx, sample, commands)
            if header[5] & FLAG_EARLY_STOP:
                break
        return readbacks

    def passive_hold(self, seconds: float):
        time.sleep(max(0.0, float(seconds)))


class MockOwnerClient:
    """Offline mock owner that exercises the REAL Unix SOCK_SEQPACKET 10,979B
    ReferencePacket wire protocol without any hardware, DDS, or GPU."""

    def __init__(self, initial_sample: dict, *, step_dt_ns: int = 20_000_000, simulate_obstruction_at: dict[int, int] | None = None):
        self.sample = dict(initial_sample)
        self.step_dt_ns = step_dt_ns
        self.committed_ticks = 150
        self._token_seq = 100
        self.last_ack = 0
        self.packets_verified = 0
        self.gait_ticks = 0
        self.planted_ticks = 0
        self.simulate_obstruction_at = simulate_obstruction_at or {}
        self._motion_index = 0
        self._engine = None
        self.lock = threading.RLock()
        self.last_anchor = None

        # Real SOCK_SEQPACKET pair to verify actual binary packet framing!
        self.client_sock, self.server_sock = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)

    def close(self):
        self.client_sock.close()
        self.server_sock.close()

    def bootstrap_hold(self, engine):
        """Run one Hold tick over SOCK_SEQPACKET and sync via init ack, matching LiveOwnerClient."""
        self._engine = engine
        self.sample["seq"] += 1
        self.sample["mapped"] += self.step_dt_ns
        fb_bytes = encode_feedback_req(self.sample["mapped"], 0, None)
        req = HEAD.pack(self.sample["seq"], self.last_ack, HOLD, 0, 0, 2) + encode_sample(self.sample) + fb_bytes
        self.client_sock.send(req)
        raw_req = self.server_sock.recv(len(req) + 1)
        seq, ack, kind, token, step, ver = HEAD.unpack_from(raw_req, 0)
        ensure(ver == 2, "mock_bootstrap_ver")
        s = decode_sample(raw_req[HEAD.size : HEAD.size + FRAME_BYTES])
        fb = decode_feedback_req(raw_req[HEAD.size + FRAME_BYTES :])
        pkt, _ = engine.propose(s, ack, kind, token, step, feedback_req=fb)
        self.server_sock.send(pkt)
        raw_rsp = self.client_sock.recv(REF_PACKET_BYTES + 1)
        ensure(len(raw_rsp) == REF_PACKET_BYTES, f"bad_ref_packet_len_{len(raw_rsp)}")
        self.last_anchor = np.frombuffer(raw_rsp, dtype="<f8", count=80, offset=HEAD.size).reshape(5, 4, 4).copy()
        self.last_ack = seq
        # Mirror LiveOwnerClient.wait_initialization(): flush committed ack before OneCode starts.
        engine.flush_ack(self.last_ack)
        ensure(engine.live is not None and np.allclose(engine.live.last, self.last_anchor, atol=1e-7), "mock_init_anchor_mismatch")
        self.packets_verified += 1

    def query_current(self) -> dict:
        if self._engine is not None and self.last_ack > 0:
            self._engine.flush_ack(self.last_ack)
        return dict(self.sample)

    def next_token(self) -> int:
        self._token_seq += 1
        return self._token_seq

    def execute_motion(self, *, token: int, max_ticks: int, has_steps: bool, has_fingers: bool, engine, on_tick) -> list[dict]:
        self._motion_index += 1
        stop_at = self.simulate_obstruction_at.get(self._motion_index)
        readbacks = []
        for idx in range(max_ticks):
            self.sample["seq"] += 1
            self.sample["mapped"] += self.step_dt_ns
            self.sample["pose"] = self.sample["pose_ns"] = self.sample["mapped"] - 10_000_000
            # Exercise the full version-2 FeedbackAtSlot wire contract on every mock tick!
            prev_q8 = np.repeat(np.asarray(self.sample["q"], dtype=float)[None], 8, axis=0)
            fb_bytes = encode_feedback_req(self.sample["mapped"] + 7_500_000, 1, prev_q8)
            req = HEAD.pack(self.sample["seq"], self.last_ack, MOTION, token, idx, 2) + encode_sample(self.sample) + fb_bytes
            self.client_sock.send(req)
            raw_req = self.server_sock.recv(len(req) + 1)
            seq, ack, kind, tok, step, ver = HEAD.unpack_from(raw_req, 0)
            ensure(ver == 2 and tok == token and step == idx, "mock_wire_mismatch")
            s = decode_sample(raw_req[HEAD.size : HEAD.size + FRAME_BYTES])
            fb = decode_feedback_req(raw_req[HEAD.size + FRAME_BYTES :])
            pkt, meta = engine.propose(s, ack, kind, tok, step, feedback_req=fb)
            self.server_sock.send(pkt)
            raw_rsp = self.client_sock.recv(REF_PACKET_BYTES + 1)
            ensure(len(raw_rsp) == REF_PACKET_BYTES, "mock_rsp_size")
            rhdr = HEAD.unpack_from(raw_rsp, 0)
            ensure(rhdr[0] == seq and rhdr[1] == MOTION and rhdr[2] == token and rhdr[3] == idx, "mock_rsp_hdr")
            flags = rhdr[5]
            if flags & FLAG_GAIT:
                self.gait_ticks += 1
            else:
                self.planted_ticks += 1
            anchor = np.frombuffer(raw_rsp, dtype="<f8", count=80, offset=HEAD.size).reshape(5, 4, 4).copy()
            digits = np.frombuffer(raw_rsp, dtype="<f8", count=12, offset=HEAD.size + ANCHOR_BYTES).copy()
            aligned_off = HEAD.size + ANCHOR_BYTES + HANDS_BYTES
            aligned_obs = decode_aligned_obs(raw_rsp[aligned_off : aligned_off + ALIGNED_OBS_BYTES])
            if not (flags & FLAG_GAIT) and engine.last_sync_propagated:
                ensure(aligned_obs["valid"] and (flags & FLAG_ALIGNED_OBS), "mock_expected_aligned_obs")
                if engine.observer_arms_enabled and engine.feedback_align is not None:
                    ensure(aligned_obs["dt_us"] > 0, "mock_expected_observer_dt")
                else:
                    ensure(aligned_obs["dt_us"] == 0, "mock_expected_time_sync_only_dt")
            prompt_bytes = raw_rsp[aligned_off + ALIGNED_OBS_BYTES :]
            ensure(len(prompt_bytes) == PROMPT_BYTES, "mock_prompt_len")
            self.packets_verified += 1
            self.last_ack = seq
            self.committed_ticks += 1

            # Update mock sample finger encoders toward commanded digits.
            self.sample["fingers"] = digits.copy()
            # Advance post-commit readback
            engine.sync_ack(self.last_ack)
            readbacks.append(dict(step=idx, sample=dict(self.sample), anchor=anchor, commands=digits, flags=flags))
            on_tick(idx, dict(self.sample), digits)
            if stop_at is not None and (idx + 1) >= stop_at:
                engine.active_obstruction = dict(
                    side="left",
                    reason="reference_limit",
                    window_ticks=8,
                    segment=1,
                    tick=idx + 1,
                    simulated_mock=True,
                )
                break
            if flags & FLAG_EARLY_STOP:
                break
        return readbacks

    def passive_hold(self, seconds: float):
        self.sample["mapped"] += int(round(seconds * 1e9))


def launch_live_session(
    case_name: str,
    *,
    package_path: Path | None = None,
    candidate_path: Path | None = None,
    tools_path: Path | None = None,
    hands_clear: bool = False,
    login: bool = False,
    observer_arms: bool = False,
) -> int:
    """Launch isolated real-hardware session (ONLY when explicitly invoked with --feet).

    Strictly separates 3 Python module namespaces + 1 native C++ process:
      - Process 1 (this process): hardware preflight + Insight9/A4 vision + sim2real-owner supervisor
      - Process 2 (sim2real.worker_runner): simulation worker_api + 50 Hz ConversionEngine + FieldPlant
      - Process 3 (sim2real.host_runner): simulation host_api + OneCode RpentExecutor
      - Process 4 (native/sim2real-owner): single Metatron S0 DDS write owner
    """
    from .config import ADAPTER_ROOT, SIM_EXPORT_ROOT, SUBPROCESS_PYTHONPATH
    from .package_loader import resolve_case_or_package
    from .vision_bridge import FieldVisionBridge

    for p in (
        str(ADAPTER_ROOT),
        str(SITE_VISION_DIR),
        str(HARDWARE_DIR / "runtime3"),
        str(HARDWARE_DIR / "g0001_field"),
        str(HARDWARE_DIR / "g0001_field" / "host"),
        str(HARDWARE_DIR / "stationary" / "ready3"),
    ):
        if p not in sys.path:
            sys.path.insert(0, p)

    import preflight as shared
    from preflight import site, meta
    import prepare
    import resident_vision
    from resident_services import inputs as resident_inputs
    import field_mount

    os.umask(0o077)
    ensure(prepare.foreground(), "operator_terminal_required")
    ensure(not os.getenv("SSH_CLIENT") and not os.getenv("SSH_CONNECTION"), "local_terminal_required")
    binary_info = verify_native_binary(NATIVE_OWNER)
    resolved = resolve_case_or_package(case_name, package_path)
    task_id = resolved["task"]

    GPU = os.environ.get("SIM2REAL_GPU_UUID", "GPU-54a39c9d-2093-b4e2-5b9e-ba9206d29bee")
    if GPU == "auto":
        GPU = sp.check_output(
            ["nvidia-smi", "--query-gpu=uuid", "--format=csv,noheader"],
            text=True,
        ).splitlines()[0].strip()
    GPU_LOCK = site.LAB / "vision" / (GPU + ".lock")
    HARDWARE_STORE.mkdir(parents=True, exist_ok=True)
    out = Path(tempfile.mkdtemp(prefix="sim2real-s0-", dir=HARDWARE_STORE))
    mode_tag = f"onecode-pure-five/1 ({'observer_arms 预测对照' if observer_arms else '仅传感器时间同步'})"
    label = f"{case_name} ({task_id}, {resolved.get('support_extension')}, {mode_tag})"
    print("RSI 3.0 · sim2real 通用 OneCode 入口 ·", label, out, flush=True)

    record = dict(
        schema="rsi3-sim2real-station/1",
        scope="onecode",
        translation_mode="onecode-pure-five/1",
        runtime_compensation=False,
        observer_arms=bool(observer_arms),
        mode_changes=0,
        captures=0,
        case=case_name,
        task_id=task_id,
        package=resolved["package_path"],
        support_extension=resolved.get("support_extension"),
        candidate=str(candidate_path) if candidate_path else resolved["candidate_path"],
        tools=str(tools_path) if tools_path else resolved["tools_path"],
        started_ns=clock(),
        binary=binary_info,
        hands_clear=bool(hands_clear),
        startup_hands_clear=bool(hands_clear),
        operator_reported_full_rig=bool(hands_clear),
        physical_acceptance=None,
        task_success=False,
        events=[],
    )

    rc = 3
    try:
        with contextlib.ExitStack() as stack:
            deadline = clock() + 30_000_000_000
            while True:
                try:
                    fd = stack.enter_context(site.exclusive())
                    break
                except BlockingIOError:
                    ensure(clock() < deadline and not os.path.lexists(SIM2REAL_PENDING), "operator_lock_busy")
                    if "operator_wait" not in record["events"]:
                        record["events"].append("operator_wait")
                        print("正在等候操作锁，不抢占其他控制器。", flush=True)
                    time.sleep(0.2)
            if os.path.lexists(SIM2REAL_PENDING):
                reconciled = False
                if SIM2REAL_PENDING.is_file() and not SIM2REAL_PENDING.is_symlink():
                    try:
                        prev_dir = Path(SIM2REAL_PENDING.read_text().strip())
                        nat_p = prev_dir / "native.json"
                        if prev_dir.parent.resolve() == HARDWARE_STORE.resolve() and nat_p.is_file():
                            nat = json.loads(nat_p.read_text())
                            if (
                                nat.get("unknown") is False
                                and nat.get("finger_unknown") is False
                                and nat.get("body_attempts") == nat.get("body_returned")
                                and nat.get("damping_attempts") == nat.get("damping_returned")
                            ):
                                SIM2REAL_PENDING.unlink()
                                record["events"].append(f"reconciled_prior:{prev_dir.name}")
                                print(f"已核对上一轮 {prev_dir.name}（无未确认写入），自动清理残留标记。", flush=True)
                                reconciled = True
                    except Exception:
                        reconciled = False
                ensure(reconciled, "pending_sim2real_owner_review")
            prepare.ensure_network(record["events"])
            wire = record["wire"] = site.field_read.wire()
            if login:
                prepare.ensure_login(True, record["events"], out)
            site.ssh_check()

            import reboot
            import console

            reboot.before_services(fd, out, wire, record)
            with resident_inputs(shared, record, vision=True, release_vio=True):
                snap = shared.collect(fd, out, wire, rig=False, diagnose_vio_source=True)
                (out / "before.json").write_text(json.dumps(snap, default=plain, ensure_ascii=False, indent=2))
                if snap["decision"]["blockers"] == ["body_source_gap_over_reference"]:
                    body = snap["streams"]["body"]
                    if (
                        snap["pairing"]["full"]
                        and body["source"]["max_ms"] < 8
                        and not body["publisher_conflict_rows"]
                        and not body["flagged_rows"]
                        and not (set(body["issues"]) - {"dequeue_gap_over_2.5ms_reference", "source_gap_over_reference", "tick_gap"})
                    ):
                        print("记录本体采样间隔变化，接管前自动重新核实一次。", flush=True)
                        record["events"].append("passive_source_recheck")
                        recheck_dir = out / "source-recheck"
                        recheck_dir.mkdir(exist_ok=True)
                        snap = shared.collect(fd, recheck_dir, wire, rig=False, diagnose_vio_source=True)
                        (recheck_dir / "summary.json").write_text(json.dumps(snap, default=plain, ensure_ascii=False, indent=2))
                if reboot.incomplete_discovery(snap):
                    import dependencies

                    record["events"].append("post_boot_endpoint_recheck")
                    print("首次命令计数和端点发现不一致，仅重新观测一次。", flush=True)
                    snap, _ = dependencies.collect_again(snap, fd, out / "endpoint-recheck", record)
                console.display(snap)
                import reboot_recovery

                if any(name in snap["decision"]["eligible_repairs"] for name in ("hands", "camera", "vio")):
                    if hands_clear:
                        print("检测到手部/VIO/相机依赖缺失或退化，按本轮 --hands-clear 自动核查并按需重启一次。", flush=True)
                    else:
                        print("如需手部/相机维护，请按提示输入 M / I 并回车。", flush=True)
                recovered, _ = reboot_recovery.recover(snap, fd, out, record)
                if recovered is not snap:
                    console.display(recovered)
                snap = recovered
                ensure(
                    snap["decision"]["dependencies_ok"]
                    and snap["pairing"]["full"]
                    and set(snap["onboard"]["bound"]) == {"left", "right"}
                    and not any(v["samples"] for v in snap["activity"].values()),
                    "not_ready_" + str(snap["decision"]["blockers"]),
                )
            ensure(
                site.field_read.wire() == wire and meta.query_mode(fd) == dict(name="", form="0", idle=True),
                "mode_or_wire_changed",
            )

            vision_status = resident_vision.control("start")
            ensure(
                vision_status["running"] and not vision_status["busy"] and vision_status["resource"]["available"],
                "vision_not_ready",
            )
            field_bundle = field_mount.field_platform()

            SIM2REAL_PENDING.write_text(str(out.resolve()) + "\n")
            try:
                peer, events = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
                camera, sync_cam = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
                ref_srv, ref_cli = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
                vis_srv, vis_cli = socket.socketpair(socket.AF_UNIX, socket.SOCK_STREAM)
                for sk in (peer, events, camera, sync_cam, ref_srv, ref_cli, vis_srv, vis_cli):
                    stack.enter_context(sk)

                gpu_lock_f = stack.enter_context(GPU_LOCK.open("rb"))
                import fcntl

                gpu_deadline = clock() + 30_000_000_000
                while True:
                    try:
                        fcntl.flock(gpu_lock_f, fcntl.LOCK_EX | fcntl.LOCK_NB)
                        break
                    except BlockingIOError:
                        ensure(clock() < gpu_deadline, "controller_gpu_lock_busy")
                        if "gpu_wait" not in record["events"]:
                            record["events"].append("gpu_wait")
                            print("正在等候本机策略 GPU 锁。", flush=True)
                        time.sleep(0.2)
                gpu_info = sp.check_output(
                    ["/usr/bin/nvidia-smi", "-i", GPU, "--query-gpu=uuid,name,memory.free", "--format=csv,noheader,nounits"],
                    text=True,
                    timeout=10,
                    env=site.ENV,
                )
                uid, _model, free_mb = map(str.strip, gpu_info.split(","))
                ensure(uid == GPU and int(free_mb) > 2048, "gpu_binding_or_capacity")

                cmd = site.vio_command()
                cmd[-1] = cmd[-1].replace("timeout -k 2s 10s ", "")
                vio_err = stack.enter_context((out / "vio.log").open("xb"))
                vio_src = stack.enter_context(site.POSE.open("rb"))
                vio = sp.Popen(cmd, stdin=vio_src, stdout=sp.PIPE, stderr=vio_err, env=site.ENV)

                # Spawn Process 2 (sim2real.worker_runner) FIRST so the 50 Hz ref_srv socket
                # is guaranteed listening before native sim2real-owner calls worker.prime(s)!
                worker_cmd = [
                    sys.executable,
                    "-B",
                    "-u",
                    "-m",
                    "sim2real.worker_runner",
                    "--case",
                    case_name,
                    "--out",
                    str(out),
                    "--peer-fd",
                    str(peer.fileno()),
                    "--ref-fd",
                    str(ref_srv.fileno()),
                    "--vision-fd",
                    str(vis_cli.fileno()),
                ]
                if package_path is not None:
                    worker_cmd += ["--package", str(package_path)]
                if candidate_path is not None:
                    worker_cmd += ["--candidate", str(candidate_path)]
                if tools_path is not None:
                    worker_cmd += ["--tools", str(tools_path)]
                if observer_arms:
                    worker_cmd += ["--observer-arms"]
                worker_env = dict(
                    os.environ,
                    PYTHONPATH=SUBPROCESS_PYTHONPATH,
                    RSI_SCENE_TRUTH="0",
                    CUDA_VISIBLE_DEVICES="",
                    PYTHONNOUSERSITE="1",
                    OMP_NUM_THREADS="1",
                    OPENBLAS_NUM_THREADS="1",
                    MKL_NUM_THREADS="1",
                )
                worker_env.pop("MUJOCO_GL", None)
                worker_proc = sp.Popen(
                    worker_cmd,
                    stdin=sp.DEVNULL,
                    stdout=sys.stdout,
                    stderr=sys.stderr,
                    env=worker_env,
                    pass_fds=(peer.fileno(), ref_srv.fileno(), vis_cli.fileno()),
                )
                peer.close()
                ref_srv.close()
                vis_cli.close()

                vis_srv.settimeout(45.0)
                vis_file = vis_srv.makefile("rwb", buffering=0)
                ready_line = vis_file.readline()
                ensure(bool(ready_line) and json.loads(ready_line.decode("utf-8")).get("event") == "ref_ready",
                       "worker_ref_server_not_ready")
                vis_srv.settimeout(None)

                owner_mode = "--feet-open" if hands_clear else "--feet"
                owner_args = [
                    str(NATIVE_OWNER),
                    owner_mode,
                    str(fd),
                    str(gpu_lock_f.fileno()),
                    str(vio.stdout.fileno()),
                    str(out),
                    str(events.fileno()),
                    str(sync_cam.fileno()),
                    str(ref_cli.fileno()),
                ]
                owner_env = dict(site.ENV, CUDA_VISIBLE_DEVICES=GPU, CUDA_CACHE_DISABLE="1")
                owner_proc = sp.Popen(
                    owner_args,
                    env=owner_env,
                    pass_fds=(
                        fd,
                        gpu_lock_f.fileno(),
                        vio.stdout.fileno(),
                        events.fileno(),
                        sync_cam.fileno(),
                        ref_cli.fileno(),
                    ),
                )
                for end in (events, sync_cam, ref_cli):
                    end.close()

                vision_bridge = FieldVisionBridge(task_id, out)
                try:
                    # Serve vision capture requests from Process 2 (worker_runner).
                    while True:
                        line = vis_file.readline()
                        if not line:
                            break
                        req = json.loads(line.decode("utf-8"))
                        if req.get("cmd") == "done":
                            break
                        if req.get("cmd") == "capture":
                            try:
                                res = vision_bridge.capture(
                                    camera,
                                    lambda _idx: None,  # worker_runner already sent EXPOSE on peer!
                                    field_bundle,
                                    lambda fdir: resident_vision.Once(fdir),
                                )
                                vis_file.write((json.dumps(res, default=plain) + "\n").encode("utf-8"))
                            except Exception as exc:
                                vis_file.write(
                                    (json.dumps(dict(error=f"{type(exc).__name__}: {exc}")) + "\n").encode("utf-8")
                                )
                finally:
                    camera.close()
                    vis_srv.close()
                    while owner_proc.poll() is None:
                        try:
                            owner_proc.wait()
                        except KeyboardInterrupt:
                            continue
                    if worker_proc.poll() is None:
                        worker_proc.terminate()
                        while worker_proc.poll() is None:
                            try:
                                worker_proc.wait(timeout=5)
                            except KeyboardInterrupt:
                                continue
                            except sp.TimeoutExpired:
                                worker_proc.kill()
                    if vio.poll() is None:
                        vio.terminate()
                        while vio.poll() is None:
                            try:
                                vio.wait(timeout=5)
                            except KeyboardInterrupt:
                                continue
                            except sp.TimeoutExpired:
                                vio.kill()
                    rc = owner_proc.returncode
            finally:
                if SIM2REAL_PENDING.exists():
                    SIM2REAL_PENDING.unlink()
    except Exception as exc:
        record["error"] = f"{type(exc).__name__}: {exc}"
        raise
    finally:
        record["ended_ns"] = clock()
        record["returncode"] = rc
        (out / "receipt.json").write_text(json.dumps(record, default=plain, ensure_ascii=False, indent=2) + "\n")
    return rc
