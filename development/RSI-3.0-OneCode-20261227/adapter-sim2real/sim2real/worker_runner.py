"""Isolated simulation-conversion Worker process (Process 2 of 3).

Imports ONLY `worker_api(case)` from RSI3-OneCode-to-Metatron-20261229, so it
never collides with hardware/g0001_field (Process 1) or host_runner (Process 3).
Directly services native/sim2real-owner's 50 Hz SOCK_SEQPACKET prompt channel
and runs FieldPlant + OneCode host_runner.
"""
from __future__ import annotations

import argparse
import gc
import json
import os
from pathlib import Path
import select
import socket
import subprocess as sp
import sys

from .config import (
    ADAPTER_ROOT,
    SIM_EXPORT_ROOT,
    SUBPROCESS_PYTHONPATH,
    ensure,
    plain,
)
from .field_plant import FieldPlant
from .native_bridge import LiveOwnerClient
from .package_loader import load_worker_context


def _vision_rpc_call(vision_sock: socket.socket, payload: dict) -> dict:
    data = (json.dumps(payload, default=plain, allow_nan=False) + "\n").encode("utf-8")
    vision_sock.sendall(data)
    buf = bytearray()
    while True:
        chunk = vision_sock.recv(65536)
        ensure(bool(chunk), "vision_supervisor_closed")
        buf.extend(chunk)
        if b"\n" in chunk:
            break
    line = bytes(buf).split(b"\n", 1)[0]
    reply = json.loads(line.decode("utf-8"))
    if "error" in reply:
        raise RuntimeError("vision_capture_failed: " + str(reply["error"]))
    return reply


def run_worker(
    case_name: str,
    out_dir: Path,
    peer_fd: int,
    ref_fd: int,
    vision_fd: int,
    *,
    package_path: Path | None = None,
    candidate_path: Path | None = None,
    tools_path: Path | None = None,
    observer_arms: bool = False,
) -> int:
    worker_ctx, sim_model, _resolved = load_worker_context(case_name, package_path)

    with (
        socket.socket(fileno=peer_fd) as peer,
        socket.socket(fileno=ref_fd) as ref_srv,
        socket.socket(fileno=vision_fd) as vision_sock,
    ):
        client = LiveOwnerClient(peer, None, ref_srv, None)

        capture_count = 0

        def _vision_fn(_plant):
            nonlocal capture_count
            capture_count += 1
            client.request_expose(capture_count)
            res = _vision_rpc_call(vision_sock, dict(cmd="capture", frame_index=capture_count))
            if res.get("image_path"):
                res["image_path"] = Path(res["image_path"])
            return res

        plant = FieldPlant(
            worker_ctx,
            sim_model,
            client,
            _vision_fn,
            out_dir,
            apply_field_mount=True,
            level_initial_torso=True,
            observer_arms=observer_arms,
        )
        # Pre-warm Torch/PromptPacker/Inertial caches and freeze GC before arming
        # so the 50 Hz ref server never suffers stop-the-world GC pauses (matching
        # adapter-d0281/r1/reference.py).
        plant.engine.warm()
        gc.collect()
        gc.disable()
        client.start_reference_server(plant.engine)
        # Signal Process 1 that the 50 Hz ref_srv socket is listening before sim2real-owner launches.
        vision_sock.sendall(b'{"event":"ref_ready"}\n')
        vision_closed = False
        try:
            try:
                init_info = client.wait_initialization(timeout_s=180.0)
            except ValueError as exc:
                if str(exc) == "owner_closed_before_init":
                    return 0
                raise
            plant.sync_from_sample(init_info["sample"], commands_norm=init_info["commands"])

            host_cmd = [
                sys.executable,
                "-B",
                "-u",
                "-m",
                "sim2real.host_runner",
                "--case",
                case_name,
                "--summary-out",
                str(out_dir / "onecode-result.json"),
            ]
            if package_path is not None:
                host_cmd += ["--package", str(package_path)]
            if candidate_path is not None:
                host_cmd += ["--candidate", str(candidate_path)]
            if tools_path is not None:
                host_cmd += ["--tools", str(tools_path)]

            host_env = dict(
                os.environ,
                PYTHONPATH=SUBPROCESS_PYTHONPATH,
                RSI_SCENE_TRUTH="0",
                CUDA_VISIBLE_DEVICES="",
                OMP_NUM_THREADS="1",
            )
            host_proc = sp.Popen(
                host_cmd,
                stdin=sp.PIPE,
                stdout=sp.PIPE,
                stderr=sys.stderr,
                text=True,
                env=host_env,
            )
            try:
                host_proc.stdin.write(
                    json.dumps(dict(kind="ready", observation=plant.public(), episode=plant.episode), default=plain)
                    + "\n"
                )
                host_proc.stdin.flush()
                for line in host_proc.stdout:
                    pkt = json.loads(line)
                    if pkt.get("command") == "close":
                        break
                    reply = plant.interact(pkt)
                    host_proc.stdin.write(json.dumps(reply, default=plain) + "\n")
                    host_proc.stdin.flush()
            finally:
                host_proc.wait(timeout=15)
            print("OneCode 执行完成，宿主继续保持。确认吊架承托及安全交还后按 X 退出。", flush=True)
            # Release vision supervisor loop so Process 1 waits cleanly on sim2real-owner,
            # while keeping the 50 Hz ref_srv alive during post-OneCode Hold until operator presses X.
            try:
                vision_sock.sendall(b'{"cmd":"done"}\n')
                vision_closed = True
            except OSError:
                pass
            peer.settimeout(None)
            while True:
                if client._ref_error is not None:
                    raise RuntimeError(f"reference_server_failed: {client._ref_error}") from client._ref_error
                rlist, _, _ = select.select([peer], [], [], 0.25)
                if not rlist:
                    if client._ref_thread is not None and not client._ref_thread.is_alive():
                        break
                    continue
                try:
                    data = peer.recv(4096)
                except OSError:
                    break
                if not data:
                    break
            return host_proc.returncode
        finally:
            if not vision_closed:
                try:
                    vision_sock.sendall(b'{"cmd":"done"}\n')
                except OSError:
                    pass
            client.stop_reference_server()


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--case", required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--peer-fd", type=int, required=True)
    ap.add_argument("--ref-fd", type=int, required=True)
    ap.add_argument("--vision-fd", type=int, required=True)
    ap.add_argument("--package", type=Path, default=None)
    ap.add_argument("--candidate", type=Path, default=None)
    ap.add_argument("--tools", type=Path, default=None)
    ap.add_argument("--observer-arms", action="store_true", default=False)
    args = ap.parse_args()
    return run_worker(
        args.case,
        args.out,
        args.peer_fd,
        args.ref_fd,
        args.vision_fd,
        package_path=args.package,
        candidate_path=args.candidate,
        tools_path=args.tools,
        observer_arms=args.observer_arms,
    )


if __name__ == "__main__":
    raise SystemExit(main())
