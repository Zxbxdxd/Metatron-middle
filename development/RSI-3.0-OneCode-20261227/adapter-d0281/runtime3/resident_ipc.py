"""Small same-uid, private Unix socket service. One lease, no shared session state."""
import contextlib
import fcntl
import json
import os
import socket
import stat
import struct
import subprocess as sp
import sys
import threading
import time
import traceback
from pathlib import Path

IDLE = 1800
now = time.monotonic


def check(ok, text):
    if not ok:
        raise RuntimeError(text)


def private(root):
    st = root.stat()
    check(root.resolve() == root and stat.S_ISDIR(st.st_mode) and
          st.st_uid == os.getuid() and not st.st_mode & 0o077, "resident_directory")


def peer(conn):
    pid, uid, _ = struct.unpack("3i", conn.getsockopt(socket.SOL_SOCKET, socket.SO_PEERCRED, 12))
    check(uid == os.getuid(), "resident_peer")
    return pid


def send(conn, obj, blob=b""):
    header = json.dumps(obj, allow_nan=False).encode()
    conn.sendall(struct.pack(">II", len(header), len(blob)) + header)
    if blob:
        conn.sendall(blob)


def exact(sock, n):
    chunks = bytearray()
    while len(chunks) < n:
        part = sock.recv(min(n-len(chunks), 131072))
        if not part:
            raise EOFError("resident_peer_closed")
        chunks.extend(part)
    return bytes(chunks)


def receive(sock, limit=0):
    n, length = struct.unpack(">II", exact(sock, 8))
    check(0 < n <= 65536 and length <= limit, "resident_packet_size")
    info = json.loads(exact(sock, n))
    if "error" in info:
        raise RuntimeError(info["error"])
    return info, exact(sock, length)


def connect(root, version, op, **fields):
    private(root)
    conn = socket.socket(socket.AF_UNIX)
    try:
        conn.settimeout(15)
        conn.connect(str(root/"service.sock"))
        server = peer(conn)
        send(conn, dict(op=op, version=version, **fields))
        reply, _ = receive(conn)
        check(reply["pid"] == server and reply["version"] == version, "resident_identity")
        return conn, reply
    except BaseException:
        conn.close()
        raise


def control(root, version, op="status"):
    if not root.exists():
        return dict(running=False)
    try:
        conn, result = connect(root, version, op)
    except (FileNotFoundError, ConnectionRefusedError):
        return dict(running=False)
    conn.close()
    return result


def spawn(root, version, script, seconds, *, args=(), env=None):
    root.mkdir(mode=0o700, exist_ok=True)
    private(root)
    with (root/"startup.lock").open("a") as lock:
        end = now()+seconds
        while True:
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
                break
            except BlockingIOError:
                check(now() < end, "resident_start_lock")
                time.sleep(.15)
        status = control(root, version, "touch")
        if status["running"]:
            return dict(status, reused=True)
        with (root/"service.log").open("ab") as log:
            proc = sp.Popen([sys.executable, "-I", "-B", "-u", str(script), "_serve", *args],
                            stdin=sp.DEVNULL, stdout=log, stderr=log, cwd=root, env=env,
                            start_new_session=True, close_fds=True)
        while now() < end:
            result = control(root, version, "touch")
            if result["running"]:
                return dict(result, reused=False)
            check(proc.poll() is None, "resident_start_failed "+str(root/"service.log"))
            time.sleep(.15)
        raise RuntimeError("resident_start_timeout "+str(root/"service.log"))


@contextlib.contextmanager
def daemon_lock(root):
    os.umask(0o077)
    private(root)
    with (root/"daemon.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        yield


def serve(root, version, worker):
    """Worker owns resources under daemon_lock; no stop or second lease during work."""
    path = root/"service.sock"
    if os.path.lexists(path):
        check(stat.S_ISSOCK(path.lstat().st_mode) and path.lstat().st_uid == os.getuid(), "resident_socket")
        path.unlink()
    busy = threading.Event()
    failed = threading.Event()
    deadline = now()+IDLE

    def run(conn, request):
        nonlocal deadline
        with conn:
            try:
                worker.use(conn, request)
            except Exception as exc:
                traceback.print_exc()
                if worker.tainted:
                    failed.set()
                with contextlib.suppress(OSError):
                    send(conn, dict(error=str(exc)[:250]))
            finally:
                deadline = now()+IDLE
                busy.clear()

    with socket.socket(socket.AF_UNIX) as srv:
        srv.bind(str(path))
        os.chmod(path, 0o600)
        srv.listen(5)
        srv.settimeout(1)
        try:
            while not failed.is_set():
                if not busy.is_set() and (now() >= deadline or not worker.alive()):
                    break
                try:
                    conn, _ = srv.accept()
                except socket.timeout:
                    continue
                with conn:
                    conn.settimeout(4)
                    try:
                        client = peer(conn)
                        request, _ = receive(conn)
                        op = request["op"]
                        check(request["version"] == version and op in ("status","stop","touch","lease"),
                              "resident_version_or_op")
                        active = busy.is_set()
                        check(not active or op == "status", "resident_in_use")
                        check(not failed.is_set() and worker.alive(), "resident_unhealthy")
                        if op in ("touch","lease"):
                            deadline = now()+IDLE
                        data = dict(pid=os.getpid(), version=version, running=True, busy=active,
                                    idle_limit_s=IDLE, **worker.status())
                        if op == "stop":
                            send(conn, dict(data, stopping=True))
                            break
                        if op == "lease":
                            request["_client"] = client
                            worker.accept(request)
                            send(conn, data)
                            busy.set()
                            thread = threading.Thread(target=run, args=(conn.dup(), request))
                            thread.start()
                        else:
                            send(conn, data)
                    except Exception as exc:
                        with contextlib.suppress(OSError):
                            send(conn, dict(error=str(exc)[:250]))
        finally:
            path.unlink(missing_ok=True)


def stop(root, version):
    reply = control(root, version, "stop")
    if reply["running"]:
        end = now()+40
        with (root/"daemon.lock").open("a") as lock:
            while True:
                try:
                    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
                    break
                except BlockingIOError:
                    check(now() < end, "resident_stop_timeout")
                    time.sleep(.1)
        return dict(running=False, stopped_pid=reply["pid"])
    return reply

