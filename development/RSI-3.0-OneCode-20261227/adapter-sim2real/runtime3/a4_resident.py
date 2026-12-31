"""A4-only server and stdio gateway. No camera or robot connection."""
import contextlib
import fcntl
import hashlib
import io
import json
import os
from pathlib import Path
import re
import select
import shutil
import signal
import socket
import struct
import subprocess as sp
import sys
import tempfile
import time
import zipfile

BASE = Path(__file__).resolve().parent
sys.path.insert(0, str(BASE))
import resident_ipc as ipc
from resident_ipc import check
import remote_vision as vision

SELECTED = {}
VERSION = vision.sha(BASE/"SHA256SUMS")
SCOPE = re.compile(r"onecode-g3f-[a-f0-9]{14}")


def gpu(own=()):
    if "index" not in SELECTED:
        choice = vision.select_gpu(own)
        check(choice is not None, "A4_GPU_in_use")
        return choice
    return vision.gpu_status(SELECTED["index"], SELECTED["uuid"], own)


def resource(info):
    """Describe the GPU actually used by the running daemon, never re-select one."""
    if not info.get("running"):
        return None
    index = info.get("gpu_index", SELECTED.get("index"))
    device = info.get("gpu", SELECTED.get("uuid"))
    if index is None or device is None:
        return gpu(info.get("workers", {}).values())
    return vision.gpu_status(index, device, info.get("workers", {}).values())


def provider_at(work):
    config = vision.read(vision.ROOT/"vision/config.json")
    cache = Path(config["wapr"]["cache_dir"]).resolve(strict=True)
    check(cache.is_relative_to("/shared/zxb-1") and cache.is_dir(), "cache")
    provider, wanted = vision.models(work, cache)
    # Keep the pinned model setup and per-image inference. Drop module-level
    # inputs/outputs before reading another frame. SAM image state is local to fn.
    text = provider.read_text()
    tag = "        req=json.loads(raw)"
    check(text.count(tag)==1 and text.rstrip().endswith("send(dict(error=str(e)[:1000]))"), "provider_loop")
    text = text.replace(tag, "        torch.cuda.reset_peak_memory_stats()\n"+tag)
    text = text.rstrip()+"\n        raise\n    finally:\n        raw=rgb=depth=masks=req=img=output=new=None\n"
    provider.write_text(text)
    return provider, wanted


class Models:
    tainted = False

    def __init__(self):
        self.procs = {}
        self.issued = set()
        self.ready = {}
        self.frames = 0
        self.gpu_lock = None

    def load(self, work):
        check(vision.sha(vision.OLD/"inputs.json") ==
              "9a313c2fcb3a442be24052b458e192a53cd0945e1448d00e8419caee225c4661", "remote_inputs")
        choice = None; free = None
        for attempt in range(8):
            choice = vision.select_gpu()
            if choice is None: break
            lock_path = BASE.parent / (".onecode-p20f-gpu%d.lock" % choice["index"])
            handle = lock_path.open("a")
            try:
                fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                handle.close()
                choice = None
                time.sleep(0.1)
                continue
            try:
                free = vision.resources(choice["index"], choice["uuid"], loading=True)
            except RuntimeError as error:
                handle.close()
                if "utilization" not in str(error): raise
                choice = None
                time.sleep(1.0)
                continue
            self.gpu_lock = handle
            break
        check(choice is not None and free is not None and self.gpu_lock is not None, "A4_GPU_in_use")
        self.index, self.device = choice["index"], choice["uuid"]
        SELECTED.update(index=self.index, uuid=self.device)
        check(free>=14336 and shutil.disk_usage(BASE).free>8*(1<<30), "A4_capacity")
        os.environ.update(TMPDIR=str(work), PYTHONDONTWRITEBYTECODE="1",
                          XDG_CACHE_HOME=str(work/"cache"), CUDA_CACHE_PATH=str(work/"cuda"),
                          HF_HUB_OFFLINE="1", TRANSFORMERS_OFFLINE="1", TORCH_HOME=str(work/"torch"))
        self.work = work
        provider, wanted = provider_at(work)
        roles = {}
        for role in ("sam3","wapr"):
            with (BASE/(role+".log")).open("ab") as err:
                proc = self.procs[role] = sp.Popen(["python3","-B",str(provider),role], cwd=BASE,
                    stdin=sp.PIPE, stdout=sp.PIPE, stderr=err, env=dict(os.environ,CUDA_VISIBLE_DEVICES=self.device))
            info, _ = vision.bridge.receive(proc)
            expected = vision.read(BASE/(role+".json"))["assets"]
            check(info["device"]==self.device and info["role"]==role and
                  info["assets"]["weights"]==expected["weights"], "provider_binding")
            if role == "wapr":
                check(info["assets"]["assets"]==wanted, "provider_geometry")
            roles[role] = info
        self.ready = dict(roles=roles, gpu_index=self.index, gpu=self.device, provider_original=vision.NATIVE,
                          provider_cache_isolated=vision.sha(provider), free_mib_before=free,
                          free_mib_loaded=vision.resources(self.index,self.device,loading=False))

    def alive(self):
        return len(self.procs)==2 and all(proc.poll() is None for proc in self.procs.values())

    def status(self):
        return dict(workers={r:p.pid for r,p in self.procs.items()}, frame_count=self.frames,
                    session_count=len(self.issued), **self.ready)

    def accept(self, request):
        scope = request.get("scope","")
        check(SCOPE.fullmatch(scope) and scope not in self.issued, "invalid_or_duplicate_session")
        check(gpu(p.pid for p in self.procs.values())["available"], "GPU3_unavailable")
        self.issued.add(scope)

    def infer(self, conn, size, scope):
        n, a, b, c = struct.unpack(">4I",size)
        check(0<n<=65536 and all(0<i<12000000 for i in (a,b,c)), "frame_size")
        classes = json.loads(ipc.exact(conn,n))
        check(isinstance(classes,dict) and bool(classes) and set(classes)<= {"chair","desk","door","cup"}, "frame_classes")
        with tempfile.TemporaryDirectory(dir=self.work,prefix="frame-") as tmp:
            folder = Path(tmp)/"jobs/grip/approach"
            folder.mkdir(parents=True)
            for name,length in zip(("rgb.png","depth.npz","camera.json"),(a,b,c)):
                (folder/name).write_bytes(ipc.exact(conn,length))
            check(gpu(p.pid for p in self.procs.values())["available"], "GPU3_unavailable")
            self.tainted = True   # discard both providers on any ambiguous exchange
            with contextlib.redirect_stdout(sys.stderr):
                receipt = vision.bridge.infer(Path(tmp),self.procs,dict(folder="grip/approach",classes=classes))
            result = dict(event="frame",**receipt,scope=scope,gpu=self.device,exposures=1,
                          camera_hash=vision.sha(folder/"camera.json"))
            archive = io.BytesIO()
            with zipfile.ZipFile(archive,"w",compression=zipfile.ZIP_DEFLATED) as z:
                for name in ("sam3.json","wapr.json","masks.npz"):
                    z.write(folder/name,name)
        check(not Path(tmp).exists(), "frame_cleanup")
        self.frames += 1
        self.tainted = False
        ipc.send(conn,result,archive.getvalue())

    def use(self, conn, request):
        scope = request["scope"]
        conn.settimeout(300)
        first = conn.recv(1)
        if first:
            conn.settimeout(60)
            self.infer(conn, first+ipc.exact(conn,15), scope)
        ipc.send(conn,dict(event="closed",scope=scope,exposures=int(bool(first)),gpu=self.device,
                           frame_present=False,models_resident=self.alive(),worker_pids=self.status()["workers"]))

    def close(self):
        for p in self.procs.values():
            with contextlib.suppress(OSError):
                p.stdin.close()
        for p in self.procs.values():
            try:
                p.wait(timeout=10)
            except sp.TimeoutExpired:
                p.terminate()
                try:
                    p.wait(timeout=3)
                except sp.TimeoutExpired:
                    p.kill()
                    p.wait()
        if self.gpu_lock is not None:
            with contextlib.suppress(OSError):
                self.gpu_lock.close()
            self.gpu_lock = None


def relay(scope, boot):
    """Forward at most one opaque frame. A clean EOF means no V was pressed."""
    conn, ready = ipc.connect(BASE,VERSION,"lease",scope=scope)
    with conn:
        check(ready["pid"]==boot["pid"] and ready["workers"]==boot["workers"], "resident_changed")
        vision.emit(dict(ready,event="ready",scope=scope,reused=boot["reused"]))
        conn.settimeout(200)
        # Do not buffer stdin until a whole read() block fills.
        while True:
            readable,_,_ = select.select([0,conn],[],[],310)
            check(readable, "vision_lease_expired")
            if conn in readable:
                break
            chunk = os.read(0,65536)
            if not chunk:
                conn.shutdown(socket.SHUT_WR)
                break
            conn.sendall(chunk)
        while chunk := conn.recv(65536):
            sys.stdout.buffer.write(chunk)
            sys.stdout.buffer.flush()


def main():
    os.umask(0o077)
    vision.bridge.local_base(BASE)
    check(BASE.parent==vision.ROOT/"checks" and BASE.name=="onecode-g3f-"+VERSION[:18], "deployment_path")
    op = sys.argv[1]
    if op=="_serve":
        # One daemon per version (daemon_lock) and one resident per physical GPU
        # (selected per-GPU lock inside Models.load). Different adapter releases
        # may coexist on different free GPUs; never fail on a parent-wide lock.
        with ipc.daemon_lock(BASE):
            with tempfile.TemporaryDirectory(dir=BASE,prefix="private-") as tmp:
                worker = Models()
                try:
                    signal.alarm(150)
                    worker.load(Path(tmp))
                    signal.alarm(0)
                    ipc.serve(BASE,VERSION,worker)
                finally:
                    worker.close()
        return
    if op=="stop":
        info = ipc.stop(BASE,VERSION)
    elif op=="status":
        info = ipc.control(BASE,VERSION)
    else:
        check(op in ("start","session"), "operation")
        before = ipc.control(BASE,VERSION)
        if not before["running"]:
            check(vision.select_gpu() is not None, "A4_GPU_busy")
        info = ipc.spawn(BASE,VERSION,Path(__file__).resolve(),165)
        if op=="session":
            relay(sys.argv[2],info)
            return
    info["resource"] = resource(info)
    print(json.dumps(info,allow_nan=False))


if __name__=="__main__":
    def interrupt(*_):
        raise RuntimeError("A4_service_timeout_or_shutdown")
    signal.signal(signal.SIGALRM,interrupt)
    signal.signal(signal.SIGTERM,interrupt)
    try:
        main()
    except Exception as exc:
        if sys.argv[1]=="session":
            vision.emit(dict(error=str(exc)[:240]))
        raise

