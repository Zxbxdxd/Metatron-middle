"""Vision model service: defaults to local RTX 5070 Ti resident daemon (set RSI_VISION_BACKEND=a4 for remote A4)."""
import hashlib
import io
import json
import os
import re
import subprocess as sp
import sys
import tarfile
import time
from functools import lru_cache
from pathlib import Path

import vision
import a4_gpu3
from vision import need, save, BASE

HERE = Path(__file__).resolve().parent
LOCAL_VISION_ROOT = HERE.parents[1] / "local-vision"
COLD_READ = a4_gpu3.read


def _use_local() -> bool:
    return os.environ.get("RSI_VISION_BACKEND", "local").strip().lower() != "a4"


def _local_client():
    if str(LOCAL_VISION_ROOT) not in sys.path:
        sys.path.insert(0, str(LOCAL_VISION_ROOT))
    from local_vision import client as lv_client

    return lv_client


@lru_cache(maxsize=1)
def bundle():
    original, raw = vision.payload()
    with tarfile.open(fileobj=io.BytesIO(raw)) as archive:
        files = {i.name:archive.extractfile(i).read() for i in archive}
    for name in ("a4_resident.py","resident_ipc.py"):
        files[name] = (HERE/name).read_bytes()
    hashes = {n:hashlib.sha256(b).hexdigest() for n,b in files.items()}
    need(all(hashes[n]==h for n,h in original.items()),"provider_files")
    checks = "".join(f"{hashes[n]}  {n}\n" for n in sorted(hashes)).encode()
    version = hashlib.sha256(checks).hexdigest()
    path = vision.CHECKS+"/onecode-g3f-"+version[:18]
    packed = io.BytesIO()
    with tarfile.open(fileobj=packed,mode="w") as z:
        for name,data in dict(files,SHA256SUMS=checks).items():
            item = tarfile.TarInfo(name)
            item.mode = 0o600
            item.size = len(data)
            z.addfile(item,io.BytesIO(data))
    return version,path,packed.getvalue(),hashes


def command(op, scope=None):
    version,path,_,_ = bundle()
    need(op in ("status","start","stop","session"),"vision_action")
    args = op
    if op=="session":
        need(re.fullmatch("onecode-g3f-[a-f0-9]{14}",scope),"vision_scope")
        args += " "+scope
    return [*vision.ssh(),
        f"set -eu; umask 077; if [ ! -e {path} ]; then exit 44; fi; "
        f"cd {path}; test \"$(pwd -P)\" = {path}; "
        f"echo '{version}  SHA256SUMS' | sha256sum -c --quiet; sha256sum -c --quiet SHA256SUMS; "
        f"exec python3 -I -B -u a4_resident.py {args}"]


def install():
    version,path,body,_ = bundle()
    # Publish a verified new directory by rename; never update a running copy.
    cmd = (f"set -eu; umask 077; cd {vision.CHECKS}; test \"$(pwd -P)\" = {vision.CHECKS}; "
           f"if [ -d {path} ]; then cat >/dev/null; exit 0; fi; "
           "stage=$(mktemp -d .g3f-XXXXXXXX); cd \"$stage\"; tar -xf -; "
           f"echo '{version}  SHA256SUMS' | sha256sum -c --quiet; sha256sum -c --quiet SHA256SUMS; "
           f"cd ..; mv -Tn \"$stage\" {path}; test -d {path}")
    sp.run([*vision.ssh(),cmd],input=body,timeout=45,check=True)


def validate(status):
    need(status["version"]==bundle()[0] and
         type(status.get("gpu_index")) is int and 0<=status["gpu_index"]<8 and
         isinstance(status.get("gpu"),str) and status["gpu"].startswith("GPU-") and
         status["provider_original"]==vision.NATIVE and set(status["roles"])=={"sam3","wapr"} and
         len(set(status["workers"].values()))==2 and all(type(p)==int and p>0 for p in status["workers"].values()),
         "resident_vision_binding")
    a4_gpu3.verify(status["gpu_index"],status["gpu"])
    for role in ("sam3","wapr"):
        item = status["roles"][role]
        need(item["device"]==status["gpu"] and item["role"]==role and
             item["assets"]["weights"]==vision.read(BASE/"parents/provenance"/(role+".json"))["assets"]["weights"],
             "resident_weights_"+role)


def control(op):
    if _use_local():
        res = _local_client().control(op)
        if isinstance(res, dict) and isinstance(res.get("resource"), dict):
            res = dict(res)
            workers = (res.get("workers") or {}).values() if isinstance(res.get("workers"), dict) else ()
            res["resource"] = a4_gpu3.normalize_local_gpu(res["resource"], own_pids=workers)
        return res
    need(op in ("start","status","stop"),"vision_control")
    p = sp.run(command(op),stdin=sp.DEVNULL,capture_output=True,timeout=200 if op=="start" else 65)
    if p.returncode==44:
        if op!="start":
            return dict(running=False,installed=False)
        install()
        p = sp.run(command(op),stdin=sp.DEVNULL,capture_output=True,timeout=200)
    if p.returncode:
        raise RuntimeError("A4 GPU "+(p.stderr.decode(errors="replace").strip().splitlines() or ["SSH unavailable"])[-1][:180])
    result = json.loads(p.stdout)
    if result["running"]:
        validate(result)
    return result


def _status_or_rebind():
    """Status of the resident daemon; if its GPU became busy while idle,
    move the resident to any other free RTX 6000D. Never evict a job or
    interrupt an active lease."""
    result = control("status")
    if not result.get("running") or result.get("busy"):
        return result
    resource = result.get("resource") or {}
    if resource.get("available") is not False:
        return result
    choice = COLD_READ()
    if not (choice.get("available") and choice.get("index") != resource.get("index")):
        return result
    moved = False
    try:
        print("A4 GPU"+str(resource.get("index"))+" 常驻视觉不可用，切换到空闲 GPU"+str(choice["index"]),flush=True)
        control("stop")
        started = control("start")
        moved = bool(started.get("running"))
    except Exception as error:
        print("A4 常驻视觉换 GPU 未完成，保留原状态",str(error)[:120],flush=True)
    if not moved:
        return result
    fresh = control("status")
    return fresh if fresh.get("running") else result


def read():
    if _use_local():
        return a4_gpu3.normalize_local_gpu(_local_client().read())
    result = _status_or_rebind()
    if not result["running"]:
        return COLD_READ()
    need(not result["busy"],"A4_GPU3_lease_busy")
    return dict(result["resource"],resident=dict(pid=result["pid"],workers=result["workers"],version=result["version"]))


class _A4Once(vision.Once):
    """Inherit the signed single-exposure request and every frame identity check."""
    def __enter__(self):
        t = time.monotonic()
        prior = _status_or_rebind()
        if prior.get("installed") is False:
            install()
        version,path,_,hashes = bundle()
        wait_gpu_info = prior.get("resource") or prior.get("gpu") or COLD_READ()
        save(self.out/"gpu-wait.json",dict(readings=[wait_gpu_info],lease=False))
        self.err = (self.out/"remote.log").open("xb")
        try:
            self.proc = sp.Popen(command("session",self.scope),stdin=sp.PIPE,stdout=sp.PIPE,stderr=self.err)
            boot,_ = self.receive(self.proc)
            validate(boot)
            need(boot["event"]=="ready" and boot["scope"]==self.scope,"resident_scope")
            self.gpu=boot["gpu"];self.index=boot["gpu_index"]
            save(self.out/"remote-input.json",dict(scope=self.scope,files=hashes,host="A4",
                 gpu=self.gpu,gpu_index=self.index,version=version,deployment=path))
            self.boot = dict(boot,launch_wall_s=time.monotonic()-t)
            save(self.out/"remote-boot.json",self.boot)
            print("A4 GPU"+str(self.index), "复用" if boot["reused"] else "启动",
                  "SAM3 和 WAPR",boot["workers"],"本轮只允许一次显式观测。",flush=True)
            return self
        except BaseException:
            self.__exit__(RuntimeError,None,None)
            raise

    def __exit__(self,kind,*_):
        try:
            if self.proc is None:
                return
            try:
                self.proc.stdin.close()
            except BrokenPipeError:
                pass
            if hasattr(self,"boot") and (not self.used or self.received):
                self.closed,_ = self.receive(self.proc)
                need(self.closed["event"]=="closed" and self.closed["scope"]==self.scope and
                     self.closed["exposures"]==int(self.received) and self.closed["frame_present"] is False and
                     self.closed["worker_pids"]==self.boot["workers"],"resident_session_not_closed")
                save(self.out/"remote-closed.json",self.closed)
        finally:
            if self.proc is not None:
                try:
                    rc = self.proc.wait(timeout=36)
                except sp.TimeoutExpired:
                    self.proc.terminate()
                    rc = self.proc.wait(timeout=10)
                self.proc.stdout.close()
            self.err.close()
        if not kind:
            need(rc==0,"vision_session_failed")


def Once(out):
    """Select local RTX 5070 Ti single-exposure lease by default, or A4 when RSI_VISION_BACKEND=a4."""
    if _use_local():
        return _local_client().Once(out)
    return _A4Once(out)

