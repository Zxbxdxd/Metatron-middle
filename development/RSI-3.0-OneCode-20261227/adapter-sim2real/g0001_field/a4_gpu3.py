"""A4 GPU selection: prefer the user-selected GPU3, otherwise any idle RTX 6000D.

All eight A4 GPUs are the same model. A busy GPU3 must not stop the run when
another identical GPU satisfies the original memory/utilization/visibility gates.
No job is evicted; selection is read-only and deterministic.
"""
from pathlib import Path
import os
import sys
from diagnostic import site,ensure,ROOT

LOCAL_VISION_ROOT=Path(__file__).resolve().parents[2]/"local-vision"
GPU3="GPU-57c070d5-480a-577f-6cc2-ef45230c0e4e"
LOCAL_GPU="GPU-54a39c9d-2093-b4e2-5b9e-ba9206d29bee"
LOCAL_COLD_MIN_FREE_MIB=5200
LOCAL_LOADED_MIN_FREE_MIB=2048
_BENIGN_LOCAL_GPU_TOKENS=(
    "--type=gpu-process",
    "nvidia-cuda-mps",
    "/xorg",
    "xwayland",
    "gnome-shell",
    "mutter",
    "kwin",
    "weston",
    "plasmashell",
    "firefox",
    "webkit",
    "chrome",
    "chromium",
    "antigravity",
    "electron",
    "orca",
    "vscode",
    "cursor",
)
PREFERRED=(3,6,7,4,5,0,1,2)
MEMORY_MIN=14336
UTIL_MAX=10


def _use_local():
    return os.environ.get("RSI_VISION_BACKEND","local").strip().lower()!="a4"


def _is_benign_local_gpu_app(app):
    name=str((app or {}).get("name") or "").lower()
    if not name:
        return False
    # Never treat ML / controller / vision workloads as benign desktop GUI apps.
    if any(k in name for k in ("owner","metatron","sim2real","python","torch","trtexec","mujoco","sam3","wapr")):
        return False
    return any(tok in name for tok in _BENIGN_LOCAL_GPU_TOKENS)


def normalize_local_gpu(gpu, *, own_pids=()):
    """Allow local RTX 5070 Ti vision alongside benign desktop GUI GPU processes when VRAM is sufficient."""
    if not isinstance(gpu, dict) or not gpu.get("local"):
        return gpu
    out=dict(gpu)
    own_set={int(p) for p in own_pids if p}
    res_info=out.get("resident") or {}
    for p in (res_info.get("workers") or {}).values():
        if p:
            own_set.add(int(p))
    apps=list(out.get("compute_apps") or [])
    ignored=[]
    unexpected=0
    for app in apps:
        try:
            pid=int(app.get("pid", -1))
        except (TypeError, ValueError):
            pid=-1
        if pid in own_set:
            continue
        if _is_benign_local_gpu_app(app):
            ignored.append(app)
            continue
        unexpected+=1
    loaded=bool(own_set) or int(out.get("resident_compute_rows", 0) or 0) > 0
    min_free=LOCAL_LOADED_MIN_FREE_MIB if loaded else LOCAL_COLD_MIN_FREE_MIB
    out["ignored_desktop_gpu_apps"]=ignored
    out["active_compute_rows"]=unexpected
    out["available"]=(int(out.get("free_mib", -1)) >= min_free) and (unexpected == 0)
    return out


def _local_read():
    if str(LOCAL_VISION_ROOT) not in sys.path:
        sys.path.insert(0,str(LOCAL_VISION_ROOT))
    from local_vision import client as lv_client
    return normalize_local_gpu(lv_client.read())


def _rows(output):
    lines=output.strip().splitlines()
    ensure(lines,"A4_GPU3_missing")
    gpus=[]; apps={}; section="gpu"
    for raw in lines:
        line=raw.strip()
        if not line:continue
        if line=="---APPS---":section="apps";continue
        if section=="gpu":
            parts=[x.strip() for x in line.split(",")]
            ensure(len(parts)==5,"A4_GPU_identity_or_data")
            index,uuid,name,free,busy=parts
            ensure(index.isdigit() and 0<=int(index)<8 and uuid.startswith("GPU-") and
                   name=="NVIDIA RTX 6000D" and free.isdigit() and busy.isdigit() and
                   0<=int(busy)<=100 and int(free)>=0,"A4_GPU_identity_or_data")
            gpus.append(dict(index=int(index),uuid=uuid,name=name,free_mib=int(free),
                             utilization=int(busy)))
        else:
            uuid=line.split(",")[0].strip()
            if uuid.startswith("GPU-"):apps[uuid]=apps.get(uuid,0)+1
    ensure(gpus,"A4_GPU3_missing")
    for row in gpus:
        row["active_compute_rows"]=apps.get(row["uuid"],0)
        row["available"]=(row["active_compute_rows"]==0 and row["free_mib"]>=MEMORY_MIN and
                          row["utilization"]<=UTIL_MAX)
    return sorted(gpus,key=lambda r:r["index"])


def parse(output):
    """Backwards-compatible parser for one GPU line plus optional compute rows."""
    rows=_rows(output.split("---APPS---")[0] if "---APPS---" in output else output)
    ensure(len(rows)==1 or output.count("\n")==1,"A4_GPU_identity_or_data")
    return rows[0]


def read():
    if _use_local():
        return _local_read()
    argv=transport()
    cmd=("nvidia-smi --query-gpu=index,uuid,name,memory.free,utilization.gpu "
         "--format=csv,noheader,nounits; echo ---APPS---; "
         "nvidia-smi --query-compute-apps=gpu_uuid,pid --format=csv,noheader,nounits")
    rc,result=site.command([*argv,cmd],timeout=24)
    ensure(rc==0,"A4_GPU3_query_failed")
    rows=_rows(result)
    by={r["index"]:r for r in rows}
    order=[i for i in PREFERRED if i in by]+[i for i in sorted(by) if i not in PREFERRED]
    for index in order:
        if by[index]["available"]:return by[index]
    # None free: report the preferred/least-busy one so waiters can keep polling.
    return by.get(3) or min(rows,key=lambda r:(r["utilization"],-r["free_mib"],r["index"]))


def verify(index,uuid):
    """Confirm the selected A4 GPU index/UUID is still an RTX 6000D."""
    argv=transport()
    rc,out=site.command([*argv,
        f"nvidia-smi -i {int(index)} --query-gpu=index,uuid,name --format=csv,noheader,nounits"],timeout=15)
    ensure(rc==0,"A4_GPU_identity_query_failed")
    parts=[x.strip() for x in out.strip().split(",")]
    ensure(len(parts)==3 and parts[0]==str(int(index)) and parts[1]==uuid and
           parts[2]=="NVIDIA RTX 6000D","A4_GPU_identity_changed")
    return dict(index=int(index),uuid=uuid)


def transport():
    # The same pinned SSH identity and host as launch.SSH. Do not import
    # an experiment launcher into the live geometry/vision namespace.
    ensure(site.fingerprint(ROOT/"src/rsi_chair_mobile/launch.py")==
           "37dd1d642c010b5f55834dffbaa3df9ab0fa4e79f574ba67d0c9fc8fa61f5683","A4_interface")
    return ["/usr/bin/ssh","-o","ForwardAgent=no","-o","ClearAllForwardings=yes",
            "-o","PermitLocalCommand=no","-T","-i",str(Path.home()/".ssh/default_key"),"-o","BatchMode=yes",
            "-o","StrictHostKeyChecking=yes","-o","UpdateHostKeys=no","-o","ConnectTimeout=18",
            "-o","ServerAliveInterval=22","-o","ServerAliveCountMax=4","-p","47129","root@119.147.202.176"]


def decision(snapshot):
    """Validate the selected vision GPU identity and thresholds (local RTX 5070 Ti or A4 RTX 6000D)."""
    from recovery_plan import repairs
    gpu=snapshot.get("gpu")
    is_local=bool(gpu and gpu.get("local"))
    if gpu:
        if is_local:
            ensure(type(gpu.get("index")) is int and gpu["index"]>=0 and
                   gpu.get("uuid")==LOCAL_GPU and
                   isinstance(gpu.get("name"),str) and gpu["name"].startswith("NVIDIA GeForce RTX 5070 Ti") and
                   0<=gpu.get("utilization",-1)<=100 and gpu.get("free_mib",-1)>=0 and
                   gpu.get("active_compute_rows",-1)>=0 and isinstance(gpu.get("available"),bool),
                   "local_vision_GPU_binding_changed")
        else:
            ensure(type(gpu.get("index")) is int and 0<=gpu["index"]<8 and
                   isinstance(gpu.get("uuid"),str) and gpu["uuid"].startswith("GPU-") and
                   gpu.get("name")=="NVIDIA RTX 6000D" and
                   0<=gpu.get("utilization",-1)<=100 and gpu.get("free_mib",-1)>=0 and
                   gpu.get("active_compute_rows",-1)>=0 and
                   gpu["available"] is (gpu["free_mib"]>=MEMORY_MIN and
                                        gpu["utilization"]<=UTIL_MAX and
                                        gpu["active_compute_rows"]==0),"A4_GPU_binding_changed")
    result=site.d.decide(snapshot)
    if snapshot.get("scope")=="rig_body_only" and snapshot.get("vision_scope") in ("not_requested","vio_source"):
        ensure("gpu" not in snapshot and "gpu" not in snapshot.get("errors",{}) and
               ("camera" in snapshot)==(snapshot["vision_scope"]=="vio_source"),"invalid_body_only_snapshot")
        result["blockers"]=[k for k in result["blockers"] if k!="A4_GPU4_unavailable"]
        result["dependencies_ok"]=not result["blockers"]
        result["vision_readiness"]=None
    unavailable_tag="local_vision_GPU_unavailable" if is_local else "A4_GPU3_unavailable"
    result["blockers"]=[unavailable_tag if k=="A4_GPU4_unavailable" else k
                        for k in result["blockers"]]
    result["eligible_repairs"],faults=repairs(snapshot,result["blockers"])
    if faults:
        result["hand_recovery_reasons"]=faults
    return result
