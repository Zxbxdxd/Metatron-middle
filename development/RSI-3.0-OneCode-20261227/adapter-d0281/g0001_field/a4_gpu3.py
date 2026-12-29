"""A4 GPU selection: prefer the user-selected GPU3, otherwise any idle RTX 6000D.

All eight A4 GPUs are the same model. A busy GPU3 must not stop the run when
another identical GPU satisfies the original memory/utilization/visibility gates.
No job is evicted; selection is read-only and deterministic.
"""
from pathlib import Path
import sys
from diagnostic import site,ensure,ROOT

GPU3="GPU-57c070d5-480a-577f-6cc2-ef45230c0e4e"
PREFERRED=(3,6,7,4,5,0,1,2)
MEMORY_MIN=14336
UTIL_MAX=10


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
    """Validate the selected A4 GPU identity and thresholds before consulting its boolean input."""
    from recovery_plan import repairs
    gpu=snapshot.get("gpu")
    if gpu:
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
    result["blockers"]=["A4_GPU3_unavailable" if k=="A4_GPU4_unavailable" else k
                        for k in result["blockers"]]
    result["eligible_repairs"],faults=repairs(snapshot,result["blockers"])
    if faults:
        result["hand_recovery_reasons"]=faults
    return result
