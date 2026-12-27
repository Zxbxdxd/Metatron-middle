"""User-selected A4 GPU 3 only. Keep the exact memory/utilization/visibility gates."""
from pathlib import Path
import sys
from diagnostic import site,ensure,ROOT

GPU3="GPU-00000000-0000-0000-0000-000000000002"


def parse(output):
    lines=output.strip().splitlines()
    ensure(lines,"A4_GPU3_missing")
    index,uuid,name,free,busy=(val.strip() for val in lines[0].split(","))
    ensure(index=="3" and uuid==GPU3 and name=="NVIDIA RTX 6000D" and
           0<=int(busy)<=100 and int(free)>=0,"A4_GPU3_identity_or_data")
    return dict(index=3,uuid=uuid,name=name,free_mib=int(free),utilization=int(busy),
                active_compute_rows=len(lines)-1,
                available=len(lines)==1 and int(free)>=14336 and int(busy)<=10)


def transport():
    # The same pinned SSH identity and host as launch.SSH. Do not import
    # an experiment launcher into the live geometry/vision namespace.
    ensure(site.fingerprint(ROOT/"src/rsi_chair_mobile/launch.py")==
           "37dd1d642c010b5f55834dffbaa3df9ab0fa4e79f574ba67d0c9fc8fa61f5683","A4_interface")
    return ["/usr/bin/ssh","-o","ForwardAgent=no","-o","ClearAllForwardings=yes",
            "-o","PermitLocalCommand=no","-T","-i",str(Path.home()/".ssh/site_identity"),"-o","BatchMode=yes",
            "-o","StrictHostKeyChecking=yes","-o","UpdateHostKeys=no","-o","ConnectTimeout=18",
            "-o","ServerAliveInterval=22","-o","ServerAliveCountMax=4","-p","22000","vision@compute.invalid"]


def read():
    argv=transport()
    rc,result=site.command([*argv,"nvidia-smi -i 3 --query-gpu=index,uuid,name,memory.free,utilization.gpu "
               "--format=csv,noheader,nounits && nvidia-smi -i 3 --query-compute-apps=used_gpu_memory "
               "--format=csv,noheader,nounits"],timeout=24)
    ensure(rc==0,"A4_GPU3_query_failed")
    return parse(result)


def decision(snapshot):
    """Same engine. Validate GPU3 identity and thresholds before consulting its boolean input."""
    from recovery_plan import repairs
    gpu=snapshot.get("gpu")
    if gpu:
        ensure(gpu["index"]==3 and gpu["uuid"]==GPU3 and gpu["name"]=="NVIDIA RTX 6000D" and
            0<=gpu["utilization"]<=100 and gpu["free_mib"]>=0 and gpu["active_compute_rows"]>=0 and
            gpu["available"] is (gpu["free_mib"]>=14336 and gpu["utilization"]<=10 and
                                 gpu["active_compute_rows"]==0),"A4_GPU3_binding_changed")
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
