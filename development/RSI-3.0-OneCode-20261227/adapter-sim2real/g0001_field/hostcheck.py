"""Static deployment integrity. Does not open a device, socket or GPU context."""
import os
from pathlib import Path
import subprocess
from preflight import site,HERE,ensure,ROOT

HOST=HERE/"host"


def check():
    ensure(site.verify_list(HOST/"required.sha256")["files"]==8,"runtime_assets")
    review=HOST/"submission_review.hpp"
    ensure(review.resolve()==review and site.fingerprint(review)==
           "a7ae3e60debeba50a1c536079e44503df4b9b966b0674367efbb921791a73721","R2_submission_review_changed")
    for k in ("listen","owner","engine","layout.txt","real.py","policy.py","gains.hpp","build.sh"):
        item=HOST/k
        ensure(item.is_file() and item.resolve()==item,"host_path_"+k)
    for k in ("listen","owner"):
        result=site.command([HOST/k,"--check"])
        ensure(result[0]==0 and "No DDS participant." in result[1],"host_protection_"+k)
    ensure(site.command([HOST/"engine","--layout"])==(0,(HOST/"layout.txt").read_text().strip()),
           "engine_ABI")
    for k in ("listen","owner","engine"):
        text=subprocess.check_output(["/usr/bin/nm","-D",str(HOST/k)],text=True,env=site.ENV)
        tx=any(t in text for t in ("dds_write","dds_create_writer","dds_create_publisher","DataWriter"))
        ensure(("MotionSwitcher" not in text) and (tx==(k=="owner")),"unexpected_output_capability_"+k)
        deps=subprocess.check_output(["/usr/bin/ldd",str(HOST/k)],text=True,env=site.ENV)
        ensure("not found" not in deps and "ROBO_sim_ws" not in deps and "live20" not in deps,
               "foreign_runtime_"+k)
        expected=({"libnvinfer.so.10":"data/hardware/ws2-import/runtime/libnvinfer.so.10",
                   "libcudart.so.12":"data/hardware/ws2-import/runtime/libcudart.so.12"} if k=="engine" else
                  {"libddscxx.so.0":"data/unitree/sdk2/lib/libddscxx.so",
                   "libddsc.so.0":"data/unitree/sdk2/lib/libddsc.so",
                   "libmujoco.so.3.3.6":"data/validation/rsi-compact-20261224/sim-deps/mujoco/libmujoco.so.3.3.6"})
        for name,path in expected.items():
            matches=[row.split()[2] for row in deps.splitlines() if row.split()[:2]==[name,"=>"]]
            ensure(len(matches)==1 and Path(matches[0]).resolve(strict=True)==ROOT/path,"binding_"+name)
    print("3.0 Metatron S0、R2 提交复核、TensorRT 接口、低层保护和只读程序符号校验完成。",flush=True)
