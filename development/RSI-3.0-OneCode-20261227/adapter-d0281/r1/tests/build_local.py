"""Build local regression tools. Never launches a device, inference engine or network service."""
from __future__ import annotations

import argparse
import hashlib
import os
from pathlib import Path
import shutil
import subprocess as sp
import tempfile

TEST=Path(__file__).resolve().parent
R1=TEST.parent
ADAPTER=R1.parent
RT=ADAPTER/"runtime3"
ROOT=R1.parents[3]
NATIVE=ROOT/"data/local-runtime/metatron/ProtoMotions/deployment/native"
MT=ROOT/"data/hardware/put_cup-20261217/metatron"
LIB=ROOT/"data/hardware/ws2-import/runtime"
MJ=ROOT/"data/validation/rsi-compact-20261224/sim-deps/mujoco"
SDK=ROOT/"data/unitree/sdk2"
GPU="GPU-54a39c9d-2093-b4e2-5b9e-ba9206d29bee"
HEADER="8bd483cab2a911b9a182dcfc268ad2e4edf9414c0e36c469c2e8cfd197733f16"


def local_types(dst):
    """Keep the exact sample ABI, projection, limits and guards from the
    pinned host. Exclude DDS auto-registration, all NIC logic and writers."""
    raw=(RT/"feedback.hpp").read_bytes()
    if hashlib.sha256(raw).hexdigest()!=HEADER:
        raise ValueError("inspect the new feedback ABI before compiling local tests")
    src=raw.decode()
    def fragment(start,end):
        i=src.index(start)
        return src[i:src.index(end,i)]
    only=("#pragma once\n"+fragment("#include <mujoco","using namespace dds::")
          +fragment("using Ns=int64_t;","using Stamp=")
          +fragment("constexpr Ns ms=","constexpr auto xml=")
          +fragment("inline Ns now()", "inline bool online(")
          +fragment("template<typename T> bool finite", '#include "vio_startup.hpp"')
          +'#include "robot.hpp"\n'
          +fragment('#include "gains.hpp"','inline Low encode(')
          +'} // namespace field\n')
    if any(x in only for x in ("dds::","rt/lowcmd","<unitree","enp130s0","class Bus")):
        raise ValueError("unexpected transport")
    (dst/"feedback.hpp").write_text(only.replace('#include "statecrc.inc"',""))


def build(tool,out):
    with tempfile.TemporaryDirectory(prefix="r1-build-") as temp:
        stage=Path(temp)
        local_types(stage)
        common=["g++","-std=c++20","-ffp-contract=off","-O3","-Wall","-Wextra","-Werror=return-type",
                "-fno-strict-aliasing","-pthread","-ffunction-sections","-fdata-sections",
                "-Wl,--gc-sections","-Wl,--as-needed"]
        inc=[stage,R1,RT,ADAPTER/"g0001_field/host",ADAPTER/"stationary/ready3",NATIVE/"include",MJ/"include"]
        opts=[f"-I{p}" for p in inc]+[f'-DFIELD_MODEL="{MT}/robot.xml"']
        libs=[]
        if tool=="model_only":
            opts+=[f'-DGPU_ID="{GPU}"',f'-DFK_PLAN="{MT}/fk.fp32.plan"',f'-DROBOT_PLAN="{MT}/robot37.fp32.plan"']
            libs+=[MT/"engine37.o",MT/"build/libprotomotions_metatron_v1_engine.a",
                   MT/"build/libprotomotions_deployment.a",f"-L{LIB}",f"-Wl,-rpath,{LIB}",
                   "-l:libnvinfer.so.10","-l:libcudart.so.12",f"-L{MJ}",f"-Wl,-rpath,{MJ}","-l:libmujoco.so.3.3.6"]
        elif tool=="input_probe":
            libs+=[MT/"build/libprotomotions_deployment.a",f"-L{MJ}",f"-Wl,-rpath,{MJ}","-l:libmujoco.so.3.3.6"]
        elif tool=="packet":
            libs+=[MT/"build/libprotomotions_deployment.a"]
        elif tool=="loop_timing":
            opts+=[f"-I{SDK}/include","-isystem",SDK/"include/ddscxx"]
            libs+=[SDK/"lib/libunitree_sdk2.a",f"-L{SDK}/lib",f"-Wl,-rpath,{SDK}/lib","-lddscxx","-lddsc"]
        elif tool=="entry_logic":
            # The test supplies a non-functional in-memory camera fixture.
            (stage/"exposure_pair.hpp").write_text("#pragma once\n")
            libs+=[f"-L{MJ}",f"-Wl,-rpath,{MJ}","-l:libmujoco.so.3.3.6"]
        elif tool not in ("check_submission","event_clock","native_limits"):
            raise ValueError(tool)
        binary=stage/tool
        sp.run([*common,*opts,TEST/(tool+".cpp"),*libs,"-o",binary],check=True,cwd=ROOT)
        if tool!="loop_timing":
            links=sp.check_output(["ldd",binary])
            syms=sp.check_output(["nm","-D",binary])
            if (any(x in links for x in (b"libdds",b"unitree_sdk",b"not found")) or
                any(x in syms for x in (b"dds_",b"create_writer",b"socket@",b"connect@",b"sendto@"))):
                raise ValueError("unexpected transport in "+tool)
        dest=out/tool
        shutil.copy2(binary,dest)
        print(tool,hashlib.sha256(binary.read_bytes()).hexdigest(),flush=True)
        return dest


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("names",nargs="+",choices=["check_submission","event_clock","native_limits","entry_logic","packet","input_probe","model_only","loop_timing"])
    p.add_argument("--out",type=Path,required=True)
    a=p.parse_args()
    a.out.mkdir(parents=True,exist_ok=True)
    for name in a.names:
        build(name,a.out)

