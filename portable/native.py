"""Compile the production C++ translation units; only run isolated CPU fixtures."""
from pathlib import Path
import os
import re
import shutil
import subprocess as sp
import tempfile
from paths import ROOT, ADAPTER, RT, FIELD, R1, BUILD, STORE, ASSETS, CONFIG, config, sha, read, save, require
from assets import check_assets

LIB = ASSETS / "lib"
MODEL = ASSETS / "model"
INC = ASSETS / "include"
TARGETS = ("r1-owner", "feedback-reader", "shutter", "activity", "mode", "signals", "switch_once",
           "listen", "inspect", "states", "traffic", "packet", "input-probe", "native-limits", "entry-logic",
           "model_only", "runtime-listen", "runtime-owner", "onecode-owner")
CPU = {"packet", "input-probe", "entry-logic", "native-limits"}


def clean_env():
    env = os.environ.copy()
    for key in ("CPATH", "CPLUS_INCLUDE_PATH", "LD_LIBRARY_PATH", "LD_PRELOAD", "LIBRARY_PATH",
                "PYTHONPATH", "PYTHONHOME", "CYCLONEDDS_URI", "ROS_DOMAIN_ID"):
        env.pop(key, None)
    env.update(CUDA_VISIBLE_DEVICES="", LC_ALL="C", OMP_NUM_THREADS="1", OPENBLAS_NUM_THREADS="1")
    return env


def cpu_header(out):
    # Only local ABI, coordinate transforms and limits. Exclude middleware
    # headers and registrations from the probe and synthetic test programs.
    src=(RT/"feedback.hpp").read_text()
    def block(a,b):
        i=src.index(a)
        return src[i:src.index(b,i)]
    s=("#pragma once\n"+block("#include <mujoco","using namespace dds::")
       +block("using Ns=int64_t;","using Stamp=")
       +block("constexpr Ns ms=","constexpr auto xml=")
       +block("inline Ns now()", "inline bool online(")
       +block("template<typename T> bool finite", '#include "vio_startup.hpp"')
       +'#include "robot.hpp"\n'+block('#include "gains.hpp"','inline Low encode(')
       +'}\n').replace('#include "statecrc.inc"',"")
    require(not any(x in s for x in ("dds::","rt/lowcmd","<unitree","class Bus")), "unexpected probe transport")
    (out/"feedback.hpp").write_text(s)
    (out/"exposure_pair.hpp").write_text("#pragma once\n")


def targets(out, cfg):
    source=out/"sources"
    adapter=source/ADAPTER.relative_to(ROOT)
    for line in (ROOT/"SHA256SUMS").read_text().splitlines():
        f=ROOT/line[66:]
        if ADAPTER not in f.parents or f.suffix not in {".inc",".cpp",".hpp"}:
            continue
        require(f.resolve()==f,"unexpected source path")
        dst=source/f.relative_to(ROOT)
        dst.parent.mkdir(parents=True,exist_ok=True)
        body=f.read_text().replace("g1demo0",cfg["nic"] or "unbound0")
        body=body.replace("192.0.2.10",cfg["robot_ipv4"] or "192.0.2.10")
        dst.write_text(body)
    site=adapter/"stationary/ready3"
    rt=adapter/"runtime3"
    r1=adapter/"r1"
    field=adapter/"g0001_field"
    fixture=out/"cpu"
    fixture.mkdir()
    cpu_header(fixture)
    def define(key,value):
        value=str(value)
        require(not any(c in value for c in ('"', '\\', '\n', '\r', ',')), "unsupported path")
        return '-D'+key+'="'+value+'"'
    common=["g++","-std=c++20","-O2","-ffp-contract=off","-fno-strict-aliasing","-pthread",
            "-Wall","-Wextra","-Werror=return-type","-ffunction-sections","-fdata-sections",
            "-Wl,--gc-sections","-Wl,--as-needed"]
    include=[r1,rt,field/"host",site,INC/"protomotions",INC/"mujoco-sdk"]
    base=[f"-I{x}" for x in include]+[define("FIELD_MODEL",MODEL/"robot.xml")]
    # No shared site locks, authority or actuator process is created by this installer.
    private=STORE/"uncommissioned"
    hw=base+["-I"+str(INC/"unitree-sdk"),"-I"+str(INC/"cyclone"),
             "-isystem",str(INC/"cyclone/ddscxx"),
             define("OPERATOR_LOCK",private/"operator.lock"),define("GPU_LOCK",private/"gpu.lock"),
             define("GPU_ID",cfg["gpu_uuid"] or "unbound"),define("STORE",private),
             define("FK_PLAN",MODEL/"fk.fp32.plan"),define("ROBOT_PLAN",MODEL/"robot37.fp32.plan")]
    cpu=["-I"+str(fixture)]+base
    libs=["-L"+str(LIB),"-Wl,-rpath,"+str(LIB)]
    mujoco=["-l:libmujoco.so.3.3.6"]
    sdk=[str(LIB/"libunitree_sdk2.a"),"-lddscxx","-lddsc"]
    deploy=[str(LIB/"libprotomotions_deployment.a")]
    engine=[str(LIB/"engine37.o"),str(LIB/"libprotomotions_metatron_v1_engine.a"),
            *deploy,"-l:libnvinfer.so.10","-l:libcudart.so.12"]
    jobs=[
        ("input-probe",r1/"tests/input_probe.cpp",cpu,deploy+mujoco),
        ("native-limits",r1/"tests/native_limits.cpp",cpu,[]),
        ("entry-logic",r1/"tests/entry_logic.cpp",cpu,mujoco),
        ("packet",r1/"tests/packet.cpp",cpu,deploy),
        ("model_only",r1/"tests/model_only.cpp",["-I"+str(fixture)]+hw,engine+mujoco),
        ("r1-owner",r1/"station.cpp",hw+["-DRSI3_INIT"],engine+sdk+mujoco),
        # Legacy runtime3 hosts are dependencies of the sealed toolkit. Compile
        # in this installation for ABI verification only. They are never run.
        ("runtime-listen",rt/"station.cpp",hw+["-DNO_TX"],engine+sdk+mujoco),
        ("runtime-owner",rt/"station.cpp",hw,engine+sdk+mujoco),
        ("onecode-owner",rt/"station.cpp",hw+["-DRSI3_INIT"],engine+sdk+mujoco),
        ("listen",field/"host/owner.cpp",hw+["-DNO_TX"],sdk+mujoco),
        ("feedback-reader",rt/"feedback_reader.cpp",hw,sdk),
        ("shutter",rt/"shutter.cpp",hw,sdk+mujoco),
        ("activity",field/"activity.cpp",hw,sdk),
        ("mode",field/"mode.cpp",hw,sdk),
        ("signals",field/"signals.cpp",hw,["-lddsc"]),
        ("switch_once",field/"switch_once.cpp",hw,sdk),
        ("inspect",site/"inspect.cpp",hw,sdk),
        ("states",site.parent/"states.cpp",hw,sdk),
        ("traffic",site/"traffic.cpp",hw,sdk)]
    for name,src,flags,links in jobs:
        yield name,common+flags+[str(src)]+libs+links+["-o",str(out/name)]


def links(path):
    env=clean_env()
    output=sp.check_output(["ldd",str(path)],env=env,text=True)
    require("not found" not in output,"unresolved library: "+path.name)
    names={}
    for line in output.splitlines():
        parts=line.split()
        if len(parts)>=3 and parts[1]=="=>" and parts[0].startswith(("libddsc","libmujoco","libnvinfer","libcudart")):
            dest=Path(parts[2]).resolve()
            require(dest.parent==LIB, "external dependency: "+str(dest))
            names[parts[0]]=dest.name
    symbols=sp.check_output(["nm","-D",str(path)],env=env,text=True)
    if path.name in ("r1-owner","runtime-owner","onecode-owner"):
        require({"libddsc.so.0","libddscxx.so.0","libmujoco.so.3.3.6","libnvinfer.so.10",
                 "libcudart.so.12"}<=names.keys(),"owner ABI incomplete")
        require("MotionSwitcher" not in symbols and re.search("dds_write|DataWriter",symbols),"owner identity")
    if path.name in CPU:
        require(not any(k.startswith(("libddsc","libnvinfer","libcudart")) for k in names)
                and not re.search("dds_|create_writer|socket@|connect@|sendto@",symbols),"unexpected test transport")
    if path.name=="model_only":
        require(not any(k.startswith("libddsc") for k in names) and "dds_" not in symbols,
                "unexpected DDS linkage in model-only build")
    if path.name in ("feedback-reader","shutter","activity","listen","runtime-listen","states","traffic"):
        require(not re.search("dds_(write|create_writer|create_publisher)|DataWriter",symbols),
                "unexpected command publisher: "+path.name)
    return names


def verify_build():
    require(BUILD.resolve()==BUILD and (BUILD/"local.json").is_file(),"run ./deploy.sh --build first")
    meta=read(BUILD/"local.json")
    require(meta["config"]==sha(CONFIG) and meta["source"]==sha(ROOT/"SHA256SUMS") and
            meta["root"]==str(ROOT) and
            meta["assets"]==sha(ASSETS/"import.json") and set(meta["targets"])==set(TARGETS),
            "site configuration, release or assets changed: rebuild")
    for name,entry in meta["targets"].items():
        path=BUILD/name
        require(path.resolve()==path and sha(path)==entry["sha256"] and os.access(path,os.X_OK),
                "changed or missing executable: "+name)
        require(links(path)==entry["links"],"link drift: "+name)
    return len(meta["targets"])


def build():
    cfg=config()
    check_assets()
    if BUILD.exists():
        print("Reverified",verify_build(),"existing targets")
        return
    require(all(shutil.which(c) for c in ("g++","nm","ldd")), "missing g++, nm or ldd")
    with tempfile.TemporaryDirectory(dir=STORE,prefix="build-") as tmp:
        out=Path(tmp)/"candidate"
        out.mkdir()
        log=STORE/"compile.log"
        data=dict(config=sha(CONFIG),source=sha(ROOT/"SHA256SUMS"),root=str(ROOT),assets=sha(ASSETS/"import.json"),
                  targets={},motion_authorized=False)
        with log.open("w") as f:
            for name,cmd in targets(out,cfg):
                print("Compiling",name,flush=True)
                status=sp.run(cmd,env=clean_env(),stdout=f,stderr=sp.STDOUT,cwd=out)
                require(status.returncode==0, "compiler failed on "+name+"; see .portable/compile.log")
                path=out/name
                data["targets"][name]=dict(sha256=sha(path),links=links(path))
        require(set(data["targets"])==set(TARGETS),"build targets incomplete")
        save(out/"local.json",data)
        out.rename(BUILD)
    print("Built and verified",verify_build(),"local targets; none launched.")
