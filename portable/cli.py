"""Portable R1 installation and validation. No service or motor command entry."""
import argparse
import fcntl
import importlib.metadata
import json
import os
from pathlib import Path
import shutil
import sys
import sysconfig
import tempfile

sys.path.insert(0,str(Path(__file__).resolve().parent))
from paths import ROOT, PROFILE, STORE, ASSETS, BUILD, CONFIG, sha, read, save, require, verify_public, configure, config
from assets import import_assets, import_task, check_assets
import native
import runtime


def installed_modules(install=False):
    """Only install into this project's venv. Refuse to merge another distribution."""
    require(Path(sys.prefix)==STORE/"env", "not in private environment")
    dest=Path(sysconfig.get_path("purelib"))/"rsi_sim2real"
    require(dest.resolve()==dest and dest.is_relative_to(STORE/"env"), "unsafe module directory")
    origin=ROOT/"portable/rsi_sim2real"
    expected={p.name:sha(p) for p in origin.glob("*.py")}
    if not dest.exists():
        require(install,"missing isolated rsi_sim2real module")
        with tempfile.TemporaryDirectory(dir=STORE) as temp:
            staging=Path(temp)/"rsi_sim2real"
            staging.mkdir()
            for name in expected:
                shutil.copyfile(origin/name,staging/name)
            staging.rename(dest)
    require({p.name:sha(p) for p in dest.glob("*.py")}==expected, "installed R1 module drift")
    return sorted(expected)


def environment(install=False,field=False):
    require(Path(sys.prefix)==STORE/"env" and sys.version_info[:2]==(3,10), "wrong isolated environment")
    versions={}
    files=["requirements-offline-py310.txt","requirements-standalone.txt"]
    if field:
        files.append("requirements-field.txt")
    for req in files:
        for row in (ROOT/req).read_text().splitlines():
            if "==" not in row or row.startswith("#"):
                continue
            name,expected=row.split("==")
            actual=importlib.metadata.version(name)
            require(actual==expected, "dependency mismatch: "+name)
            versions[name]=actual
    import numpy, scipy, mujoco, PIL, jsonschema
    import rsi_sim2real.direct_pose, rsi_sim2real.metatron_walk, rsi_sim2real.minimal
    return {"field":field,"python":sys.version.split()[0],"versions":versions,"source":sha(ROOT/"SHA256SUMS"),
            "rsi_sim2real":installed_modules(install)}


def install_scene(path):
    path=path.expanduser().resolve(strict=True)
    require(path.is_file() and sha(path)==runtime.SCENE, "different g0010 model")
    dest=STORE/"chair.mjb"
    if not dest.exists():
        with tempfile.TemporaryDirectory(dir=STORE) as tmp:
            scene=Path(tmp)/"chair.mjb"
            shutil.copyfile(path,scene)
            require(sha(scene)==runtime.SCENE, "model changed during copy")
            scene.rename(dest)
    require(dest.resolve()==dest and sha(dest)==runtime.SCENE,"local scene mismatch")


def main():
    parser=argparse.ArgumentParser(description=__doc__,allow_abbrev=False)
    parser.add_argument("--environment",action="store_true",help=argparse.SUPPRESS)
    parser.add_argument("--configure",action="store_true",help="Create the uncommissioned local configuration")
    parser.add_argument("--no-gpu-probe",action="store_true",help="Configure without invoking nvidia-smi")
    parser.add_argument("--nic",help="Optional physical NIC name, never activated")
    parser.add_argument("--gpu-index",type=int,help="Optional GPU inventory index, no inference")
    parser.add_argument("--import-assets",type=Path,metavar="LIBRARY")
    parser.add_argument("--package",type=Path,help="Original g0010 delivery ZIP")
    parser.add_argument("--scope",type=Path,help="Original closed scope JSON for that ZIP")
    parser.add_argument("--scene",type=Path,help="Matching private chair MJB")
    parser.add_argument("--build",action="store_true")
    parser.add_argument("--check",action="store_true",help="Run CPU checks and load g0010")
    parser.add_argument("--load",action="store_true",help="Load a OneCode without executing a cell")
    parser.add_argument("--onecode",default="g0010",choices=["g0010"])
    parser.add_argument("--require-full",action="store_true",help="Require the original ZIP and chair scene")
    parser.add_argument("--field",action="store_true",help="Require the full local R1 field dependency probe")
    parser.add_argument("--field-kit",type=Path,metavar="ZIP",help="Import pinned private R1 dependencies")
    args=parser.parse_args()
    if args.field and not (args.check or args.load or args.environment):
        parser.error("--field requires a check")
    if args.field_kit and (args.load or args.environment or not args.import_assets):
        parser.error("use deploy.sh --import-assets LIBRARY --field-kit ZIP")
    if not any((args.environment,args.configure,args.import_assets,args.package,args.scope,args.scene,args.build,args.check,args.load)):
        parser.error("Select a deployment step or --check")
    if args.load and any((args.import_assets,args.package,args.scope,args.scene,args.build,args.configure,args.environment)):
        parser.error("Use deploy.sh for installation; run.sh never imports or builds")
    if args.no_gpu_probe and (not args.configure or args.gpu_index is not None):
        parser.error("--no-gpu-probe requires --configure and no --gpu-index")
    if not args.configure and (args.nic or args.gpu_index is not None):
        parser.error("--nic and --gpu-index require --configure")
    if args.require_full and not(args.check or args.load):
        parser.error("--require-full requires --check or --load")
    if args.package or args.scope or args.scene:
        require(args.package and args.scope and args.scene,"provide --package, --scope and --scene together")
    require(STORE.resolve()==STORE and (STORE/"tmp").resolve()==STORE/"tmp" and
            not (STORE/"deploy.lock").is_symlink(), "unsafe working directory")
    with (STORE/"deploy.lock").open("a") as guard:
        fcntl.flock(guard,fcntl.LOCK_EX|fcntl.LOCK_NB)
        count=verify_public()
        record=STORE/"installed.json"
        require(args.environment or record.is_file(),"run ./install.sh first")
        full_env=args.field if args.environment else read(record).get("field",False)
        require(not (args.field_kit or args.field) or full_env,"need a fresh ./install.sh --field")
        env=environment(install=args.environment and not record.exists(),field=full_env)
        if args.environment and not record.exists():
            save(record,env)
        require(read(record)==env,"environment or source changed; use a fresh clone")
        if args.environment:
            print("Environment verified:",env["python"],len(env["versions"]),"packages")
            return
        if args.configure:
            if CONFIG.exists() and not args.nic and args.gpu_index is None:
                config()
                print("Reusing local configuration")
            else:
                configure(args.nic,args.gpu_index,probe_gpu=not args.no_gpu_probe)
        if args.import_assets:
            import_assets(args.import_assets)
        if args.package:
            import_task(args.package)
            runtime.install_scope(args.scope)
            install_scene(args.scene)
        if args.build:
            native.build()
        if args.field_kit:
            import field
            native.verify_build()
            field.install(args.field_kit,args.import_assets)
        if args.check or args.load:
            config()
            evidence=dict(schema=PROFILE,release_files=count,manifest=env["source"],
                          config_sha256=sha(CONFIG),hardware_contacted=False,dds_started=False,
                          robot_output=False,motion_authorized=False,station_qualified=False,
                          assets=check_assets(),compiled_targets=native.verify_build(),
                          cpu=runtime.verify_native(),task=runtime.load_task())
            if args.require_full or full_env:
                require(evidence["task"]["scope"]=="closed_simulation" and evidence["task"]["scene_loaded"],
                        "full g0010 private assets required")
            if full_env:
                import field
                evidence["field"]=field.check()
                require(evidence["field"]["version"]==evidence["task"]["version"],"cross-check failed")
            save(STORE/"last-check.json",evidence)
            print(json.dumps(evidence,indent=2))
            if full_env:
                print("PASS R1 field dependencies; g0010 CPU only; no hardware or task execution.")
                return
            print("PASS g0010",evidence["task"]["scope"],"CPU only; no physical execution.")


if __name__=="__main__":
    try:
        main()
    except (ValueError,OSError,ImportError,KeyError,RuntimeError,importlib.metadata.PackageNotFoundError) as e:
        sys.exit(f"Portable validation stopped: {e}")
