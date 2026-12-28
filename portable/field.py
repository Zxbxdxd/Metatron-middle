"""Build a sealed offline copy of the R1 Python layout. No site binary is installed here."""
import hashlib
import json
import os
from pathlib import Path
import stat
import subprocess
import sys
import tempfile
import zipfile

from paths import ROOT, STORE, ASSETS, BUILD, R1, RT, FIELD, ADAPTER, MT, read, require, sha, relative
from runtime import ARCHIVE, SCENE, verify_scope
from native import clean_env

TREE=STORE/"field"
PROJECT=R1.parents[1].relative_to(ROOT)
KIT=ROOT/"configs/field-kit.sha256"
CODE=Path("portable/field-code")
CHAIR=Path("data/validation/agent-hand-20261215/dev/b64/worker/runtimes/chair_alone/model.mjb")
CHAIR_FILE=Path("data/validation/microwave-side-hinge-20261209/production/models/"
                "d103cbce550a94057f8c2de9f74d54e6f2a7762e5f30ce7a8bda7f99a8dc6753/model.mjb")
GRAPH_ALIAS=MT/"one-code-v3/assets/unified_pipeline.onnx"
GRAPH=MT/"generic/unified_pipeline.onnx"
MODELS=(GRAPH,MT/"generic/unified_pipeline.yaml",MT/"fk.onnx",MT/"fk.yaml")
SEALS=(R1/"runtime.sha256",RT/"runtime.sha256",RT/"toolkit.sha256",FIELD/"host/toolkit.sha256",
       ADAPTER/"stationary/ready3/SOURCE.sha256",ADAPTER/"stationary/ready3/bin/targets.sha256")


def pins(path):
    result={}
    for line in path.read_text().splitlines():
        digest,name=line.split("  ",1)
        p=Path(name)
        require(not p.is_absolute() and ".." not in p.parts and str(p)==name and p.parts and p not in result
                and len(digest)==64 and all(x in "0123456789abcdef" for x in digest),"invalid manifest: "+path.name)
        result[p]=digest
    require(result,"empty manifest")
    return result


def regular(path,digest):
    require(path.resolve()==path and path.is_file() and sha(path)==digest,"missing or changed: "+str(path))


def unpack(kit,tree,expected):
    # ZIP paths never select a destination. The public allowlist does.
    with zipfile.ZipFile(kit) as z:
        require(len(z.infolist())==len(expected) and set(z.namelist())==set(map(str,expected)),
                "private field kit membership mismatch")
        require(sum(x.file_size for x in z.infolist())<64*1024**2,"field kit too large")
        for name,digest in expected.items():
            info=z.getinfo(str(name))
            require(stat.S_ISREG(info.external_attr>>16) and not info.flag_bits&1,"invalid kit member")
            data=z.read(info)
            require(hashlib.sha256(data).hexdigest()==digest,"field kit mismatch: "+str(name))
            put(tree/name,data)


def put(path,data):
    path.parent.mkdir(mode=0o700,parents=True,exist_ok=True)
    with path.open("xb") as f:
        f.write(data)


def layout():
    """Only tracked modules, immutable kit members and previously sealed task inputs."""
    verify_scope()
    private=pins(KIT)
    files={}
    for p,digest in pins(ROOT/"SHA256SUMS").items():
        if p.is_relative_to(CODE):
            dst=p.relative_to(CODE)
        elif p.parts[0] in ("development","hardware","src") or p.parent==MT:
            dst=p
        else:
            continue
        if dst not in private:
            require(dst not in files,"duplicate field module")
            files[dst]=(ROOT/p,digest)
    for p in ("scope-closed.json","offline-audit.json","tools.json","chair_approach_grip.py"):
        source=ARCHIVE/p
        files[source.relative_to(ROOT)]=(source,sha(source))
    # Import-time resident reader identity needs its original relative path.
    # Stage non-executable bytes under the mirror. Native ABI and executable
    # permissions are checked separately in .portable/build.
    build=read(BUILD/"local.json")["targets"]
    for name,target in host_map().items():
        files[name]=(BUILD/target,build[target]["sha256"])
    files[CHAIR_FILE]=(STORE/"chair.mjb",SCENE)
    return files,private


def host_map():
    a=ADAPTER.relative_to(ROOT)
    dest={}
    def binary(prefix,*names):
        for pair in names:
            src,_,target=pair.partition("=")
            dest[a/prefix/src]=target or Path(src).name
    binary("r1","r1-owner","tests/model_only","tests/packet")
    binary("runtime3","onecode-owner","owner=runtime-owner","listen=runtime-listen","shutter","feedback-reader")
    binary("g0001_field","host/listen=listen")
    binary("g0001_field/bin","activity","mode","signals","switch_once")
    binary("stationary/ready3/bin","states","traffic","inspect")
    return dest


def seal_map():
    """Reconcile each historical entry with a source, private asset or local native build."""
    dest=host_map()
    build=read(BUILD/"local.json")["targets"]
    current=pins(ROOT/"SHA256SUMS")
    result={}
    for seal in SEALS:
        entries=pins(seal)
        counts={}
        for name,original in entries.items():
            if name in dest:
                target=dest[name]
                regular(BUILD/target,build[target]["sha256"])
                kind="local_build"
            elif name in current:
                # Both the historical manifest and sanitized release bytes are
                # pinned by SHA256SUMS. Do not rewrite the original site's pins.
                regular(TREE/name,current[name])
                kind="original" if current[name]==original else "portable_source"
            elif name.suffix==".stl" and name.parent.name=="G1":
                regular(ASSETS/"model/meshes"/name.name,original)
                kind="mesh"
            elif "protomotions" in name.parts and "include" in name.parts:
                part=name.parts[name.parts.index("include")+1:]
                regular(ASSETS/"include/protomotions"/Path(*part),original)
                kind="header"
            elif name==MT/"robot.xml":
                from assets import XML_PIN
                regular(ASSETS/"model/robot.xml",XML_PIN)
                kind="relocated_xml"
            elif name.suffix==".plan":
                regular(ASSETS/"model"/name.name,original)
                kind="engine"
            elif name.suffix in (".a",".o") or ".so" in name.suffixes:
                from assets import specs
                key="lib/"+name.name
                allowed=specs()[key][0]
                require(original in allowed and sha(ASSETS/key) in allowed,"unregistered ABI "+key)
                kind="library"
            else:
                regular(TREE/name,original)
                kind="original"
            counts[kind]=counts.get(kind,0)+1
        result[relative(seal)]={"entries":len(entries),"sha256":sha(seal),"verified_by":counts}
    return result


def verify_tree(tree=TREE):
    files,private=layout()
    require(tree.is_dir() and tree.resolve()==tree,"field kit missing; import --field-kit first")
    expected={n:v for n,(_,v) in files.items()}
    expected.update(private)
    expected.update({n:pins(SEALS[0])[n] for n in MODELS})
    aliases={CHAIR:CHAIR_FILE,GRAPH_ALIAS:GRAPH}
    actual=set()
    for p in tree.rglob("*"):
        name=p.relative_to(tree)
        if p.is_symlink():
            require(name in aliases and p.resolve(strict=True)==tree/aliases[name],"invalid alias "+str(name))
        elif not p.is_dir():
            require(name in expected,"unexpected field file: "+str(name))
            regular(p,expected[name])
        else:
            continue
        actual.add(name)
    missing=(set(expected)|set(aliases))-actual
    require(not missing,"missing field files: "+str(sorted(map(str,missing))[:4]))
    return {"files":len(expected),"private_files":len(private),"kit_manifest":sha(KIT),
            "aliases":len(aliases),"model_sidecars":len(MODELS)}


def install(kit,library):
    kit=kit.expanduser().resolve(strict=True)
    require(kit.is_file(),"--field-kit expects a ZIP")
    source=library.expanduser().resolve(strict=True)
    files,private=layout()
    with tempfile.TemporaryDirectory(dir=STORE,prefix="install-field-") as tmp:
        root=Path(tmp)/"layout"
        unpack(kit,root,private)
        if TREE.exists() or TREE.is_symlink():
            verify_tree()
            print("Reverified installed R1 field dependencies.")
            return
        for name,(path,digest) in files.items():
            regular(path,digest)
            if name==CHAIR_FILE:
                (root/name).parent.mkdir(parents=True,exist_ok=True)
                # Link only within this checkout, never to the original library.
                os.link(path,root/name)
            else:
                put(root/name,path.read_bytes())
        from assets import locate
        import shutil
        for name in MODELS:
            path=locate(source,(name,), (pins(SEALS[0])[name],))
            (root/name).parent.mkdir(parents=True,exist_ok=True)
            shutil.copyfile(path,root/name)
        for alias,real in ((CHAIR,CHAIR_FILE),(GRAPH_ALIAS,GRAPH)):
            (root/alias).parent.mkdir(parents=True,exist_ok=True)
            (root/alias).symlink_to(os.path.relpath(root/real,(root/alias).parent))
        evidence=verify_tree(root)
        root.rename(TREE)
        print("Installed R1 field dependencies:",evidence)


def nested_seals():
    results={}
    for name in ("DELIVERY.sha256","chair_approach_grip/SOURCE.sha256"):
        manifest=TREE/PROJECT/"adapter"/name
        table=pins(manifest)
        for key,pin in table.items():
            regular(manifest.parent/key,pin)
        results[name]=len(table)
    return results


def check():
    installed=verify_tree()
    installed["seals"]=seal_map()
    installed["nested_seals"]=nested_seals()
    # A fresh interpreter prevents the seven catalog modules in the parent
    # from satisfying imports intended for the exact R08 scene overlay.
    with tempfile.TemporaryDirectory(dir=STORE) as tmp:
        env=clean_env()
        env={k:env[k] for k in ("PATH","LC_ALL","OMP_NUM_THREADS","OPENBLAS_NUM_THREADS","CUDA_VISIBLE_DEVICES")}
        env.update(HOME=tmp,TMPDIR=tmp,XDG_CACHE_HOME=tmp,MUJOCO_GL="disable",USE_GPU="0",MKL_NUM_THREADS="1")
        proc=subprocess.run([sys.executable,"-IB",ROOT/"portable/field_probe.py"],cwd=tmp,
                            env=env,capture_output=True,text=True,timeout=120)
        require(proc.returncode==0,"field probe failed: "+proc.stderr[-1800:])
        report=json.loads(proc.stdout)
        require(report["offline_only"] and report["scope"]=="closed_simulation","invalid field check")
    return {**installed,**report}
