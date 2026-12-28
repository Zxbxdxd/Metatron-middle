"""Import a verified copy from a local model library. No symlinks into live trees."""
from pathlib import Path
import hashlib
import os
import re
import shutil
import tempfile
import xml.etree.ElementTree as ET

from paths import ROOT, R1, STORE, ASSETS, MT, sha, read, save, require

XML_PIN = "7e843a3d4acf37c4bfef6b851d22648a67cbd23d5a4453666090fecb4f707083"
SDK = Path("data/unitree/src/unitree_sdk2")
PM = Path("data/local-runtime/metatron/ProtoMotions/deployment/native")
TREES = {
    "include/unitree-sdk": ("73a8388af8943aebc754f8481e410836a4b988f7fa2e29abe042b48e234e661a", SDK/"include"),
    "include/cyclone": ("3eff9ed0619784d0640f411b3683cbf315f7c1ef4784ce89bde02c1157e3e0ec", SDK/"thirdparty/include"),
    "include/protomotions": ("66b36c17d0f0e62822b7a52616606a559976b134d09311500f272adcee09ff69", PM/"include"),
    "include/mujoco-sdk": ("b2c2a2d4bf4ec863b09c8180ac1398d5909bef5d4bd20a164460b797d558b6d6",
                           Path(".ws3/gpu/mujoco/include"), Path("data/validation/rsi-compact-20261224/sim-deps/mujoco/include")),
}
EXTRA = {
    "lib/libunitree_sdk2.a": ("08402aea74150dfbfc3fbfded4ca746916a8d892b54d2bade0cbf392a3be4029", SDK/"lib/x86_64/libunitree_sdk2.a"),
    "lib/libddsc.so": ("4038630c231412f7b34a2ea60df192bbdebd0a57f22ac7f35c1b6d28323e695c", SDK/"thirdparty/lib/x86_64/libddsc.so"),
    "lib/libddscxx.so": ("d3e7c1b03123c2745839f2465041777ded090ad66d62f1372949209254f7ebe5", SDK/"thirdparty/lib/x86_64/libddscxx.so")
}
TRT_ALT = "366342e2c2da994d281237449a16c23a44cbfb5a4806d3de6a8c68d995a7c5de"
G0010 = "b81a4d8f1f500d7307aefa74c924ea72757497936e4df8a2896c52895e9ac3d6"


def tree_digest(root):
    h = hashlib.sha256()
    for f in sorted(root.rglob("*")):
        require(not f.is_symlink(), "symbolic link in SDK tree")
        if f.is_file():
            h.update((sha(f)+"  "+f.relative_to(root).as_posix()+"\n").encode())
    return h.hexdigest()


def normalized_xml(raw):
    # Never load the original XML. Rewrite only compiler.meshdir and require
    # the resulting bytes to match the reference, including every mesh name.
    data, count = re.subn(br'meshdir="[^"]+"', b'meshdir="meshes"', raw)
    require(count == 1 and hashlib.sha256(data).hexdigest() == XML_PIN, "unrecognized G1 geometry")
    return data


def specs():
    files = {key: ((pin,), (path,)) for key,(pin,path) in EXTRA.items()}
    pins = {Path(s[66:]):s[:64] for s in (R1/"runtime.sha256").read_text().splitlines()}
    for path,pin in pins.items():
        name = path.name
        if path.parent.name=="G1" and path.suffix==".stl":
            files["model/meshes/"+name] = ((pin,), (path, Path("meshes")/name, Path("model/meshes")/name))
        elif path.parent == MT and name in ("robot37.fp32.plan","fk.fp32.plan","engine37.o","robot37.json"):
            files[("lib/" if name.endswith(".o") else "model/")+name] = ((pin,), (path,Path(name)))
        elif path.parent == MT/"build" and name.endswith(".a"):
            files["lib/"+name] = ((pin,), (path,Path("build")/name))
        elif name=="libnvinfer.so.10":
            files["lib/"+name] = ((pin,TRT_ALT), (path,Path(".ws3/trt/tensorrt_libs")/name))
        elif name=="libcudart.so.12":
            files["lib/"+name] = ((pin,), (path,Path(".ws3/trt/nvidia/cuda_runtime/lib")/name))
        elif name=="libmujoco.so.3.3.6":
            files["lib/"+name] = ((pin,), (path,Path(".ws3/gpu/mujoco")/name))
    require(sum(n.endswith(".stl") for n in files)==63 and
            all("model/"+n in files for n in ("robot37.json","robot37.fp32.plan","fk.fp32.plan")),
            "incomplete pinned model manifest")
    return files


def locate(source, choices, pins, directory=False):
    for rel in choices:
        path = source/rel
        if path.resolve()!=path:
            continue
        if directory and path.is_dir() and tree_digest(path) in pins:
            return path
        if not directory and path.is_file() and sha(path) in pins:
            return path
    raise ValueError("Missing or changed dependency: "+str(choices[0]))


def check_assets(root=ASSETS):
    require(root.is_dir() and root.resolve()==root, "run ./deploy.sh --import-assets first")
    report = read(root/"import.json")
    require(report["source_manifest"]==sha(R1/"runtime.sha256"), "different source manifest")
    for dest,(pins,_) in specs().items():
        file = root/dest
        require(file.is_file() and file.resolve()==file and sha(file)==report["files"][dest]["sha256"]
                and report["files"][dest]["sha256"] in pins, "asset mismatch: "+dest)
    for dest,(pin,*_) in TREES.items():
        tree = root/dest
        require(tree.resolve()==tree and tree_digest(tree)==pin, "header mismatch: "+dest)
    for name in ("libddsc","libddscxx"):
        require((root/"lib"/(name+".so.0")).resolve()==root/"lib"/(name+".so"), "DDS SONAME changed")
    xml = root/"model/robot.xml"
    require(xml.resolve()==xml and sha(xml)==XML_PIN, "relocated model changed")
    names = {m.attrib["file"] for m in ET.parse(xml).iter("mesh") if "file" in m.attrib}
    require(names and all("model/meshes/"+n in report["files"] for n in names), "mesh missing")
    return dict(verified_assets=len(report["files"]), mesh_files=63, xml_mesh_references=len(names),
                header_sets=len(TREES), model_sha256=XML_PIN, engines="sha256_verified_only")


def import_assets(folder):
    source = folder.expanduser().resolve(strict=True)
    require(source.is_dir() and source!=ROOT and not source.is_relative_to(STORE), "invalid source tree")
    if ASSETS.exists():
        check_assets()
        require(read(ASSETS/"import.json")["source"]==str(source), "use a fresh checkout to change asset source")
        print("Verified existing asset copy")
        return
    record = dict(source=str(source),source_manifest=sha(R1/"runtime.sha256"),files={})
    with tempfile.TemporaryDirectory(dir=STORE,prefix="assets-") as scratch:
        out=Path(scratch)/"candidate"
        for dest,(pins,paths) in specs().items():
            src=locate(source, (Path(dest),*paths), pins)
            file=out/dest
            file.parent.mkdir(parents=True,exist_ok=True)
            shutil.copyfile(src,file)
            digest=sha(file)
            require(digest in pins,"source changed during import")
            record["files"][dest]=dict(source=src.relative_to(source).as_posix(),sha256=digest)
        for dest,(pin,*choices) in TREES.items():
            tree=locate(source,(Path(dest),*choices),(pin,),True)
            shutil.copytree(tree,out/dest,symlinks=True)
        for name in ("libddsc","libddscxx"):
            (out/"lib"/(name+".so.0")).symlink_to(name+".so")
        candidates=[source/p for p in (MT/"robot.xml",Path("robot.xml"),Path("model/robot.xml"))]
        xml=next((p for p in candidates if p.resolve()==p and p.is_file()),None)
        require(xml and xml.stat().st_size<2_000_000,"missing robot.xml")
        original=xml.read_bytes()
        (out/"model/robot.xml").write_bytes(normalized_xml(original))
        record["xml_before"]=hashlib.sha256(original).hexdigest()
        record["xml_after"]=XML_PIN
        save(out/"import.json",record)
        checked=check_assets(out)
        out.rename(ASSETS)
        print("Imported",checked)


def import_task(package):
    package=package.expanduser().resolve(strict=True)
    require(package.is_file() and sha(package)==G0010,"unregistered g0010 delivery")
    dest=STORE/"g0010.zip"
    if not dest.exists():
        with tempfile.TemporaryDirectory(dir=STORE) as tmp:
            copy=Path(tmp)/"g0010.zip"
            shutil.copyfile(package,copy)
            require(sha(copy)==G0010,"delivery changed in transit")
            copy.rename(dest)
    require(dest.resolve()==dest and sha(dest)==G0010,"different delivery present")
    print("Verified local g0010 delivery", G0010)
