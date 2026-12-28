"""CPU-only G1 validation. No samples from a robot, no actuator process."""
import hashlib
import io
import os
import socket
import struct
import subprocess as sp
import sys
import tempfile
from pathlib import Path
from zipfile import ZipFile
from paths import ROOT, R1, RT, FIELD, ASSETS, BUILD, STORE, MT, sha, read, save, require
from native import clean_env
from assets import G0010

SCOPE = "a244a4427ee6797f670986233b60ada074141a72ed5ad8e50cb98e28d1144dbc"
VERSION = "2f39e200b7564beb62ddc85f26522f0b06cccc28960b8c5102347682e4fc4b5c"
SCENE = "f0c5b5ed571b4d532a60a613258347642b6ec75e389da7c3f846c1213059d385"
ARCHIVE = R1.parents[1]/"runs/r3-g0010-13316"
PUBLIC = ROOT/"onecodes/programs/g0010-ready-grip"


def archive_files(package):
    require(package.resolve()==package and sha(package)==G0010, "invalid delivery")
    with ZipFile(package) as z:
        return {"chair_approach_grip.py": z.read("source/chair_approach_grip.py"),
                "tools.json": z.read("tools.json"),
                "offline-audit.json": z.read("evidence/offline-audit.json")}


def install_scope(source):
    """Preserve the authenticated, closed original; never generate scope or authority."""
    source=source.expanduser().resolve(strict=True)
    require(source.is_file() and sha(source)==SCOPE, "unregistered closed simulation record")
    files=archive_files(STORE/"g0010.zip")
    files["scope-closed.json"]=source.read_bytes()
    require(ARCHIVE.resolve()==ARCHIVE, "archive path contains a link")
    if not ARCHIVE.exists():
        ARCHIVE.parent.mkdir(mode=0o700,exist_ok=True)
        with tempfile.TemporaryDirectory(dir=STORE) as tmp:
            tree=Path(tmp)/"receipt"
            tree.mkdir()
            for name,data in files.items():
                (tree/name).write_bytes(data)
            tree.rename(ARCHIVE)
    verify_scope()


def verify_scope():
    require(ARCHIVE.resolve()==ARCHIVE and ARCHIVE.is_dir(), "original --scope file required")
    for name,data in archive_files(STORE/"g0010.zip").items():
        p=ARCHIVE/name
        require(p.resolve()==p and p.read_bytes()==data,"archive disagrees with delivery: "+name)
    p=ARCHIVE/"scope-closed.json"
    require(p.resolve()==p and sha(p)==SCOPE and read(p)["experiments_paused"] is True, "closed scope mismatch")


def run_fixture(exe):
    """Only the isolated NO_TX probe, using an anonymous local socket pair."""
    import mujoco as mj
    import numpy as np
    from rsi_sim2real.minimal import static
    from rsi_sim2real.direct_pose import planted
    sys.path.insert(0,str(R1))
    from torso_target import level_torso
    require(mj.__version__=="3.3.6","MuJoCo version")
    cfg=read(ASSETS/"model/robot37.json")
    model=mj.MjModel.from_xml_path(str(ASSETS/"model/robot.xml"))
    require((model.nq,model.nv,model.nu)==(36,35,29),"G1 model layout")
    names=[model.joint(int(j)).name for j in model.actuator_trnid[:,0]]
    require(names==cfg["joint_names"],"unexpected G1 joint order")
    d=mj.MjData(model)
    q=np.arange(29)*.0001
    dq=-q
    imu=np.array([np.cos(.02),0.,np.sin(.02),0.,.01,.02,.03])
    root=np.array([.01,.02,.8])
    d.qpos[:3]=0.;d.qpos[3:7]=imu[:4];d.qpos[7:]=q
    mj.mj_kinematics(model,d)
    goal=np.tile(np.eye(4),(5,1,1))
    for j,body in enumerate(("torso_link","left_ankle_roll_link","right_ankle_roll_link",
                             "left_wrist_yaw_link","right_wrist_yaw_link")):
        i=model.body(body).id
        goal[j,:3,:3]=d.xmat[i].reshape(3,3)
        goal[j,:3,3]=root+d.xpos[i]
        if j>=3:goal[j,:3,3]+=.120*goal[j,:3,0]
    target=level_torso(goal)
    x={}
    for line in (FIELD/"host/layout.txt").read_text().splitlines():
        name,kind,*dims=line.split()
        x[name]=np.zeros(tuple(map(int,dims)),dtype=np.bool_ if kind=="b" else np.float32)
    x["scene_boxes_object_rot"][...,3]=1.
    planted(x,static(target).window(0,0.))
    rot=np.roll(d.xquat[model.body("torso_link").id],-1)
    for key,values in (("anchor_rot",rot/np.linalg.norm(rot)),("dof_pos",q),("dof_vel",dq),
                       ("root_local_ang_vel",imu[4:])):
        x["noisy_"+key][0]=values
        x["noisy_historical_"+key][0]=values
    x["noisy_anchor_pos"][0]=goal[0,:3,3]
    control=cfg["control"]
    seed=(q-np.asarray(control["pd_action_offset"],np.float32))/np.asarray(control["action_scale"],np.float32)
    x["current_action"][0]=seed
    x["noisy_historical_raw_actions"][0]=seed
    prompt=b"".join(t.tobytes() for k,t in x.items() if k.startswith("masked_mimic_"))
    require(len(prompt)==10979 and len(x)==37,"R1 prompt layout")
    sensor=struct.pack("<12q",1,1,1,*([1_000_000_000]*8),8)+np.r_[q,dq,np.zeros(29),imu,root,np.zeros(39)].astype("<f8").tobytes()
    require(len(sensor)==1184, "fixture ABI")
    host,child=socket.socketpair(socket.AF_UNIX,socket.SOCK_SEQPACKET)
    with host,child:
        host.settimeout(5)
        proc=sp.Popen([exe,str(child.fileno())],stdin=sp.PIPE,stdout=sp.PIPE,stderr=sp.PIPE,
                      pass_fds=(child.fileno(),),env=clean_env())
        child.close()
        try:
            proc.stdin.write(sensor);proc.stdin.flush()
            msg=host.recv(2048)
            require(len(msg)==1232 and struct.unpack("<6q",msg[:48])==(1,0,0,0,0,1),"probe handshake")
            host.sendall(struct.pack("<6q",1,0,0,0,0,0)+target.astype("<f8").tobytes()+bytes(96)+prompt)
            data,err=proc.communicate(timeout=10)
            require(proc.returncode==0,"CPU probe: "+err.decode(errors="replace")[:200])
        finally:
            if proc.poll() is None:
                proc.terminate();proc.wait(timeout=5)
    f=io.BytesIO(data)
    for name,expected in x.items():
        key,flag,*dims=f.readline().decode().split()
        require(key==name and tuple(map(int,dims))==expected.shape and
                int(flag)==int(expected.dtype==np.bool_), "tensor layout mismatch "+name)
        values=np.frombuffer(f.read(expected.nbytes),expected.dtype).reshape(expected.shape)
        require(np.array_equal(values,expected),"native input mismatch: "+name)
    require(f.read()==target.astype("<f8").tobytes(),"stationary cache changed")
    return dict(model_nq=model.nq,dofs=model.nu,inputs_equal=37,history_samples=8,
                fixed_reference=True,source="synthetic G1 state",gpu_inference=False)


def verify_native():
    # Query the linked ABI only. Do not create a TensorRT runtime, CUDA
    # context or an inference engine on a workstation shared with a live run.
    import ctypes
    version=ctypes.CDLL(str(ASSETS/"lib/libnvinfer.so.10")).getInferLibVersion
    version.argtypes=[]
    version.restype=ctypes.c_int32
    trt=version()
    require(trt==100900,"expected TensorRT 10.9")
    with tempfile.TemporaryDirectory(dir=STORE) as tmp:
        for name in ("native-limits","entry-logic"):
            p=sp.run([BUILD/name,tmp],env=clean_env(),capture_output=True,text=True,timeout=35,cwd=tmp)
            require(p.returncode==0 and "PASS" in p.stdout, "fixture failed: "+name)
    return dict(run_fixture(BUILD/"input-probe"),tensorrt_version=trt)


def load_task():
    import mujoco as mj
    import numpy as np
    sys.path[:0]=[str(R1),str(RT)]
    import binding
    import packages
    import field_view
    from jsonschema import Draft202012Validator
    package=STORE/"g0010.zip"
    if package.exists() or package.is_symlink():
        verify_scope()
        info,program,tools=binding.load(package)
        require(info["r1_intake"]=="closed_simulation" and info["bound_simulation_run"]==ARCHIVE.name,
                "original delivery not validated by R1")
        level="closed_simulation"
    else:
        require(not (STORE/"chair.mjb").exists() and not ARCHIVE.exists(),
                "partial g0010 deployment, reimport the three original files")
        # A catalog entry is never a sealed field package. Validate the original
        # task and tool schema for development use, without forging a manifest.
        info,program,tools=packages.decode_package(PUBLIC)
        level="catalog_only"
    profile=read(R1/"profile.json")
    doc=program.document
    require(doc==read(PUBLIC/"onecode.json") and program.version==VERSION and
            tools==read(PUBLIC/"tools.json") and info["tool_contract"]==binding.API and
            doc["view_ready"]==profile["view_ready"] and doc["feedback_policy"]==profile["feedback_policy"]
            and info["motion_authorized"] is False and info["dispatchable"] is False,
            "different program or permission")
    cells=[c for stage in doc["stages"] for c in stage["cells"]]
    compiled=[compile(c["code"],c["id"],"exec",dont_inherit=True) for c in cells]
    schemas={name:Draft202012Validator(v["parameters"]) for name,v in tools.items()}
    require(len(compiled)==2 and len(schemas)==4 and schemas["observe"].is_valid({"mode":"capture"}),
            "g0010 cell or initial tool mismatch")
    _,profiles=binding.normalize(cells[-1]["code"])
    paths=[field_view.local_view_rows(np.eye(4),row) for row in profiles]
    scene=STORE/"chair.mjb"
    result=dict(id="g0010",version=program.version,scope=level,tools=sorted(schemas),cells=len(cells),
                tool_contract=info["tool_contract"],reference="R1-level-measured/1",
                profile_count=len(paths),graph=read(ROOT/MT/"robot37.json")["graph_sha256"],
                scene_loaded=False,robot_output=False,motion_authorized=False,task_executed=False)
    if level=="closed_simulation":
        require(scene.is_file() and scene.resolve()==scene and sha(scene)==SCENE==program.dependencies["model_sha256"],
                "original --scene not available")
        model=mj.MjModel.from_binary_path(str(scene))
        require(model.body("robot_1/torso_link").id>0,"missing G1 torso in task scene")
        for side in ("left","right"):
            require(model.body(f"robot_1/revo2_{side}/{side}_hand_base_link").id>0,"missing hand")
        with ZipFile(package) as z:
            chair=z.read("resources/vision/chair.obj")
            require(hashlib.sha256(chair).hexdigest()==profile["chair"],"chair geometry mismatch")
            vertices=sum(row.startswith(b"v ") for row in chair.splitlines())
            require(vertices>0, "empty chair mesh")
        result.update(scene_loaded=True,scene_sha256=SCENE,chair_vertices=vertices,scene_bodies=model.nbody,
                      package_sha256=G0010,closed_run=ARCHIVE.name)
    return result
