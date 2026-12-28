"""One-shot non-actuating readiness check in a fresh interpreter, under portable.field."""
import json
from pathlib import Path
import sys

sys.path.insert(0,str(Path(__file__).resolve().parent))
from paths import STORE, require, sha
from field import TREE, PROJECT


def offline(event,args):
    if event.startswith(("socket.","subprocess.","os.exec","os.spawn","os.posix_spawn")) or event in (
            "os.system","os.fork","os.forkpty","os.kill","pty.spawn"):
        raise PermissionError("No process or network in R1 field probe: "+event)
    if event=="open" and isinstance(args[0],str) and args[0].startswith(
            ("/dev/nvidia","/dev/video","/dev/ttyUSB","/dev/ttyACM","/dev/dri/")):
        raise PermissionError("Device access in R1 field probe")


def probe():
    sys.addaudithook(offline)
    adapter=TREE/PROJECT/"adapter"
    sys.path.insert(0,str(adapter/"r1"))
    # Import the production entry but never parse action flags or invoke main.
    import entry, binding, field_mount, common, planning, reference, delivery, port
    import numpy as np
    from jsonschema import Draft202012Validator
    from rpent.code_arm.runtime import CellRuntime
    from rpent.code_arm.ledger import Ledger
    from rpent.code_arm.feedback import build_feedback
    require(common.ROOT==TREE and callable(CellRuntime) and callable(Ledger) and
            callable(build_feedback),"wrong runtime root")
    info,program,api=entry.load(STORE/"g0010.zip")
    require(info["motion_authorized"] is False and not info["dispatchable"],"scope")
    for spec in api.values():
        Draft202012Validator.check_schema(spec["parameters"])
    require(set(api)=={"observe","change_stance","preview_bimanual","move_bimanual"} and
            issubclass(port.Port,port.FieldPort),"unexpected tool interface")
    # The parent has validated all six source/build maps. The live site entry
    # retains its own original host and toolkit verifier.
    g0001,changes=delivery.verify()
    require(not changes and g0001["calibration_qualified"] is False,"g0001 snapshot mismatch")
    bundle=binding.verify_platform()
    runtime,model,layout,cfg,project,quaternion=bundle
    release=runtime.verify_release()
    ops=planning.bindings()
    # Assemble the exact vision payload locally, including both provenance records.
    # No service/status/session command or camera operation is called.
    import resident_vision, reboot_recovery, resident_feedback, single_frame, grip_lane
    from rsi_vision import insight9
    from rsi_sim2real.alignment import register, wrist_surfaces
    from rsi_sim2real.compact_approach import visible_points, sensed_path
    camera=insight9.checked(insight9.camera_config())
    require(camera["profile_sha256"]==g0001["camera_profile"] and
            camera["calibration_qualified"] is False,"camera identity")
    require(reboot_recovery.camera_service_only(),"camera maintenance source")
    vision_version,_,_,vision_files=resident_vision.bundle()
    require({"sam3.json","wapr.json","native.py","a4_resident.py"}<=vision_files.keys(),"vision payload")
    import rsi_cola.motion as motion
    actual=Path(motion.__file__)
    require(actual==planning.EXTRA/"rsi_cola/motion.py" and ops.region,"incorrect R08 overlay")
    mount=field_mount.installed()
    ops.scene.audit_model(model)
    hand=ops.AgentHand(planning.DEPLOY/"hands",Path.cwd()/"preview")
    hands={side:len(rec["active"]) for side,rec in hand.describe()["joints"].items()}
    require(hands=={"left":6,"right":6},"invalid finger models")
    require(ops.visual_fit.mesh("chair").shape==(3340,3),"bad chair CAD")
    # Deliberately synthetic. No camera data, no fake observation or physical result.
    s=dict(q=np.zeros(29),dq=np.zeros(29),root=np.array([0.,0.,.8]),imu=np.array([1.,0.,0.,0.,0.,0.,0.]),
           velocity=np.zeros(3),seq=1,mapped=1_000_000_000,fingers=np.zeros(12),rates=np.zeros(12))
    measured=planning.Measured(bundle,s)
    coordinator=measured.prepare()
    require(coordinator is not None and len(measured.records()["palms"])==2,"planning not bound")
    from rsi_sim2real.metatron_walk import Reference
    lane=reference.FieldLane(bundle)
    require(lane.prompt.torch.version.cuda is None,"expected CPU-only FK11 packer")
    neutral=Reference(np.zeros((2,5,3)),np.tile(np.eye(3),(2,5,1,1)),np.zeros(2),1,(),1)
    gait=lane.prompt.packet(neutral.window(0,0.))
    stationary=lane.prompt.packet(lane.static(np.tile(np.eye(4),(5,1,1))).window(0,0.))
    require(len(gait)==len(stationary)==reference.PROMPT_BYTES and gait!=stationary and
            lane.live is lane.pending is None and lane.last_ack==0,"reference preparation")
    for name,module in tuple(sys.modules.items()):
        if name.split(".")[0] in {"rpent","protomotions","rsi_code","rsi_sim2real","rsi_agent_hand",
            "rsi_cola","rsi_vision","rsi_revo2","rsi_chair_mobile","rsi_chair_push"}:
            path=getattr(module,"__file__",None)
            if path:require(Path(path).resolve().is_relative_to(TREE),"foreign module "+name)
    return dict(offline_only=True,scope=info["r1_intake"],version=program.version,tools=sorted(api),
                g0001_release=common.assets.RELEASE,g0001_binding=common.assets.BINDING,
                grip_files=len(planning.read(planning.DEPLOY/"inventory.json")),
                r08_files=len(planning.read(planning.EXTRA/"inventory.json")),
                motion_sha256=sha(actual),graph=release["unified_pipeline.onnx"],scene_bodies=model.nbody,
                vision_payload=vision_version,vision_files=len(vision_files),
                calibration_qualified=False,registered_region=ops.region["name"],hand_channels=hands,wrist_profile=mount["id"],
                coordinated_planner=type(coordinator).__name__,rpent="loaded",reference_bytes={"R1":len(stationary),"FK11":len(gait)},
                encoder=reference.START_PROFILE,reference_commits=0,device_access=False,vision_inference=False,
                host_launched=False,task_executed=False,physical_acceptance=None)


if __name__=="__main__":
    print(json.dumps(probe(),allow_nan=False))
