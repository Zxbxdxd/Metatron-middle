"""Test fixtures only. Their inputs cannot enter the field CLI or an actuator."""
import io
import struct
import json
from copy import deepcopy
from unittest.mock import patch
from pathlib import Path
import sys
import time

HERE=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(HERE/"host"))
from planning import (assets,bindings,digest,read,Measured,np,rad_to_revo,SIDES,
                      revo_to_rad,dump,site)
import taskport
import grip_lane
import real
from slot_audit import CASE,read_closed
from preflight import PROGRAM

def lens_input():
    import io,struct
    from PIL import Image
    from rsi_vision import insight9
    from scipy.spatial.transform import Rotation
    from capture import RGB,DEPTH,LEFT
    from one_frame import COLOR_K,DEPTH_K,RGB as I,DEPTH as D,TF
    a,b=insight9.lens(upright=False),insight9.lens("depth",upright=False)
    def info(k,s):
        return dict(frame=s,width=k["width"],height=k["height"],p=np.c_[k["K"],np.zeros(3)].ravel().tolist(),
                    r=np.eye(3).ravel().tolist())
    ab=np.linalg.inv(b["body_T_camera"])@a["body_T_camera"]
    meta=dict(domain=3,rgb_ns=12000000,depth_ns=13500000,wall_ns=30000000,mono_ns=28000000,opened_ns=11000000,
        count=dict(rgb=1,depth=1),publishers={k:["a0"*16] for k in (COLOR_K,DEPTH_K,I,D,TF)},
        info={COLOR_K:info(a,RGB),DEPTH_K:info(b,LEFT)},tf={
        DEPTH:[LEFT,[0,0,0],[0,0,0,1]],RGB:[LEFT,ab[:3,3].tolist(),Rotation.from_matrix(ab[:3,:3]).as_quat().tolist()]})
    buf=io.BytesIO()
    Image.new("RGB",(1088,1920),color=(11,33,66)).save(buf,format="JPEG")
    z=np.full((640,544),1200,dtype="<u2")
    z[100:130,40:70]=65535
    z[250:270,190:220]=0
    return meta,buf.getvalue(),z.tobytes()


def pack(meta,color,depth):
    encoded=dump(meta)
    return struct.pack(">4sIII",b"G3V1",len(encoded),len(color),len(depth))+encoded+color+depth


def input_case():
    read_closed()
    data=(CASE/"cold.bin").read_bytes()[16:1200]
    # The receipt has its own monotonic epoch. No retimestamping as fresh data.
    with patch.object(real,"clock",return_value=struct.unpack_from("<q",data,48)[0]):
        sample=real.decode(data)
    return sample


def robot_case(bundle):
    from scipy.spatial.transform import Rotation
    j=assets.RUN/"job"/"receipt"
    # This is a geometry check on two public records. The FK readback is
    # after the image. No claim of physical synchronisation or task timing.
    ref=read(j/"tools.json")[2]["output"]["observation"]
    a=ref["robot"]
    m=np.array(a["base_T"])
    s=input_case()
    robot=Measured(bundle,s)
    def fingers(k):
        return np.concatenate([rad_to_revo(robot.hands[side].profile,a["hands"][side][k]) for side in SIDES])
    s.update(q=np.array(a["q_rad"]),dq=np.array(a["dq_rad_s"]),root=m[:3,3],
        imu=np.r_[np.roll(Rotation.from_matrix(m[:3,:3]).as_quat(),1),[0,0,0]],velocity=np.zeros(3),
        mapped=round(a["time_s"]*1e9),ns=round(a["time_s"]*1e9),fingers=fingers("encoder_rad"),
        rates=np.zeros(12))
    measured=Measured(bundle,s,commands=fingers("command_rad"))
    err=max(float(np.max(abs(measured.sense()["hands"][side]["fk"]-np.array(a["hands"][side]["fk"]))))
            for side in SIDES)
    folder=j/"frames"/"view_01"
    # Verify all received files against the original closure used by g0001.
    closure=read(j/"closed.json")["files"]
    for file in ("tools.json","frames/view_01/camera.json","frames/view_01/depth.npz",
                 "frames/view_01/rgb.png","frames/view_01/masks.npz","frames/view_01/sam3.json",
                 "frames/view_01/wapr.json"):
        if site.fingerprint(j/file)!=closure[file]:
            raise ValueError("changed_fixture_"+file)
    view=measured.register(folder)["vision"]
    return measured,view,s,dict(fk_max_abs_error=err,image_s=read(folder/"camera.json")["time_s"],
               public_feedback_s=a["time_s"],synchronised=False,field=False,frame_id=view["frame_id"])


def permit(plan,public,*,expiry=None):
    ticket=dict(program=PROGRAM,session="unit-test-only",lease="no-device",epoch=0,
       frame=public["observation_id"],path=digest(plan),assessment=digest(public["assessment"]),
       registration="test",origin="test",expires_ns=time.monotonic_ns()+5_000_000_000 if expiry is None else expiry)
    return dict(**ticket,tool="move_bimanual",arguments={"plan_id":digest(ticket)})


def synthetic_receipt(batch,*,count=8,fault=0,hands=None):
    seq,phase=struct.unpack_from("<2q",batch)
    wire=np.frombuffer(batch,"<f8",count=696,offset=48).astype("<f4")
    wire[count*87:]=0.
    if hands is None:
        hands=3 if phase else 0
    return struct.pack("<4q",seq,count,hands,fault)+wire.tobytes()


def provision(plan,public):
    request=permit(plan,public)
    c=grip_lane.Cursor(request,plan,public,"no-device")
    c.activate(digest(request),supported=True,settled=True,unchanged=True)
    return c


class Bench:
    """In-memory service. Use only with a private test directory."""
    lease="test-only"
    motion=True
    def __init__(self,robot,view,public,path):
        self.state=taskport.packet(robot,deepcopy(view),support=True)
        self.state["vision"]["field_extrinsics_qualified"]=True
        self.public=deepcopy(public)
        self.plan=deepcopy(path)
        self.captures=self.executions=self.confirmations=0
        self.allow=True
        self.fresh=True
        self.failure=True
        self.robot=robot

    def capture(self):
        self.captures+=1
        return deepcopy(self.state)

    def preview(self,view):
        return self.public,self.plan,deepcopy(self.state)

    def confirm(self,request):
        self.confirmations+=1
        return digest(request) if self.allow else None

    def current(self,request,state):
        return self.fresh

    def execute(self,request,path):
        self.executions+=1
        if self.failure:
            raise RuntimeError("test_receipt_lost")
        item=deepcopy(self.state)
        item["time_s"]+=1.
        item["robot"].update(control_phase="grip",time_s=item["time_s"])
        item["vision"]["stale"]=True
        tracking=self.robot.ops.palm_tracking(path["paths"][-1]["goal"],item["robot"]["hands"])
        reply=dict(preview=False,segments=path["segments"],assessment=self.public["assessment"],tracking=tracking)
        return reply,item,dict(independent=False,accepted=False)

