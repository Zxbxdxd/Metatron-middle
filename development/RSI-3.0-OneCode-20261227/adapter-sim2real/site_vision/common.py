"""Installed robot layout and IPC. Task code cannot open the command channel."""
from pathlib import Path
import json
import sys
import struct
import math
import time
import os
import socket
from types import SimpleNamespace as NS

HERE=Path(__file__).resolve().parent
RT=HERE.parent/"runtime3"
PROJECT=HERE.parents[1]
ROOT=HERE.parents[3]
sys.path[:0]=[str(RT),str(HERE)]
import packages
import aligned
from policy import site,ensure,clock,np,assets,tensors
from planning import Measured,bindings,digest,dump,acceptable
from real import decode,FRAME,VIEW
from grip_lane import compile_plan
from rsi_code.contracts import clone

TASK="chair_approach_grip"
PHASES=("raise","over","lower","grip","secure")
STATIC,RAISE,WALK,GRIP,FREEZE=range(5)
COMPACT=7
SPREAD=8
SPREAD_TICKS=296  # 35 stationary + 81 endpoint-inclusive reach + 80 settle + 100 hold
HEAD=struct.Struct("<6q")
RSP=struct.Struct("<6q")
ANCHOR=5*4*4*8
LENGTH=struct.Struct("<I")
PREFIX=35

def checked_sample(raw):
    return decode(raw,exposure=True)

def pose_ok(s):
    return bool(len(s["dq"])==29 and np.isfinite(s["q"]).all() and
        np.max(abs(s["dq"]))<=.20 and 1-2*np.square(s["imu"][1:3]).sum()>math.cos(math.radians(20)) and
        np.linalg.norm(s["velocity"][:2])<.15 and np.linalg.norm(s["imu"][4:])<.4)

def inside(blob):
    return json.loads(dump(blob))

def read_one(sk,limit):
    data=sk.recv(limit+1)
    ensure(data and len(data)<=limit,"invalid_or_closed_channel")
    return data

def write(sk,data):
    ensure(sk.send(data)==len(data),"incomplete_private_packet")

def receive_bytes(sk,length):
    out=bytearray()
    while len(out)<length:
        chunk=sk.recv(min(131072,length-len(out)))
        ensure(chunk,"private_stream_closed")
        out.extend(chunk)
    return bytes(out)

def stream_send(sk,data):
    ensure(0<len(data)<=16*1024*1024,"reference_capacity")
    sk.sendall(LENGTH.pack(len(data))+data)

def stream_recv(sk):
    n,=LENGTH.unpack(receive_bytes(sk,4))
    ensure(0<n<=16*1024*1024,"reference_capacity")
    return receive_bytes(sk,n)

def platform():
    bundle=assets.resolve()
    ops=bindings()
    ensure("field_hand_mount" not in ops.cfg,"R1_process_already_bound_to_field_geometry")
    from rsi_sim2real import metatron_walk as walk
    from rsi_sim2real import minimal, direct_pose
    ensure(minimal.control_manifest()['planted']=="R1-direct-pose" and
           minimal.control_manifest()['gait']=="FK11" and walk.GRAPH==site.GRAPH and
           list(walk.AHEAD)==[3,8,15,24,35] and direct_pose.SLOTS==[16,7,13,24,32] and
           tuple(walk.SIDES)==("left","right") and walk.DT==.020,"r08_five_point_identity")
    return bundle

def signature(path):
    return site.fingerprint(Path(path))

def proof_target(s):
    return np.r_[s["q"],s["root"],s["imu"][:4],s["fingers"]].astype("<f8").tobytes()

