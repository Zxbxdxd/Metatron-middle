"""Field graph binding. Only fresh, measured FK and acknowledged Metatron samples feed the policy."""
from __future__ import annotations

from collections import deque
from copy import copy, deepcopy
from contextlib import contextmanager
import fcntl
import json
import os
from pathlib import Path
import socket
import subprocess
import sys
import time

HERE = Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent))
import native_review as assets
from preflight import site, ensure, ROOT
import numpy as np

GPU = "GPU-00000000-0000-0000-0000-000000000001"
GPU_LOCK = site.LAB/"vision"/(GPU+".lock")
OUTPUTS = ["joint_pos_targets","stiffness_targets","damping_targets","actions"]
SIDES = ("left","right")
PHASES = ("stand","raise","over","lower","grip","secure")
NS = 1_000_000_000
clock = time.monotonic_ns


def tensors():
    arrays = {}
    for row in (HERE/"layout.txt").read_text().splitlines():
        name,kind,*sizes = row.split()
        ensure(name not in arrays and kind in ("f","b"),"robot37_layout")
        arrays[name] = np.zeros(tuple(map(int,sizes)), np.bool_ if kind=="b" else np.float32)
    ensure(len(arrays)==37 and arrays["current_action"].shape==(1,29),"wrong_input_count")
    arrays["scene_boxes_object_rot"][...,3] = 1.
    return arrays


def local_resource():
    result = subprocess.check_output(["/usr/bin/nvidia-smi","-i",GPU,
        "--query-gpu=uuid,name,memory.free,utilization.gpu","--format=csv,noheader,nounits"],
        text=True,timeout=15,env=site.ENV)
    uid,card,free,load = (col.strip() for col in result.strip().split(","))
    ensure(uid==GPU and card=="NVIDIA GeForce RTX 5070 Ti Laptop GPU","wrong_controller_gpu")
    ensure(int(free)>2048 and 0<=int(load)<=100,"controller_resource")
    ensure(Path("/sys/class/power_supply/ADP0/online").read_text().strip()=="1","external_power")
    return dict(device=uid,description=card,free_mib=int(free),utilization=int(load))


class Engine:
    """Private binary IPC. No ORT CPU fallback. No command channel in the graph process."""
    def __init__(self,peer,process,meta):
        self.peer,self.process,self.meta = peer,process,meta
        # The pinned layout is checked once at engine startup. No file reads
        # in an inference slot. New owners get fresh, independently seeded arrays.
        self.initial = tensors()
        for v in self.initial.values():
            v.flags.writeable=False
        self.layout = tuple((k,v.shape,v.dtype) for k,v in self.initial.items())
        self.precomputed=None
        self.used=0
        self.request_ns=self.reply_ns=0

    def get_providers(self):
        return ["TensorRT-10.9-FP32-CUDA-Graph"]

    def run(self,outputs,x):
        ensure(outputs==OUTPUTS and len(x)==37 and self.process.poll() is None,"graph_contract")
        chunks = []
        for k,shape,dtype in self.layout:
            v = x[k]
            ensure(v.shape==shape and dtype==v.dtype and v.flags.c_contiguous,"graph_input_"+k)
            chunks.append(memoryview(v).cast("B"))
        if self.precomputed is not None:
            expected,result=self.precomputed
            self.precomputed=None
            ensure(expected==b"".join(chunks),"native_tensor_disagreement")
            self.used+=1
            return result
        self.request_ns=clock()
        self.reply_ns=0
        ensure(self.peer.sendmsg(chunks)==sum(map(len,chunks)),"short_graph_input")
        raw = self.peer.recv(465)
        self.reply_ns=clock()
        ensure(len(raw)==464,"partial_engine_output")
        return np.frombuffer(raw,np.float32).reshape(4,1,29)

    @staticmethod
    @contextmanager
    def active(out):
        with GPU_LOCK.open("rb") as lock, (out/"engine.log").open("xb") as log:
            fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
            meta = local_resource()
            parent,child = socket.socketpair(socket.AF_UNIX,socket.SOCK_SEQPACKET)
            with parent,child:
                proc = subprocess.Popen([HERE/"engine","--private",str(child.fileno()),str(lock.fileno())],
                    env=dict(site.ENV, CUDA_VISIBLE_DEVICES=GPU,CUDA_CACHE_DISABLE="1"),
                    stdin=subprocess.DEVNULL,stdout=log,stderr=log,pass_fds=(child.fileno(),lock.fileno()))
                child.close()
                try:
                    parent.settimeout(50)
                    ensure(parent.recv(8192)==(HERE/"layout.txt").read_bytes(),"TensorRT_startup_failed")
                    parent.settimeout(.25)
                    yield Engine(parent,proc,meta)
                finally:
                    parent.close()
                    try:
                        proc.wait(timeout=4)
                    except subprocess.TimeoutExpired:
                        proc.kill()
                        proc.wait()


class Policy:
    def __init__(self,graph):
        from rsi_sim2real.metatron_walk import policy_step
        ensure(type(graph) is Engine and graph.process.poll() is None,"TensorRT_required")
        self.graph = graph
        self.inputs = {k:v.copy() for k,v in graph.initial.items()}
        self.reference_graph = None
        self.previous = np.zeros(29,np.float32)
        self.uncommitted_sample = None
        self.yesterday = deque(maxlen=9)
        self.encoder_step=policy_step

    def forward(self,walker,frame):
        return self.encoder_step(self,walker,frame)

    def prompt(self,ref):
        from rsi_sim2real.direct_pose import planted
        ensure("planted_rotations" in ref,"stationary_references_only")
        return planted(self.inputs,ref)


class Owner:
    def __init__(self,bundle,graph,*,cold_template=None):
        from rsi_sim2real.compact_approach import ConfinedApproach
        runtime,self.m,self.layout,self.cfg,_,self.quat = bundle
        self.actor = Policy(graph)
        if cold_template is None:
            self.w=ConfinedApproach(self.m,self.layout,runtime=(self.actor,self.cfg))
        else:
            # Sequential, uncommitted diagnostics only. Reuse the FK scratch space
            # but never a controller, history, pending sequence or current action.
            ensure(type(cold_template) is ConfinedApproach and cold_template.model is self.m
                and cold_template.policy is None and cold_template.native is None,"dirty_warm_template")
            self.w=copy(cold_template)
            self.w.policy=self.actor
        self.cold=cold_template is not None
        self.log = {}
        self.native = None
        self.cursor = self.partial = self.last_seq = 0
        self.last_fingers = None
        self.pending = self.forecast = None
        self.work = None
        if not self.cold:
            self.work=ConfinedApproach(self.m,self.layout,runtime=(None,self.cfg))

    def sense(self,s):
        ensure(s["seq"]>self.last_seq,"replayed_policy_feedback")
        self.last_seq = s["seq"]
        self.measure(self.w,s)
        if self.native is None:
            # Native's optional provider check understands ORT only. Require the actual
            # serialized CUDA engine above, with the original plant and actor, no ORT.
            self.native = self.w.bind_native(self.log,require_cuda=False)
            ensure(self.native.substeps==8 and self.native.delay==2 and len(self.actor.inputs)==37,
                   "wrong_native_timing")
            self.start = self.w.measured()[0].copy()

    def measure(self,w,s):
        d=w.data
        d.qpos[:3]=s["root"]
        d.qpos[3:7]=self.quat(np.asarray(s["imu"][:4]))
        d.qpos[w.q]=s["q"]
        d.qvel[:3]=s["velocity"]
        d.qvel[3:6]=s["imu"][4:]
        d.qvel[w.v]=s["dq"]
        w.sense(d.qpos,d.qvel,s["ns"]/NS)

    def unsubmitted_s0(self,s):
        """NO_TX only. Keep the real initial anchor and one policy instance.
        New sensor inputs are measured, never committed. There are no applied
        actions or recurrent updates without a real actuator receipt.
        """
        self.sense(s)
        n=self.native
        ensure(not self.cold and self.cursor==self.partial==0 and not self.actor.yesterday and
               n.stats["committed"]==n.stats["substeps"]==0 and self.pending is None and
               self.forecast is None and n.pending is None and self.actor.graph.precomputed is None and
               self.actor.uncommitted_sample is None and np.array_equal(n.previous,self.actor.previous) and
               not n.ref.transfers and not n.ref.correct and n.paired is None and n.shift is None,
               "stream_history_or_mode")
        w=self.w
        path=n.ref
        frame=path.window(path.n,n.floor,None)
        n.landing.update(path,path.n,frame,w,None)
        n.tracking.landing_offset=n.landing.delta.mean(0)
        n.tracking.correct(w,path,path.n,frame,shift=None,paired=None)
        target,kp,kd=self.actor.forward(w,frame)
        ensure(np.isfinite(target).all() and np.array_equal(np.stack([kp,kd]),n.gains.astype("f")) and
               self.actor.uncommitted_sample is not None and not self.actor.yesterday,
               "stream_output_contract")
        self.actor.uncommitted_sample=None
        # Do not return a position packet to the transport.
        return self.actor.graph.request_ns,self.actor.graph.reply_ns

    def precompute(self,s,phase=0,path=None,index=None,*,committed=False):
        """Overlap the GPU with the identical, unmodified tail of a real packet.

        At this point the endpoint has ALREADY been written and returned. No
        pending history is committed here. Only an exact 37-tensor match after
        receipt eight can use this value. A partial receipt cannot send a batch.
        """
        n=self.native
        graph=self.actor.graph
        ensure(not self.cold and n is not None and self.forecast is None and
               s["seq"]>self.last_seq and graph.precomputed is None,"forecast_order")
        if committed:
            # Reacquisition after an expired, completely unused forecast.
            # Native.command() and submitted() have not run for that forecast.
            ensure(phase==0 and path is None and index is None and self.cursor>0 and
                   self.partial==8 and self.pending is None and n.pending is None and
                   n.stats["committed"]==self.cursor and self.actor.uncommitted_sample is None,
                   "not_at_committed_endpoint")
        else:
            ensure(self.pending is not None and 4<=self.partial<8 and n.pending is not None and
                   np.array_equal(n.drive,n.pending) and (self.pending[self.partial:]==n.drive).all(),
                   "endpoint_not_yet_returned")
        w=self.work
        self.measure(w,s)
        predictor=Policy(graph)
        predictor.previous=n.previous.copy()
        predictor.yesterday.extend(self.actor.yesterday)
        if not committed:
            sample=self.actor.uncommitted_sample
            ensure(sample is not None and np.array_equal(sample["raw_actions"],n.history[-1]),
                   "pending_input_missing")
            predictor.yesterday.appendleft(sample)
        predictor.defer_history=True
        w.policy=predictor
        from rsi_sim2real.minimal import static
        if path is None:
            path=n.ref
            index=n.idx
            if index<path.n:
                old=path
                path=static(n.last)
                path.correct=tuple(getattr(old,"correct",()))
                if hasattr(old,"contact_local"):
                    path.contact_local=old.contact_local.copy()
                index=path.n
        ensure(not path.transfers and 0<=index<=path.n and n.paired is None and n.shift is None,
               "unsupported_lookahead")
        frame=path.window(index,n.floor,None)
        landing=deepcopy(n.landing)
        landing.update(path,index,frame,w,None)
        tracker=deepcopy(n.tracking,{id(n.tracking.history):[]})
        tracker.landing_offset=landing.delta.mean(0)
        tracker.correct(w,path,index,frame,shift=None,paired=None)
        # Run the original encoder and graph once. Preserve all four float
        # outputs, including raw actions. The native owner alone consumes them.
        capture=[]
        class Record:
            def run(self,names,inputs):
                result=graph.run(names,inputs)
                capture.append((b"".join(inputs[k].tobytes() for k,_,_ in graph.layout),result))
                return result
        predictor.graph=Record()
        predictor.forward(w,frame)
        ensure(len(capture)==1,"missing_precomputed_graph")
        graph.precomputed=capture[0]
        self.forecast=(s["seq"],phase)

    def propose(self,s,phase=0,path=None,index=None):
        ensure(self.pending is None and self.partial in (0,8),"control_receipts_incomplete")
        if self.forecast is not None:
            ensure(self.forecast==(s["seq"],phase) and self.actor.graph.precomputed is not None,
                   "stale_prefetch")
            self.forecast=None
        self.sense(s)
        ensure(0<=phase<len(PHASES) and (path is None or (phase>0 and not path.transfers)),
               "no_locomotion")
        name = PHASES[phase] if path is not None else "hold"
        packet = self.native.command(self.w,name,path,index)
        seq = self.native.samples(packet)
        ensure(seq.shape==(8,3,29) and np.isfinite(seq).all() and not seq.flags.writeable
               and np.array_equal(seq[-1],packet),"native_output_contract")
        self.pending = seq
        self.partial = 0
        return seq

    def cancel_prediction(self):
        ensure(self.pending is None and self.partial==8 and self.forecast is not None and
               self.actor.graph.precomputed is not None,"cannot_discard_pending_action")
        self.actor.graph.precomputed=None
        self.forecast=None

    def accept(self,seq,accepted,encoded,*,prefix=False):
        # Only DDS writes that returned are counted. They do not prove physical tracking.
        ensure(not self.cold and seq==self.last_seq and self.pending is not None and 0<=accepted<=8,
               "foreign_acknowledgement")
        wire = np.asarray(encoded,dtype=np.float32).reshape(accepted,3,29)
        ensure(self.partial<=accepted and (not prefix or (not self.partial and 4<=accepted<8)),
               "stale_acknowledgement")
        ensure(np.array_equal(self.pending[:accepted].astype(np.float32),wire),"wire_mismatch")
        for j in range(self.partial,accepted):
            packet = self.pending[j]
            ensure(np.array_equal(packet.astype(np.float32),wire[j]),"wire_mismatch")
            self.native.submitted(j,packet)
            self.partial = j+1
        if accepted==8:
            self.cursor += 1
        if not prefix:
            self.pending = None

    def archive(self,out):
        if self.native is None:
            return
        self.native.archive(out)
        site.save(out/"actor.json",dict(backend=self.actor.graph.get_providers(),device=GPU,
            complete_cycles=self.cursor,returned_last=self.partial,last_seq=self.last_seq,
            identical_tensor_prefetches=self.actor.graph.used,
            notes="minimal.json identifies the upstream implementation, not field qualification"))


def transition(owner,s,seq):
    c = owner.cfg["control"]
    q = np.asarray(s["q"])
    delta = np.abs(np.diff(np.vstack([q,seq[:,0]]),axis=0))
    i,j = np.unravel_index(np.argmax(delta),delta.shape)
    estimated = np.abs(seq[:,1]*(seq[:,0]-q)-seq[:,2]*s["dq"])
    ratios = estimated/np.asarray(c["effort_limits"])
    at = np.unravel_index(np.argmax(ratios),ratios.shape)
    return dict(endpoint_rad=float(np.max(abs(seq[-1,0]-q))),first_packet_rad=float(delta[0].max()),
        largest_step_rad=float(delta[i,j]),substep=int(i),joint=owner.cfg["joint_names"][int(j)],
        per_substep_rad=delta.max(axis=1).tolist(),peak_estimated_effort_ratio=float(ratios[at]),
        peak_effort_joint=owner.cfg["joint_names"][int(at[1])],native_limits=owner.native.stats["limited"],
        span=int(owner.native.ramps[-1]))

