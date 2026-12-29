"""Only passive state inputs for the foreground preflight. No S0 IPC, camera or commands."""
from __future__ import annotations
from collections import deque
import contextlib
import fcntl
import hashlib
import json
import os
from pathlib import Path
import select
import signal
import socket
import subprocess as sp
import sys
import threading
import time
import uuid

HERE = Path(__file__).resolve().parent
sys.path.insert(0,str(HERE))
sys.path.insert(0,str(HERE.parent/"stationary/ready3"))
import siteprobe as site
import resident_ipc as ipc
from resident_ipc import check

BINARY = HERE/"feedback-reader"
ROOT = site.ROOT/"data/hardware/.onecode-feedback"
LOCK = site.METATRON/"operator.lock"
STANDARD = site.LAB/"cache/ssh/g1-observe"
VERSION = hashlib.sha256("".join(site.fingerprint(p) for p in
    (Path(__file__), BINARY, HERE/"resident_ipc.py", site.POSE, Path(site.__file__))).encode()).hexdigest()
clock = time.monotonic_ns
NAMES = {"B":"body","L":"left","R":"right"}


def verify():
    # Keep the registered source, CRC and SDK pins. Never run the old one-shot
    # binary when validating a resident session.
    for path,pin in site.field_read.PINS.items():
        if path != site.field_read.READER:
            check(path.resolve()==path and site.fingerprint(path)==pin,"feedback_dependency_"+path.name)
    for name in ("libddsc.so","libddscxx.so"):
        lib = site.ROOT/"data/unitree/sdk2/lib"/name
        check(lib.with_name(name+".0").resolve(strict=True)==lib,"dds_library_drift")
    check(BINARY.resolve()==BINARY and BINARY.is_file(), "reader_identity")
    check(not any(x in BINARY.read_bytes() for x in (b"rt/lowcmd",b"rt/arm_sdk",b"/cmd",b"DataWriter",
        b"dds_write",b"dds_create_writer",b"dds_create_publisher",b"MotionSwitcher")), "unexpected_writer")
    check(site.command([BINARY,"--check"])[0]==0, "reader_crc")
    check(len(os.fsencode(ROOT/"service.sock"))<108, "local_path")


def checked_lock(fd):
    st = os.fstat(fd)
    check(fd>=3 and LOCK.is_file() and LOCK.resolve()==LOCK and os.path.samestat(st,LOCK.stat()), "preflight_lock")
    fcntl.flock(fd,fcntl.LOCK_EX|fcntl.LOCK_NB)


def ensure_running(fd,wire):
    checked_lock(fd)
    verify()
    check(site.field_read.wire()==wire, "wire_changed")
    result = ipc.spawn(ROOT,VERSION,Path(__file__).resolve(),12,env=site.ENV)
    check(result["wire"]==wire and result["reader_hash"]==site.fingerprint(BINARY), "feedback_service_changed")
    return result


def control(op):
    check(op in ("status","stop"),"feedback_action")
    return ipc.stop(ROOT,VERSION) if op=="stop" else ipc.control(ROOT,VERSION)


def finish(p):
    if p.poll() is None:
        p.terminate()
        try:
            p.wait(timeout=3)
        except sp.TimeoutExpired:
            p.kill()
            p.wait()
    p.stdout.close()


class Pose:
    """Reuse the bound read-only subscription between checks, close before native ownership."""
    def __init__(self, path):
        check(path.resolve()==path and path.is_socket() and path.stat().st_uid==os.getuid(), "vio_socket")
        check(path==STANDARD or (path.name=="mux" and path.parent.name.startswith("chair3-preflight-")
              and path.parent.parent==ROOT.parent and not path.parent.stat().st_mode & 0o077), "private_vio_socket")
        cmd = site.vio_command()
        cmd[cmd.index("-S")+1] = str(path)
        check(cmd[-1].count("timeout -k 2s 10s ")==1,"pose_reader_binding")
        cmd[-1] = cmd[-1].replace("timeout -k 2s 10s ","timeout -k 2s 1800s ")
        self.path = path
        self.identity = path.stat()
        self.rows = deque(maxlen=12000)
        self.failure = None
        self.last_use = time.monotonic()
        self.lock = threading.Lock()
        with site.POSE.open("rb") as script:
            self.child = sp.Popen(cmd,stdin=script,stdout=sp.PIPE,stderr=sp.DEVNULL,env=site.ENV)
        self.thread = threading.Thread(target=self.read,daemon=True)
        self.thread.start()

    def read(self):
        try:
            for raw in self.child.stdout:
                t = clock()
                line = raw.decode(errors="replace").strip()
                if line.startswith("V1 "):
                    with self.lock:
                        self.rows.append((t,line))
                elif line.startswith("E1 "):
                    self.failure = "no_publisher" if "发布者为 0" in line else "pose_reader_error"
        finally:
            self.failure = self.failure or "VIO_channel_ended"

    def reusable(self,path):
        return path==self.path and path.is_socket() and os.path.samestat(self.identity,path.stat()) and (
            not self.failure and self.child.poll() is None and self.thread.is_alive()
            and time.monotonic()-self.last_use<120)

    def close(self):
        finish(self.child)
        self.thread.join(timeout=2)


class Monitor:
    tainted = False

    def __init__(self):
        self.wire = site.field_read.wire()
        self.reader_hash = site.fingerprint(BINARY)
        self.vio = None
        self.active = False
        self.total = 0
        self.last = None
        self.reader = sp.Popen([BINARY,"--passive"],stdin=sp.PIPE,stdout=sp.PIPE,env=site.ENV)
        try:
            check(select.select([self.reader.stdout],[],[],6)[0] and self.reader.stdout.readline()==b"READY\n",
                  "reader_startup")
        except BaseException:
            self.close()
            raise

    def detach(self):
        if self.vio:
            self.vio.close()
            self.vio = None

    def close(self):
        self.detach()
        self.reader.stdin.close()
        finish(self.reader)

    def alive(self):
        if not self.active and self.vio and time.monotonic()-self.vio.last_use>120:
            self.detach()
        return self.reader.poll() is None and (Path("/sys/class/net")/self.wire["interface"]/"carrier").read_text().strip()=="1"

    def status(self):
        p = self.vio
        return dict(reader=self.reader.pid,reader_hash=self.reader_hash,windows=self.total,
                    vio_reader=p.child.pid if p and p.child.poll() is None else None,
                    wire=self.wire,last_window=self.last,motor_writer=False,operator_lock=False)

    def accept(self,request):
        client = Path("/proc")/str(request["_client"])/"fd"/str(int(request["fd"]))
        check(os.path.samestat(client.stat(),LOCK.stat()) and request["action"] in ("sample","detach"),
              "operator_session")
        check(request["wire"]==self.wire==site.field_read.wire(),"wire_changed")

    def use(self,conn,request):
        self.active = True
        try:
            if request["action"]=="detach":
                self.detach()
                ipc.send(conn,dict(detached=True))
                return
            path = Path(request["mux"])
            if self.vio and not self.vio.reusable(path):
                self.detach()
            if self.vio is None:
                self.vio = Pose(path)
            self.vio.last_use = time.monotonic()
            self.window(conn,request["nonce"])
        finally:
            self.active = False

    def window(self,conn,nonce):
        reader,p = self.reader,self.vio
        self.tainted = True
        reader.stdin.write(b"W")
        reader.stdin.flush()
        mark,start = reader.stdout.readline().split()
        check(mark==b"BEGIN","feedback_begin")
        start = int(start)
        ipc.send(conn,dict(start_ns=start,nonce=nonce,vio_reader=p.child.pid))
        conn.settimeout(23)
        msg,_ = ipc.receive(conn)
        check(msg==dict(end=nonce),"feedback_end")
        reader.stdin.write(b"F")
        reader.stdin.flush()
        mark,lo,hi,code = reader.stdout.readline().split()
        lo,hi = int(lo),int(hi)
        check(mark==b"END" and start<=lo<hi<=clock(),"feedback_clock")
        # Never timestamp the buffered data at export. Match the original
        # host receive times only, entirely within this foreground lease.
        with p.lock:
            records = [(t,line) for t,line in p.rows if start<=t<=hi and t>=lo-350_000_000]
        failure = p.failure
        if not failure and (not records or hi-records[-1][0]>1_000_000_000):
            failure = "VIO_end_gap"
        raw = bytearray()
        counts = dict.fromkeys(NAMES,0)
        for line in reader.stdout:
            if line==b"DONE\n":
                break
            counts[chr(line[0])] += 1
            raw.extend(line)
            check(len(raw)<36000000,"receiver_capacity")
        else:
            raise RuntimeError("reader_ended")
        self.tainted = False
        check(self.wire==site.field_read.wire(),"wire_changed")
        data = "".join(f"{t} {line}\n" for t,line in records).encode()
        self.total += 1
        self.last = dict(begin_ns=lo,end_ns=hi,rows={NAMES[k]:v for k,v in counts.items()},vio=len(records))
        p.last_use = time.monotonic()
        ipc.send(conn,dict(self.last,number=self.total,nonce=nonce,failure=failure,split=len(raw),
                           window_exit=int(code)),raw+data)


class Window:
    """One fresh, bounded real session. No snapshot stored by the daemon is reusable."""
    def __init__(self,fd,wire):
        self.fd,self.wire = fd,wire
        self.token = uuid.uuid4().hex
        self.guard = threading.Lock()
        self.done = False
        self.result = None

    def __enter__(self):
        checked_lock(self.fd)
        self.ready = ensure_running(self.fd,self.wire)
        self.opened = clock()
        self.conn,info = ipc.connect(ROOT,VERSION,"lease",action="sample",wire=self.wire,fd=self.fd,
                                    mux=str(site.SOCKET),nonce=self.token)
        try:
            self.conn.settimeout(25)
            current,_ = ipc.receive(self.conn)
            self.start = current["start_ns"]
            self.vio_pid = current["vio_reader"]
            check(info["reader"]==self.ready["reader"] and self.opened<=self.start<=clock() and
                  current["nonce"]==self.token, "feedback_epoch")
            return self
        except BaseException:
            self.conn.close()
            raise

    def __exit__(self,*_):
        self.conn.close()

    def collect(self,out=None,*,overlap=True):
        with self.guard:
            if self.done:
                check(self.result is not None,"feedback_window_failed")
                return self.result
            self.done = True
            # Concurrent with the fresh 5 s command window. Never count any
            # sample from before this invocation, including during a recovery.
            until = max(self.start+6_600_000_000,clock()+(5_100_000_000 if overlap else 0))
            time.sleep(max(0,until-clock())/1e9)
            checked_lock(self.fd)
            ipc.send(self.conn,dict(end=self.token))
            head,raw = ipc.receive(self.conn,42000000)
            lo,hi = head["begin_ns"],head["end_ns"]
            check(head["nonce"]==self.token and self.start<=lo<hi<=clock() and
                  6_300_000_000<=hi-lo<=6_350_000_000 and clock()-hi<2_000_000_000 and
                  site.field_read.wire()==self.wire,"feedback_window_expired")
            states,poses = raw[:head["split"]],raw[head["split"]:]
            rows = []
            for line in poses.decode().splitlines():
                t,value = line.split(" ",1)
                check(self.start<=int(t)<=hi,"pose_outside_session")
                rows.append((int(t),value))
            if out:
                for name,data in (("states.txt",states),("pose.txt",poses)):
                    with (out/name).open("xb") as f:
                        f.write(data)
            lanes = site.diagnose.parse(states,lo,hi)
            check(head["rows"]=={NAMES[k]:len(v) for k,v in lanes.items()} and head["vio"]==len(rows),
                  "feedback_truncated")
            complete = all(lanes.values())
            check(head["window_exit"]==int(not complete),"feedback_window_result")
            detail = dict(start_ns=lo,end_ns=hi,complete=complete,reader_exit=head["window_exit"],
                reader_exit_scope="native_window",hand_subscriptions_released=True,
                resident_pid=self.ready["pid"],reader_pid=self.ready["reader"],vio_reader_pid=self.vio_pid,
                version=VERSION,window=head["number"],reused=self.ready["reused"],lease=self.token)
            if out:
                with (out/"receiver.log").open("xb") as f:
                    if not complete:
                        f.write(b"incomplete stream discovery\n")
            if lanes["B"]:
                check(hi-int(lanes["B"][-1][1])<=site.d.HAND_LIMIT,"feedback_body_end_gap")
            pose = site.d.poses(rows,head["failure"])
            self.result = ((lanes,detail),pose)
            return self.result

    def states(self,fd,out,ready):
        check(fd==self.fd,"feedback_fd")
        ready.set()
        return self.collect(out)[0]

    def vio(self,out,ready):
        ready.set()
        return self.collect(out)[1]


def detach(fd,wire):
    checked_lock(fd)
    conn,_ = ipc.connect(ROOT,VERSION,"lease",action="detach",wire=wire,fd=fd)
    with conn:
        reply,_ = ipc.receive(conn)
        check(reply==dict(detached=True),"pose_not_detached")


def probe(fd,wire):
    with Window(fd,wire) as window:
        (lanes,detail),(pose,readings) = window.collect(overlap=False)
    coverage = site.d.pairing(lanes,readings)
    channels = {NAMES[k]:site.diagnose.analyze(k,v) for k,v in lanes.items()}
    issues = {k:v["issues"] for k,v in channels.items() if v["issues"]}
    spans = {NAMES[k]:(int(v[-1][1])-int(v[0][1]))/1e9 for k,v in lanes.items() if v}
    for lane,values in lanes.items():
        if values and (spans[NAMES[lane]]<6 or detail["end_ns"]-int(values[-1][1])>site.d.HAND_LIMIT):
            issues.setdefault(NAMES[lane],[]).append("incomplete_window")
    if any(abs(v-1)>.01 for v in channels["body"].get("imu_norm_range",())):
        issues.setdefault("body",[]).append("imu_norm")
    return dict(detail,rows={k:v["rows"] for k,v in channels.items()},diagnostics=issues,
                span_s=spans,pose=pose,pairing=coverage,commands=0,captures=0,physical_acceptance=None)


if __name__=="__main__":
    check(sys.argv[1:]==["_serve"],"internal_service")
    verify()
    with ipc.daemon_lock(ROOT):
        worker = Monitor()
        try:
            ipc.serve(ROOT,VERSION,worker)
        finally:
            worker.close()

