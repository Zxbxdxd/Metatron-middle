"""Independent 3.0 preflight. The read-only path has no dependency recovery or motor channel."""
from __future__ import annotations

from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager
import fcntl
import hashlib
import json
import os
from pathlib import Path
import shlex
import subprocess as sp
import sys
import tempfile
import threading
import time

HERE = Path(__file__).resolve().parent
STATION, PROJECT, ROOT = HERE.parent, HERE.parents[2], HERE.parents[4]
LAB = ROOT / "data/hardware/put_cup-20261217"
METATRON = LAB / "metatron"
SOCKET = LAB / "cache/ssh/g1-observe"
PEER = "unitree@192.168.123.164"
INSPECT = HERE / "bin/inspect"
RECEIVER = HERE / "bin/states"
POSE = ROOT / "hardware/walk_vio/pose_node.py"
MODEL = ROOT / "data/validation/agent-hand-20261215/dev/b64/worker/runtimes/chair_alone/model.mjb"
MODEL_FILE = ROOT / ("data/validation/microwave-side-hinge-20261209/production/models/"
                     "d103cbce550a94057f8c2de9f74d54e6f2a7762e5f30ce7a8bda7f99a8dc6753/model.mjb")
GRAPH = "8022fb53f9d73d35ec6f15d92d7d9f8046c30ff7e98a0df35ff38eb42e5b9344"
PROGRAM = "3faeb4f2102b5526e245ec37fbd15fff66f450c8f046717df2ac52841662cc5a"
CONTROL = "c2f9d3ccf0e76ab9aaf5a3ec2bb2e0dec03a0ee7e6e9a1d49b09c2b19af3f4e2"
ENV = dict(PATH="/usr/sbin:/usr/bin:/sbin:/bin", LC_ALL="C", OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1")
SSH = ["/usr/bin/ssh","-T","-B","enp130s0","-S",str(SOCKET),"-o","ClearAllForwardings=yes",
       "-o","ForwardAgent=no","-o","StrictHostKeyChecking=yes","-o","UpdateHostKeys=no",
       "-o","ConnectTimeout=7","-o","PermitLocalCommand=no","-o","ControlMaster=no"]
MUX = [*SSH,"-o","BatchMode=yes","-o","ProxyCommand=/bin/false"]
XML = ('<CycloneDDS><Domain><General><AllowMulticast>false</AllowMulticast></General>'
       '<Discovery><ParticipantIndex>auto</ParticipantIndex><MaxAutoParticipantIndex>40</MaxAutoParticipantIndex>'
       '<Peers><Peer address="127.0.0.1"/></Peers></Discovery></Domain></CycloneDDS>')
sys.path.insert(0, str(STATION))
import field_read
import diagnose
import decision as d


def fingerprint(path):
    h = hashlib.sha256()
    with path.open("rb") as f:
        for block in iter(lambda: f.read(1 << 20), b""):
            h.update(block)
    return h.hexdigest()


def json_digest(v):
    return hashlib.sha256(json.dumps(v, ensure_ascii=False, sort_keys=True, separators=(",", ":"),
                                     allow_nan=False).encode()).hexdigest()


def verify_list(path):
    seen = set()
    for line in path.read_text().splitlines():
        pin, name = line.split("  ", 1)
        item = ROOT/name
        d.ensure(item.resolve() == item and ROOT in item.parents and not item.is_symlink()
                 and name not in seen and fingerprint(item) == pin, "pin_mismatch "+name)
        seen.add(name)
    d.ensure(seen, "empty check list")
    return dict(files=len(seen), digest=fingerprint(path))


def verify():
    src = verify_list(HERE/"SOURCE.sha256")
    targets = verify_list(HERE/"bin/targets.sha256")
    assets = {name: pin for pin, name in (v.split("  ",1) for v in
              (HERE/"bin/targets.sha256").read_text().splitlines())}
    for name in ("libddsc.so", "libddscxx.so"):
        lib = ROOT / "data/unitree/sdk2/lib" / name
        d.ensure(lib.with_name(name+".0").resolve(strict=True) == lib, "DDS library drift")
    registry = json.loads((METATRON/"robot37.json").read_bytes())
    for path, key in (("robot37.fp32.plan","plan_sha256"),("fk.fp32.plan","fk_sha256"),
                      ("generic/unified_pipeline.onnx","graph_sha256")):
        d.ensure(assets[str((METATRON/path).relative_to(ROOT))] == registry[key], "asset_binding_"+key)
    task = PROJECT / "candidates/chair_push"
    document = json.loads((task/"onecode.json").read_bytes())
    deps = document["dependencies"]
    tools = json.loads((task/"tools.json").read_bytes())
    d.ensure(MODEL.resolve(strict=True) == MODEL_FILE and fingerprint(MODEL_FILE) == deps["model_sha256"]
             and document["origin"]["simulation_only"] is True and json_digest(document) == PROGRAM
             and document["stages"][1]["cells"][0]["code"] == (PROJECT/"programs/chair_push.py").read_text()
             and deps["controller"] == CONTROL and json_digest(tools) == deps["tool_contract"]
             and registry["graph_sha256"] == GRAPH and len(set(registry["joint_names"])) == 29, "program_binding")
    for binary in (INSPECT, RECEIVER):
        p = sp.run([binary, "--check"], env=ENV, capture_output=True, stdin=sp.DEVNULL, timeout=6)
        d.ensure(p.returncode == 0, "native_self_check")
    import traffic
    traffic.check()
    d.ensure(not any(s in RECEIVER.read_bytes() for s in
                     (b"rt/lowcmd",b"rt/arm_sdk",b"/cmd",b"dds_create_writer",b"dds_write",b"MotionSwitcher")),
             "unexpected_receiver_symbol")
    return dict(sources=src, targets=targets, program=PROGRAM, tool_contract=deps["tool_contract"],
                controller=CONTROL, plant_model=deps["model_sha256"], graph=GRAPH, plan=registry["plan_sha256"],
                fk=registry["fk_sha256"], source_simulation_only=True, registered_physical_owner=None)


def command(args, *, timeout=10, payload=None, fds=()):
    r = sp.run(args, input=payload, stdin=sp.DEVNULL if payload is None else None, capture_output=True,
               timeout=timeout, pass_fds=fds, env=ENV)
    return r.returncode, r.stdout.decode("utf-8", "replace").strip()


def ssh_check():
    d.ensure(not SOCKET.is_symlink() and SOCKET.is_socket() and SOCKET.stat().st_uid == os.getuid(), "ssh_login_needed")
    rc, _ = command([*MUX, "-O","check",PEER], timeout=5)
    d.ensure(rc == 0, "ssh_master_unavailable")


def select_private_socket(path):
    """Use this invocation's directory if a reboot left an unusable old socket."""
    global SOCKET
    d.ensure(path.parent.parent == ROOT/"data/hardware" and path.parent.name.startswith("chair3-preflight-")
             and path.name == "mux" and path.parent.resolve() == path.parent and len(os.fsencode(path)) <= 88
             and path.parent.stat().st_uid == os.getuid() and not path.parent.stat().st_mode & 0o077
             and not path.is_symlink() and not path.exists(), "unsafe_private_socket")
    SOCKET = path
    for argv in (SSH, MUX):
        argv[argv.index("-S")+1] = str(path)


def onboard():
    rc, output = command([*MUX, PEER, "exec timeout 10s /usr/bin/python3 -IB -"],
                         payload=(HERE / "service.py").read_bytes(), timeout=14)
    d.ensure(rc == 0, "service_status_unavailable")
    report = json.loads(output)
    d.ensure(isinstance(report, dict) and isinstance(report["service"], dict), "service_status_format")
    return report


def a4():
    # Use only the project's existing SSH configuration. Never read or log the key.
    sys.path.extend(str(ROOT/p) for p in ("src","extensions","data/validation/rsi-compact-20261224/agent-deps"))
    from rsi_chair_mobile.launch import SSH as connection
    d.ensure(connection[-1] == "root@119.147.202.176" and "47129" in connection, "A4_binding")
    argv = ["/usr/bin/ssh", "-o", "ForwardAgent=no", "-o", "ClearAllForwardings=yes",
            "-o", "PermitLocalCommand=no", *connection[1:]]
    rc, output = command([*argv, "nvidia-smi -i 4 --query-gpu=uuid,memory.free,utilization.gpu "
                          "--format=csv,noheader,nounits && nvidia-smi -i 4 "
                          "--query-compute-apps=used_gpu_memory --format=csv,noheader,nounits"], timeout=24)
    d.ensure(rc == 0, "A4_query_failed")
    return d.gpu(output)


def query(fd):
    rc, output = command([INSPECT, "--query", str(fd)], fds=(fd,), timeout=9)
    return d.mode(rc, output)


def topics(fd):
    rc, output = command([INSPECT, "--topics", str(fd)], fds=(fd,), timeout=10)
    d.ensure(rc == 0, "DDS_discovery_failed")
    return d.endpoints(output.splitlines())


def vio_command():
    remote = ("set -e; source /opt/ros/humble/setup.bash >/dev/null; "
              "export ROS_DOMAIN_ID=84 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp "
              "CYCLONEDDS_URI="+shlex.quote(XML)+"; exec timeout -k 2s 10s /usr/bin/python3 -Bu -")
    return [*MUX, PEER, "bash -c "+shlex.quote(remote)]


def vio(out, ready):
    rows = []
    failure = None
    # Store monotonic receive time next to the unchanged message. Only the subscriber is time-limited.
    with POSE.open("rb") as script, (out/"pose.txt").open("x") as record:
        with sp.Popen(vio_command(), stdin=script, stdout=sp.PIPE, stderr=sp.DEVNULL, env=ENV) as p:
            timer = threading.Timer(16, p.kill)
            timer.start()
            try:
                for raw in p.stdout:
                    t = time.monotonic_ns()
                    line = raw.decode(errors="replace").strip()
                    if line.startswith("V1 "):
                        rows.append((t, line))
                        ready.set()
                        record.write(str(t)+" "+line+"\n")
                    elif line.startswith("E1 "):
                        failure = "no_publisher" if "发布者为 0" in line else "pose_reader_error"
                    if len(rows) > 24000:
                        raise ValueError("pose_capacity")
                code = p.wait(timeout=1)
            finally:
                timer.cancel()
                timer.join()
    if code != 124 and not failure:
        failure = "VIO_channel_ended"
    if rows and time.monotonic_ns()-rows[-1][0] > 1_000_000_000:
        failure = failure or "VIO_end_gap"
    return d.poses(rows, failure)


def states(fd, out, ready):
    ready.wait(timeout=2.0)
    raw = out/"states.txt"
    start = time.monotonic_ns()
    with raw.open("xb") as data, (out/"receiver.log").open("xb") as err:
        p = sp.run([RECEIVER, "--states-only", str(fd)], stdin=sp.DEVNULL, stdout=data, stderr=err,
                   env=ENV, pass_fds=(fd,), timeout=17)
    end = time.monotonic_ns()
    lanes = diagnose.parse(raw.read_bytes(), start, end)
    success = all(lanes.values())
    d.ensure((p.returncode == 0 and success and not (out/"receiver.log").read_bytes()) or
             (p.returncode == 1 and not success and (out/"receiver.log").read_bytes() ==
              b"incomplete stream discovery\n"), "DDS_receiver_error")
    return lanes, dict(start_ns=start, end_ns=end, complete=success, reader_exit=p.returncode)


@contextmanager
def exclusive():
    lock = METATRON/"operator.lock"
    d.ensure(lock.is_file() and lock.resolve() == lock, "operator_lock_missing")
    with lock.open("rb") as f:
        fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
        yield f.fileno()


def reason(e):
    if isinstance(e, BlockingIOError):
        return "operator_lock_busy"
    if isinstance(e, sp.TimeoutExpired):
        return "timeout"
    if isinstance(e, sp.CalledProcessError):
        return Path(e.cmd[0]).name+"_exit_"+str(e.returncode)
    if isinstance(e, (ValueError, RuntimeError)) and not isinstance(e, json.JSONDecodeError):
        return str(e)[:180]
    return type(e).__name__


def collect(fd, out, wire):
    from traffic import read as count_activity
    snap = dict(started=diagnose.taipei(time.time_ns()), wire=wire, errors={})
    def get(key, fn):
        try:
            return fn()
        except Exception as e:
            snap["errors"][key] = reason(e)
            return None

    # Do not short-circuit independent evidence when a different check fails.
    snap["mode"] = get("mode", lambda: query(fd)) or "unknown"
    snap["gpu"] = get("gpu", a4)
    snap["onboard"] = get("onboard", onboard)
    # Inspect subscribers before starting the command monitor. It would
    # otherwise count as a subscriber on all three command topics.
    snap["endpoints"] = get("endpoints", lambda: topics(fd))
    ready = threading.Event()
    def watch():
        ready.wait(timeout=2.0)
        start=time.monotonic_ns()
        counts=count_activity(fd)
        return counts, dict(start_ns=start,end_ns=time.monotonic_ns(),duration_s=5)
    with ThreadPoolExecutor(max_workers=3) as pool:
        v = pool.submit(vio, out, ready)
        r = pool.submit(states, fd, out, ready)
        watchdog = pool.submit(watch)
        body = get("receiver", r.result)
        pose = get("vio", v.result)
        snap["activity"], snap["counter_window"] = get("command_counter", watchdog.result) or (None,None)
    lanes, snap["capture"] = body or ({}, None)
    snap["vio"], readings = pose or ({}, [])
    snap["streams"] = {diagnose.SIDE[k]: diagnose.analyze(k, rows) for k, rows in lanes.items()}
    snap["coverage"] = d.coverage(lanes, bool(body and snap["capture"]["complete"]),snap["counter_window"])
    snap["pairing"] = d.pairing(lanes, readings) if body else None
    if snap["onboard"] and snap["onboard"].get("stable"):
        final_service = get("service_post", onboard)
        snap["onboard"]["stable"] = bool(final_service and final_service.get("stable") and
            all(final_service.get(key)==snap["onboard"].get(key)
                for key in ("service","usb","hand_adapter","bound","workers")))
    if get("mode_post",lambda: query(fd)) != snap["mode"]:
        snap["errors"]["mode_post"]="changed"
    if get("wire", field_read.wire) != wire:
        snap["errors"]["wire"] = "changed"
    snap["ended"] = diagnose.taipei(time.time_ns())
    snap["files"] = {name: fingerprint(out/name) for name in ("states.txt","receiver.log","pose.txt")
                     if (out/name).is_file()}
    snap["decision"] = d.decide(snap)
    return snap


def save(path, row):
    with path.open("x") as f:
        f.write(diagnose.encode(row))


def folder():
    return Path(tempfile.mkdtemp(prefix="chair3-preflight-", dir=ROOT/"data/hardware"))


def guidance(issues):
    # Keep machine-readable issue tags in the receipt. Explain independent
    # blockers together, without advising a blind retry or a controller switch.
    groups=(
        (("operator_lock",),"项目操作锁正在使用。保留现有进程及执行权。"),
        (("mode_",),"MotionSwitcher 未确认空闲。请现场核对模式和现有控制器。"),
        (("external_command","multiple_command","command_","endpoints_","lowcmd_"),
         "命令活动或订阅端未核实。请核对其他发令端，保留现场控制权。"),
        (("A4","gpu"),"检查 A4 上指定的 GPU4 状态。不占用其他卡，不清理任务。"),
        (("ssh","service_status"),"需要有效的 G1 认证。准备入口的 --login 只在本机终端提示认证。"),
        (("driver","network","wire","dedicated","G1_NIC","missing G1","missing_G1"),
         "核对专用有线口、网线、内核版本和 G1 直连地址。保留其他网卡和默认路由。"),
        (("hand","missing_hand","hands","binding_","same_hand","service_","onboard"),
         "核对双手供电、USB 转接器、服务进程及单侧状态。恢复结果不明时请保留回执。"),
        (("VIO","vio"),"核对机载域 84 的骨盆位姿源和时间戳。状态文件不能代替实时反馈。"),
        (("lowstate","body_","receiver","feedback_","multiple_state"),
         "核对本体 CRC、状态来源、时间和反馈配对。恢复手部服务不能修复本体控制时序。"))
    return [message for prefixes,message in groups if any(k.startswith(prefixes) for k in issues)]


def display(snap):
    print("MotionSwitcher",snap.get("mode"),"  A4 GPU4",snap.get("gpu"))
    print("机载手部", (snap.get("onboard") or {}).get("bound"))
    print("总线", {k: v["rows"] for k,v in snap["streams"].items()}, "   VIO", snap.get("vio"))
    print("反馈配对",snap.get("pairing"))
    print("反馈覆盖时间与计数进程重合情况",snap.get("coverage"))
    print("5 秒命令有效消息数",{k:v["samples"] for k,v in (snap.get("activity") or {}).items()})
    print("命令端点（发布者，订阅者）",{k:(v["publishers"],v["subscribers"])
              for k,v in (snap.get("endpoints") or {}).items() if k in d.COMMANDS})
    print("阻塞",snap["decision"]["blockers"],"  诊断",snap["decision"]["diagnostic"])
    if snap["errors"]:
        print("检查未完成",snap["errors"])
    if snap["decision"]["eligible_repairs"]:
        print("准备入口可处理",snap["decision"]["eligible_repairs"])
    print("依赖检查", "通过" if snap["decision"]["dependencies_ok"] else "未通过")
    for hint in guidance(snap["decision"]["blockers"]+list(snap["errors"].values())):
        print("  ·",hint)
    print("3.0 实机动作仍锁定。尚缺独立绑定、控制周期验证和现场执行权。")


def run_read_only():
    out = folder()
    print("仅检查，记录目录", out, flush=True)
    rec = dict(schema="chair3-field-check/1", mode="probe", started=diagnose.taipei(time.time_ns()),
               physical_commands=0, mode_changes=0, service_restarts=0, captures=0, control_acquired=False,
               motion_authorized=False, hardware_ready=False, automatic_retry=False, dependencies_ok=False)
    code = 2
    try:
        rec["verification"] = verify()
        with exclusive() as fd:
            wire = field_read.wire()
            ssh_check()
            snap = collect(fd, out, wire)
            rec["snapshot"] = snap
            rec["dependencies_ok"] = snap["decision"]["dependencies_ok"]
            code = 0 if rec["dependencies_ok"] else 3
            display(snap)
    except Exception as ex:
        rec["fault"] = reason(ex)
        print("预检未完成",rec["fault"],file=sys.stderr)
        for hint in guidance([rec["fault"]]):
            print(hint,file=sys.stderr)
    finally:
        rec.update(ended=diagnose.taipei(time.time_ns()), exit=code)
        save(out/"receipt.json",rec)
    print("预检没有授予动作权限，未接管或发动作。")
    return code
