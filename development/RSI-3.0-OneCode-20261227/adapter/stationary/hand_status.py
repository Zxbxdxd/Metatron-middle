"""Read-only G1 hand transport inspection via stdin. No serial open, no service changes."""
import collections
import datetime
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import time


def read(*argv):
    p = subprocess.run(argv, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                       stderr=subprocess.DEVNULL, timeout=4, text=True, errors="replace")
    return p.returncode, p.stdout.splitlines()


def status():
    props = ("LoadState", "ActiveState", "SubState", "MainPID", "ActiveEnterTimestampMonotonic",
             "NRestarts", "Result", "ExecMainStartTimestampMonotonic")
    code, lines = read("systemctl", "show", "brainco_hand.service", "--no-pager",
                       "--property=" + ",".join(props))
    state = {k: v for k, sep, v in (v.partition("=") for v in lines) if sep and k in props}
    us = int(state.get("ActiveEnterTimestampMonotonic", "0"))
    if us:
        state["active_for_s"] = round(time.monotonic() - us / 1e6, 2)
    return state


def serial_info():
    ports = {}
    for pattern in ("ttyUSB*", "ttyHAND*", "ttyUN*", "ttyACM*"):
        for node in Path("/dev").glob(pattern):
            if not node.is_char_device():
                continue
            name = node.resolve().name
            if not re.fullmatch("tty(USB|HAND|UN|ACM)[a-zA-Z0-9_-]+", name):
                continue
            desc = {"target": name}
            dev = (Path("/sys/class/tty") / name / "device").resolve()
            for parent in (dev, *dev.parents):
                if (parent / "idVendor").is_file() and (parent / "idProduct").is_file():
                    desc["usb_path"] = parent.name
                    desc["usb_id"] = ":".join((parent / k).read_text().strip() for k in ("idVendor", "idProduct"))
                    break
            ports[node.name] = desc
    return ports


def journal():
    # Retain a whitelist of event categories only. No raw log, serial number, command line or environment.
    code, logs = read("journalctl", "-u", "brainco_hand.service", "-b", "--no-pager",
                      "-o", "cat", "-n", "250", "--quiet")
    events = collections.Counter()
    for line in logs:
        m = re.findall(r"\b(?:left|right|ttyUSB[0-9]+|ttyACM[0-9]+|starting|worker|bound|failed|trying|"
                       r"disconnected|connected|mismatch|timeout|error|not found|no response|lost|stopped|"
                       r"exiting|invalid|denied|unavailable|open|closed|found|skipped|slave|offline|detected)\b",
                       line.lower(), re.I)
        if m:
            events[" ".join(m[:10])] += 1
    return dict(returncode=code, lines=len(logs), categories=events.most_common(32))


def counts():
    from cyclonedds.domain import Domain, DomainParticipant
    from cyclonedds.builtin import BuiltinDataReader, BuiltinTopicDcpsPublication
    from cyclonedds.qos import Policy, Qos
    from cyclonedds.sub import DataReader
    from cyclonedds.topic import Topic
    from unitree_sdk2py.idl.unitree_go.msg.dds_ import MotorStates_
    dom = Domain(0, '<CycloneDDS><Domain Id="any"><General><Interfaces>'
                 '<NetworkInterface name="enP8p1s0"/></Interfaces></General></Domain></CycloneDDS>')
    p = DomainParticipant(0)
    pub = BuiltinDataReader(p, BuiltinTopicDcpsPublication)
    qos = Qos(Policy.History.KeepLast(64), Policy.Reliability.BestEffort)
    labels = {"rt/brainco/"+side+"/state": side for side in ("left", "right")}
    readers = {side: DataReader(p, Topic(p, name, MotorStates_), qos=qos) for name, side in labels.items()}
    writers = {side: {} for side in readers}
    seen = {side: set() for side in readers}
    rx = {side: [] for side in readers}
    sizes = {side: collections.Counter() for side in readers}
    start = time.monotonic_ns()
    while time.monotonic_ns() - start < 5_000_000_000:
        for endpoint in pub.take(256):
            if not endpoint.sample_info.valid_data:
                for items in writers.values():
                    items.pop(getattr(endpoint, "key", None), None)
            elif endpoint.topic_name in labels:
                writers[labels[endpoint.topic_name]][endpoint.key] = endpoint.type_name.endswith("MotorStates_")
        for side, reader in readers.items():
            for sample in reader.take(64):
                if sample.sample_info.valid_data:
                    rx[side].append(time.monotonic_ns())
                    sizes[side][len(sample.states)] += 1
                    seen[side].add(sample.sample_info.publication_handle)
        time.sleep(.002)
    return {side: dict(announced=len(writers[side]), expected_type=sum(writers[side].values()),
                       sources=len(seen[side]), samples=len(ns), channel_counts=sizes[side],
                       read_gap_max_ms=max(((b-a)/1e6 for a, b in zip(ns, ns[1:])), default=None))
            for side, ns in rx.items()}


def main():
    if sys.argv[1:] != ["--hand-status-only"]:
        raise SystemExit(2)
    out = dict(schema="hand-status/1", onboard_time=datetime.datetime.now().astimezone().isoformat(),
               service=status(), serial=serial_info(), journal=journal())
    try:
        out["status_topics"] = counts()
    except Exception as exc:
        out["dds_error_type"] = type(exc).__name__
    out["service_after"] = status()
    print(json.dumps(out, ensure_ascii=False, sort_keys=True, allow_nan=False))


if __name__ == "__main__":
    main()
