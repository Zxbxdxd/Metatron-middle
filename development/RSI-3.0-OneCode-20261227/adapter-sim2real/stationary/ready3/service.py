"""Sent to the authenticated G1 over stdin. Metadata only, no serial opens or unit changes."""
import json
import hashlib
import os
from pathlib import Path
import re
import subprocess as sp
import time

UNIT = "brainco_hand.service"


def cmd(*argv):
    p = sp.run(argv, stdin=sp.DEVNULL, stdout=sp.PIPE, stderr=sp.DEVNULL, text=True, errors="replace", timeout=4)
    return p.returncode, p.stdout.splitlines()


def status():
    fields = ["LoadState", "MainPID", "ActiveState", "SubState", "ActiveEnterTimestampMonotonic",
              "StateChangeTimestampMonotonic", "NRestarts", "Result"]
    rc, lines = cmd("systemctl", "show", UNIT, "--no-pager", "--property=" + ",".join(fields))
    if rc:
        raise RuntimeError("systemctl status unavailable")
    return {k: v for k, eq, v in (line.partition("=") for line in lines) if eq and k in fields}


def adapter(ports):
    # Recorded on this G1 before and after re-enumeration. Never open a serial port.
    result = {}
    for name in ports:
        device = (Path("/sys/class/tty")/name/"device").resolve()
        for parent in (device,*device.parents):
            if (parent/"idVendor").is_file() and (parent/"idProduct").is_file():
                ids = ":".join((parent/key).read_text().strip() for key in ("idVendor","idProduct"))
                if ids == "0403:6011":
                    result[name] = parent.name
                break
    return result


def snapshot():
    current = status()
    ports = sorted(f.name for f in Path("/dev").glob("ttyUSB*") if f.is_char_device()
                   and re.fullmatch("ttyUSB[0-9]+", f.name))
    pid = int(current["MainPID"])
    rc, lines = -1, []
    if pid > 0:
        rc, lines = cmd("journalctl", "-b", "_SYSTEMD_UNIT="+UNIT, "_PID="+str(pid), "--quiet", "--no-pager",
                        "-o", "cat", "-n", "300")
    bound, workers = {}, set()
    for line in lines:
        b = re.search(r"\b(left|right) hand bound to (?:/dev/)?(ttyUSB\d+) port\b", line, re.I)
        if b:
            bound[b.group(1).lower()] = b.group(2)
        w = re.search(r"\bStarting worker for (left|right)\b", line, re.I)
        if w:
            workers.add(w.group(1).lower())
    check = status()
    # Read only the ready flag and age. A status file is not a VIO stream.
    p = Path("/home/unitree/G1-LioNav_visual/visual_rolling_experiment/runs/current/pure_vio_status.json")
    try:
        flag = json.loads(p.read_text())["vio_pose_ready"]
        age = round(time.time()-p.stat().st_mtime, 3)
        vio = dict(ready=flag is True, age_s=age)
    except (OSError, ValueError, TypeError, KeyError):
        vio = None
    launcher = Path("/home/unitree/G1-LioNav_visual/launch_pure_vio.sh")
    launch_sha = (hashlib.sha256(launcher.read_bytes()).hexdigest() if launcher.is_file()
                  and not launcher.is_symlink() and os.access(launcher,os.R_OK) else None)
    return dict(service=current, stable=current == check, usb=ports, hand_adapter=adapter(ports), bound=bound,
                workers=sorted(workers), logs_accessible=rc == 0 and bool(lines),
                vio_status=vio, vio_launcher_sha256=launch_sha,
                vio_launcher_present=bool(launch_sha) and os.access(launcher, os.X_OK))


if __name__ == "__main__":
    print(json.dumps(snapshot(), sort_keys=True, allow_nan=False))
