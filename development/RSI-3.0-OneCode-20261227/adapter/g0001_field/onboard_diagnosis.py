"""One-boot hand enumeration and pure VIO diagnostic on G1. Metadata only."""
from pathlib import Path
import os
import re
import time
import json
import subprocess as sp
import hashlib

def run(*command):
    p=sp.run(command,stdout=sp.PIPE,stderr=sp.DEVNULL,stdin=sp.DEVNULL,timeout=5,text=True,errors="replace")
    return p.returncode,p.stdout.splitlines()


def service():
    props=("ActiveState","SubState","MainPID","StateChangeTimestampMonotonic","NRestarts")
    rc,lines=run("systemctl","show","brainco_hand.service","--no-pager","--property="+",".join(props))
    if rc: raise RuntimeError("unit_unavailable")
    return {k:v for k,eq,v in (line.partition("=") for line in lines) if eq and k in props}


def inspect():
    before=service()
    pid=before["MainPID"]
    stopped=pid=="0" and before["ActiveState"] in ("inactive","failed")
    if not stopped and not (pid.isdecimal() and int(pid)>0):
        raise RuntimeError("unverified_hand_PID")
    rc,lines=(1,[]) if stopped else run("journalctl","-b","_SYSTEMD_UNIT=brainco_hand.service","_PID="+pid,
                 "--no-pager","--quiet","-o","cat","-n","500")
    # Only leave the machine with a fixed vocabulary of interface events.
    events=[]
    for line in lines:
        words=re.findall(r"\b(left|right|ttyusb\d+|starting|worker|trying|failed|bound|disconnected|"
                         r"invalid|timeout|not found|no response|mismatch|offline|denied|unavailable|error)\b",
                         line.lower())
        if words and len(events)<48: events.append(" ".join(words[:8]))
    fds=None
    try:
        fds=[] if stopped else sorted({p.name for item in Path("/proc",pid,"fd").iterdir()
                    if re.fullmatch("ttyUSB[0-9]+",(p:=item.resolve()).name) and p.parent==Path("/dev")})
    except OSError: pass
    ports={}
    for node in Path("/dev").glob("ttyUSB*"):
        if not re.fullmatch("ttyUSB[0-9]+",node.name) or not node.is_char_device():continue
        item=Path("/sys/class/tty",node.name,"device").resolve()
        usb=next((k for k in item.parents if (k/"idVendor").exists()),None)
        if usb and (usb/"idVendor").read_text().strip()=="0403" and (usb/"idProduct").read_text().strip()=="6011":
            ports[node.name]=dict(path=usb.name,service_open=None if fds is None else node.name in fds)
    root=Path("/home/unitree/G1-LioNav_visual")
    current=root/"visual_rolling_experiment/runs/current"
    launcher=root/"launch_pure_vio.sh"
    status=current/"pure_vio_status.json"
    vio=dict(launcher_present=launcher.is_file() and not launcher.is_symlink() and os.access(launcher,os.X_OK),
             status_present=status.is_file(),known_process_names=[])
    if vio["launcher_present"]:vio["launcher_hash"]=hashlib.sha256(launcher.read_bytes()).hexdigest()
    if vio["status_present"]:
        age=time.time()-status.stat().st_mtime
        vio.update(status_age_s=round(age,2),status_before_boot=age>float(Path("/proc/uptime").read_text().split()[0]))
    # Count only visible current-user working directories under the configured VIO project.
    working=0
    for proc in Path("/proc").glob("[0-9]*"):
        try:
            if proc.stat().st_uid!=os.getuid():continue
            cwd=(proc/"cwd").resolve(strict=True)
            if cwd==root or root in cwd.parents: working+=1
            label=(proc/"comm").read_text().strip().lower()
            if label in ("vio","vio_node","pure_vio","stereo_inertial","vins_node","launch_pure_vio"):
                vio["known_process_names"].append(label)
        except (OSError,RuntimeError):pass
    vio["visible_processes_in_project"]=working
    # Test only whether a policy query for this particular service can run non-interactively.
    # No validation/refresh of credentials, no privileged command execution.
    can_list=run("sudo","-n","-l","--","/usr/bin/systemctl","restart","brainco_hand.service")[0]==0
    return dict(service=before,stable=service()==before,usb=ports,enumeration=events,
                journal_accessible=rc==0 and bool(lines),hand_sudo_policy_query_available=can_list,
                vio=vio,device_writes=0,images=0)
if __name__=="__main__":
    print(json.dumps(inspect(),allow_nan=False))
