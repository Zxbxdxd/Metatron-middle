"""g0001 startup maintenance. Never grant control, suppress a fault or choose a hand port."""
import re

from camera_info import NAMES
import decision as d

SIDES=("left","right")
HAND_TYPE="unitree_go::msg::dds_::MotorStates_"
# This G1's 0403:6011. A reconnect may change the ttyUSB numbers independently.
HAND_BUS="1-2.1"


def camera_missing(cam):
    return bool(cam and cam.get("domain")==3 and cam.get("images")==cam.get("image_subscriptions")==0
                and cam.get("publishers")==dict.fromkeys(NAMES,0) and cam.get("calibration_info")=={}
                and cam.get("inconsistent")==[] and cam.get("single_origin") is False)


def hand_faults(s):
    """Classify total silence only. A DDS endpoint can outlive its serial port.
    Partial frames, bad digits, competing writers and source changes don't qualify.
    The active service must be identified again immediately before a restart.
    """
    h=s.get("onboard") or {}
    unit=h.get("service") or {}
    ep=s.get("endpoints") or {}
    ports=h.get("hand_adapter") or {}
    bound=h.get("bound") or {}
    workers=set(h.get("workers",()))
    cap=s.get("capture") or {}
    down=unit.get("ActiveState") in ("inactive","failed") and unit.get("MainPID")=="0"
    running=(unit.get("ActiveState")=="active" and unit.get("SubState")=="running" and
             str(unit.get("MainPID","")).isdecimal() and int(unit["MainPID"])>0 and h.get("logs_accessible"))
    if not (h.get("stable") and unit.get("LoadState")=="loaded" and (down or running) and
            set(ep)==set(d.STATES+d.COMMANDS) and len(ports)>=2 and set(ports)==set(h.get("usb",())) and
            set(ports.values())=={HAND_BUS} and set(bound)<=set(SIDES) and workers<=set(SIDES) and
            len(set(bound.values()))==len(bound) and all(re.fullmatch(r"ttyUSB[0-9]+",v)
                for v in (*ports,*bound.values())) and cap.get("complete") is False and cap.get("reader_exit")==1
            and cap.get("end_ns",0)-cap.get("start_ns",0)>=5_000_000_000):
        return {}
    faults={}
    for i,side in enumerate(SIDES,1):
        r=s["streams"].get(side,{})
        state,command=ep[d.STATES[i]],ep[d.COMMANDS[i]]
        pub=(s.get("dds") or {}).get(d.STATES[i],{})
        n=state["publishers"]
        if not (n==state["writers_seen"]==pub.get("present",0)==pub.get("seen",0) and n in (0,1)
                and (not n or pub.get("kind")==HAND_TYPE) and
                command["subscribers"]==command["readers_seen"] and command["subscribers"] in (0,1)):
            return {}
        if r.get("rows"):
            if (down or r.get("issues") or n!=1 or command["subscribers"]!=1 or
                    bound.get(side) not in ports or side not in workers):
                return {}
            continue
        if r.get("rows")!=0 or r.get("issues")!=["no_samples"]:
            return {}
        if down or side not in bound:
            if side in workers or n or command["subscribers"] or side in bound:
                return {}
            faults[side]="service_down" if down else "unbound"
        elif side not in workers:
            return {}
        elif bound[side] not in ports:
            faults[side]="usb_renumbered"
        else:
            # Require a *second*, onboard DDS check to distinguish a silent
            # worker from failure of the laptop's own subscription.
            faults[side]="silent_worker"
    return faults


def repairs(s,blockers):
    """Keep all original blockers. Only a complete new observation can clear them."""
    if not blockers or (s.get("mode_detail") or {})!=dict(name="",form="0",idle=True):
        return [],{}
    remaining=set(blockers)
    order=[]
    if (s.get("errors") or {}).get("camera_geometry")=="camera_sources" and camera_missing(s.get("camera")):
        order.append("camera")
        remaining.discard("camera_geometry")
    faults=hand_faults(s)
    if faults:
        order.append("hands")
        for side,kind in faults.items():
            remaining.discard("missing_hand_"+side)
            remaining.discard("hand_stream_or_endpoint_"+side)
            if kind=="usb_renumbered":
                remaining.discard("binding_contradiction_"+side)
    if "vio_unavailable" in remaining and d.vio_restartable(s.get("vio") or {},s.get("onboard") or {}):
        order.append("vio")
        remaining.remove("vio_unavailable")
    if "hands" in order or "vio" in order:
        remaining.discard("feedback_pairing_unverified")
    if remaining or not order:
        return [],{}
    return order,faults
