"""Explicit operator preparation, strictly before any controller. No motor port and no retry after unknown effects."""
from __future__ import annotations

import json
import os
from pathlib import Path
import re
import subprocess as sp
import sys
import time
import decision as d
import siteprobe as site

PROFILE = "RSI-G1-enp130s0-98"
LOADER = site.ROOT / "data/hardware/chair3-link-20261227-W1Dz8hky/load-local-nic.sh"
LOADER_SHA = "cb5512ef6439c9c9b4a66f660cbf094858896a72b40eff5f430e2c828e765bfa"


def foreground():
    return sys.stdin.isatty() and sys.stdout.isatty() and os.tcgetpgrp(0) == os.getpgrp()


def ask(what):
    d.ensure(foreground(), "foreground_terminal_required")
    print("本次按需准备",what, flush=True)
    print("只允许接管前恢复。确认现场有监护、独立急停、防跌支撑和双脚承重，"
          "双手空载，活动与夹持范围清空，没有其他控制器。手服务重新绑定时手指可能动作。")
    d.ensure(input("仅同意上述准备请输入 PREP，其他输入取消。 ").strip() == "PREP", "operator_cancelled")


def validate_profile(output):
    parts = output.strip().splitlines()
    d.ensure(len(parts) == 7 and parts[:5] == ["enp130s0","192.168.123.98/24","yes","yes","no"]
             and parts[5].split()[0] == "1800" and parts[6] == "manual", "network_profile_drift")


def dedicated_profile():
    rc, selected=site.command(["nmcli","-g","GENERAL.CONNECTION","device","show","enp130s0"])
    d.ensure(rc==0 and selected.strip() in ("","--",PROFILE),"network_device_in_use")
    fields = ("connection.interface-name,ipv4.addresses,ipv4.never-default,ipv6.never-default,"
              "connection.autoconnect,ipv4.dad-timeout,ipv4.method")
    rc,profile=site.command(["nmcli","-g",fields,"connection","show","id",PROFILE])
    d.ensure(rc==0,"missing_G1_profile")
    validate_profile(profile)
    extra="ipv4.gateway,ipv4.routes,ipv6.gateway,ipv6.routes,ipv4.dns,ipv6.dns,connection.secondaries"
    rc,value=site.command(["nmcli","-g",extra,"connection","show","id",PROFILE])
    d.ensure(rc==0 and all(v.strip() in ("","--") for v in value.splitlines()),"network_profile_extra_settings")


def ensure_network(events):
    dev = Path("/sys/class/net/enp130s0")
    if not dev.exists():
        d.ensure(LOADER.resolve() == LOADER and site.fingerprint(LOADER) == LOADER_SHA, "driver_helper_changed")
        sp.run(["/bin/bash",LOADER,"--check"], check=True, timeout=8, env=site.ENV)
        events.append("temporary_driver_requested")
        sp.run(["/bin/bash",LOADER,"--load"], check=True, timeout=75, env=site.ENV)
        until = time.monotonic()+5
        while time.monotonic()<until and not dev.exists():
            time.sleep(.2)
    d.ensure(dev.is_dir() and (dev/"device").resolve() == Path("/sys/bus/pci/devices/0000:82:00.0").resolve(),
             "G1_NIC_missing_or_wrong_PCI")
    rc, raw = site.command(["ip","-j","-4","addr","show","dev","enp130s0"])
    d.ensure(rc == 0, "cannot_read_address")
    addresses = [a for row in json.loads(raw) for a in row["addr_info"]]
    if not addresses:
        dedicated_profile()
        events.append("activate_dedicated_wire")
        rc, _ = site.command(["nmcli","--wait","12","connection","up","id",PROFILE,"ifname","enp130s0"], timeout=16)
        d.ensure(rc == 0, "dedicated_network_activation_failed")
        until = time.monotonic()+3.5
        while time.monotonic() < until:
            try:
                return site.field_read.wire()
            except ValueError:
                time.sleep(.15)
    # Wrong existing addresses or routing are not silently replaced.
    return site.field_read.wire()


def ensure_login(login, events, out):
    path=site.SOCKET
    d.ensure(not path.is_symlink() and not (path.exists() and not path.is_socket()), "ssh_control_path_busy")
    if path.is_socket():
        d.ensure(path.stat().st_uid == os.getuid(), "ssh_control_path_owner")
        try:
            site.ssh_check()
            rc,_=site.command([*site.MUX,site.PEER,"true"],timeout=8)
            if rc==0:
                events.append("ssh_session_available")
                return
        except (ValueError,sp.TimeoutExpired):
            pass
        # Preserve the old master. Do not close any other operator's session.
        d.ensure(login, "ssh_login_needed")
        site.select_private_socket(out/"mux")
        events.append("prior_socket_unresponsive")
    d.ensure(login, "ssh_login_needed")
    events.append("terminal_ssh_authentication")
    args = [*site.SSH[:-2], "-M","-N","-f","-o","ControlPersist=15m","-o","NumberOfPasswordPrompts=1",site.PEER]
    sp.run(args, check=True, timeout=100)
    site.ssh_check()


def same_generation(old, new):
    d.ensure(new["stable"] and old["stable"] and old["service"] == new["service"]
             and old["usb"] == new["usb"] and old["hand_adapter"] == new["hand_adapter"]
             and old["bound"] == new["bound"]
             and old["workers"] == new["workers"], "service_generation_changed")


def hand_command(old):
    fields = old["service"]
    pid = fields["MainPID"]
    generation = fields["StateChangeTimestampMonotonic"]
    d.ensure(all(re.fullmatch("[0-9]{1,20}", s) for s in (pid, generation)), "service_generation_format")
    return ("set -eu; unit=brainco_hand.service; sudo -v; "
            f'test "$(systemctl show --value -p MainPID "$unit")" = {pid}; '
            f'test "$(systemctl show --value -p StateChangeTimestampMonotonic "$unit")" = {generation}; '
            'exec sudo -n systemctl restart brainco_hand.service')


def repair_hands(old):
    args = list(site.MUX)
    args[1] = "-tt"
    sp.run([*args, site.PEER, hand_command(old)], check=True, timeout=90)
    time.sleep(3.0)
    new = site.onboard()
    d.ensure(new["stable"] and new["service"]["ActiveState"] == "active"
             and int(new["service"]["MainPID"]) > 0 and new["service"]["StateChangeTimestampMonotonic"]
             != old["service"]["StateChangeTimestampMonotonic"], "hands_new_generation_unverified")


def repair_vio(old):
    # Existing operator-designated pure-VIO launcher only. Recheck its identity right before use.
    pin = old["vio_launcher_sha256"]
    d.ensure(pin == d.VIO_LAUNCHER, "missing_VIO_launcher_identity")
    cmd = ("set -eu; cd /home/unitree/G1-LioNav_visual; test ! -L launch_pure_vio.sh; "
           "test -x launch_pure_vio.sh; "
           f'test "$(sha256sum launch_pure_vio.sh | cut -d" " -f1)" = {pin}; '
           "exec ./launch_pure_vio.sh")
    rc, _ = site.command([*site.MUX,site.PEER,cmd], timeout=45)
    d.ensure(rc == 0, "VIO_launch_unconfirmed")
    time.sleep(2.0)


def recover(snapshot, fd, out, events):
    allowed = snapshot["decision"]["eligible_repairs"]
    if not allowed:
        return snapshot
    d.ensure(allowed in (["hands"],["vio"],["hands","vio"]) and
             allowed==d.decide(snapshot)["eligible_repairs"], "repair_scope")
    # One complete check after each individual change. Never act on new faults
    # or use the first result as permission to continue after an unverified repair.
    for service in list(allowed):
        if service not in snapshot["decision"]["eligible_repairs"]:
            break
        d.ensure(foreground() and d.decide(snapshot)["eligible_repairs"]==
                 snapshot["decision"]["eligible_repairs"], "repair_evidence_changed")
        before = snapshot["onboard"]
        if service=="vio":
            check, _ = _verify_vio_absent(out)
            site.save(out/"confirm_vio/summary.json",check)
            d.ensure(d.vio_absent(check,before), "VIO_presence_changed")
        fresh = recheck(snapshot,fd,out,service)
        if service == "hands":
            print("本次只重启一次 BrainCo 服务。手指可能动作，密码仅交给机载 sudo。",flush=True)
            events.append("hands_restart_requested")
            repair_hands(fresh)
            events.append("hands_generation_changed")
        else:
            d.ensure(d.vio_absent(check,fresh), "VIO_status_changed")
            print("仅启动已核对的机载纯 VIO 入口。",flush=True)
            events.append("vio_launch_requested")
            repair_vio(fresh)
            events.append("vio_launcher_returned")
        after = out/("after_"+service)
        after.mkdir()
        snapshot = site.collect(fd, after, site.field_read.wire())
        site.save(after/"summary.json",snapshot)
        if service in snapshot["decision"]["eligible_repairs"] or (
                service=="hands" and any("hand" in k for k in snapshot["decision"]["blockers"])):
            break
    return snapshot


def recheck(snapshot,fd,out,service):
    d.ensure(foreground() and snapshot["mode"] == "idle" and site.query(fd) == "idle", "mode_not_idle")
    now = site.topics(fd)
    from traffic import read as count_activity
    counts=count_activity(fd)
    site.save(out/("before_"+service+".json"),dict(endpoints=now,activity=counts))
    d.ensure(not d.command_check(now,counts)[0], "external_writer_or_coverage")
    for name in d.STATES+d.COMMANDS:
        keys=("writers_seen","publishers") if name in d.STATES else (
            "writers_seen","publishers","subscribers","readers_seen")
        d.ensure(all(now[name][k]==snapshot["endpoints"][name][k] for k in keys),
                 "endpoints_changed")
    before = snapshot["onboard"]
    fresh = site.onboard()
    same_generation(before, fresh)
    d.ensure(foreground() and site.query(fd) == "idle", "mode_changed")
    d.ensure(site.field_read.wire()==snapshot["wire"],"wire_changed")
    return fresh


def _verify_vio_absent(out):
    import threading
    check = out/"confirm_vio"
    check.mkdir()
    return site.vio(check, threading.Event())


def run(login):
    if not foreground():
        print("现场准备需要本机交互终端。无人值守请使用离线 check。", file=sys.stderr)
        return 2
    out = site.folder()
    events = []
    print("3.0 独立准备，记录目录", out, flush=True)
    record = dict(schema="chair3-prepare/1", events=events, physical_commands_from_adapter=0,
                  motion_authorized=False, field_submission_allowed=False,
                  mode_changes=0, captures=0, control_acquired=False, hardware_ready=False, dependencies_ok=False,
                  started=site.diagnose.taipei(time.time_ns()))
    code = 2
    try:
        record["verification"] = site.verify()
        with site.exclusive() as fd:
            ask("本机专用网口、G1 SSH、机载 BrainCo 双手与纯 VIO。每个缺失服务至多恢复一次，保留现有控制模式。")
            wire = ensure_network(events)
            ensure_login(login, events, out)
            first = site.collect(fd, out, wire)
            record["initial"] = first
            site.save(out/"before.json", first)
            site.display(first)
            final = recover(first, fd, out, events)
            if final is not first:
                record["after"] = final
                site.display(final)
            record["dependencies_ok"] = final["decision"]["dependencies_ok"]
            code = 0 if record["dependencies_ok"] else 3
    except (Exception, KeyboardInterrupt) as error:
        record["fault"] = site.reason(error)
        print("准备停止，未进入动作", record["fault"], file=sys.stderr)
        for hint in site.guidance([record["fault"]]):
            print(hint,file=sys.stderr)
    finally:
        record["hand_service_may_have_moved_fingers"]="hands_restart_requested" in events
        record.update(ended=site.diagnose.taipei(time.time_ns()), exit=code)
        site.save(out/"receipt.json", record)
    print("本入口只准备依赖。没有 3.0 实机执行权，未启动动作。")
    return code
