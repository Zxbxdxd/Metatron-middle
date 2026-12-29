"""One bounded 3-stream DDS read on the existing G1 wire. No camera, SSH, or motion."""
from __future__ import annotations

import argparse
import fcntl
from hashlib import sha256
import json
import os
from pathlib import Path
import subprocess
import tempfile
import time

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[3]
STORE = ROOT / "data/hardware"
KIT = STORE / "chair3-link-20261227-W1Dz8hky"
LOCK = STORE / "put_cup-20261217/metatron/operator.lock"
NIC = "enp130s0"
PEER = "192.168.123.164"
READER = KIT / "states"
PINS = {
    READER: "248fcd097e43d47042eb85dc0ebe1c474e3c7f4e29307f94f97c2f24984dd12e",
    HERE / "states.cpp": "aab32e6252f43e99b47d3f17455de561235b26b91c02707b600c31744cf91693",
    ROOT / "data/unitree/sdk2/lib/libddsc.so": "4038630c231412f7b34a2ea60df192bbdebd0a57f22ac7f35c1b6d28323e695c",
    ROOT / "data/unitree/sdk2/lib/libddscxx.so": "d3e7c1b03123c2745839f2465041777ded090ad66d62f1372949209254f7ebe5",
}
ENV = dict(PATH="/usr/sbin:/usr/bin:/sbin:/bin", LC_ALL="C")


def need(ok, reason):
    if not ok:
        raise ValueError(reason)


def checksum(path):
    return sha256(path.read_bytes()).hexdigest()


def check_reader():
    for path, pin in PINS.items():
        need(path.resolve() == path and checksum(path) == pin, "receiver dependency changed " + path.name)
    for name in ("libddsc.so", "libddscxx.so"):
        library = ROOT / "data/unitree/sdk2/lib" / name
        need(library.with_name(name + ".0").resolve(strict=True) == library, "DDS link changed")
    binary = READER.read_bytes()
    need(all(k not in binary for k in (b"rt/lowcmd", b"rt/arm_sdk", b"/cmd", b"dds_create_writer",
                                        b"dds_write", b"MotionSwitcher")), "unexpected write capability")
    subprocess.run([READER, "--check"], check=True, stdin=subprocess.DEVNULL, env=ENV, timeout=4)
    return {str(k.relative_to(ROOT)): v for k, v in PINS.items()}


def verify_wire(info, route):
    row, = info
    addr, = row["addr_info"]
    link, = route
    need(row["ifname"] == NIC and {"LOWER_UP", "UP", "MULTICAST"} <= set(row["flags"])
         and addr["local"] in ("192.168.123.98", "192.168.123.99") and addr["prefixlen"] == 24
         and not any(addr.get(flag) for flag in ("tentative", "dadfailed", "deprecated")), "wire address/link")
    need(link["dev"] == NIC and link["dst"] == PEER and not link.get("gateway")
         and link.get("prefsrc") == addr["local"], "not a direct G1 route")
    return dict(interface=NIC, direct=True, local=addr["local"], peer=PEER)


def wire():
    nic = Path("/sys/class/net") / NIC
    need(nic.is_dir() and (nic / "carrier").read_text().strip() == "1", "missing G1 NIC or carrier")
    need((nic / "device").resolve() == Path("/sys/bus/pci/devices/0000:82:00.0").resolve(),
         "unexpected network device")

    def query(*args):
        return json.loads(subprocess.check_output(["ip", "-j", "-4", *args], env=ENV, timeout=4))
    return verify_wire(query("address", "show", "dev", NIC), query("route", "get", PEER))


def read_once():
    inputs = check_reader()
    need(LOCK.is_file() and not LOCK.is_symlink(), "operator lock absent")
    with LOCK.open("rb") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        attached = wire()
        folder = Path(tempfile.mkdtemp(prefix="chair3-read-", dir=STORE))
        print(folder, flush=True)
        receipt = dict(schema="stationary-dds-receipt/1", wire=attached, pins=inputs, reader=checksum(Path(__file__)),
                       source="DDS state subscriptions", started_wall_ns=time.time_ns(), started_ns=time.monotonic_ns(),
                       physical_commands=0, captures=0, mode_changes=0, retries=0, vio_observed=False,
                       control_acquired=False, hardware_ready=False, motion_authorized=False, exit=None)
        raw = folder / "states.txt"
        try:
            with raw.open("xb") as out, (folder / "stderr.log").open("xb") as err:
                proc = subprocess.run([READER, "--states-only", str(lock.fileno())],
                                      pass_fds=(lock.fileno(),), env=ENV, timeout=18, stdin=subprocess.DEVNULL,
                                      stdout=out, stderr=err)
                receipt["exit"] = proc.returncode
            need(wire() == attached, "wire changed during read")
            need(proc.returncode == 0, "state window incomplete")
        except Exception as exc:
            receipt["fault"] = str(exc)
            raise
        finally:
            receipt.update(ended_ns=time.monotonic_ns(), ended_wall_ns=time.time_ns(),
                           raw_sha256=checksum(raw) if raw.is_file() else None)
            with (folder / "receipt.json").open("x") as f:
                json.dump(receipt, f, indent=2, sort_keys=True)
                f.write("\n")
    return 3  # recording completed, never motion readiness


if __name__ == "__main__":
    cli = argparse.ArgumentParser(allow_abbrev=False, description=__doc__)
    cli.add_argument("action", choices=["check", "read"], default="check", nargs="?")
    args = cli.parse_args()
    if args.action == "check":
        check_reader()
    else:
        raise SystemExit(read_once())
