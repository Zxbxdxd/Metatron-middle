"""Independent installation state. Never read a user's SSH or robot credentials."""
from pathlib import Path
import hashlib
import json
import os
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
ADAPTER = ROOT / "development/RSI-3.0-OneCode-20261227/adapter"
R1 = ADAPTER / "r1"
RT = ADAPTER / "runtime3"
FIELD = ADAPTER / "g0001_field"
STORE = ROOT / ".portable"
ASSETS = STORE / "assets"
BUILD = STORE / "build"
CONFIG = ROOT / "configs/site.local.json"
PROFILE = "r1-portable/1"
MT = Path("data/hardware/put_cup-20261217/metatron")


def require(condition, message):
    if not condition:
        raise ValueError(message)


def sha(path):
    h = hashlib.sha256()
    with path.open("rb") as f:
        for buf in iter(lambda: f.read(1 << 20), b""):
            h.update(buf)
    return h.hexdigest()


def read(path):
    return json.loads(path.read_text(encoding="utf-8"))


def save(path, value):
    with tempfile.NamedTemporaryFile("w", dir=path.parent, delete=False, encoding="utf-8") as f:
        json.dump(value, f, ensure_ascii=False, indent=2, allow_nan=False)
        f.write("\n")
    os.replace(f.name, path)


def relative(p):
    return p.relative_to(ROOT).as_posix()


def verify_public():
    require(not STORE.is_symlink() and CONFIG.parent.resolve() == CONFIG.parent, "unsafe installation root")
    seen = set()
    for line in (ROOT / "SHA256SUMS").read_text().splitlines():
        digest, path = line.split("  ", 1)
        f = ROOT / path
        require(f.resolve() == f and ROOT in f.parents and f.is_file() and path not in seen, "unsafe member " + path)
        require(sha(f) == digest, "public file mismatch: " + path)
        seen.add(path)
    for directory in (ROOT / "portable", R1, RT, ROOT / "src/rsi_code"):
        for f in directory.rglob("*.py"):
            require(relative(f) in seen, "unlisted module " + relative(f))
    return len(seen)


def configure(nic=None, gpu=None, *, probe_gpu=True):
    require(not CONFIG.exists() and not CONFIG.is_symlink(), "site.local.json exists; review it rather than overwrite")
    cfg = read(ROOT / "configs/site.example.json")
    interfaces = sorted(p.name for p in Path("/sys/class/net").iterdir() if (p / "device").exists())
    cfg["local_interfaces"] = interfaces
    if nic:
        require(nic in interfaces, "unknown physical interface")
        cfg["nic"] = nic
    devices = []
    if probe_gpu:
        try:
            lines = subprocess.check_output(["nvidia-smi", "--query-gpu=index,uuid,name", "--format=csv,noheader"],
                                            text=True, timeout=8, stderr=subprocess.DEVNULL).splitlines()
            for line in lines:
                i, uid, name = map(str.strip, line.split(",", 2))
                if gpu is None or str(gpu) == i:
                    devices.append((uid, name))
        except (OSError, subprocess.SubprocessError):
            pass
    if gpu is not None:
        require(len(devices) == 1, "GPU unavailable")
    if len(devices) == 1:
        cfg["gpu_uuid"], cfg["gpu_name"] = devices[0]
    save(CONFIG, cfg)
    print("Configured", relative(CONFIG), "GPU detected:", len(devices) == 1, "NIC selected:", bool(nic))


def config():
    import ipaddress
    require(CONFIG.is_file() and CONFIG.resolve() == CONFIG, "run ./deploy.sh --configure first")
    cfg = read(CONFIG)
    require(cfg["schema"] == PROFILE and cfg["motion_authorized"] is False, "invalid portable scope")
    for key in ("nic", "robot_ipv4", "gpu_uuid", "vision_host"):
        require(key in cfg, "missing site key " + key)
    if cfg["nic"] is not None:
        require(re.fullmatch("[A-Za-z0-9_.-]{1,15}", cfg["nic"]) and
                cfg["nic"] in cfg["local_interfaces"], "bad interface")
    if cfg["robot_ipv4"] is not None:
        ip = ipaddress.IPv4Address(cfg["robot_ipv4"])
        require(ip.is_private and not ip.is_loopback and not ip.is_multicast and not ip.is_unspecified, "bad G1 address")
    if cfg["gpu_uuid"] is not None:
        require(re.fullmatch(r"GPU-[a-fA-F0-9]{8}(?:-[a-fA-F0-9]{4}){3}-[a-fA-F0-9]{12}", cfg["gpu_uuid"]), "bad GPU identity")
    if cfg["vision_host"] is not None:
        require(re.fullmatch("[A-Za-z0-9_.-]{1,128}",cfg["vision_host"]),"use a host alias without credentials")
    return cfg
