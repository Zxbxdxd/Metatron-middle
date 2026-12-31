"""Build-time G1 axis identity. No live configuration overrides."""
from pathlib import Path
import hashlib
import json

root = Path(__file__).resolve().parents[5]
source = (root/"data/hardware/put_cup-20261217/metatron/robot37.json").read_bytes()
if hashlib.sha256(source).hexdigest()!="7c882e56e2238830ed11dd0bea254c8c1c72251776c3e64c8363065391876f82":
    raise ValueError("changed Metatron axis registry")
cfg = json.loads(source)
for label,key in (("Kp","stiffness"),("Kd","damping"),("Effort","effort_limits")):
    data = cfg["control"][key]
    if len(data)!=29 or min(data)<=0:
        raise ValueError("invalid native physical limits")
    print("constexpr Row",label,"={",",".join(map(str,data)),"};")
print("constexpr const char* labels[29]={",",".join(json.dumps("robot_1/"+s) for s in cfg["joint_names"]),"};")
