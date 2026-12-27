"""Assemble only the pinned, shared sensor and guard code into a private build directory."""
import hashlib
import json
from pathlib import Path
import sys

here=Path(__file__).resolve().parent
host=here.parent/"g0001_field/host"
out=Path(sys.argv[1]).resolve(strict=True)
if out.parent!=here or not out.name.startswith(".build-"):
    raise RuntimeError("private_build_required")

def sealed(path,sha):
    raw=path.read_bytes()
    if hashlib.sha256(raw).hexdigest()!=sha:
        raise RuntimeError("unreviewed_input "+path.name)
    return raw.decode()

cfg=json.loads(sealed(here.parents[3]/"data/hardware/put_cup-20261217/metatron/robot37.json",
    "7c882e56e2238830ed11dd0bea254c8c1c72251776c3e64c8363065391876f82"))
names=cfg["joint_names"]
if len(set(names))!=29:raise ValueError("registry")
with (out/"axes.hpp").open("x") as f:
    print("#pragma once\n#include <array>",file=f)
    print("constexpr const char* axis_name[29]={"+",".join(map(json.dumps,names))+"};",file=f)
    for key,name in (("action_scale","ActionScale"),("pd_action_offset","ActionOffset")):
        values=cfg["control"][key]
        if len(values)!=29:raise ValueError("axis_size")
        print("constexpr std::array<float,29> "+name+"={"+",".join(str(float(x))+"f" for x in values)+"};",file=f)
source=sealed(host/"sensors.hpp","cd31a96cd0ee5bc38ab1638ea28727782a778b6ecbbf0b8a9bb2dddaa226cf99")
contract=sealed(host/"contract.hpp","048d6767b8d33836e3805d8cb74d0d5d7c984c111f6537d10242f41faa68b781")
def block(text,a,b):
    i=text.index(a)
    return text[i:text.index(b,i)]
# Keep the pinned DDS reader, but use this runtime's physical model and
# VIO acquisition policy. Never rewrite the old field release in place.
body=(source[:source.index("struct Vio {")]+'#include "vio_startup.hpp"\n'
      +block(source,"struct Source {","struct Projection {")+'#include "robot.hpp"\n'
      +source[source.index("struct Feedback {"):])
for old,new in (("vio.count>=5 && p.mapped<=s.arrival && p.received<=s.arrival",
                 "vio.pairable(s.arrival)"),
                ("pose.anchor(a,p);vio.commissioned=true;", "pose.anchor(a,p);vio.anchored(a.seq);")):
    if body.count(old)!=1:
        raise RuntimeError("unexpected_vio_alignment_site")
    body=body.replace(old,new)
check=block(contract,"struct Checks{","    void verify(const Batch")
check=check.replace("std::string_view(name)==labels[i]","std::string_view(name)==axis_name[i]")
check=check.replace("for(int b:{1,16})","for(int b:{k.pelvis,k.torso})")
check=check.replace("s?13:7",'mj_name2id(k.m,mjOBJ_BODY,s?"right_ankle_roll_link":"left_ankle_roll_link")')
body+='\nnamespace field {\n#include "gains.hpp"\n'
body+=block(contract,"constexpr Ns warmup_timeout","constexpr Ns handover_valid")
body+=block(contract,"struct Position{","struct Batch{")+check+"};\n"
body+=block(contract,"inline Low encode(","inline Hand glove(")+"\n}\n"
(out/"feedback.hpp").write_text(body)
