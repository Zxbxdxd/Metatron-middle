"""Explicitly dispatch a single, digest-bound simulation with the existing simulation group launcher."""
from pathlib import Path
import json
import os
import subprocess
from common import PROJECT,ROOT,ensure,signature

def run(info,program,plan_only):
    origin=PROJECT/"runs"/info["bound_simulation_run"]
    binding=json.loads((origin/"binding.json").read_bytes())
    ensure(binding["program"]==program.version and binding["simulation_only"] and not binding["robot_output"]
           and binding["attempts"]==1 and binding["gpu"]==7 and binding["server"]=="A4","wrong_simulator_binding")
    seed=str(binding["seed"])
    current=PROJECT/"candidates/ready_grip"
    ensure(signature(current/"onecode.json")==binding["program_file"] and
           signature(current/"tools.json")==info["tools_file_sha256"],"simulation_source_has_moved")
    # The low-numbered slots belong to the main simulation series. The
    # original serial lock and exclusive mkdir remain authoritative.
    runs=PROJECT/"runs"
    slot=next((f"g{i:04d}" for i in range(8100,9000) if not any(runs.glob(f"r3-g{i:04d}-*"))),None)
    ensure(slot and not (PROJECT/"stop").exists(),"simulation_stopped_or_no_slot")
    env=dict(os.environ,RSI3_GRIP_START=program.document["view_ready"]["natural_start"])
    def command(action):
        return ["/bin/bash","ready_grip/try.sh",action,slot,seed,"--version",program.version]
    proof=subprocess.run(command("plan"),cwd=PROJECT,env=env,stdout=subprocess.PIPE,check=True,text=True)
    row,=[json.loads(l[5:]) for l in proof.stdout.splitlines() if l.startswith("PLAN ")]
    ensure(row["program"]==program.version and row["attempts"]==1 and row["simulation_only"] and
           not row["robot_output"] and not row["restore"] and not row["automatic_dispatch"] and
           row["tool_contract"]==info["tool_contract"] and row["gpu"]==7 and
           row["view_ready"]==program.document["view_ready"] and row["seed"]==int(seed) and
           row["run"]==f"r3-{slot}-{seed}","simulation_plan_mismatch")
    print("一次独立仿真",row["run"],"A4 GPU7，原项目串行锁与暂停策略生效。只使用该包对应的程序与初态。",flush=True)
    if plan_only:
        print("计划已核对，未派发。")
        return 0
    result=subprocess.run(command("run"),cwd=PROJECT,env=env)
    out=runs/row["run"]
    if (out/"scope-closed.json").exists() and (out/"job/receipt/result.json").exists():
        print("新仿真回执",out/"job/receipt/result.json")
        record=json.loads((out/"job/receipt/result.json").read_bytes())
        print("独立判定",record.get("accepted"),"停止原因",record.get("stopped"))
        if result.returncode==0:
            ensure(record.get("accepted") is True and record.get("robot_output") is False,
                   "unverified_terminal")
    return result.returncode

