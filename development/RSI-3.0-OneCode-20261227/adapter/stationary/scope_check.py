"""Use the unchanged v2 cell and offline ports. Deny all motion outside a single fixture grip."""
import sys
from checks import verify as original
sys.addaudithook(original.offline)
from bridge3.contracts import CHAIR, PROJECT, Contract, digest, read
from bridge3.ports import Memory, Recording
from bridge3.session import Session
from checks.runner import execute, fixture_session
from checks.history import frames
from diagnose import sha, need, encode

def examine(label):
    run=PROJECT/"runs/r3-c0006-13316"
    c=Contract(CHAIR,public_run=run)
    seen=[]
    def confirm(scope):
        need(type(s.port) in (Memory,Recording) and not s.scenario["robot_output"]
             and s.scenario["simulation_only"], "unexpected physical service")
        seen.append(scope["tool"])
        if (len(seen)==1 and label!="refused" and scope["tool"]=="move_bimanual"
              and scope["phase"]=="free" and scope["action_epoch"]==0 and scope["sequence"]==3
              and scope["session"]==s.session and scope["program"]==c.program.version
              and scope["frame"]==s.frame and scope["plan"]["sequence"]==2
              and scope["request"]==digest(dict(plan_id=scope["plan"]["argument"]))):
            return digest(scope)
        return None
    if label=="original":
        folder=run/"job/receipt"
        need(sha((folder/"closed.json").read_bytes())=="f03c112cafa070ebe1a344e288f81918b75ef75396fe9dced13024a6042eecb2"
             and sha((folder/"tools.json").read_bytes())==read(folder/"closed.json")["files"]["tools.json"],"archive")
        rows=read(folder/"tools.json")
        captured=frames(folder,c.spec.name,rows)
        s=Session(c,Recording(c.spec,rows,rgb_frames={x["id"]:x["frame_s"] for x in captured}),confirm=confirm)
    else:
        s=fixture_session(c,case="reposition" if label=="reposition" else "nominal",confirm=confirm)
    host=execute(c,s)
    original.validate_journal(s.journal)
    entered=[e["tool"] for e in s.journal if e["scoped_service_entered"]]
    denied=s.journal[-1]
    need(not denied["called"] and not denied["confirmed"] and denied["dispatch"]=="none"
         and denied["reason"]=="confirmation_missing_or_expired"
         and all(not e["device_connected"] and not e["physical_commands"] for e in s.journal), "unexpected dispatch")
    nominal=label=="nominal"
    need(host["status"]=="failed" and host["exposures"]==1 and
         entered==(["move_bimanual"] if nominal else []) and
         seen=={"nominal":["move_bimanual","push_bimanual"],"refused":["move_bimanual"],
                "original":["change_stance"],"reposition":["change_stance"]}[label],
         "stationary scope changed")
    cause=(host["cells"][-1]["exception"] or "").strip().splitlines()
    if nominal:
        need(host["host_failure"]=="cell_postcondition" and host["cell_outcome"]["phase"]=="push"
             and host["cell_outcome"]["status"]=="blocked","push was not blocked")
    else:
        need(host["host_failure"]=="cell_exception" and cause[-1].endswith("UnitFailure: motion_declined"),
             "host failure changed")
    return dict(source=s.port.kind,program=c.program.version, review=seen, mock_motion_entries=entered,
                host_status=host["status"], host_failure=host["host_failure"], cell_outcome=host["cell_outcome"],
                exception=cause[-1] if cause else None,encountered=[e["tool"] for e in s.journal],
                local_denial=denied["tool"], denied_reason=denied["reason"], denied_dispatch=denied["dispatch"],
                exposure_count_in_fixture=host["exposures"], physical_commands=0)


if __name__=="__main__":
    cases={k:examine(k) for k in ("original","nominal","refused","reposition")}
    need(not original.BLOCKED,"offline boundary")
    sys.stdout.write(encode(dict(schema="chair3-scope-replay/1",cases=cases,
                                 simulated_only=True, hardware_ready=False, field_actions=0)))
