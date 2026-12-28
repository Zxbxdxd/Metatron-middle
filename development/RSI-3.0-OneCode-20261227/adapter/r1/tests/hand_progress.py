"""Pure data checks, no IO or hand command objects."""
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from hand_audit import verify


def deny(*args,**kw):
    try:verify(*args,**kw)
    except ValueError:return
    raise AssertionError("accepted inconsistent finger evidence")


def main():
    lengths=[136,169,69,32,18]
    permit={"lengths":lengths,"token":55,"count":sum(lengths)}
    rows=[]
    history=[]
    phases=[0]*5
    def status(unknown=False):
        return dict(finger_attempts=(len(rows)+1)//2,finger_returns=len(rows)//2,
                    finger_unknown=unknown,grip_committed=len(history)==sum(lengths),grip_phases=phases[:])
    assert verify(status(),rows,history,None)["verified"]
    cases=0
    for stage,n in enumerate(lengths,1):
        for _ in range(n):
            index=len(history)
            seq=200+index*20
            at=(seq+10)*1_000_000
            last=(seq,at)
            tick=(3,55,index,seq,seq+9,at)
            for side in (0,1):
                start=(seq,stage,index,side,at+200_000+side*800_000,0)
                rows.append(start)
                half=verify(status(True),rows,history,permit,last_body=last)
                assert not half["verified"] and half["verified_pairs"]==index and half["incomplete_pair"]
                assert half["tail"][-1]["uncertain"] and not half["tail"][-1]["api_returned"]
                if index in (0,136,395):deny(status(False),rows,history,permit,last_body=last)
                rows.append((*start[:5],start[4]+200_000))
                delayed=verify(status(True),rows,history,permit,last_body=last)
                assert delayed["tail"][-1]["uncertain"] and delayed["tail"][-1]["api_returned"]
                if side==0:
                    one=verify(status(),rows,history,permit,last_body=last)
                    assert not one["delivery_unknown"] and not one["verified"] and one["incomplete_pair"]
                    assert one["tail"][0]["side"]=="left"
                else:
                    deny(status(),rows,history,permit,last_body=last)
                cases+=3
            history.append(tick);phases[stage-1]+=1
            assert verify(status(),rows,history,permit)["verified"]
            cases+=1
    confirmed=verify(status(),rows,history,permit)
    assert confirmed["verified_pairs"]==424 and confirmed["complete_plan"] and not confirmed["tail"]
    deny(status(),rows,history,None)
    deny(status(True),rows,history,permit)
    for change in ((2,1),(3,0),(5,42),(4,2)):
        altered=rows.copy()
        dirty=list(altered[-2]);dirty[change[0]]=change[1]
        altered[-2]=tuple(dirty)
        deny(status(),altered,history,permit)
    print("PASS",cases,"prefix, partial pair, uncertain and confirmed paths on all five synthetic segments")


if __name__=="__main__":main()

