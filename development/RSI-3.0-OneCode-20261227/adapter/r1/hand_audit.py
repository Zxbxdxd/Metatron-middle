"""Check each independent Revo2 write against the paired body commit.
Record a possible unmatched *last* pair without ever accepting it as progress.
"""
from __future__ import annotations
from itertools import accumulate


def check(condition,why):
    if not condition:raise ValueError(why)


def verify(task,rows,grip,approval,*,last_body=None):
    n=len(grip)
    attempted=task["finger_attempts"]
    returned=task["finger_returns"]
    unknown=task["finger_unknown"]
    done=task["grip_committed"]
    check(type(unknown) is bool and type(done) is bool and
          type(attempted) is int and type(returned) is int and
          2*n<=returned<=attempted<=2*n+2 and attempted-returned<=1 and
          len(rows)==attempted+returned,"finger_ledger_count")
    check((not unknown and attempted==returned) or (unknown and attempted>2*n),"finger_result_mismatch")
    if not approval:
        check(not (attempted or n or done or unknown),"finger_without_approval")
        lengths=[0]*5
    else:
        lengths=approval["lengths"]
        check(len(lengths)==5 and all(type(x) is int and x>0 for x in lengths)
              and sum(lengths)==approval["count"] and n<=sum(lengths)
              and done==(n==sum(lengths)),"grip_plan_length")
    cumulative=list(accumulate(lengths))
    phases=[0]*5
    for i,row in enumerate(grip):
        check(row[0]==3 and row[1]==approval["token"] and row[2]==i,"unpaired_grip_motion")
        phases[next(p for p,k in enumerate(cumulative) if i<k)]+=1
    check(task["grip_phases"]==phases,"finger_phases")
    tail=[]
    previous=0
    for i in range(attempted):
        pair,side=divmod(i,2)
        p=next((j for j,k in enumerate(cumulative,1) if pair<k),None)
        check(p is not None,"finger_after_secure")
        if pair<n:
            basis=grip[pair][3];body_at=grip[pair][5]
        else:
            check(last_body and (not n or last_body[0]>grip[-1][3]) and
                  (not n or last_body[1]>grip[-1][5]) and
                  last_body[1]>0 and not done,"missing_body_for_finger_tail")
            basis,body_at=last_body
        begin=rows[2*i]
        check(begin[:4]==(basis,p,pair,side) and begin[5]==0 and
              body_at<=begin[4]<body_at+2_500_000 and begin[4]>=previous,"finger_dispatch_identity")
        reply=i<returned
        confirmed=reply and not (i==attempted-1 and unknown)
        if reply:
            end=rows[2*i+1]
            check(begin[:5]==end[:5] and end[5]>=begin[4],"finger_return_identity")
            previous=end[5]
            if confirmed:check(end[5]-body_at<2_500_000,"unreviewed_late_finger")
        if pair==n:
            tail.append(dict(side=("left","right")[side],phase=p,at_step=pair+1,
                 body_basis_seq=basis,api_returned=reply,uncertain=not confirmed))
    check(len(tail)<=1 or unknown,"missing_completed_grip_row")
    return dict(verified=not unknown and not tail,verified_pairs=n,
                submitted=attempted,returned=returned,tail=tail,
                incomplete_pair=bool(tail),delivery_unknown=unknown,
                complete_plan=done,physical_acceptance=None)

