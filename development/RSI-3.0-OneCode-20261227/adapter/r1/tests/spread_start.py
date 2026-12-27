"""Archived body/IMU geometry only. No DDS, device, command or camera."""
import json
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import entry, binding, ready_service, standing_spread
from common import ROOT, np, site, signature, SPREAD_TICKS
from field_host import TRACE

PINS={
    "ao5s78k3": ("3b8a936c1e4d49873aa2bcb429083ad63668848badbb95711e804fc9e992fd99",
                 "3a993f61aa01b0027cad3bf7a61ec53e4b2d1099442e2ec9526d74d6d341710c"),
    "43mv2yd_": ("3a9ccf381d8b10f28d9e495708e1a1533da10c84fd39eb5ca23256a5e506dbf5",
                  "1656c3f3a1747e653c5f38aeac731488d9d160ae3cc68b0600258bbfb7bae177")}


def record(bundle,name):
    d=ROOT/("data/hardware/chair3-preflight-s0-"+name)
    assert (signature(d/"receipt.json"),signature(d/"states.txt"))==PINS[name]
    receipt=json.loads((d/"receipt.json").read_bytes())
    assert signature(d/"writes.bin")==receipt["audit"]["files"]["writes.bin"]
    assert receipt["spread_requested"] and not any(receipt["motion_counts"])
    lanes=site.diagnose.parse((d/"states.txt").read_bytes(),0,10**19)
    fingers=np.array([x for k in ("L","R") for x in lanes[k][-1][5::4]],float)
    first=receipt["initialization"]["body_sequence"]
    settle=standing_spread.Settle()
    prior=0
    for row in TRACE.iter_unpack((d/"writes.bin").read_bytes()):
        if row[0] not in (1,2) or row[2]<first or row[5]-prior<50_000_000:continue
        prior=row[5]
        s=dict(seq=row[2],mapped=prior,imu=np.array(row[-7:]),q=np.array(row[13:42]),
               dq=np.array(row[42:71]),root=np.array([0.,0.,.78]),velocity=np.zeros(3),
               rates=np.zeros(12),fingers=fingers)
        p=ready_service.new_robot(bundle,s)
        if not settle.records:
            assert s["seq"]==first
            k=p.prepare().k
        ready=settle.observe(standing_spread.support_sample(p,k))
        if s["seq"]==first or ready:
            p.prepare()
            s["anchor"]=p.walker.measured()[0]
            checks=[]
            try:
                result=standing_spread.plan(p,s,assessment_log=checks.append)
            except ValueError:
                assert not ready and name=="43mv2yd_" and checks[0]["issues"]==["support_margin"]
            else:
                assert checks[0]["feasible"] and result.public["ticks"]==SPREAD_TICKS
            if s["seq"]==first:
                initial=checks[0]
                if name=="ao5s78k3":
                    proof=initial["natural_departure"]
                    assert proof["mode"]=="verified_clear_sweep" and not proof["pairs"]
                    assert proof["zero_checks"] and all(x["cleared"] for x in proof["zero_checks"])
            if ready:
                assert checks[0]["feasible"]
                delay=(s["mapped"]-settle.records[0]["mapped_ns"])/1e9
                assert .5<=delay<10
                if name=="43mv2yd_":
                    assert delay>4 and any((a["verified_lower_bound_mm"] or 0)>0
                                for a in checks[0]["natural_departure"]["start_pairs"])
                return dict(record=name,initial=initial,wait_s=delay,matched_sample=settle.records[-1],
                            after_settle=checks[0],predicted_outward_mm=result.public["predicted_outward_mm"])
    raise AssertionError("no eligible window")


def negatives():
    from view_clearance import opening
    ok=lambda _:True
    assert opening([{},{}],2,ok)[1]=="unverified_start_pair"
    assert opening([{},{}],2,ok,all_zeros_separated=True)[1] is None
    assert opening([{}, {1:0.}],2,ok,all_zeros_separated=True)[1]=="new_or_returning_pair"
    assert opening([{1:0.},{}],2,ok,all_zeros_separated=True)[1]=="unverified_start_pair"
    assert opening([{1:.0004},{1:.0002},{}],3,ok)[1]=="unverified_or_closing_pair"
    stable=standing_spread.Settle()
    for seq in range(50):
        m=5.9 if seq%6==0 else 30.
        assert not stable.observe(dict(seq=seq,mapped_ns=seq*50_000_000,quiet=True,
                                       static_margin_mm=m,sole_gap_mm=0.))
    assert not stable.observe(dict(seq=51,mapped_ns=4_000_000_000,quiet=True,
                                    static_margin_mm=30.,sole_gap_mm=0.))


if __name__=="__main__":
    b=binding.verify_local()
    negatives()
    print(json.dumps(dict(scope="geometry_only",device_contacted=False,motion=False,physical_acceptance=None,
        assumptions="Saved body and IMU snapshots at approximately 50 ms intervals. Preflight finger values, fixed translation, zero base velocity, measured FK as reference. No exact preview sample in these runs.",
        cases=[record(b,name) for name in PINS]),indent=2,allow_nan=False))

