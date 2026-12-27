"""Exact integer phase sweep. Permits even sample reuse to obtain an optimistic bound only."""
from evidence import *
from collections import defaultdict
P=2_500_000

def sweep(arrival,expiry,epoch,reserve,count=2399,period=P):
    # A body sample can serve slot s only if max(s,arrival)+reserve < min(s+P,expiry).
    # Hence possible integer starts for each sample are [arrival-P+reserve+1, expiry-reserve).
    # Union first. Each complete period in that union covers every start phase once.
    intervals=[]
    for a,b in zip(arrival,expiry):
        a=int(a);b=int(b)
        if a+reserve>=b:continue
        lo=max(0,a-epoch-period+reserve+1);hi=min(period*count,b-epoch-reserve)
        if hi<=lo:continue
        need(not intervals or intervals[-1][0]<=lo,'arrival regression')
        if intervals and intervals[-1][1]>=lo:intervals[-1][1]=max(intervals[-1][1],hi)
        else:intervals.append([lo,hi])
    changes=defaultdict(int);changes[0]=0;whole=0
    for lo,hi in intervals:
        q,r=divmod(hi-lo,period)
        whole+=q
        a=lo%period
        if not r:continue
        changes[a]+=1
        if a+r<=period:changes[a+r]-=1
        else:changes[period]-=1;changes[0]+=1;changes[a+r-period]-=1
    active=whole;missing=[]
    for t,change in sorted(changes.items()):
        if t>=period:break
        active+=change
        need(0<=active<=count,'invalid phase total')
        missing.append((count-active,t))
    best,when=min(missing)
    return dict(slots=count,period_ns=period,reserve_ns=reserve,minimum_empty_slots=best,
                earliest_minimum_phase_ns=when,worst_empty_slots=max(missing)[0],
                original_phase_empty=missing[0][0],phase_events=len(missing))

def test():
    # Exhaustively check the endpoint algebra on many small integer examples.
    rng=np.random.default_rng(77)
    for _ in range(300):
        p=int(rng.integers(3,32));n=int(rng.integers(1,20));r=int(rng.integers(p))
        arrivals=np.sort(rng.integers(0,(n+2)*p,size=32))
        end=arrivals+rng.integers(-1,p+1,size=32)
        result=sweep(arrivals,end,p,r,n,p)
        phases=np.arange(p)[:,None,None];starts=p+phases+p*np.arange(n)[None,:,None]
        empty=(~np.any(np.maximum(starts,arrivals)+r<np.minimum(starts+p,end),axis=2)).sum(axis=1)
        need(min(empty)==result['minimum_empty_slots'] and max(empty)==result['worst_empty_slots'] and
             np.argmin(empty)==result['earliest_minimum_phase_ns'] and empty[0]==result['original_phase_empty'],'phase sweep differs from brute force')
def analyze(folder,inputs=None):
    verify();test();output={}
    inputs=inputs or folder
    for name in CODES:
        item=read(inputs/'tapes/inventory.json')[name]
        src=inputs/'tapes'/(name+'.bin')
        need(sha(src)==item['sha'],'changed capture')
        with src.open('rb') as file:
            tag,n,_,_,epoch=np.fromfile(file,dtype='<i8',count=5)
            rows=np.fromfile(file,dtype=[('clock','<i8',9),('payload','<f8',97)],count=n)
        clock=rows['clock'];arrival=clock[:,3];expiry=arrival-clock[:,4]+P
        # Compare the same number of complete windows for every phase and
        # exclude the observations at the uneven capture stop boundaries.
        count=2395
        need(tag==40020261223 and arrival[-1]-epoch>(count+1)*P and epoch-arrival[0]>P,'insufficient edges')
        desc=dict(optimistic=sweep(arrival,expiry,epoch,0,count),
            reserved=sweep(arrival,expiry,epoch,500000,count))
        output[name]=desc;print(name,desc['optimistic']['minimum_empty_slots'],desc['reserved']['minimum_empty_slots'])
    save(folder/'phase-bound.json',dict(inputs='recorded callback and relative backlog only',allow_repeat_for_bound_only=True,
        coverage_phase_ns=[0,P-1],integer_bruteforce_checks=300,sources=output))
if __name__=='__main__':analyze(Path(sys.argv[1]))
