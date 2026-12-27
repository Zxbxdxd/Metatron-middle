"""Restore the five saved numeric streams without borrowing later hand or VIO measurements."""
from pathlib import Path
import hashlib,json,sys
import numpy as np

ROOT=Path(__file__).resolve().parents[4]
SRC=Path(__file__).resolve().parent
ARCH=ROOT/'data/hardware/chair-passive-v6-20261223-88KY2H7T'
HOLD=ROOT/'data/hardware/chair-handoff-review-20261223-kHLjXM9D'
CODES=('c1040','c1042','c1257','c1301a','c1301b')
def read(p):return json.loads(Path(p).read_bytes())
def sha(p):
    h=hashlib.sha256()
    with Path(p).open('rb') as f:
        for b in iter(lambda:f.read(1<<20),b''):h.update(b)
    return h.hexdigest()
def save(p,x):
    def enc(a):
        if isinstance(a,np.ndarray):return a.tolist()
        if isinstance(a,np.generic):return a.item()
        if isinstance(a,Path):return str(a)
        raise TypeError(type(a))
    Path(p).write_text(json.dumps(x,default=enc,allow_nan=False,indent=2,ensure_ascii=False)+'\n')
def need(b,why):
    if not b:raise RuntimeError(why)
def verify():
    for file in [HOLD/'active.sha256',ARCH/'delivery.sha256']:
        for l in file.read_text().splitlines():
            code,path=l.split('  ',1)
            need(sha(ROOT/path)==code,'pinned input changed '+path)
    need('live 已暂停' in (ROOT/'chair_phase1.sh').read_text(),'suspended entry required')
def pack(code,dst):
    need(code in CODES,'invalid tape')
    meta=read(ARCH/'tapes'/(code+'.json'));src=Path(meta['source'])
    need(sha(src/'inputs.sha256')==meta['inputs'],'changed input manifest')
    for item in (src/'inputs.sha256').read_text().splitlines():
        dig,name=item.split('  ',1)
        need(sha(src/name)==dig,'changed capture '+name)
    state=src/'states';body=[];hands=[];poses=[];old=0
    def records(p):
        with p.open() as stream:
            for l in stream:yield json.loads(l)
    for f in records(state/'body.jsonl'):
        a,t=f['dds_arrival_ns'],f['ns']
        lag=f['queue_delay_lower_ns']-(t-a)
        need(f['seq']==len(body)+1 and a<=t<=f['ready_ns'] and lag>=0 and not f['queue_lost']
             and f['mode_pr']==0 and f['tracker']=='vio-xyz-unitree-imu/v6','source validation')
        body.append(((f['seq'],f['tick'],f['dds_source_ns'],a,lag,f['mode_machine'],f['mode_pr'],t,f['ready_ns']),
            (*f['root_xyzw'],*f['root_gyro'],*f['root_acc'],*f['q_measured'],*f['dq'],*f['tau_est'])))
        if f['vio_ns'] and old!=f['vio_ns']:
            need(old<f['vio_ns'] and 0<f['mapped_ns']<=f['vio_receive_ns']<=f['ready_ns'],'VIO order')
            old=f['vio_ns']
            poses.append(((old,f['mapped_ns'],f['vio_receive_ns'],f['vio_publish_age_ns'],f['vio_count'],f['vio_source_gap_ns'],f['vio_arrival_gap_ns'],f['resets']),
                          (*f['vio_xyz'],*f['vio_xyzw'])))
    for h in records(state/'hands.jsonl'):
        need(h['side'] in ('left','right') and h['ns']==h['receive_ns']-h['queue_delay_lower_ns'],'hand')
        hands.append(((h['receive_ns'],h['source_ns'],h['queue_delay_lower_ns'],h['seq'],int(h['side']=='right')),
                      (*h['q'],*h['dq'],*h['tau_est'])))
    hands.sort(key=lambda h:h[0][0])
    need(len(poses)>5 and len(body)>6000 and len(hands)>500,'short capture')
    def rows(items,a,b):
        v=np.array(items,dtype=[('stamp','<i8',a),('value','<f8',b)])
        need(np.isfinite(v['value']).all(),'nonfinite archive')
        return v
    b,p,h=rows(body,9,97),rows(poses,8,7),rows(hands,5,18)
    need(np.all(np.diff(b['stamp'][:,3])>=0) and np.all(np.diff(b['stamp'][:,2])>0) and
         np.all(np.diff(p['stamp'][:,2])>=0) and np.all(np.diff(p['stamp'][:,1])>0),'time regression')
    for k in (0,1):
        side=h['stamp'][h['stamp'][:,4]==k]
        need(np.all(np.diff(side[:,0])>0) and np.all(np.diff(side[:,3])>0),'hand regression')
    dest=dst/(code+'.bin')
    with dest.open('xb') as fp:
        np.array([40020261223,len(b),len(p),len(h),meta['first_ns']],dtype='<i8').tofile(fp)
        for block in (b,p,h):block.tofile(fp)
    return dict(body=len(b),pose=len(p),hand=len(h),begin=meta['first_ns'],original=meta['inputs'],sha=sha(dest),
                first_arrival=int(b['stamp'][0,3]),last_arrival=int(b['stamp'][-1,3]),support=meta['support'])
def prepare(dst):
    verify()
    dst.mkdir(parents=True,exist_ok=False)
    out={code:pack(code,dst) for code in CODES}
    save(dst/'inventory.json',out)
    return out
if __name__=='__main__':print(prepare(Path(sys.argv[1])))
