"""One-shot server on A4. No service socket, no background dispatch, no live robot."""
import contextlib
import fcntl
import json
import os
from pathlib import Path
import signal
import shutil
import struct
import subprocess as sp
import sys
import tempfile
import time
import zipfile
import io

base=Path(__file__).resolve().parent
sys.path.insert(0,str(base))
from rsi_sim2real import gpu0_bridge as bridge
GPU3="GPU-00000000-0000-0000-0000-000000000002"
from rsi_sim2real.io import sha,read,save
from rsi_sim2real.gpu0_bridge import require
ROOT=Path('/shared/site/runtime/rsi-code')
# Candidate-local restore directory on A4; no legacy/other-task directory is touched.
OLD=ROOT/'checks/onecode-coldseed-vision-a4-20261225'
NATIVE='f8fe45cdf84e5d0b29bc94c9011c6668b7e67929c550723ff803c29d41bb0a97'
EXTRA={'vessel':'2e4107e7ccb1c5bc056d6daaa8b8514e7ef19034a40eba0df8b607823de1e60a',
       'dish':'4e3366f7fc84ec5b8036098211d20e5782d3f1dda47c765ccd13f35504322219'}


def emit(info,body=b''):
    line=json.dumps(info,allow_nan=False).encode()
    sys.stdout.buffer.write(struct.pack('>II',len(line),len(body))+line+body)
    sys.stdout.buffer.flush()


def readn(n):
    buf=sys.stdin.buffer.read(n)
    require(len(buf)==n,'short frame or closed input')
    return buf


def models(path,cache):
    # The original GPU0 recipe adds two CAD labels before loading the provider.
    # Redirect only WAPR's mutable cache. Model code below setup is identical.
    native=(base/'native.py').read_text()
    import hashlib
    require(hashlib.sha256(native.encode()).hexdigest()==NATIVE,'provider mismatch')
    tag="WAPR_CACHE_DIR=part['cache_dir']"
    require(native.count(tag)==1,'unrecognized provider launcher')
    src=native.replace(tag,'WAPR_CACHE_DIR=str(W/"private-wapr")')
    provider=path/'native.py'
    provider.write_text(src)
    shutil.copytree(cache,path/'private-wapr')
    wanted=dict(read(base/'wapr.json')['assets']['assets'],**EXTRA)
    for name,h in wanted.items():
        file=OLD/'vision'/(name+'.obj')
        require(file.resolve().is_relative_to(ROOT) and sha(file)==h,'changed CAD '+name)
        shutil.copyfile(file,path/file.name)
    return provider,wanted


def resources(index,device,*,loading):
    args=['nvidia-smi','-i',str(index),'--query-gpu=uuid,memory.free,utilization.gpu',
          '--format=csv,noheader,nounits']
    gpu,free,usage=sp.check_output(args,text=True).strip().split(',')
    require(gpu==device,'unexpected remote GPU UUID')
    if loading:
        require(int(usage)<=10,'remote GPU utilization is high, no exposure requested')
        cgroup=Path('/sys/fs/cgroup')
        maximum=(cgroup/'memory.max').read_text().strip()
        current=int((cgroup/'memory.current').read_text())
        require(maximum=='max' or int(maximum)-current>=16*(1<<30),'insufficient host memory')
    return int(free)


def main():
    require(len(sys.argv)==2 and sys.argv[1]=='3','invalid remote GPU')
    index=int(sys.argv[1])
    device=GPU3
    bridge.local_base(base)
    require(base.parent==ROOT/'checks' and base.resolve()==base,'wrong A4 workspace')
    require(base.name.startswith('onecode-g3f-'),'not a private verification directory')
    # No eviction. Cooperate with any other instance of this independent reader.
    reserved=(base.parent/f'.onecode-p20f-gpu{index}.lock').open('a')
    fcntl.flock(reserved,fcntl.LOCK_EX|fcntl.LOCK_NB)
    processes=sp.check_output(['nvidia-smi','-i',device,'--query-compute-apps=pid',
                               '--format=csv,noheader,nounits'],text=True)
    require(not processes.strip(),f'remote GPU{index} is busy, skipped before exposure')
    require(not (base/'claimed.json').exists(),'one invocation only')
    save(base/'claimed.json',dict(at_ns=time.time_ns(),pid=os.getpid()))
    remote=read(base/'payload.json')
    for name,sig in remote.items():
        require((base/name).resolve().is_relative_to(base) and sha(base/name)==sig,'payload changed')
    require(sha(OLD/'inputs.json')=='9a313c2fcb3a442be24052b458e192a53cd0945e1448d00e8419caee225c4661',
            'remote release is different')
    free=resources(index,device,loading=True)
    require(free>=14336,'insufficient GPU headroom')
    require(shutil.disk_usage(base).free>8*(1<<30),'insufficient private scratch')
    cfg=read(ROOT/'vision/config.json')
    cache=Path(cfg['wapr']['cache_dir']).resolve(strict=True)
    require(cache.is_relative_to('/shared/site') and cache.is_dir(),'wrong WAPR cache')
    receipts={};procs={};codes={}
    os.environ.update(TMPDIR=str(base),PYTHONDONTWRITEBYTECODE='1',XDG_CACHE_HOME=str(base/'cache'),
                      CUDA_CACHE_PATH=str(base/'cuda'),HF_HUB_OFFLINE='1',TRANSFORMERS_OFFLINE='1',
                      TORCH_HOME=str(base/'torch'))
    with tempfile.TemporaryDirectory(dir=base,prefix='private-') as tmp:
        provider,wanted=models(Path(tmp),cache)
        result=None;archive=None
        try:
            for role in ('sam3','wapr'):
                with (base/(role+'.log')).open('xb') as err:
                    proc=procs[role]=sp.Popen(['python3','-B',str(provider),role],cwd=base,
                       stdin=sp.PIPE,stdout=sp.PIPE,stderr=err,
                       env=dict(os.environ,CUDA_VISIBLE_DEVICES=device))
                info,_=bridge.receive(proc)
                actual=info['assets']
                expected=read(base/(role+'.json'))['assets']
                require(info['device']==device and info['role']==role and
                        actual['weights']==expected['weights'],'weights or GPU changed')
                if role=='wapr':
                    require(actual['assets']==wanted,'wrong geometry')
                receipts[role]=info
            ready=dict(event='ready',roles=receipts,scope=base.name,provider_original=NATIVE,
                       provider_cache_isolated=sha(provider),gpu=device,
                       free_mib_before=free,gpu_index=index,free_mib_loaded=resources(index,device,loading=False))
            save(base/'boot.json',ready)
            emit(ready)
            n,a,b,c=struct.unpack('>4I',readn(16))
            require(0<n<=65536 and all(0<i<=12000000 for i in (a,b,c)),'invalid transfer')
            request=json.loads(readn(n))
            require(set(request)=={'chair','desk'},'unexpected classes')
            folder=Path(tmp)/'jobs'/'grip'/'approach'
            folder.mkdir(parents=True,exist_ok=False)
            for name,size in zip(('rgb.png','depth.npz','camera.json'),(a,b,c)):
                (folder/name).write_bytes(readn(size))
            with contextlib.redirect_stdout(sys.stderr):
                receipt=bridge.infer(Path(tmp),procs,dict(folder='grip/approach',classes=request))
            result=dict(event='frame',**receipt,scope=base.name,gpu=device,exposures=1,
                        camera_hash=sha(folder/'camera.json'))
            save(base/'inference.json',result)
            buf=io.BytesIO()
            with zipfile.ZipFile(buf,'w',compression=zipfile.ZIP_DEFLATED) as z:
                for name in ('sam3.json','wapr.json','masks.npz'):
                    z.write(folder/name,name)
            archive=buf.getvalue()
            emit(result,archive)
        finally:
            for proc in procs.values():
                try:proc.stdin.close()
                except BrokenPipeError:pass
            for role,proc in procs.items():
                try:codes[role]=proc.wait(timeout=12)
                except sp.TimeoutExpired:
                    proc.terminate()
                    try:codes[role]=proc.wait(timeout=5)
                    except sp.TimeoutExpired:
                        proc.kill();codes[role]=proc.wait()
    closed=dict(event='closed',scope=base.name,worker_returncodes=codes,exposures=int(result is not None),
        private_cache_present=Path(tmp).exists(),frame_present=(Path(tmp)/'jobs').exists(),gpu=device)
    save(base/'closed.json',closed)
    emit(closed)


if __name__=='__main__':
    def halt(signum,frame):
        raise RuntimeError('provider interrupted')
    signal.signal(signal.SIGTERM,halt)
    try:main()
    except Exception as exc:
        import traceback
        traceback.print_exc()
        emit(dict(error=str(exc)[:500]))
        sys.exit(1)
