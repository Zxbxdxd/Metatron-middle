"""Explicit one-use g0001 Insight9 transfer. Only the isolated vision pair on A4 GPU3."""
import hashlib
import io
import json
from pathlib import Path
import re
import struct
import subprocess as sp
import tarfile
import time
import uuid
import zipfile
from policy import ROOT,site,ensure as need,HERE
from planning import bindings,DEPLOY,read
import a4_gpu3
from a4_gpu3 import transport as ssh
from gpu_wait import wait_gpu

BASE=ROOT/"data/parallel/onecode20-chair-adapt-20261223/inputs"
FROZEN=DEPLOY/"runtime"
CHECKS="/shared/zxb-1/runtime/rsi-code/checks"
digest=site.fingerprint
save=site.save

NATIVE='f8fe45cdf84e5d0b29bc94c9011c6668b7e67929c550723ff803c29d41bb0a97'


def payload():
    src=BASE/'parents/v6/data/validation/visual-tolerance-20261221/vision/native.py'
    marker='    raw={k:trimesh.load(str(v),process=False) for k,v in meshes.items()}'
    source=src.read_text()
    need(source.count(marker)==1,'registry')
    new=source.replace(marker,"    meshes.update(vessel=W/'vessel.obj',dish=W/'dish.obj')"+chr(10)+marker)
    need(hashlib.sha256(new.encode()).hexdigest()==NATIVE,'formal provider setup')
    items={'native.py':new.encode(),'remote_vision.py':(HERE/'vision_worker.py').read_bytes()}
    for role,pin in (("sam3","c22ea9301087da05f5df536c82dcef00451ce24e9f8b1b87d3a8261c2ebcb236"),
                     ("wapr","e9182f4399348414378fde87cf61cc65cff86fbd329e9e7ba845ebefa4b39171")):
        item=BASE/'parents/provenance'/(role+'.json')
        need(digest(item)==pin,"vision_role_"+role)
        items[role+".json"]=item.read_bytes()
    for name in ('__init__.py','io.py','gpu0_bridge.py'):
        rel='rsi_sim2real/'+name
        items[rel]=(FROZEN/rel).read_bytes()
    signatures={k:hashlib.sha256(v).hexdigest() for k,v in items.items()}
    items['payload.json']=json.dumps(signatures).encode()
    packed=io.BytesIO()
    with tarfile.open(fileobj=packed,mode='w') as z:
        for name,data in items.items():
            entry=tarfile.TarInfo(name)
            entry.mode=0o600
            entry.size=len(data)
            z.addfile(entry,io.BytesIO(data))
    return signatures,packed.getvalue()


class Once:
    def __init__(self,out):
        self.index=None
        self.gpu=None
        self.out=out
        self.scope='onecode-g3f-'+uuid.uuid4().hex[:14]
        self.used=False
        self.proc=None
        self.closed=None
        self.received=False
        self.bridge=bindings().signals_rgbd
        from rsi_sim2real import gpu0_bridge
        self.receive=gpu0_bridge.receive

    def __enter__(self):
        need(re.fullmatch('onecode-g3f-[a-f0-9]{14}',self.scope),'session')
        dest=CHECKS+'/'+self.scope
        self.transport=ssh()
        probes=[]
        try:
            need(wait_gpu(30,probes),'A4_GPU_unavailable')
            choice=a4_gpu3.read()
            need(choice.get('available'),'A4_GPU_unavailable')
            self.index,self.gpu=choice['index'],choice['uuid']
        finally:
            save(self.out/'gpu-wait.json',dict(readings=probes,lease=False))
        sums,blob=payload()
        save(self.out/'remote-input.json',dict(scope=self.scope,files=sums,host='A4',gpu=self.gpu,gpu_index=self.index))
        print('远端一次性视觉进程',self.scope,'GPU',self.index,flush=True)
        sp.run([*self.transport,'umask 077 && mkdir '+dest+' && cd '+dest+' && tar -xf -'],input=blob,
               timeout=35,check=True)
        t=time.monotonic()
        self.err=(self.out/'remote.log').open('xb')
        self.proc=sp.Popen([*self.transport,'umask 077 && cd '+dest+' && exec timeout -k 20 300 nice -n 10 python3 -I -B -u remote_vision.py '+str(self.index)],
                           stdin=sp.PIPE,stdout=sp.PIPE,stderr=self.err)
        try:
            boot,_=self.receive(self.proc)
            need(boot['event']=='ready' and boot['scope']==self.scope and
                 boot['gpu']==self.gpu and boot['gpu_index']==self.index and
                 boot['provider_original']==NATIVE,'bad remote readiness')
            for role in ('sam3','wapr'):
                item=boot['roles'][role]
                expected=read(BASE/'parents/provenance'/(role+'.json'))
                need(item['device']==self.gpu and item['assets']['weights']==expected['assets']['weights'],
                     'weights or GPU differ')
            save(self.out/'remote-boot.json',dict(boot,launch_wall_s=time.monotonic()-t))
            print('远端模型和权重已核对，两路共用一次 RGB-D 观测。',flush=True)
            return self
        except BaseException:
            self.__exit__(True,None,None)
            raise

    def request(self,path,keys):
        known={'chair','desk','door','cup'}
        extra={
            'door':['microwave oven door','black microwave door with a vertical handle on its right',
                    'microwave door','black microwave door','microwave glass door','black glass door',
                    'microwave oven front door','glass oven door','oven door','microwave oven'],
            'cup':['lidded takeaway cup','takeaway cup','cup'],
        }
        need(not self.used and isinstance(keys,list) and bool(keys) and
             all(isinstance(k,str) and k in known for k in keys) and len(set(keys))==len(keys)
             and path.name=='approach' and path.resolve().is_relative_to(self.out.resolve()),
             'one exposure only')
        self.used=True
        start=time.monotonic()
        classes={k:(self.bridge.PROMPTS[k] if k in self.bridge.PROMPTS else extra[k]) for k in keys}
        parts=[json.dumps(classes).encode(),*[(path/k).read_bytes() for k in ('rgb.png','depth.npz','camera.json')]]
        self.proc.stdin.write(struct.pack('>4I',*map(len,parts))+b''.join(parts))
        self.proc.stdin.flush()
        reply,archive=self.receive(self.proc)
        need(reply['event']=='frame' and reply['scope']==self.scope and reply['gpu']==self.gpu and
             reply['exposures']==1 and digest(path/'camera.json')==reply['camera_hash'],'request mismatch')
        need(all(reply[n]==digest(path/n) for n in ('rgb.png','depth.npz')),'different exposure')
        with zipfile.ZipFile(io.BytesIO(archive)) as z:
            need(sorted(z.namelist())==['masks.npz','sam3.json','wapr.json'],'bad response')
            for name in z.namelist():
                need(z.getinfo(name).file_size<8000000,'bad size')
                with (path/name).open('xb') as out:out.write(z.read(name))
        for role in ('sam3','wapr'):
            item=read(path/(role+'.json'))
            need(item['role']==role and item['rgb_sha256']==reply['rgb.png'] and
                 item['paired_depth_sha256' if role=='sam3' else 'depth_sha256']==reply['depth.npz'],
                 'unpaired frame')
        self.received=True
        result=dict(reply,total_s=time.monotonic()-start,classes=classes)
        save(path/'timing.json',result)
        print('收到同帧识别结果',round(result['total_s'],3),'秒',flush=True)
        return result

    def __exit__(self,kind,*_):
        if self.proc is None:return
        try:
            try:self.proc.stdin.close()
            except BrokenPipeError:pass
            if self.received:
                self.closed,_=self.receive(self.proc)
                need(self.closed['event']=='closed' and self.closed['scope']==self.scope and
                     self.closed['exposures']==1 and self.closed['frame_present'] is False
                     and not self.closed['private_cache_present'] and
                     self.closed['worker_returncodes']=={'sam3':0,'wapr':0},'provider did not cleanly stop')
                save(self.out/'remote-closed.json',self.closed)
        finally:
            try:rc=self.proc.wait(timeout=36)
            except sp.TimeoutExpired:
                self.proc.terminate()
                rc=self.proc.wait(timeout=10)
            self.proc.stdout.close()
            self.err.close()
        if not kind:need(rc==0,'failed remote process')
