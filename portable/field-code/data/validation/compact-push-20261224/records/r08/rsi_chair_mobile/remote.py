"""A measured worker, one world and no restore command."""
import base64,json,os,re,sys,uuid,traceback,contextlib
from pathlib import Path
from rsi_sim2real.io import read,save,sha,plain
from rsi_sim2real.tilt import TiltStop
from rsi_sim2real.native_plant import gain_receipt
from rsi_sim2real.minimal import control_manifest
from rsi_sim2real.gpu0_bridge import require,local_base
from rsi_chair_mobile.provider import check

def send(packet):
    print('RSIPACKET '+json.dumps(packet,ensure_ascii=False,allow_nan=False,default=plain,separators=(',',':')),file=sys.__stdout__,flush=True)

def validate(source,base):
    sealed=read(source/'release.json')
    require(source.resolve().parent==base/'sources' and sealed['version']==source.name and __debug__,'bad worker root')
    device,space=check(base)
    require(device==sealed['device'] and space>2900 and os.getenv('RSI_SCENE_TRUTH')=='0','invalid GPU or scope')
    require(sha(base/'inventory.json')==sealed['inventory'] and all(sha(base/k)==v for k,v in read(base/'inventory.json').items()),'runtime changed')
    require(all(sha(source/k)==v for k,v in sealed['files'].items()),'sealed program interface changed')
    require(sha(base/'artifacts/model.mjb')==sealed['chair_model'] and sha(base/'artifacts/unified_pipeline.onnx')==sealed['graph'],'model mismatch')
    require(sealed["control"]==control_manifest(),"native controller seal mismatch")
    return sealed

def interact(store,packet):
    skill=packet['command'];args=packet.get('args',{})
    require(skill in ('observe','change_stance','preview_bimanual','move_bimanual'),'unsupported skill')
    begin=store.d.time
    before=store.actions
    image=None
    try:
        if store.stopped or store.complete:raise ValueError('episode_end')
        if skill=='observe':
            require(args=={'mode':'capture'},'explicit exposure required')
            answer=store.capture_one()
            image=base64.b64encode(store.image.read_bytes()).decode('ascii')
        elif skill=='change_stance':
            answer=store.adjust(**args)
        elif skill=='preview_bimanual':
            answer=store.review(**args)
        else:
            answer=store.execute(**args)
        answer=dict(answer,completed=True,status='completed')
    except TiltStop as exc:
        store.stopped=str(exc)
        answer=dict(completed=False,status='attitude_protection',error=str(exc))
    except (ValueError,KeyError,IndexError) as exc:
        if store.slow.failed or store.actions!=before:raise
        answer=dict(completed=True,status='declined',declined=True,reason=str(exc)[:256])
    reply=len(store.commands)+1
    answer.update(physical_state_changed=bool(store.actions!=before),physics_advanced=bool(store.d.time>begin),
                  simulation_s=store.d.time-begin)
    store.commands.append(dict(seq=reply,skill=skill,input=args,output=answer,begin_s=begin,end_s=store.d.time))
    send(dict(kind='reply',seq=reply,result=dict(answer,observation=store.public_state()),rgb=image))

def main(source,base):
    from .simulation import setup,MobilePlant
    label=sys.argv[2]
    require(re.fullmatch('[a-z][a-z0-9-]{1,50}',label),'bad run name')
    if sys.argv[1]=='render':
        from .video import render
        return render(source,base,label)
    sealed=validate(source,base)
    ready=read(base/'ready.json')
    require(ready['inventory']==sealed['inventory'] and ready['device']==sealed['device'] and (base/'vision.sock').is_socket() and not(base/'stop').exists(),'service unavailable')
    req=json.loads(sys.stdin.readline())
    require(req['run']==label and req['seed'] in range(13309,13321) and req['source_sha256']==sha(source/'release.json')
            and req['mode']==sys.argv[1] and req['mode'] in ('diagnose','explore','validate','replay'),'binding')
    work=base/'jobs'/label
    work.mkdir()
    out=work/'receipt'
    out.mkdir()
    episode=uuid.uuid4().hex
    save(out/'binding.json',dict(device=sealed['device'],episode=episode,source=sealed['version'],digest=sha(source/'release.json'),
        inventory=sealed['inventory'],model=sealed['chair_model'],restore=False,robot_output=False,request=req))
    store=None
    error=None
    with (out/'runtime.log').open('x') as log,contextlib.redirect_stdout(log):
        try:
            x,layout=setup(base,req['seed'])
            save(out/'initial.json',layout)
            store=MobilePlant(x,base,out,dict(req,run=str(work/'frames')))
            save(out/'gains.json',gain_receipt(store.walker))
            from rsi_chair_mobile.attest import record
            record(source, sealed, out)
            store.start_run()
            send(dict(kind='ready',observation=store.public_state(),episode=episode))
            for line in sys.stdin:
                packet=json.loads(line)
                if packet['command']=='close':break
                interact(store,packet)
        except Exception as exc:
            traceback.print_exc(file=log)
            error=type(exc).__name__+': '+str(exc)[:240]
            try:send(dict(error=error))
            except (BrokenPipeError,ConnectionError):pass
        finally:
            if store is not None:
                if store.walker.native is not None:
                    store.walker.native.archive(out)
                store.archive()
                result=dict(store.scores or dict(accepted=False))
                result.update(seed=req['seed'],mode=req['mode'],frames=len(store.sensor.log),moves=store.step_count,
                 previews=store.tries,stopped=store.stopped,simulation_only=True,robot_output=False,
                 simulation_s=float(store.d.time),tilt=store.monitor.evidence(),restores=0,unassisted=store.unassisted,
                 policy_gpu=store.model_gpu,commands=len(store.commands),timed_accepted=None,error=error)
                if error or not store.unassisted or store.stopped:result['accepted']=False
                save(out/'result.json',result)
    save(out/'closed.json',dict(plan=sha(source/'release.json'),episode=episode,
         files={str(f.relative_to(out)):sha(f) for f in out.rglob('*') if f.is_file() and not f.is_symlink()}))
    return 0 if error is None else 3
