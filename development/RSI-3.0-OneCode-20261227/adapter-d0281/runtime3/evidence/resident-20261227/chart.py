"""One local HTML plot, no web dependencies or telemetry."""
from pathlib import Path
import csv
import json

base=Path(__file__).resolve().parent
data=json.loads((base/"angles.json").read_bytes())
for item in data:
    with (base/(item["run"]+".csv")).open() as src:
        rows=list(csv.reader(src))[1:]
    item["samples"]=[[round(float(row[0]),6),int(row[1]),round(float(row[3]),4),round(float(row[4]),4),
                      round(float(row[5]),4) if row[5] else None] for row in rows]
html="""<!doctype html>
<html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>抬手前后的角度保护 · S0</title>
<style>
body{margin:0;background:#f4f7f9;color:#163444;font:16px/1.6 system-ui,sans-serif}
main{max-width:1050px;padding:24px;margin:auto}h1{font-size:30px;letter-spacing:-1px;margin:8px 0}
h2{font-size:20px;margin:0}p{margin:8px 0}small{color:#496877}
article{background:#fff;border:1px solid #dce6eb;border-radius:14px;padding:18px;margin:18px 0}
header,nav,.legend{display:flex;align-items:center;flex-wrap:wrap;gap:8px 20px;justify-content:space-between}
.legend{justify-content:flex-start;font-weight:600;padding:10px 0;font-size:14px}
button{font:inherit;border:1px solid #bbcad4;border-radius:6px;color:#1b4b66;background:#fafcfd;cursor:pointer;padding:5px 12px}
button[aria-pressed=true]{color:white;background:#174f6a}button:focus-visible{outline:3px solid #64b9df}
canvas{width:100%;height:235px;display:block;cursor:crosshair;touch-action:pan-y}
output{display:block;background:#f1f6f8;color:#25485d;padding:8px 12px;border-radius:6px;font-size:14px;font-variant-numeric:tabular-nums}
a{color:#136b85;font-weight:500}b{color:#a43826}code{font-size:.9em}
@media(max-width:600px){main{padding:12px}article{padding:12px}h1{font-size:24px}.legend{gap:4px 10px}}
</style>
<main><small>RSI 3.0　/　G1　/　2026-12-27　/　同一版 OneCode S0 宿主</small>
<h1>抬手后的角度保护发生在哪一步</h1>
<p>两次停止前，按已下发位置目标复算的躯干倾角都逼近 <b>29.79°</b>。停止时的实测躯干倾角分别为 6.70° 和 7.95°。最后一个被拒绝的策略目标没有写入回执，图线止于上一笔已发送目标。</p>
<div class="legend"><span style="color:#156185">━ 实测躯干</span><span style="color:#208173">━ 实测骨盆</span><span style="color:#cc650f">━ 已发目标复算的躯干</span><span style="color:#a43826">┄ 保护线</span><span style="color:#5f6987">▥ 抬手参考过渡</span></div>
<small>横轴为按 S 后经过的秒数。移动指针或在图内用方向键核对记录。每幅图都可放大最后 0.5 秒。</small>
<section></section><small>实测曲线用同一条反馈中的骨盆 IMU 和实际腰部关节角计算。橙线把该条反馈中的腰部实测角换成对应的已发送 PD 位置目标。每次位置更新和保持写入各取一个点。末点实测值取自与停止快照序号相同的首笔阻尼记录。曲线不代表脚底载荷、接触或动态预测。</small>
</main><script>
const sessions=__DATA__;
const two=x=>x.toFixed(2);
for (const m of sessions.reverse()){
 const e=document.createElement('article'),a=m.samples,N=a.length-1,end=m.stop_s;
 e.innerHTML='<header><h2>'+(m.start_A_s?(m.complete_A_s?'抬完后保持 19.48 秒触发保护':'抬手至 149 / 150 时触发保护'):'未抬手，由操作员正常退出')+'</h2><nav><button aria-pressed="true">全程</button><button aria-pressed="false">末 0.5 秒</button></nav></header><p><small><code>'+m.run+'</code>　目标复算峰值 '+two(m.projected_peak_deg)+'°　停止时实测躯干 '+two(m.measured_stop_deg[1])+'°　<a href="'+m.run+'.csv">下载数据</a></small></p><canvas tabindex="0" aria-label="倾角与时间"></canvas><output></output>';
 document.querySelector('section').append(e);
 const c=e.querySelector('canvas'),ctx=c.getContext('2d'),o=e.querySelector('output'),buttons=e.querySelectorAll('button');
 let start=0,selected=N,lo=0;
 function draw(){
  let w=c.clientWidth,h=c.clientHeight,d=window.devicePixelRatio||1;c.width=w*d;c.height=h*d;ctx.scale(d,d);
  let X=t=>42+(w-58)*(t-start)/(end-start),Y=v=>h-30-(h-50)*v/32;
  ctx.font='12px system-ui';ctx.lineWidth=1;
  if(m.start_A_s && (m.complete_A_s||end)>start){
   let l=X(Math.max(m.start_A_s,start)),r=X(m.complete_A_s||end);
   ctx.fillStyle='#edf0fa';ctx.fillRect(l,10,r-l,h-40);
   ctx.fillStyle='#546489';ctx.fillText('A',l+2,14)
  }
  for(const y of [0,10,20,29.79]){
   let stop=y>29;ctx.strokeStyle=stop?'#a43826':'#dce4e8';ctx.setLineDash(stop?[5,4]:[]);
   ctx.beginPath();ctx.moveTo(42,Y(y));ctx.lineTo(w-16,Y(y));ctx.stroke();ctx.fillStyle=stop?'#a43826':'#496877';ctx.fillText(y+'°',0,Y(y)+4)
  }
  ctx.setLineDash([]);ctx.textAlign='center';ctx.fillStyle='#496877';
  let steps=w<450?4:8;
  for(let i=0;i<=steps;i++){let t=start+i*(end-start)/steps;ctx.fillText(t.toFixed(start?3:1),X(t)-(i==steps?6:0),h-7)}
  ctx.textAlign='left';ctx.lineWidth=1.5;
  for(const [j,col] of [[2,'#208173'],[3,'#156185'],[4,'#cc650f']]){
   ctx.strokeStyle=col;ctx.beginPath();
   for(let i=lo;i<=N;i++)if(a[i][j]!=null)ctx.lineTo(X(a[i][0]),Y(a[i][j]));
   ctx.stroke();
  }
  const [t,id,p,b,g]=a[selected];
  ctx.strokeStyle='#375465';ctx.lineWidth=1;ctx.beginPath();ctx.moveTo(X(t),12);ctx.lineTo(X(t),h-30);ctx.stroke();
  o.textContent='S + '+t.toFixed(4)+' 秒　序号 '+id+'　实测躯干 '+two(b)+'°　实测骨盆 '+two(p)+'°　'+(g==null?'停止快照，无新位置写入':'目标复算 '+two(g)+'°')
 }
 c.onpointermove=ev=>{
  let t=start+(ev.clientX-c.getBoundingClientRect().left-42)*(end-start)/(c.clientWidth-58);
  let l=lo,r=N;while(l<r){let mid=(l+r)>>1;if(a[mid][0]<t)l=mid+1;else r=mid}
  selected=l>lo && t-a[l-1][0]<a[l][0]-t?l-1:l;draw()
 };
 c.onkeydown=ev=>{if(!['ArrowRight','ArrowLeft'].includes(ev.key))return;ev.preventDefault();selected=Math.min(N,Math.max(lo,selected+(ev.key==='ArrowRight'?1:-1)));draw()};
 buttons.forEach((b,j)=>b.onclick=()=>{start=j?end-.5:0;lo=a.findIndex(row=>row[0]>=start);selected=N;buttons.forEach((k,i)=>k.setAttribute('aria-pressed',i===j));draw()});
 new ResizeObserver(draw).observe(c);draw();
}
</script></html>"""
(base/"angles.html").write_text(html.replace("__DATA__",json.dumps(data,ensure_ascii=False,separators=(",",":"))))

