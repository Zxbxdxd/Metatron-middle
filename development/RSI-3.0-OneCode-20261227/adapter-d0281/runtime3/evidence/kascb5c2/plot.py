"""Generate the human-facing plot from the read-only summary and measured records."""
from pathlib import Path
import json
import csv

out=Path(__file__).resolve().parent
sessions=json.loads((out/"analysis.json").read_text())
navy="#142f3c"
muted="#4c6877"
blue="#176baf"
orange="#c3501d"
green="#15776d"
svg=['<svg xmlns="http://www.w3.org/2000/svg" width="1416" height="946" viewBox="0 0 1416 946">',
     '<rect width="1416" height="946" fill="#f7f8fa"/>',
     '<g font-family="Noto Sans CJK SC, sans-serif" fill="#142f3c">']
def label(x,y,s,size=17,c=navy,bold=False,align="start"):
    svg.append(f'<text x="{x}" y="{y}" font-size="{size}" fill="{c}" font-weight="{700 if bold else 400}" text-anchor="{align}">{s}</text>')
def line(x,y,a,b,c,w=1,d=''):
    svg.append(f'<path d="M{x:.1f} {y:.1f}L{a:.1f} {b:.1f}" fill="none" stroke="{c}" stroke-width="{w}" stroke-dasharray="{d or "none"}"/>')
def box(x,y,w,h,c):
    svg.append(f'<rect x="{x:.1f}" y="{y:.1f}" width="{w:.1f}" height="{h:.1f}" rx="4" fill="{c}"/>')
label(48,48,"G1   /   METATRON S0      ·      2026-12-27      ·      实测关节与 IMU",18,green,True)
label(48,100,"前倾在抬手时加重，另一轮接管初段也出现前倾",33,navy,True)
for j,(name,color) in enumerate([("躯干俯仰",blue),("骨盆俯仰",orange),("模型质心相对双踝中点的前向距离",green)]):
    left=[48,227,405][j]
    line(left,139,left+32,139,color,4)
    label(left+46,145,name,18,color,True)
label(1355,145,"横轴从按 S 起计时，两图时间尺度不同",16,muted,False,"end")
chart_data=[]
for col,s in enumerate(sessions):
    rows=list(csv.DictReader((out/(s["run"]+".csv")).open()))
    nums=lambda key:[float(row[key]) for row in rows]
    times=nums('time_after_S_s')
    series=[nums(key) for key in ['torso_pitch_deg','pelvis_pitch_deg','model_com_ahead_mm']]
    chart_data.append(list(zip(times,*series)))
    x0=[105,965][col]; width=[720,390][col]
    duration=[11.01,.84][col]
    X=lambda t:x0+width*t/duration
    box(x0-65,174,width+95,632,"#fff")
    label(x0-37,210,["上一轮   o1ywnvhj    ·    11.008 秒","最新一轮   kascb5c2   ·   0.836 秒"][col],20,navy,True)
    if col==0:
        A=X(s['start_to_A_s']);B=X(s['raise_complete_s'])
        box(A,250,B-A,485,"#fff0dd")
        for x,t in ((A,'A 开始'),(B,'抬手参考完成')):
            line(x,250,x,745,"#d3a66d",1.4,"4 5")
            label(x,243,t,15,orange,False,"middle")
    else:label(x0+5,240,"仅接管，未进入抬手",16,muted)
    for j,(bottom,height,lo,hi,ticks) in enumerate([(489,231,-3,7,[-2,0,2,4,6]),(664,120,60,160,[60,100,140])]):
        Y=lambda v:bottom-height*(v-lo)/(hi-lo)
        label(x0-40,bottom-height-1,["°","mm"][j],14,muted)
        for val in ticks:
            y=Y(val)
            line(x0,y,x0+width,y,"#8da5ae" if not val else "#dce6e9",1.4 if not val else 1)
            label(x0-12,y+6,str(val),15,muted,False,"end")
        for k in ([1,0] if j==0 else [2]):
            curve=' '.join(f'{X(t):.2f},{Y(v):.2f}' for t,v in zip(times,series[k]))
            color=[blue,orange,green][k]
            svg.append(f'<polyline points="{curve}" fill="none" stroke="{color}" stroke-width="2.4" stroke-linejoin="round"/>')
        if j==0:
            i=series[0].index(max(series[0]))
            x,y=X(times[i]),Y(series[0][i])
            align="middle" if not col else "end"
            svg.append(f'<circle cx="{x}" cy="{y}" r="5" fill="{blue}" stroke="white" stroke-width="1.4"/>')
            label(x-9,y-12,f'{series[0][i]:.2f}°',18,blue,True,align)
    for y,key,k in ((699,'left_ankle_limit','左踝'),(727,'right_ankle_limit','右踝')):
        line(x0,y,x0+width,y,'#dce6e9')
        label(x0-10,y+5,k,15,muted,False,"end")
        for row in rows:
            t=float(row["time_after_S_s"])
            if int(row[key]):line(X(t),y-9,X(t),y+9,orange,2)
    for t in ([0,2,4,6,8,10,11] if col==0 else [0,.2,.4,.6,.8]):
        label(X(t),769,str(t),15,muted,False,"middle")
    label(x0+width,793,"秒",14,muted,False,"end")
    svg.append(f'<line id="pointer{col}" x1="{x0}" x2="{x0}" y1="249" y2="741" stroke="#243745" visibility="hidden" stroke-dasharray="3 4"/>')
    svg.append(f'<rect id="hit{col}" x="{x0}" y="249" width="{width}" height="492" fill="#fff" fill-opacity="0" pointer-events="all"/>')
label(48,850,"正值表示前倾。橙色短线表示已提交的踝俯仰目标到达模型限位，未把保持包或送达未知的写入算作新提交。",18,navy)
label(48,888,"质心位置由原始 G1 模型和实测姿态计算，不能代替足底压力、实际接触或稳定裕量。两轮均无取景或握椅。",17,muted)
label(48,919,"取样时间对应写入返回。最新一轮的最后一笔仅包含发送前反馈，送达状态未知。",15,muted)
svg.append('</g></svg>')
drawing='\n'.join(svg)
(out/'posture.svg').write_text(drawing)
page="""<!doctype html><html lang="zh-CN"><meta charset="utf-8"><title>G1 实测前倾与踝部限位</title>
<style>body{background:#f7f8fa;font-family:system-ui,sans-serif;margin:0}main{margin:auto;max-width:1416px}svg{width:100%;height:auto}output{display:block;position:sticky;bottom:0;padding:16px 3%;color:white;background:#142f3c;font-variant-numeric:tabular-nums}rect[id]{cursor:crosshair}</style>
<main>"""+drawing+"""<output id="info">移动指针或点选曲线，查看对应反馈值</output></main>
<script>
const data="""+json.dumps([[[round(x,5) for x in a] for a in series] for series in chart_data],separators=(',',':'))+""";
data.forEach((points,i)=>{
 const area=document.querySelector('#hit'+i),bar=document.querySelector('#pointer'+i),len=[11.01,.84][i];
 function show(event){
  const b=area.getBoundingClientRect(),time=len*(event.clientX-b.left)/b.width;
  const row=points.reduce((prev,cur)=>Math.abs(cur[0]-time)<Math.abs(prev[0]-time)?cur:prev);
  const [t,chest,hips,com]=row;
  const x=area.x.baseVal.value+t/len*area.width.baseVal.value;
  bar.setAttribute('visibility','visible');bar.setAttribute('x1',x);bar.setAttribute('x2',x);
  document.querySelector('#info').textContent=(i?'最新一轮':'上一轮')+'　'+t.toFixed(3)+' 秒　　躯干 '+chest.toFixed(2)+'°　　骨盆 '+hips.toFixed(2)+'°　　模型质心前向距离 '+com.toFixed(1)+' mm';
 }
 area.onpointermove=show;area.onclick=show;
});
</script></html>"""
(out/'posture.html').write_text(page)

