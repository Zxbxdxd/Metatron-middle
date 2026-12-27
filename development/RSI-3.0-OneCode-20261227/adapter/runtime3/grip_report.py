"""Save a local, display-only overlay of planned palm centres in the original camera frame."""
from html import escape
import json


def write_report(out, raw):
    geometry=raw["geometry"]
    view=raw.get("vision",{})
    measured=geometry.get("placement",{})
    assessed=geometry.get("assessment",{})
    answer=raw.get("onecode",{})
    align=raw.get("camera",{}).get("single_exposure_alignment",{})
    status={"feasible":"五段预演可达","not_aligned":"需要重新布置站位",
            "infeasible":"双手预演不可达","blocked":"观测或预演受阻",
            "waiting_for_hands":"已暂停，等待双手入镜"}
    headline=status.get(geometry["status"],"预演未完成")
    state=answer.get("outcome") or {}
    reasons = geometry.get("issues") or [raw.get("fault") or answer.get("blocked") or state.get("reason")]
    if geometry["status"]=="not_aligned":
        keys={"distance":"法向距离","extension":"最大伸展","center":"中心侧偏","lateral":"横偏","yaw":"偏航"}
        reasons = [keys[k]+"超出范围" for k,v in measured["checks"].items() if not v]
    if raw["exit"]==0:
        headline="五段预演完成"
        reasons=["已核对握椅请求并作废计划。现场未执行动作。"]
    elif raw["exit"]==4:
        reasons=["尚未派发。抬手并停稳后可从等待记录继续，新状态需要重新观测。"]
    elif raw.get("fault"):
        headline="本轮未完成"
        reasons=[raw["fault"]]+[item for item in reasons if item!=raw["fault"]]
    rows=[]
    def row(label,value):
        rows.append("<tr><td>"+escape(label)+"</td><td>"+escape(str(value))+"</td></tr>")
    def measures(source,columns):
        for key,title,unit in columns:
            if source.get(key) is not None:
                row(title,format(source[key],".3f")+" "+unit)
    row("原包调用"," → ".join(answer.get("tools",[])) or "未调用")
    row("RGB-D 采集",raw["exposures"] if raw["exposures"] is not None else "未知")
    point=raw.get("chair_point") or {}
    marker=""
    rim=raw.get("rim",{})
    if rim.get("edge_uv"):
        u,v=rim["edge_uv"]
        line=" ".join(f"{int(x)},{int(y)}" for x,y in rim["contour"])
        marker=(f'<polyline points="{line}" fill="none" stroke="#53f5cd" stroke-width="4"/>'
                f'<circle cx="{int(u)}" cy="{int(v)}" r="12" stroke="#53f5cd" stroke-width="5" fill="none"/>')
        row("上沿可见中点（青色）",f"{u}, {v} px")
        if "optical_z_m" in rim:
            row("附近光轴深度",f'{rim["optical_z_m"]:.3f} m')
        if rim.get("refinement"):
            cx,cy=rim["refinement"]["pixel_uv"]
            row("上沿 CAD 拟合参考",f"{cx:.1f}, {cy:.1f} px")
            marker+=f'<path d="M{float(cx)} {float(cy)-9}l9 9 -9 9 -9 -9Z" fill="#ffe596" stroke="#403311" stroke-width="2"/>'
        if rim.get("issue"):
            row("原始投影诊断",rim["issue"])
    if raw.get("synchronization"):
        row("RGB 与深度时间差",f'{raw["synchronization"]["rgb_depth_ms"]:.3f} ms')
    if point.get("in_view"):
        u,v=point["pixel_uv"]
        marker+=(f'<circle cx="{float(u)}" cy="{float(v)}" r="20" stroke="#ffe982" stroke-width="6" fill="none"/>'
                f'<circle cx="{float(u)}" cy="{float(v)}" r="5" fill="#ffe982"/>')
        row("椅背中心（黄圈）",f"{u:.1f}, {v:.1f} px")
        if point.get("robot_flz_m"):
            row("中心相对机体　前 / 左 / 上"," / ".join(f"{v:.3f}" for v in point["robot_flz_m"])+" m")
    row("同帧注册","、".join(label for key,label in
        (("chair","椅背"),("left","左手"),("right","右手")) if view.get("registration_frames",{}).get(key))
        or "未完成")
    if align:
        row("单帧手壳对齐","通过" if align.get("calibrated") else "未通过")
        row("手壳点数 / 水平面点数",f'{align.get("shell_samples")} / {align.get("horizontal_support")}')
    measures(measured,[("distance_m","法向距离","m"),("target_m","建议距离","m"),
        ("side_m","横偏","m"),("center_y_m","抓握中心侧偏","m"),("yaw_rad","偏航","rad")])
    measures(assessed,[("max_tilt_deg","预测最大倾角","°"),("com_margin_mm","质心余量","mm"),
        ("capture_margin_mm","捕获点余量","mm"),("wrist_mm","腕部最大位置误差","mm"),
        ("wrist_deg","腕部最大角度误差","°")])
    row("实际运动派发","无")
    row("真机握稳验收","未进行")
    available=(out/"approach/rgb.png").is_file()
    figure=('<div class="photo"><img alt="本次正立 RGB 原图" src="approach/rgb.png">'
            '<svg viewBox="0 0 1088 1920" aria-label="预演路径">'+marker+'<g id="overlay"></g></svg></div>') if available else (
            '<div class="empty">本轮没有可展示的 RGB 图像</div>')
    page=TEMPLATE.replace("<!--photo-->",figure).replace("<!--metrics-->","".join(rows))
    page=page.replace("<!--headline-->",headline).replace("<!--why-->",escape(" · ".join(str(x) for x in reasons if x)))
    data=json.dumps(geometry.get("phases",[]) if available else [],ensure_ascii=False,
                    allow_nan=False,separators=(",",":")).replace("<",r"\u003c")
    with (out/"preview.html").open("x",encoding="utf-8") as stream:
        stream.write(page.replace("/*samples*/[]",data))


TEMPLATE = r"""<!DOCTYPE html>
<html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<meta http-equiv="Content-Security-Policy" content="default-src 'none'; img-src 'self' file:; style-src 'unsafe-inline'; script-src 'unsafe-inline'; base-uri 'none'">
<title>RSI 3.0 · 握椅双手预演</title>
<style>
*{box-sizing:border-box}body{margin:0;background:#10181d;color:#f5f7f8;font:15px/1.6 system-ui,sans-serif}
main{max-width:1120px;margin:auto;padding:26px;display:grid;grid-template-columns: minmax(0,1fr) minmax(0,1.12fr);gap:36px}
p{color:#b4c6cf}small,footer{color:#8cded1;letter-spacing:.07em}h1{margin:8px 0 0;line-height:1.25;font-size:30px}
.photo{position:relative;width:100%;max-width:min(53vh,530px);margin:auto;background:#0b1116}.photo img{display:block;width:100%}
svg{position:absolute;inset:0;width:100%;height:100%;overflow:hidden}.empty{padding:6em 1em;text-align:center;background:#1e2930}
table{width:100%;border-collapse:collapse;font-size:14px}td{border-bottom:1px solid #304049;padding:8px 0;vertical-align:top}
td:first-child{color:#b0bfc6;width:38%}td+td{text-align:right;overflow-wrap:anywhere;font-variant-numeric:tabular-nums}
nav{display:flex;gap:5px;flex-wrap:wrap}button{border:none;background:#2a3942;color:white;padding:8px 13px;border-radius:5px;cursor:pointer}
button[aria-pressed=true]{background:#98e4d1;color:#102025}input{width:100%;accent-color:#98e4d1}
a{color:#98e4d1}#why{overflow-wrap:anywhere}footer{margin-top:18px}section{min-width:0}
@media(max-width:750px){main{grid-template-columns:1fr;padding:16px;gap:18px}.photo{max-width:38vh}}
</style>
<main><section><!--photo--></section><section>
<small>RSI 3.0　/　g0001　/　单帧几何</small><h1><!--headline--></h1>
<p id="why"><!--why--></p>
<div id="track" hidden><nav id="phases"></nav>
<p><span style="color:#62f0dc">● 左掌</span>　<span style="color:#ffb047">● 右掌</span>　<output id="progress"></output></p>
<input type="range" id="scrub" aria-label="当前阶段参考进度" min="0" value="0">
<p>拖动滑块查看双掌中心。轨迹投影到曝光时的固定相机视角，超出画面的点不显示。实机未执行这条路径。</p>
</div>
<table><tbody><!--metrics--></tbody></table>
<footer>青色上沿只表示可见轮廓。静态观测不证明时钟同步或外参合格。<br><a href="receipt.json">打开本轮回执</a></footer>
</section></main>
<script>
const phases=/*samples*/[];
if(phases.length){
 const svg=document.querySelector('#overlay'),slider=document.querySelector('#scrub'),tabs=document.querySelector('#phases');
 let at=0;
 const names=['抬臂','越过椅背','下落','合指','持稳'];
 function add(name,props){
   const el=document.createElementNS('http://www.w3.org/2000/svg',name);
   for(const [k,v] of Object.entries(props))el.setAttribute(k,v);
   svg.append(el);
 }
 function draw(){
   const phase=phases[at],index=+slider.value;
   document.querySelector('#progress').textContent=names[at]+'  '+(phase.nominal_s*index/phase.samples).toFixed(2)+' / '+phase.nominal_s.toFixed(2)+' s';
   svg.replaceChildren();
   for(const [key,color] of [['left','#62f0dc'],['right','#ffb047']]){
     const pts=phase.pixels[key],current=pts[index];
     const d=pts.map((p,i)=>p?((i&&pts[i-1]?'L':'M')+p.join(' ')):'').join(' ');
     add('path',{d,stroke:'#0e171f','stroke-width':12,fill:'none',opacity:.7});
     add('path',{d,stroke:color,'stroke-width':6,fill:'none'});
     if(current)add('circle',{cx:current[0],cy:current[1],r:16,fill:color,stroke:'#11202a','stroke-width':5});
   }
 }
 phases.forEach((p,i)=>{
   const b=document.createElement('button'); b.textContent=names[i];tabs.append(b);
   b.onclick=()=>{at=i;slider.max=p.samples;slider.value=p.samples;
       [...tabs.children].forEach(x=>x.setAttribute('aria-pressed',x===b));draw()};
 });
 document.querySelector('#track').hidden=false;slider.oninput=draw;tabs.children[0].click();
}
</script></html>"""

