"""First-person + plan + IMU synchronised animation.

The first-person view is rendered from the exact observation the
policy received (61 obstacle base-row columns, target bearing/size,
64 deg FOV) -- geometric projection, NOT a real camera image.
Outputs viz_firstperson.html (playable) and firstperson_loop.mp4.
"""
import json, math, os, subprocess
segs=json.load(open("curve_loop.json"))
legs=json.load(open("loop_trial.json"))
# flatten frames with leg route
frames=[]
for leg in legs:
    for fr in leg.get("frames",[]):
        fr=dict(fr); fr["route"]=leg["route"]; frames.append(fr)
frames=frames[::2]  # 5 fps playback of 10 Hz control
data=json.dumps({"segs":segs,"legs":legs,"frames":frames})
html=r"""<!doctype html><meta charset="utf-8"><title>Muse Autonomous Rover first-person sim</title>
<body style="background:#fff;color:#000;font-family:sans-serif">
<h2>第一视角仿真（几何投影渲染，非真实相机）+ 平面图 + IMU 同步</h2>
<p>左：平面图与参考曲线，红三角=车头方向。右：策略每一步实际看到的观测渲染（64° FOV，障碍底边列，红框=目标标记）。下：IMU 航向/角速度/PID 误差。</p>
<canvas id="plan" width="634" height="700" style="border:2px solid #000"></canvas>
<canvas id="fpv" width="640" height="480" style="border:2px solid #000"></canvas>
<div id="imu" style="font-size:20px;font-family:monospace;white-space:pre"></div>
<button onclick="play()">播放</button> <input id="scrub" type="range" min="0" max="1000" value="0" style="width:500px" oninput="draw(Math.floor(this.value/1000*(D.frames.length-1)))">
<script>
const D=__DATA__;
const F=[[138,272,317,350],[251,222,317,272],[0,0,146,104],[239,0,317,83]];
const P=[["门边",32,175],["沙发边",203,63],["墙边",262,136],["长桌边",64,306]];
const pc=document.getElementById('plan').getContext('2d');
const fc=document.getElementById('fpv').getContext('2d');
function X(x){return x*2} function Y(y){return 700-y*2}
function draw(i){
 const fr=D.frames[i]; if(!fr)return;
 // plan
 pc.fillStyle="#fff";pc.fillRect(0,0,634,700);pc.fillStyle="#000";
 for(const f of F)pc.fillRect(X(f[0]),Y(f[3]),X(f[2]-f[0]),(f[3]-f[1])*2);
 pc.font="bold 22px sans-serif";
 for(const p of P){pc.fillStyle="#f00";pc.beginPath();pc.arc(X(p[1]),Y(p[2]),7,0,7);pc.fill();pc.fillText(p[0],X(p[1])+10,Y(p[2]));}
 for(const seg of D.segs){pc.strokeStyle=seg.kind=="reverse"?"#f00":"#000";pc.lineWidth=2;
   pc.setLineDash(seg.kind=="reverse"?[6,5]:[]);pc.beginPath();
   seg.poses_xy_headingrad.forEach((q,j)=>{j?pc.lineTo(X(q[0]),Y(q[1])):pc.moveTo(X(q[0]),Y(q[1]))});
   pc.stroke();pc.setLineDash([]);}
 if(fr.person_active){pc.fillStyle="#f00";pc.beginPath();pc.arc(X(fr.person_x),Y(fr.person_y),16,0,7);pc.fill();
   pc.fillText("人",X(fr.person_x)+18,Y(fr.person_y));}
 pc.save();pc.translate(X(fr.x),Y(fr.y));pc.rotate(-fr.phi_deg*Math.PI/180);
 pc.fillStyle="#f00";pc.beginPath();pc.moveTo(28,0);pc.lineTo(-18,-15);pc.lineTo(-18,15);pc.closePath();pc.fill();pc.restore();
 // first person: columns of obstacle base row
 fc.fillStyle="#ddd";fc.fillRect(0,0,640,240);       // wall above horizon
 fc.fillStyle="#999";fc.fillRect(0,240,640,240);     // floor
 const cols=fr.columns_base_row, cw=640/cols.length;
 for(let c=0;c<cols.length;c++){
   const row=cols[c]; if(row<0)continue;
   const y=row*480;
   const top=Math.max(0,480-y); // furniture body above its base edge (mirror approx)
   fc.fillStyle="#222";fc.fillRect(c*cw,top,cw+1,y-top);
   fc.fillStyle="#000";fc.fillRect(c*cw,y-2,cw+1,3);    // base edge line
 }
 fc.strokeStyle="#f00";fc.lineWidth=2;
 fc.beginPath();fc.moveTo(320,0);fc.lineTo(320,480);fc.stroke();
 if(fr.target_visible){
   const cx=(0.5+fr.target_bearing_deg/64)*640, w=Math.max(8,fr.target_ang_size_deg/64*640);
   fc.strokeStyle="#f00";fc.lineWidth=4;fc.strokeRect(cx-w/2,240-w/2,w,w);
   fc.fillStyle="#f00";fc.font="bold 20px sans-serif";fc.fillText("目标",cx-w/2,225-w/2);
 }
 if(fr.waiting_dynamic){fc.fillStyle="#f00";fc.font="bold 34px sans-serif";fc.fillText("停等：前方未知障碍",150,60);}
 fc.fillStyle="#000";fc.font="18px sans-serif";
 fc.fillText("64° FOV 灰度观测渲染（几何投影，非真实相机）",10,25);
 document.getElementById('imu').textContent=
  `t=${fr.t.toFixed(1)}s ${fr.route}  航向 真值=${fr.phi_deg.toFixed(0)}° 估计=${fr.est_heading_deg.toFixed(0)}° 期望=${fr.desired_heading_deg.toFixed(0)}°\n`+
  `IMU角速度=${fr.imu_yaw_rate_deg_s.toFixed(1)}°/s  PID误差=${fr.pid_err_deg.toFixed(1)}°  转向PWM=${fr.steer_pwm.toFixed(0)}  速度=${fr.speed_cm_s.toFixed(1)}cm/s`+
  (fr.waiting_dynamic?"  [停等中]":"");
}
let timer=null;
function play(){clearInterval(timer);let i=0;timer=setInterval(()=>{draw(i);document.getElementById('scrub').value=i/(D.frames.length-1)*1000;i+=1;if(i>=D.frames.length)clearInterval(timer)},120)}
draw(0);
</script></body>"""
open("viz_firstperson.html","w").write(html.replace("__DATA__",data))
print("wrote viz_firstperson.html frames",len(frames))

# MP4 via PIL
try:
    from PIL import Image, ImageDraw, ImageFont
except ImportError:
    print("no PIL, skip mp4"); raise SystemExit
font=ImageFont.truetype("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",22)
fontb=ImageFont.truetype("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",28)
FURN=[(138,272,317,350),(251,222,317,272),(0,0,146,104),(239,0,317,83)]
PLACES=[("门边",32,175),("沙发边",203,63),("墙边",262,136),("长桌边",64,306)]
os.makedirs("/tmp/fpv_frames",exist_ok=True)
for idx,fr in enumerate(frames):
    img=Image.new("RGB",(1280,760),"white"); d=ImageDraw.Draw(img)
    # plan 634x700 -> scale 1.9
    def X(x): return x*1.9
    def Y(y): return 700-y*1.9
    for f in FURN: d.rectangle([X(f[0]),Y(f[3]),X(f[2]),Y(f[1])],fill="black")
    for name,x,y in PLACES:
        d.ellipse([X(x)-7,Y(y)-7,X(x)+7,Y(y)+7],fill="red")
        d.text((X(x)+10,Y(y)-12),name,fill="red",font=font)
    for seg in segs:
        pts=[(X(q[0]),Y(q[1])) for q in seg["poses_xy_headingrad"]]
        if len(pts)>1: d.line(pts,fill="red" if seg["kind"]=="reverse" else "black",width=2)
    if fr.get("person_active"):
        d.ellipse([X(fr["person_x"])-15,Y(fr["person_y"])-15,X(fr["person_x"])+15,Y(fr["person_y"])+15],fill="red")
    phi=math.radians(fr["phi_deg"])
    cx,cy=X(fr["x"]),Y(fr["y"])
    tip=(cx+28*math.cos(phi),cy-28*math.sin(phi))
    l=(cx+18*math.cos(phi+2.6),cy-18*math.sin(phi+2.6))
    r=(cx+18*math.cos(phi-2.6),cy-18*math.sin(phi-2.6))
    d.polygon([tip,l,r],fill="red")
    # fpv at x offset 640, 640x480
    ox=640
    d.rectangle([ox,0,ox+640,240],fill=(221,221,221))
    d.rectangle([ox,240,ox+640,480],fill=(153,153,153))
    cols=fr["columns_base_row"]; cw=640/len(cols)
    for c,row in enumerate(cols):
        if row<0: continue
        y=row*480
        top=max(0,480-y)
        d.rectangle([ox+c*cw,top,ox+(c+1)*cw+1,y],fill=(34,34,34))
        d.rectangle([ox+c*cw,y-2,ox+(c+1)*cw+1,y+1],fill=(0,0,0))
    d.line([ox+320,0,ox+320,480],fill="red",width=2)
    if fr["target_visible"]:
        cx2=ox+(0.5+fr["target_bearing_deg"]/64)*640
        w=max(8,fr["target_ang_size_deg"]/64*640)
        d.rectangle([cx2-w/2,240-w/2,cx2+w/2,240+w/2],outline="red",width=4)
        d.text((cx2-w/2,215-w/2),"目标",fill="red",font=font)
    if fr.get("waiting_dynamic"):
        d.text((ox+150,40),"停等：前方未知障碍",fill="red",font=fontb)
    d.text((ox+10,8),"第一视角 64°（几何投影，非真实相机）",fill="black",font=font)
    d.text((10,705),f"t={fr['t']:.1f}s {fr['route']} 航向真值={fr['phi_deg']:.0f}° 估计={fr['est_heading_deg']:.0f}° 期望={fr['desired_heading_deg']:.0f}° IMU={fr['imu_yaw_rate_deg_s']:.1f}°/s PID误差={fr['pid_err_deg']:.1f}° PWM={fr['steer_pwm']:.0f} v={fr['speed_cm_s']:.1f}cm/s",fill="black",font=font)
    img.save(f"/tmp/fpv_frames/{idx:05d}.png")
subprocess.run(["ffmpeg","-y","-framerate","8","-i","/tmp/fpv_frames/%05d.png",
                "-c:v","libx264","-pix_fmt","yuv420p","firstperson_loop.mp4"],
               check=True,capture_output=True)
print("wrote firstperson_loop.mp4")
