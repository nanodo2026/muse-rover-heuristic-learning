"""Animation: reference curve + actual car (heading tangent) walking it."""
import json
segs=json.load(open("curve_loop.json"))
legs=json.load(open("loop_trial.json"))
data=json.dumps({"segs":segs,"legs":legs})
html="""<!doctype html><meta charset="utf-8"><title>Muse Autonomous Rover curve loop</title>
<body style="background:#fff;color:#000;font-family:sans-serif">
<h2>参考曲线 + 实际行走（车头切线）门边→沙发边→墙边→长桌边</h2>
<canvas id="c" width="634" height="700" style="border:2px solid #000"></canvas>
<br><button onclick="play()">播放</button> <span id="s"></span>
<script>
const D=__DATA__;
const cv=document.getElementById('c'),ctx=cv.getContext('2d');
const F=[[138,272,317,350],[251,222,317,272],[0,0,146,104],[239,0,317,83]];
const P=[["门边",32,175],["沙发边",203,63],["墙边",262,136],["长桌边",64,306]];
function X(x){return x*2} function Y(y){return 700-y*2}
function draw(frame){
 ctx.fillStyle="#fff";ctx.fillRect(0,0,634,700);
 ctx.fillStyle="#000";
 for(const f of F)ctx.fillRect(X(f[0]),Y(f[3]),X(f[2]-f[0]),Y(0)-Y(f[3]-f[1]));
 ctx.font="bold 22px sans-serif";
 for(const p of P){ctx.fillStyle="#f00";ctx.beginPath();ctx.arc(X(p[1]),Y(p[2]),7,0,7);ctx.fill();ctx.fillText(p[0],X(p[1])+10,Y(p[2]));}
 // reference curve
 for(const seg of D.segs){
   ctx.strokeStyle=seg.kind=="reverse"?"#f00":"#000";ctx.lineWidth=2;
   ctx.setLineDash(seg.kind=="reverse"?[6,5]:[]);
   ctx.beginPath();
   seg.poses_xy_headingrad.forEach((q,i)=>{i?ctx.lineTo(X(q[0]),Y(q[1])):ctx.moveTo(X(q[0]),Y(q[1]))});
   ctx.stroke();ctx.setLineDash([]);
 }
 // actual trajectory up to frame
 let n=0,car=null;
 for(const leg of D.legs){
   ctx.strokeStyle="#f00";ctx.lineWidth=2.5;ctx.beginPath();
   for(let i=0;i<leg.traj.length&&n<frame;i++,n++){
     const q=leg.traj[i]; i?ctx.lineTo(X(q[0]),Y(q[1])):ctx.moveTo(X(q[0]),Y(q[1]));
     car=[q[0],q[1],leg.headings_rad[i],leg.route];
   }
   ctx.stroke();
 }
 if(car){
   const[x,y,phi]=car;
   ctx.save();ctx.translate(X(x),Y(y));ctx.rotate(-phi);
   ctx.fillStyle="#f00";ctx.beginPath();
   ctx.moveTo(26,0);ctx.lineTo(-18,-14);ctx.lineTo(-18,14);ctx.closePath();ctx.fill();
   ctx.restore();
   document.getElementById('s').textContent=car[3];
 }
}
let total=D.legs.reduce((a,l)=>a+l.traj.length,0),f=0,timer=null;
function play(){clearInterval(timer);f=0;timer=setInterval(()=>{draw(f+=4);if(f>=total)clearInterval(timer)},30)}
draw(total);
</script></body>"""
open("viz_curve_animation.html","w").write(html.replace("__DATA__",data))
print("wrote viz_curve_animation.html")
