"""Visualisation: floor plan + representative trajectories (PNG) and a
playable animation (HTML). Black/white/red only, Chinese place labels.
START is drawn at the bottom of each route panel's legend order and END
at the top; on the plan itself, START = white circle with black ring,
END = red filled circle, success = black line, failure = red line.

Display orientation (frank, 2026-12-31 17:02 EST): sofa at bottom-left,
the way frank looks at his lab. Simulation coordinates are unchanged.
In the PNG (matplotlib, y up) sim y is plotted directly with a normal
axis -- sofa y=0..104 lands at the bottom. In the HTML canvas (y down)
every element (furniture, places, trajectories) is fed through the
same flip y_disp = 350 - y_sim. Both pictures are self-consistent and
show the identical layout.
Forward-only policy: no reversing anywhere in these trajectories.

Usage: python3 make_viz.py
Outputs: viz_trajectories.png, viz_animation.html
"""
import json
import math
import random

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import Rectangle, Circle

from sim import PLACES, DESKS, BOUNDS, sample_task, run_episode
from policy import make_policy

for f in font_manager.findSystemFonts():
    if "NotoSerifCJK" in f or "NotoSansCJK" in f:
        font_manager.fontManager.addfont(f)
plt.rcParams["font.family"] = ["Noto Sans CJK JP", "DejaVu Sans"]

PLACE_ZH = {"door": "门边", "long_table_side": "长桌边",
            "sofa_side": "沙发边", "wall_side": "墙边"}
FURN_ZH = {"long_table": "长桌", "long_table_leg": "长桌腿",
           "sofa": "沙发", "round_table": "圆桌"}


ROOM_H = BOUNDS[3]  # 350 cm


def fy(y):
    """Display flip: sim y (south/down on the mapped plan) -> display y
    with the sofa at bottom-left."""
    return ROOM_H - y


def collect():
    """Run held-out seeds 200..259 (perturb75), pick representative episodes."""
    eps = []
    for i in range(200, 260):
        rng = random.Random(i)
        start, goal, sname, gname = sample_task(rng, "perturb75")
        r = run_episode(make_policy(), start, goal, rng)
        r.update(seed=i, route=f"{sname}->{gname}",
                 route_zh=f"{PLACE_ZH[sname]}→{PLACE_ZH[gname]}")
        eps.append(r)
    succ = [e for e in eps if e["outcome"] == "success"]
    fail = [e for e in eps if e["outcome"] != "success"]
    # diverse routes, longer paths first
    def pick(pool, k):
        pool = sorted(pool, key=lambda e: -e["path_len_cm"])
        chosen, seen = [], set()
        for e in pool:
            if e["route"] not in seen:
                chosen.append(e); seen.add(e["route"])
            if len(chosen) == k:
                break
        return chosen
    return pick(succ, 4), pick(fail, 4), eps


def draw_plan(ax):
    x0, y0, x1, y1 = BOUNDS
    ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0,
                           facecolor="white", edgecolor="black", lw=3))
    for name, a, b, c, d in DESKS:
        ax.add_patch(Rectangle((a, b), c - a, d - b, facecolor="black",
                               edgecolor="black"))
        ax.text((a + c) / 2, (b + d) / 2, FURN_ZH[name], color="white",
                ha="center", va="center", fontsize=13, fontweight="bold")
    for name, (x, y) in PLACES.items():
        ax.plot(x, y, marker="s", ms=11, mfc="white", mec="black", mew=2.5, zorder=5)
        off = {"door": (10, 6), "long_table_side": (10, 6),
               "sofa_side": (-52, 14), "wall_side": (10, 6)}[name]
        ax.annotate(PLACE_ZH[name], (x, y), textcoords="offset points",
                    xytext=off, fontsize=14, fontweight="bold", color="black")
    ax.set_xlim(-15, x1 + 15)
    ax.set_ylim(-15, y1 + 15)  # normal axis: sofa (small y) bottom-left
    ax.set_aspect("equal")
    ax.axis("off")


def main():
    succ, fail, _ = collect()
    chosen = succ + fail
    fig, axes = plt.subplots(2, 4, figsize=(20, 11))
    fig.patch.set_facecolor("white")
    for ax, e in zip(axes.flat, chosen):
        draw_plan(ax)
        xs = [p[0] for p in e["traj"]]
        ys = [p[1] for p in e["traj"]]
        ok = e["outcome"] == "success"
        ax.plot(xs, ys, color="black" if ok else "red", lw=3, zorder=4)
        # END on top of legend, START at bottom (frank's display rule)
        ax.plot(xs[-1], ys[-1], "o", ms=15, mfc="red", mec="black", mew=2, zorder=6)
        ax.plot(xs[0], ys[0], "o", ms=15, mfc="white", mec="black", mew=3, zorder=6)
        title = (f"{e['route_zh']}  seed{e['seed']}\n"
                 f"{'成功 SUCCESS' if ok else '撞家具 COLLISION'}  "
                 f"{e['time_s']}s  路径{e['path_len_cm']:.0f}cm")
        ax.set_title(title, fontsize=14, fontweight="bold",
                     color="black" if ok else "red")
    fig.suptitle("Muse Rover 仿真轨迹（单目+IMU，无深度，前进-only无倒车）黑线=成功 红线=撞家具\n"
                 "白圈=START起点 红点=END终点 黑块=家具 方块=命名地点（沙发在左下角）",
                 fontsize=19, fontweight="bold")
    fig.tight_layout(rect=[0, 0, 1, 0.93])
    fig.savefig("viz_trajectories.png", dpi=130, facecolor="white")
    print("wrote viz_trajectories.png")
    for e in chosen:
        print(e["seed"], e["route"], e["outcome"], e["time_s"], "s")

    # ---- animation HTML (self-contained, black/white/red) ----
    data = []
    for e in chosen:
        pts = e["traj"][::2]
        data.append({"label": f"{e['route_zh']} seed{e['seed']} "
                              f"{'成功' if e['outcome']=='success' else '撞家具'}",
                     "ok": e["outcome"] == "success",
                     "pts": [[round(x), round(fy(y))] for x, y in pts]})
    html = """<!DOCTYPE html><html lang="zh"><head><meta charset="utf-8">
<title>Muse Rover 仿真动画</title>
<style>body{font-family:sans-serif;background:#fff;color:#000;text-align:center}
button{font-size:20px;padding:8px 22px;margin:6px;border:3px solid #000;background:#fff;cursor:pointer}
select{font-size:18px;padding:6px}</style></head><body>
<h2>Muse Rover 仿真动画（单目+IMU，无深度，前进-only无倒车，沙发在左下角）</h2>
<p>黑线=成功轨迹　红线=撞家具　白圈=START起点　红点=END终点　黑块=家具</p>
<select id="sel"></select><button id="play">▶ 播放</button>
<br><canvas id="cv" width="634" height="700" style="border:3px solid #000"></canvas>
<script>
const DATA=__DATA__, PLACES=__PLACES__, DESKS=__DESKS__;
const cv=document.getElementById('cv'), ctx=cv.getContext('2d');
const sel=document.getElementById('sel');
DATA.forEach((d,i)=>{let o=document.createElement('option');o.value=i;o.textContent=d.label;sel.appendChild(o);});
let timer=null;
function draw(ep, upto){
  ctx.fillStyle='#fff'; ctx.fillRect(0,0,634,700);
  const S=2; // px per cm
  ctx.fillStyle='#000';
  DESKS.forEach(d=>{ctx.fillRect(d[1]*S,d[2]*S,(d[3]-d[1])*S,(d[4]-d[2])*S);
    ctx.fillStyle='#fff';ctx.font='bold 26px sans-serif';ctx.textAlign='center';
    ctx.fillText(d[0],(d[1]+d[3])/2*S,(d[2]+d[4])/2*S+9);ctx.fillStyle='#000';});
  ctx.font='bold 24px sans-serif';ctx.textAlign='left';
  Object.entries(PLACES).forEach(([n,p])=>{
    ctx.strokeStyle='#000';ctx.lineWidth=4;ctx.strokeRect(p[0]*S-9,p[1]*S-9,18,18);
    ctx.fillStyle='#000';ctx.fillText(n,p[0]*S+14,p[1]*S+8);});
  const pts=ep.pts.slice(0,upto);
  ctx.strokeStyle=ep.ok?'#000':'#f00';ctx.lineWidth=5;ctx.beginPath();
  pts.forEach((p,i)=>i?ctx.lineTo(p[0]*S,p[1]*S):ctx.moveTo(p[0]*S,p[1]*S));ctx.stroke();
  let s=ep.pts[0], e=ep.pts[ep.pts.length-1], cur=pts[pts.length-1]||s;
  ctx.beginPath();ctx.arc(s[0]*S,s[1]*S,13,0,7);ctx.fillStyle='#fff';ctx.fill();
  ctx.lineWidth=5;ctx.strokeStyle='#000';ctx.stroke();
  ctx.fillStyle='#000';ctx.font='bold 22px sans-serif';ctx.fillText('START 起点',s[0]*S+18,s[1]*S+8);
  ctx.beginPath();ctx.arc(e[0]*S,e[1]*S,13,0,7);ctx.fillStyle='#f00';ctx.fill();ctx.stroke();
  ctx.fillStyle='#f00';ctx.fillText('END 终点',e[0]*S+18,e[1]*S+8);
  ctx.beginPath();ctx.arc(cur[0]*S,cur[1]*S,28*S/2,0,7);
  ctx.strokeStyle='#f00';ctx.lineWidth=5;ctx.stroke();
  ctx.beginPath();ctx.arc(cur[0]*S,cur[1]*S,7,0,7);ctx.fillStyle='#f00';ctx.fill();
}
function play(){
  const ep=DATA[sel.value]; let i=1; clearInterval(timer);
  timer=setInterval(()=>{draw(ep,i); i+=2; if(i>ep.pts.length+4)clearInterval(timer);},60);
}
document.getElementById('play').onclick=play;
sel.onchange=()=>draw(DATA[sel.value],DATA[sel.value].pts.length);
draw(DATA[0],DATA[0].pts.length);
</script></body></html>"""
    # display flip for canvas too (canvas y grows downward, so feed
    # flipped coordinates: sofa rect lands at bottom-left)
    desks_zh = [[FURN_ZH[n], a, fy(d), c, fy(b)] for n, a, b, c, d in DESKS]
    places_zh = {PLACE_ZH[k]: [v[0], fy(v[1])] for k, v in PLACES.items()}
    html = (html.replace("__DATA__", json.dumps(data, ensure_ascii=False))
                .replace("__PLACES__", json.dumps(places_zh, ensure_ascii=False))
                .replace("__DESKS__", json.dumps(desks_zh, ensure_ascii=False)))
    with open("viz_animation.html", "w") as f:
        f.write(html)
    print("wrote viz_animation.html")


if __name__ == "__main__":
    main()
