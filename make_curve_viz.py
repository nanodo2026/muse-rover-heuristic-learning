"""Draw the loop reference curve + actual simulated trajectory.

Display orientation frank-confirmed: sofa bottom-left, L-shaped long
table at top, wall side right-middle (display y = 350 - internal y).
Black/white/red only. Heading arrows are tangent to the curve.
"""
import json, math
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
font_manager.fontManager.addfont("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")
from matplotlib.font_manager import FontProperties
fp=FontProperties(fname="/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")
plt.rcParams["font.family"]=fp.get_name()
from matplotlib.patches import Rectangle, Circle

FURN = [("long_table",138,272,317,350),("long_table_leg",251,222,317,272),
        ("sofa",0,0,146,104),("round_table",239,0,317,83)]
PLACES = [("门边",32,175),("沙发边",203,63),("墙边",262,136),("长桌边",64,306)]
def dy(y): return y  # internal coords already display: sofa bottom-left, long table top

def base(ax, title):
    ax.set_xlim(0,317); ax.set_ylim(0,350); ax.set_aspect("equal")
    ax.set_title(title, fontsize=13)
    for name,x0,y0,x1,y1 in FURN:
        ax.add_patch(Rectangle((x0,y0),x1-x0,y1-y0,facecolor="black",edgecolor="black"))
    for name,x,y in PLACES:
        ax.plot(x,dy(y),"o",color="red",ms=9)
        ax.annotate(name,(x+6,dy(y)+6),fontsize=12,color="red",weight="bold")
    ax.set_xlabel("cm"); ax.set_ylabel("cm")

def arrows(ax, poses, step=10):
    for i in range(0,len(poses),step):
        x,y,phi = poses[i]
        # display heading: y flipped => angle negated
        ax.annotate("", xy=(x+16*math.cos(phi), dy(y)+16*math.sin(phi)),
                    xytext=(x,dy(y)),
                    arrowprops=dict(arrowstyle="->",color="red",lw=1.6))

segs=json.load(open("curve_loop.json"))
fig,axes=plt.subplots(1,2,figsize=(15,8))
base(axes[0],"参考曲线（先画后走）门边→沙发边→墙边→长桌边")
colors=["black","red","black","red"]
LEG_COLOR={"sofa_side":"black","wall_side":"red","long_table_side":"black","door":"red"}
for i,seg in enumerate(segs):
    poses=seg["poses_xy_headingrad"]
    xs=[p[0] for p in poses]; ys=[dy(p[1]) for p in poses]
    style="--" if seg["kind"]=="reverse" else "-"
    axes[0].plot(xs,ys,style,color="red" if seg["kind"]=="reverse" else LEG_COLOR.get(seg["leg"],"black"),lw=2.5,
                 label=f"{seg['leg']} {seg['kind']}")
    arrows(axes[0],poses,step=8)
axes[0].legend(fontsize=8,loc="upper center")

try:
    legs=json.load(open("loop_trial.json"))
    base(axes[1],"实际仿真轨迹 v62（车头切线）")
    for i,leg in enumerate(legs):
        xs=[p[0] for p in leg["traj"]]; ys=[dy(p[1]) for p in leg["traj"]]
        axes[1].plot(xs,ys,"-",color=colors[i%4],lw=2,label=f"{leg['route']} {leg['outcome']}")
        poses=[[leg["traj"][j][0],leg["traj"][j][1],leg["headings_rad"][j]] for j in range(len(xs))]
        arrows(axes[1],poses,step=45)
    axes[1].legend(fontsize=9,loc="lower right")
except FileNotFoundError:
    base(axes[1],"实际轨迹（未生成）")
plt.tight_layout()
plt.savefig("viz_curve_loop.png",dpi=130)
print("wrote viz_curve_loop.png")
