"""Draw the exported planner results and independently verify predicted areas."""
from pathlib import Path
import csv
import sys
import numpy as np
import matplotlib as mpl
mpl.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties
from matplotlib.collections import LineCollection
from matplotlib.colors import ListedColormap
from matplotlib.lines import Line2D
from matplotlib.patches import Patch, Rectangle

raw, out, regular, bold = map(Path, sys.argv[1:5])
out.mkdir(exist_ok=True,parents=True)
font = FontProperties(fname=str(regular))
heavy = FontProperties(fname=str(bold))
mpl.rcParams.update({"axes.unicode_minus":False,"font.family":"DejaVu Sans"})
navy,gray,green,orange,blue,red = "#102F46","#476176","#007663","#BF5706","#275CBB","#BB3C39"
blank,washed,repeat,block,prior = "#FFE4B1","#A4E2CE","#51AFAD","#26394D","#DFE7EF"
C = [blank,washed,repeat,block,prior,"#FFFFFF"]
summary={row["scene"]:{k:float(v) for k,v in row.items() if k!="scene" and v}
         for row in csv.DictReader((raw/"metrics.csv").open())}

def read(key,kind):
    return np.loadtxt(raw/(key+"_"+kind+".csv"),delimiter=",",skiprows=int(kind!="grid"),ndmin=2)

def raster(key):
    m=summary[key]
    grid=read(key,"grid")
    # Sum by distinct brush passes on each cell. A centreline alone cannot
    # establish wash coverage. Reconstruct from the exported tool stations.
    hits=np.zeros_like(grid)
    xy=read(key,"brush")
    for group in np.unique(xy[:,2]):
        pts=xy[xy[:,2]==group,:2]/.05-.5
        x,y=pts[:,0,None],pts[:,1,None]
        dx,dy=np.meshgrid(np.arange(-5,6),np.arange(-5,6))
        i=np.rint(x).astype(int)+dx.ravel()
        j=np.rint(y).astype(int)+dy.ravel()
        valid=((i-x)**2+(j-y)**2<=25)&(i>=0)&(i<240)&(j>=0)&(j<180)
        hits[j[valid],i[valid]]+=1
    new=((grid==0)&(hits>0)).sum()*.0025
    dup=(np.maximum(0,hits[grid==0]-1).sum()+hits[grid==50].sum())*.0025
    assert abs(new-m["new_m2"])<1.e-6 and abs(dup-m["overlap_m2"])<1.e-6,(key,new,dup)
    tile=np.where(grid==0,np.minimum(hits,2),np.where(grid==50,np.where(hits>0,2,4),np.where(grid==100,3,5)))
    return tile.astype(int),grid

# Captions are tied to this regression dataset. Do not silently reuse them
# with a different planner revision.
for name, expected in {"fixed_base":35.055, "fixed_best":37.4675,
                       "hinged_base":34.94, "hinged_best":37.3475,
                       "strip_base":.32, "margin_best":25.3925}.items():
    assert abs(summary[name]["new_m2"]-expected)<1.e-6, "Refresh captions for "+name
data={key:raster(key) for key,m in summary.items() if m["variant"]>=0}

def txt(f,x,y,s,size=12,col=navy,b=False,align="left"):
    f.text(x,y,s,ha=align,va="center",color=col,fontsize=size,fontproperties=heavy if b else font)
def canvas(n,title,sub,h=6.65):
    f=plt.figure(figsize=(13,h),facecolor="white")
    txt(f,.038,1-.34/h,n+"   /   清洁覆盖测试",11,green,True)
    txt(f,.962,1-.34/h,"ROSIWIT    /    NAVIGATION     •     5c132891",9,gray,False,"right")
    txt(f,.035,1-.83/h,title,21,navy,True)
    txt(f,.038,1-1.27/h,sub,11.4,gray)
    return f

def panel(f,box,key,show=True,tiles=None,zoom=None):
    m=summary[key];w,h=m["width"],m["height"]
    a=f.add_axes(box)
    a.imshow(data[key][0] if tiles is None else tiles,cmap=ListedColormap(C),vmin=0,vmax=len(C)-1,
             origin="lower",extent=(0,12,0,9),interpolation="nearest")
    if show:
        p=read(key,"path")
        seg=np.stack((p[:-1,:2],p[1:,:2]),axis=1)
        for wet,col,lw,style in [(False,orange,1.55,"solid"),(True,navy,1.22,"solid")]:
            a.add_collection(LineCollection(seg[p[1:,4]==wet],color=col,lw=lw,linestyle=style,zorder=3))
        d=np.diff(p[:,:2],axis=0);step=np.linalg.norm(d,axis=1)
        s=np.cumsum(step)
        for target in np.arange(.97,s[-1],2.35):
            i=np.searchsorted(s,target)
            if p[i+1,4] and step[i]>0:
                v=d[i]/step[i]
                a.annotate("",xy=p[i,:2]+.065*v,xytext=p[i,:2]-.065*v,
                           arrowprops=dict(arrowstyle="-|>",color=navy,lw=1.2,shrinkA=0,shrinkB=0,mutation_scale=10))
        a.scatter(*p[p[:,6]==1,:2].T,s=14,c="white",edgecolors=orange,linewidths=1.1,zorder=4)
        for pt,col,mark in [(p[0],blue,"o"),(p[-1],red,"s")]:
            a.scatter(*pt[:2],s=59,c=col,marker=mark,edgecolors="white",linewidths=1.2,zorder=6)
    a.set_xlim(1,1+w);a.set_ylim(1,1+h)
    if zoom:
        a.set_xlim(*zoom[:2]);a.set_ylim(*zoom[2:])
    a.set_aspect("equal")
    for sp in a.spines.values():sp.set_color("#A0AFBC")
    a.tick_params(colors=gray,labelsize=9,length=3)
    return a

def keyline(f,extra=None):
    items=[Patch(fc=washed,label="预计新增"),Patch(fc=repeat,label="重复刷洗"),Patch(fc=blank,label="预计未刷")]
    if extra:items.append(Patch(fc=extra[0],label=extra[1]))
    items += [Line2D([],[],color=navy,lw=2,label="开刷行驶"),
              Line2D([],[],color=orange,marker="o",mfc="white",lw=1.5,label="空驶 / 原地转向"),
              Line2D([],[],color=blue,marker="o",ls="",label="起点"),
              Line2D([],[],color=red,marker="s",ls="",label="终点")]
    f.legend(handles=items,loc="lower center",bbox_to_anchor=(.5,.015),ncol=len(items),
             columnspacing=1.4,handlelength=1.35,frameon=False,prop=FontProperties(fname=str(regular),size=10.5))
def save(f,n):
    f.savefig(out/(n+".png"),dpi=175,facecolor="white")
    plt.close(f)

def pair(n,name,title,sub,left,right,la,lb,extra=None):
    h=7.45 if name in ("03-fixed","04-hinged") else 6.35
    f=canvas(n,title,sub,h)
    for x,key,lab in [(.052,left,la),(.542,right,lb)]:
        m=summary[key]
        txt(f,x,1-1.86/h,lab,14,green,True)
        txt(f,x,1-2.23/h,"预计新增 %.4g m²     空驶 %.2f m     原地转向 %d 次"%(m["new_m2"],m["transit_m"],m["pivots"]),10.6)
        panel(f,[x,.88/h,.414,1-3.35/h],key)
    keyline(f,extra)
    save(f,name)

pair("01","01-layout","有障碍岛时，扫线被切分成更多短段",
     "两图均为 8 × 4 m，坐标单位为米。此处仅比较扫线几何，车体外形参数为零，不能据此验证实车间隙。",
     "room_best","island_best","空房间   /   9 个开刷段","中央障碍岛   /   22 个开刷段",(block,"静态障碍"))
for num,model,label,change in [("03","fixed","固定式","2.4125"),("04","hinged","铰接式","2.4075")]:
    pair(num,num+"-"+model,label+"水扒   /   利用边带延伸行末，预计多洗 "+change+" m²",
         "8 × 6 m，边带 1 m，刷盘前置 0.30 m，水扒后置 0.30 m。"+("铰臂 0.25 m、单侧极限 0.52 rad 为仿真值。" if model=="hinged" else "橙色为停刷后继续行驶或转场的部分。"),
         model+"_base",model+"_best","基准方案   /   原方向","选中方案   /   行末延伸")


f=canvas("02","同一障碍岛   /   加入车体外形后，原内缩量下没有可用路线",
         "车体检测框前伸 0.55 m、后伸 0.30 m、半宽 0.405 m。左图只画障碍和车心禁入区，右图为扩大内缩的诊断对照。",6.6)
txt(f,.052,.716,"内缩 0.405 m   /   0 个可行候选",14,red,True)
txt(f,.542,.716,"内缩 1.05 m   /   4 个可行候选",14,green,True)
txt(f,.052,.66,"仅显示车心禁入区及障碍，未生成可执行路线。",10.6)
txt(f,.542,.66,"预计新增 25.3925 m²，仍有 5.5575 m² 未刷。",10.6)
grid=data["island_best"][1]
Y,X=np.indices(grid.shape)
d=np.maximum.reduce([88-X,X-108,X*0])+np.maximum.reduce([49-Y,Y-68,Y*0])
assert summary["body_best"]["variant"]==-1
tiles=np.where(d==0,3,np.where(d<=np.ceil(.405/.05),4,5))
panel(f,[.052,.164,.414,.44],"island_best",False,tiles)
panel(f,[.542,.164,.414,.44],"margin_best")
txt(f,.052,.126,"浅灰蓝为车心禁入区，深色为静态障碍。",9.8,gray)
txt(f,.542,.126,"1.05 m 仅作对照，尚未标定为设备参数。",9.8,gray)
keyline(f,(block,"静态障碍"))
save(f,"02-obstacle")

f=canvas("05","漏扫补洗   /   首行偏移 15 cm 后，重新规划能补回 80% 漏扫面积",
         "6 × 3 m，原路径中心附近已刷。下排放大区域底边 0.5 m，展示规划器按刷盘宽度找回的条带。",7.2)
key="strip_base"
t,g=data[key]
before=np.where(g==50,4,np.where(g==0,0,5))
for x,title,desc,show in [(.052,"偏移后   /   待刷 0.40 m²","灰蓝色为上一轮已刷区域。",False),
                          (.542,"补扫方案   /   预计剩余 0.08 m²","预计补回 0.32 m²，同时重复刷洗 2.365 m²。",True)]:
    txt(f,x,.742,title,14,green,True)
    txt(f,x,.689,desc,10.5)
    a=panel(f,[x,.266,.414,.39],key,show,t if show else before)
    a.add_patch(Rectangle((1,1),6,.5,fill=False,edgecolor=blue,lw=1.35,ls="--"))
    a=panel(f,[x,.122,.414,.066],key,show,t if show else before,(1,7,1,1.5))
    a.set_yticks([1,1.5])
    for sp in a.spines.values():sp.set_color(blue)
keyline(f,(prior,"上一轮已刷"))
save(f,"05-resweep")

f=canvas("06","铰接水扒换行   /   五次开刷，原地转向前均已收完",
         "5 × 2 m 理想轨迹回放。每次停刷后继续前行，待回收记录降至零后再原地转向。横轴是合成回放时间。",7.0)
trace=read("rows_best","trace")
t=trace[:,0]
assert trace[trace[:,5]==1,7].max()==0 and trace[-1,-1]==0
for j,(col,label,color,lim,ticks) in enumerate([(7,"待回收记录数",green,(-4,80),[0,35,70]),(6,"摆角  /  rad",blue,(-.62,.62),[-.52,0,.52])]):
    a=f.add_axes([.105,.445-j*.29,.84,.226])
    a.set(xlim=(0,t[-1]),ylim=lim,yticks=ticks)
    for k,c in [(4,"#DBF5EC"),(5,"#FCE4CB")]:
        a.fill_between(t,*lim,where=trace[:,k]>.5,color=c,lw=0)
    a.plot(t,trace[:,col],c=color,lw=1.9)
    a.set_ylabel(label,fontproperties=font,fontsize=11,color=navy)
    a.spines[["top","right","left"]].set_visible(False)
    a.spines["bottom"].set_color("#9EB8C5")
    a.grid(axis="y",color="#9EB8C5",alpha=.45,lw=.55)
    a.tick_params(colors=gray,length=2,labelsize=10)
    if not j:a.tick_params(labelbottom=False)
    else:a.set_xlabel("回放时间  /  s",fontproperties=font,fontsize=10,color=gray)
for i,v in enumerate(t[np.where(np.diff(trace[:,4])==1)[0]+1]):
    txt(f,.105+.84*(v+7)/t[-1],.699,"第 %d 行"%(i+1),10,green,True,"center")
f.legend(handles=[Patch(fc="#DBF5EC",label="开刷"),Patch(fc="#FCE4CB",label="原地转向"),
                  Patch(fc="white",ec=gray,label="停刷前行 / 转场")],loc="upper center",bbox_to_anchor=(.5,.785),
         frameon=False,ncol=3,prop=FontProperties(fname=str(regular),size=11))
txt(f,.052,.04,"待回收峰值 69 条，记录数不代表水量或面积。摆角来自被动铰接模型，机械限位为 ±0.52 rad。",10,gray)
save(f,"06-row-cycle")
print("Reconciled",len(data),"successful exports. Turn and terminal pending counts are zero.")


f=canvas("07","逐格对照   /   行末延伸带来的新增和损失分布在哪里",
         "固定式水扒，两个方案使用相同起点、地图和工具尺寸。按 5 cm 栅格比较，红色小块表示仅基准方案刷到。",6.8)
base,best=(data["fixed_"+k][0] for k in ["base","best"])
delta=np.where((base==0)&(best>0),2,np.where((base>0)&(best==0),3,np.where(best==0,0,1)))
a=f.add_axes([.06,.115,.48,.62])
a.imshow(delta,origin="lower",extent=(0,12,0,9),cmap=ListedColormap(["#F8E3B8","#DDE6EC",green,red]),interpolation="nearest")
a.set(xlim=(1,9),ylim=(1,7))
a.tick_params(labelsize=10,colors=gray)
for sp in a.spines.values():sp.set_color("#ABBDCA")
vals=[(delta[20:140,20:180]==i).sum()*.0025 for i in range(4)]
assert abs(vals[2]-vals[3]-2.4125)<1e-6
txt(f,.60,.683,"净增  %.4f m²"%(vals[2]-vals[3]),22,green,True)
for j,(i,col,lab) in enumerate([(2,green,"仅延伸方案覆盖"),(3,red,"仅基准方案覆盖"),(1,"#DDE6EC","两者均覆盖"),(0,"#F8E3B8","两者均未覆盖")]):
    y=.56-j*.082
    f.patches.append(Rectangle((.60,y-.011),.013,.024,transform=f.transFigure,fc=col))
    txt(f,.629,y,lab,12)
    txt(f,.927,y,"%.4f m²"%vals[i],12,navy,True,"right")
txt(f,.60,.164,"外圈仍有连续未刷区。只看净增面积会掩盖局部损失。",10.4,gray)
save(f,"07-difference")

from matplotlib.patches import Circle,Arc
f=canvas("08","收水几何   /   为什么停刷后还需要继续前行",
         "俯视示意，位置和宽度按米绘制。以驱动轴中心为原点，假设 base_link 与其重合。虚线仅演示摆角变化。",6.45)
a=f.add_axes([.04,.10,.57,.655])
a.set(xlim=(-.78,.85),ylim=(-.61,.6),aspect="equal")
a.axis("off")
a.add_patch(Rectangle((-.30,-.25),.85,.50,fc="#EDF4F7",ec="none"))
a.plot([-.67,.72],[0,0],ls="--",color="#9EB6C2",lw=.9)
a.add_patch(Circle((.30,0),.25,fc=washed,ec=green,lw=1.6))
a.plot([0,0],[-.27,.27],lw=2,color=navy)
a.plot([-.30,-.30],[-.405,.405],lw=4.5,color=blue,solid_capstyle="round")
a.plot([-.30,-.05],[0,0],lw=2,color=blue)
phi=.43
pivot=np.array([-.05,0])
center=pivot-.25*np.array([np.cos(phi),np.sin(phi)])
n=.405*np.array([-np.sin(phi),np.cos(phi)])
a.plot(*np.stack([center-n,center+n]).T,ls="--",color=orange,lw=1.6)
a.plot(*np.stack([pivot,center]).T,color=orange,ls="--",lw=1.2)
a.scatter(*pivot,s=38,color=orange,zorder=4)
a.scatter([0,.3],[0,0],s=28,color=navy,zorder=4)
def ann(x,y,s,c=navy,ha="center"):
    a.text(x,y,s,fontproperties=font,ha=ha,va="center",color=c,fontsize=11)
def dim(p,q):
    a.annotate("",xy=p,xytext=q,arrowprops=dict(arrowstyle="<->",shrinkA=0,shrinkB=0,color=gray,lw=1))
dim((-.53,-.405),(-.53,.405))
ann(-.576,0,"0.81 m",blue,"right")
dim((.61,-.25),(.61,.25))
ann(.655,0,"0.50 m",green,"left")
ann(-.34,.495,"水扒",blue)
ann(.30,.34,"刷盘",green)
ann(0,.353,"驱动轴")
dim((-.3,-.47),(0,-.47));dim((0,-.47),(.30,-.47))
ann(-.15,-.54,"0.30 m");ann(.15,-.54,"0.30 m")
a.annotate("",xy=(.57,.465),xytext=(.12,.465),arrowprops=dict(arrowstyle="-|>",lw=1.5,color=navy))
ann(.34,.53,"前进方向")
txt(f,.633,.635,"约 0.85 m",26,green,True)
txt(f,.633,.534,"直行时从水扒到刷盘最前缘",12,navy,True)
txt(f,.633,.448,"0.30 + 0.30 + 0.25 = 0.85 m",12,gray)
txt(f,.633,.342,"实际执行按待回收记录决定停止位置。",11,navy)
txt(f,.633,.272,"橙点为铰点，虚线为摆动后的水扒。",11,navy)
txt(f,.633,.202,"仿真臂长 0.25 m，实机需要重新标定。",11,navy)
save(f,"08-geometry")

# P1 probes are separate from the default route tests.
turns=np.loadtxt(raw/"turns.csv",delimiter=",",skiprows=1)
arc=np.loadtxt(raw/"turn_path.csv",delimiter=",",skiprows=1)
assert turns[:,2].tolist()==[0,8,8,0] and turns[:,3].tolist()==[17,1,1,17]
f=canvas("09","换行对照   /   加入收水曲率上限后，8 个连续换行全部回退",
         "8 × 6 m，无障碍，边带 1 m。放大同一对相邻扫线的连接处，坐标单位为米。仅对照几何生成器。",6.65)
for i,lab in enumerate(["默认停转","半圆换行","连续曲率换行","加入曲率上限"]):
    x=.06+i*.236
    txt(f,x,.712,lab,13,green,True)
    txt(f,x,.646,"%d 段弧线   /   %d 次原地转向"%(turns[i,2],turns[i,3]),10.2)
    a=f.add_axes([x,.186,.186,.411])
    p=arc[arc[:,0]==i]
    k=np.flatnonzero((p[:,4]==2)&(p[:,1]>7.86)&(p[:,2]<2.2))[0]
    end=k+np.flatnonzero((p[k:,4]==2)&(p[k:,2]>2.55)&(p[k:,1]<7.43))[0]
    pts=p[k-11:end+1]
    a.plot(pts[:,1],pts[:,2],color=navy,lw=2)
    idx=(pts[:,4]!=2)
    q=pts[np.where(idx)[0][0]-1:np.where(idx)[0][-1]+1]
    a.plot(q[:,1],q[:,2],color=orange if i in [0,3] else green,lw=3,marker="o" if i in [0,3] else None,ms=2)
    for yy,xx,sign in ((2.125,7.68,1),(2.575,7.61,-1)):
        a.annotate("",xy=(xx+.12*sign,yy),xytext=(xx,yy),
                   arrowprops=dict(arrowstyle="-|>",color=navy,mutation_scale=13))
    a.set(xlim=(7.45,8.55),ylim=(1.94,2.78),xticks=[7.5,8,8.5],yticks=[2.,2.35,2.7],aspect="equal")
    a.grid(True,lw=.55,c="#DCE6EC")
    a.tick_params(labelsize=8,colors=gray)
    for sp in a.spines.values():sp.set_color("#A3B4C3")
    txt(f,x,.177,"全程 %.2f m"%turns[i,6],11,gray)
txt(f,.06,.089,"首对行距 0.45 m，半圆曲率约 4.44 /m。该铰接模型的示例上限为 1.875 /m，不能靠降低车速解决。",11.5,navy,True)
save(f,"09-turns")

edge=list(csv.DictReader((raw/"boundary.csv").open()))
f=canvas("10","贴边指令   /   对称墙面产生镜像转向，失去可靠墙面时停止",
         "直接调用 followBoundary，输入左右镜像的合成扫描点。采用 500 mm 刷盘和 40 mm 车体最小间隙。",6.5)
rows=["双门框","内凹角","外凸角","无支撑墙端","前景障碍","障碍贴近车体"]
for k,v in enumerate(["v","w"]):
    x=.142+k*.465
    txt(f,x,.679,"线速度  /  m/s" if not k else "角速度  /  rad/s",12,green,True)
    a=f.add_axes([x,.15,.335,.485])
    for side,c,y in [("1",green,-.16),("-1",blue,.16)]:
        values=[float(r[v]) for r in edge if r["side"]==side]
        a.barh(np.arange(6)+y,values,height=.27,color=c,label="左墙" if side=="1" else "右墙")
        for j,num in enumerate(values):
            if num:a.text(num+(1 if num>0 else -1)*(.004 if not k else .018),j+y,("%g"%num),size=8,color=c,ha="left" if num>0 else "right",va="center")
            elif side=="1":a.text(.004 if not k else .02,j,"0",va="center",fontsize=10,color=gray)
    a.set_xlim((-.005,.185) if not k else (-.55,.55))
    a.axvline(0,color=gray,lw=.75)
    a.set_yticks(np.arange(6),labels=rows if not k else [""]*6,fontproperties=font)
    a.invert_yaxis()
    a.spines[:].set_visible(False)
    a.tick_params(length=0,labelsize=10,colors=gray,pad=7)
    a.grid(axis="x",alpha=.2)
f.legend(handles=[Patch(fc=green,label="左墙"),Patch(fc=blue,label="右墙")],loc="lower center",
         bbox_to_anchor=(.5,.012),ncol=2,frameon=False,prop=FontProperties(fname=str(regular),size=11))
txt(f,.945,.68,"单帧候选指令，未验证完整回接。",9.5,gray,False,"right")
save(f,"10-boundary")

slip=np.loadtxt(raw/"adaptive.csv",delimiter=",",skiprows=1)
f=canvas("11","打滑反馈   /   触发限幅后，即使反馈中断也不会立即放开",
         "10 Hz 合成输入，偏航角速度残差 0.8 rad/s，试验阈值 0.25 rad/s。图中纵轴为限幅比例，不是实测车速。",6.15)
a=f.add_axes([.09,.177,.855,.47])
a.axvspan(2,3.2,fc="#FFE4B1");a.axvspan(3.2,4.8,fc="#DCE6EF")
for k,lab,c in [(2,"线速度",green),(3,"角速度",blue),(4,"加速度",orange),(5,"置信度",gray)]:
    a.plot(slip[:,0],slip[:,k],color=c,lw=2.2 if k!=5 else 1.5,ls="-" if k!=5 else "--",label=lab)
a.set(xlim=(0,14),ylim=(-.04,1.08),yticks=[0,.25,.5,.75,1])
a.set_yticklabels(["0","25%","50%","75%","100%"])
a.set_xlabel("时间  /  s",fontproperties=font,fontsize=10.5)
a.spines[["top","right","left"]].set_visible(False)
a.grid(axis="y",lw=.6,alpha=.35)
a.tick_params(labelsize=10,colors=gray)
for t,lab in [(2.6,"高残差"),(4,"断流"),(9.5,"恢复正常输入，缓慢解除限制")]:
    a.text(t,1.15,lab,fontproperties=font,color=navy,fontsize=10,ha="center")
a.legend(loc="upper right",bbox_to_anchor=(1.02,-.15),ncol=4,frameon=False,prop=FontProperties(fname=str(regular),size=10))
save(f,"11-adaptive")
