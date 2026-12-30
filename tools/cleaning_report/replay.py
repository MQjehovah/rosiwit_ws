"""Render time-ordered pickup and brush sweeps from exported ROS-independent trace."""
from pathlib import Path
import math
import argparse
import csv
import subprocess
import functools
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from math import sin,cos

# The input is produced by export.cpp --rows-700. Offsets and arm must
# match the C++ articulation trace; the drive and base_link frames coincide.
BRUSH_X,BAR_X,ARM,HALF=.20,-.26,.25,.35

def configure(argv=None):
    global args,dst,regular,bold,R,reach,rows
    parser=argparse.ArgumentParser(description=__doc__)
    for key in ("source","dst","regular","bold"):
        parser.add_argument(key,type=Path)
    for key,value in (("diameter",.25),("spacing",.25),("stagger",0.),("brush-y",0.)):
        parser.add_argument("--"+key,type=float,default=value,help="metres, left minus right for stagger")
    args=parser.parse_args(argv)
    source,dst,regular,bold=args.source,args.dst,args.regular,args.bold
    R=args.diameter/2
    if not (0<R and args.spacing>=0 and math.isclose(args.spacing+args.diameter,.5)):
        parser.error("Equal discs must span 0.500 m in total")
    reach=max(.71,math.hypot(abs(BRUSH_X)+abs(args.stagger)/2,abs(args.brush_y)+args.spacing/2)+R)
    dst.mkdir(exist_ok=True,parents=True)
    rows=np.loadtxt(source,delimiter=",",skiprows=1)
    rows=np.vstack(([0,1.8,1.5,0,0,0,0,0],rows))
    assert np.allclose(np.diff(rows[:,0]),.05) and rows[-1,7]==0

fps,stride=20,4
# 5 mm pixel centres, with histories clipped to the 5 m x 2 m assigned zone.
width,height=1000,400
px=200
X=(np.arange(width)+.5)/px+1
Y=3-(np.arange(height)+.5)/px
B=np.zeros((height,width),np.uint16)
S=B.copy()
navy="#112F45"; slate="#476276"; border="#C6D5DC"; teal="#007962"; amber="#B65005"; blue="#1A59C3"
green="#83D9C5";yellow="#FFB041";sky="#9DBFFC";light="#F4F8FA";white="#FFFFFF"
@functools.lru_cache(None)
def font(size,strong):
    return ImageFont.truetype(str(bold if strong else regular),size)
def txt(d,x,y,t,n=22,c=navy,b=False,anchor="lm"):
    d.text((x,y),t,font=font(n,b),fill=c,anchor=anchor)
def swatch(d,x,y,c,label):
    d.rounded_rectangle((x,y-8,x+17,y+9),radius=4,fill=c)
    txt(d,x+26,y,label,18,slate)

def geom(x,y,h,j):
    # Brush and pivot coordinates in the drive frame. Blade pose follows the arm.
    a=h+j
    front=[]
    for side in (1,-1):
        dx=BRUSH_X+side*args.stagger/2
        dy=args.brush_y+side*args.spacing/2
        front.append((x+dx*cos(h)-dy*sin(h),y+dx*sin(h)+dy*cos(h)))
    pivot=(x+(BAR_X+ARM)*cos(h),y+(BAR_X+ARM)*sin(h))
    rear=(pivot[0]-ARM*cos(a),pivot[1]-ARM*sin(a))
    return front,pivot,rear,a

def update(k):
    _,x,y,h,on,rot,j,_=rows[k]
    _,x0,y0,h0,_,_,j0,_=rows[k-1]
    dh=math.remainder(h-h0,2*math.pi)
    # Interpolate to bound blade endpoint motion and handle rotation at zero translation.
    n=max(1,math.ceil((math.hypot(x-x0,y-y0)+reach*abs(dh)+.66*abs(j-j0))/.008))
    front,pivot,a,phi=geom(x0,y0,h0,j0)
    for i in range(1,n+1):
        u=i/n
        f,_,b,psi=geom(x0+(x-x0)*u,y0+(y-y0)*u,h0+dh*u,j0+(j-j0)*u)
        # Sweep the transverse bar. A cell is traversed when the blade's
        # longitudinal coordinate changes sign within the finite segment.
        ex=HALF*max(abs(sin(phi)),abs(sin(psi)))+.001
        ey=HALF*max(abs(cos(phi)),abs(cos(psi)))+.001
        l,r=X.searchsorted([min(a[0],b[0])-ex,max(a[0],b[0])+ex])
        t,q=(-Y).searchsorted([-max(a[1],b[1])-ey,-min(a[1],b[1])+ey])
        xx=X[None,l:r];yy=Y[t:q,None]
        pre=(xx-a[0])*cos(phi)+(yy-a[1])*sin(phi)
        post=(xx-b[0])*cos(psi)+(yy-b[1])*sin(psi)
        change=(pre*post<=0)&(pre!=post)
        iy,ix=np.nonzero(change)
        ratio=pre[iy,ix]/(pre[iy,ix]-post[iy,ix])
        ang=phi+ratio*(psi-phi)
        tangent=(Y[t+iy]-a[1]-ratio*(b[1]-a[1]))*np.cos(ang)-(X[l+ix]-a[0]-ratio*(b[0]-a[0]))*np.sin(ang)
        ok=np.abs(tangent)<=HALF
        S[t+iy[ok],l+ix[ok]]=k
        if on:
            for c0,c1 in zip(front,f):
                # Closest point on the small brush-centre chord.
                l,r=X.searchsorted([min(c0[0],c1[0])-R,max(c0[0],c1[0])+R])
                t,q=(-Y).searchsorted([-max(c0[1],c1[1])-R,-min(c0[1],c1[1])+R])
                xx=X[None,l:r]-c0[0];yy=Y[t:q,None]-c0[1]
                dx=c1[0]-c0[0];dy=c1[1]-c0[1]
                v=np.clip((xx*dx+yy*dy)/max(dx*dx+dy*dy,1.e-18),0,1)
                B[t:q,l:r][(xx-v*dx)**2+(yy-v*dy)**2<=R**2]=k
        a,phi,front=b,psi,f

def robot(draw,row,ox,oy,factor,kind):
    _,x,y,h,on,_,j,_=row
    f,p,a,phi=geom(x,y,h,j)
    def pos(v): return (round(ox+(v[0]-1)*factor),round(oy+(3-v[1])*factor))
    def circle(c,r,fill=None,edge=None,lw=1):
        cx,cy=pos(c);rr=int(r*factor)
        draw.ellipse((cx-rr,cy-rr,cx+rr,cy+rr),fill=fill,outline=edge,width=lw)
    def at(dx,dy):return (x+dx*cos(h)-dy*sin(h),y+dx*sin(h)+dy*cos(h))
    if kind in ("both","brush"):
        for c in f:
            edge=amber if on else "#8294A2"
            circle(c,R,None,edge,3)
            circle(c,.025,edge)
    if kind in ("both","bar"):
        draw.line([pos(p),pos(a)],blue,4)
        ends=[(a[0]-s*HALF*sin(phi),a[1]+s*HALF*cos(phi)) for s in (-1,1)]
        draw.line([pos(z) for z in ends],white,10)
        draw.line([pos(z) for z in ends],blue,6)
        for z in ends:circle(z,.019,blue)
    if kind=="both":
        circle((x,y),.106,navy,white,2)
        draw.polygon([pos(at(dx,dy)) for dx,dy in [(.079,0),(-.05,.059),(-.022,0),(-.05,-.059)]],fill=white)
    else:circle((x,y),.045,navy,white,1)

def background():
    base=Image.new("RGB",(1440,1000),"#EDF3F6")
    d=ImageDraw.Draw(base)
    txt(d,38,46,"双刷盘与铰接水扒  /  五行覆盖回放",34,navy,True)
    txt(d,1400,46,"5 × 2 m    ·    铰接假设  250 mm / ±0.52 rad    ·    理想轨迹 4 倍回放",21,slate,False,"rm")
    for box in [(24,92,1140,640),(1154,92,1416,640),(24,656,712,944),(728,656,1416,944)]:
        d.rounded_rectangle(box,18,white)
    txt(d,50,127,"按先后顺序核对收水",24,navy,True)
    swatch(d,451,127,green,"刷后已收");swatch(d,610,127,yellow,"仍待收水")
    swatch(d,768,127,sky,"仅水扒经过");swatch(d,942,127,"#E7EDF1","均未经过")
    txt(d,1180,133,"当前动作",19,slate)
    for y in [216,351,466]:d.line((1178,y,1392,y),border,1)
    txt(d,1180,254,"刷后待收面积",19,slate)
    txt(d,1180,384,"刷后已收面积",19,slate)
    txt(d,1180,504,"水扒相对摆角",19,slate)
    txt(d,49,692,"双刷盘累计扫过",22,amber,True)
    txt(d,754,692,"水扒累计扫过",22,blue,True)
    txt(d,34,974,"双盘直径各 %g mm，横距 %g mm，错位 %g mm。盘心前 200 mm，水扒后 260 mm。仅统计区内几何扫过。"%tuple(x*1000 for x in (args.diameter,args.spacing,args.stagger)),17,slate)
    txt(d,1404,974,"ROSIWIT   /   261a5b27",17,slate,False,"rm")
    return base

def panel(im,dr,ox,oy,w,arr,row,kind):
    h=round(w*.4)
    tile=Image.fromarray(arr.astype("uint8"),mode="P")
    palette=("#E8EEF2",green,yellow,sky)
    tile.putpalette([int(s[i:i+2],16) for s in palette for i in (1,3,5)])
    tile=tile.convert("RGB")
    if w!=width:tile=tile.resize((w,h),Image.Resampling.BOX)
    im.paste(tile,(ox,oy))
    dr.rectangle((ox,oy,ox+w,oy+h),outline="#91A8B6",width=1)
    overlay=Image.new("RGBA",im.size)
    robot(ImageDraw.Draw(overlay),row,ox,oy,w/5,kind)
    bounds=(28,151,1136,636) if kind=="both" else (ox-80,711,ox+w+80,940)
    part=overlay.crop(bounds)
    im.paste(part,bounds[:2],part)
def draw(k,passes,areas,base):
    row=rows[k]
    t,x,y,h,on,pivot,j,_=row
    b,s,wet=areas
    im=base.copy();d=ImageDraw.Draw(im)
    done=k==len(rows)-1
    status="回放结束" if done else "刷洗并收水" if on else "原地转向" if pivot else "停刷收水" if wet else "空驶转场"
    phase=teal if on else amber if wet else navy
    panel(im,d,147,218,870,np.where(B>0,np.where(S>B,1,2),np.where(S>0,3,0)),row,"both")
    panel(im,d,123,730,490,(B>0)*2,row,"brush")
    panel(im,d,827,730,490,(S>0)*3,row,"bar")
    txt(d,1180,177,status,30,phase,True)
    txt(d,1180,302,f"{wet:.3f} m²",33,amber if wet else teal,True)
    txt(d,1180,426,f"{b-wet:.3f} m²",30,navy,True)
    txt(d,1180,547,f"{round(math.degrees(j),1) or 0:+.1f}°",30,blue,True)
    txt(d,1180,601,"第 %d / 5 行"%passes if passes else "准备进入首行",20,navy)
    txt(d,684,692,f"总宽 500 mm     {b:.3f} m²",20,navy,True,"rm")
    txt(d,1388,692,f"宽 700 mm     {s:.3f} m²",20,navy,True,"rm")
    return im


def main():
    cmd=["ffmpeg","-loglevel","error","-y","-f","rawvideo","-pix_fmt","rgb24",
         "-s","1440x1000","-r",str(fps),"-i","-","-an","-c:v","libx264","-threads","4",
         "-crf","17","-preset","veryfast","-pix_fmt","yuv420p","-movflags","+faststart",
         str(dst/"sweeps.mp4")]
    video=subprocess.Popen(cmd,stdin=subprocess.PIPE)
    pipe=getattr(video.stdin,'buffer',video.stdin)
    base=background()
    passes=0
    with (dst/"areas.csv").open("w",newline="") as file:
        w=csv.writer(file)
        w.writerow(["simulation_s","video_s","row","brush_m2","bar_m2","waiting_m2","recovered_m2","pivot","brush_on"])
        for k,row in enumerate(rows):
            if k:
                update(k)
                if row[4] and not rows[k-1,4]:passes+=1
            if k%stride and k!=len(rows)-1:continue
            areas=[i/(px*px) for i in [np.count_nonzero(B),np.count_nonzero(S),np.count_nonzero((B>0)&(B>=S))]]
            w.writerow([round(row[0],2),round(math.ceil(k/stride)/fps,4),passes,*areas,round(areas[0]-areas[2],6),int(row[5]),int(row[4])])
            im=draw(k,passes,areas,base)
            if k in (380,596,len(rows)-1):
                im.save(dst/("frame-%d.png"%k))
            pipe.write(im.tobytes())
    for _ in range(32):pipe.write(im.tobytes())
    video.stdin.close()
    assert video.wait()==0
    print("frames",len(rows),"passes",passes,"areas",areas,"terminal wet area",areas[-1])

if __name__=="__main__":
    configure()
    main()
