"""Regression check for the archived rows_best trajectory, without creating a video."""
import sys
from pathlib import Path
import numpy as np

import replay as sim

trace, csv_path, *fonts = sys.argv[1:]
sim.configure([trace, str(Path(csv_path).parent), ".", "."])

def run():
    sim.B.fill(0)
    sim.S.fill(0)
    samples = []
    for k, row in enumerate(sim.rows):
        if k:
            sim.update(k)
        if row[5] or k % sim.stride == 0 or k == len(sim.rows)-1:
            pending = np.count_nonzero((sim.B > 0) & (sim.B >= sim.S))
            if row[5]:
                assert not pending, (k, pending)
            if k % sim.stride == 0 or k == len(sim.rows)-1:
                samples.append([np.count_nonzero(sim.B), np.count_nonzero(sim.S), pending])
    return np.array(samples)/sim.px**2

table = np.loadtxt(csv_path, delimiter=",", skiprows=1)
dual = run()
dual_mask = sim.B > 0
np.testing.assert_allclose(dual, table[:,3:6], atol=1e-9)
np.testing.assert_allclose(dual[:,0]-dual[:,2], table[:,6], atol=1e-9)
np.testing.assert_allclose(dual[-1], [8.1978,9.884775,0])
assert np.all(np.diff(dual[:,:2],axis=0)>=0) and table[-1,2] == 5
# Two coincident discs equal a single disc. Keep times and sampling unchanged.
sim.R = .25
sim.args.spacing = 0
single = run()
np.testing.assert_allclose(single[:,1],dual[:,1])
np.testing.assert_allclose(single[-1], [8.6425,9.884775,0])
print("single",single[-1],"dual",dual[-1],"peak sampled pending",dual[:,2].max())

# On this straight, symmetric fixture the two tangent brushes lie inside the
# one larger disc. Plot the difference directly, preserving the aspect ratio.
single_mask = sim.B > 0
assert not np.any(dual_mask & ~single_mask)
if fonts:
    from PIL import Image, ImageDraw
    sim.regular,sim.bold=map(Path,fonts)
    im=Image.new("RGB",(1440,404),sim.light)
    d=ImageDraw.Draw(im)
    tile=np.empty((sim.height,sim.width,3),np.uint8)
    tile[:]=(226,233,239)
    tile[single_mask]=(229,103,13)
    tile[dual_mask]=(123,211,191)
    im.paste(Image.fromarray(tile).resize((860,344),Image.Resampling.BOX),(30,30))
    d.rectangle((30,30,890,374),outline="#849AA8",width=2)
    sim.txt(d,935,56,"同轨迹  /  开刷区差异",31,sim.navy,True)
    sim.txt(d,935,111,"总宽相同，行端轮廓不同",24,sim.slate)
    for x,ys,r,c in [(1035,[214],61,sim.slate),(1270,[183,245],31,sim.teal)]:
        for y in ys:
            d.ellipse((x-r,y-r,x+r,y+r),outline=c,width=4)
            d.ellipse((x-5,y-5,x+5,y+5),fill=c)
    for y,c,t in [(312,"#E5670D",f"仅单盘模型计入    {single[-1,0]-dual[-1,0]:.4f} m²"),(358,"#7BD3BF",f"两种模型均计入    {dual[-1,0]:.4f} m²")]:
        d.rectangle((935,y-11,957,y+11),fill=c)
        sim.txt(d,974,y,t,24,sim.navy,True)
    im.save(Path(csv_path).with_name("comparison.png"))
