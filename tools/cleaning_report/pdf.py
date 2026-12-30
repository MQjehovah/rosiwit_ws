"""Typeset the Markdown report as a paged PDF with embedded TrueType fonts."""
import re
import sys
from pathlib import Path
from xml.sax.saxutils import escape
from reportlab.pdfgen.canvas import Canvas
from reportlab.lib.colors import HexColor as color
from reportlab.lib.pagesizes import A4
from reportlab.lib.styles import ParagraphStyle
from reportlab.platypus import Paragraph, Table, TableStyle, Spacer, Image
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont

md,output,regular,bold=map(Path,sys.argv[1:5])
output.parent.mkdir(exist_ok=True,parents=True)
for name,file in [('R',regular),('B',bold)]:
    pdfmetrics.registerFont(TTFont(name,str(file)))
ink='#112E45'
teal='#006F60'
gray='#476176'
w,h=A4
pad=37
W=w-2*pad
c=Canvas(str(output),pagesize=A4,pageCompression=1)
biz=md.stem=="navigation-cleaning-business-design"
headline="面向清洁业务的导航系统设计" if biz else "面向清洁的区域覆盖规划器"
c.setTitle(headline+" | 设计与测试说明")
c.setAuthor("ROSIWIT Navigation")
pages=re.split(r'^## ',md.read_text(encoding='utf8'),flags=re.M)[1:]
def label(x,y,msg,size=10,fg=ink,font='R',right=False):
    c.setFont(font,size)
    c.setFillColor(color(fg))
    (c.drawRightString if right else c.drawString)(x,y,msg)

def para(s,size=10.3,fg=ink,strong=False):
    st=ParagraphStyle("body",fontName='B' if strong else 'R',fontSize=size,leading=size*1.57,
                      wordWrap='CJK',textColor=color(fg),splitLongWords=1)
    return Paragraph(escape(s).replace('\n','<br/>'),st)

def card(s,size):
    t=Table([[para(s,10.2*size,teal,True)]],colWidths=[W])
    t.setStyle(TableStyle([("BACKGROUND",(0,0),(-1,-1),color('#E6F6F1')),
         ('LINEBEFORE',(0,0),(0,-1),3,color(teal)),('LEFTPADDING',(0,0),(-1,-1),12),
         ('RIGHTPADDING',(0,0),(-1,-1),11),('TOPPADDING',(0,0),(-1,-1),8),('BOTTOMPADDING',(0,0),(-1,-1),8)]))
    return t

def block(s,scale):
    if s.startswith('!['):
        file=md.parent/re.match(r'!\[.*?\]\((.*?)\)',s).group(1)
        pic=Image(str(file))
        return Image(str(file),width=W,height=pic.imageHeight*W/pic.imageWidth)
    if s.startswith('### '): return para(s[4:],13*scale,teal,True)
    if s.startswith('> '):return card(s.replace('> ',''),scale)
    if s.startswith('|'):
        rows=[line[1:-1].strip().split('|') for line in s.splitlines() if not line.startswith('| ---')]
        fmt={2:[.233,.767],3:[.26,.255,.485],4:[.28,.24,.24,.24]}[len(rows[0])]
        if "键名" in s:fmt=[.443,.157,.40]
        if "阶段" in rows[0][0] and len(rows[0])==3:fmt=[.195,.212,.593]
        if "规划输出" in rows[0][0]:fmt=[.30,.35,.35]
        if "条件" in rows[0][0] and len(rows[0])==4:fmt=[.29,.15,.20,.36]
        if "事项" in rows[0][0]:fmt=[.18,.25,.57]
        if "能力" in rows[0][0]:fmt=[.15,.42,.43]
        cells=[[para(v.strip(),9.25*scale,ink if i else '#FFFFFF',not i) for v in row] for i,row in enumerate(rows)]
        t=Table(cells,colWidths=[v*W for v in fmt])
        t.setStyle(TableStyle([('BACKGROUND',(0,0),(-1,0),color(ink)),
                    ('ROWBACKGROUNDS',(0,1),(-1,-1),[color('#EFF4F7'),color('#FAFCFD')]),
                    ('VALIGN',(0,0),(-1,-1),'MIDDLE'),
                    ('TOPPADDING',(0,0),(-1,-1),5*scale),('BOTTOMPADDING',(0,0),(-1,-1),5*scale),
                    ('LEFTPADDING',(0,0),(-1,-1),7),('RIGHTPADDING',(0,0),(-1,-1),7)]))
        return t
    if biz and s.startswith('['):return para('随附材料    /    ' + '    ·    '.join(re.findall(r'\[(.*?)\]',s)),9.4,gray)
    if s.startswith('['):return para("随附材料    /    原始数据、绘图脚本、水扒接口和独立测试图",9.4,gray)
    return para(s,10.35*scale)

for idx,page in enumerate(pages,1):
    line,content=page.strip().split('\n',1)
    title=line[4:]
    start=h-108
    if idx==1:
        title=headline
        start-=16
    c.bookmarkPage(str(idx))
    c.addOutlineEntry(line,str(idx))
    label(pad,h-35,"ROSIWIT    /    NAVIGATION",9,teal,'B')
    label(w-pad,h-35,"业务导航    /    设计评审      261a5b27" if biz else "清洁导航    /    设计与测试说明      5c132891",9,gray,'R',True)
    c.setFillColor(color(teal))
    c.rect(pad,h-51,28,2.3,fill=1,stroke=0)
    label(pad,h-85,title,23 if idx==1 else 20,ink,'B')
    if idx==1: label(pad,h-106,"应用范围  /  偏心差速清洁机器人     ·     规划、控制、业务联动与验收",10.5,gray)
    groups=content.strip().split('\n\n')
    for i in range(36):
        scale=(1.15 if biz else 1.06)-i*.01
        items=[block(s.strip(),scale) for s in groups if s.strip()]
        heights=[p.wrap(W,h)[1] for p in items]
        available=start-57-sum(heights)
        if available>=7*scale*(len(items)-1):break
    gap=min(17,available/(len(items)-1))
    print(idx,round(scale,2),round(gap,1),round(available))
    assert gap>=3 and scale>.76
    y=start
    for p,dy in zip(items,heights):
        y-=dy
        p.drawOn(c,pad,y)
        y-=gap
    c.setStrokeColor(color('#CCD8DF'))
    c.line(pad,43,w-pad,43)
    label(pad,25,"清洁业务与导航接口    /    现状、目标与验收" if biz else "区域覆盖规划器    /    算法测试与隔离仿真",8.5,gray)
    label(w-pad,25,"%02d    /    %02d"%(idx,len(pages)),9,teal,'B',True)
    c.showPage()
c.save()
