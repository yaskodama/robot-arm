import numpy as np
from PIL import Image, ImageDraw
from scipy import ndimage as nd
def load(p): return np.asarray(Image.open(p).convert('RGB')).astype(np.float32)
def find_cube(a, floor_y=None, exclude=()):
    """赤いハートの塊 → 立方体。(x, y, 面積, 外接) を返す（1920x1080 座標）"""
    r,g,b=a[...,0],a[...,1],a[...,2]
    m=(r>100)&(r>g*1.6)&(r>b*1.7)
    if floor_y: m[:floor_y]=False
    for (x0,y0,x1,y1) in exclude: m[y0:y1,x0:x1]=False
    m=nd.binary_closing(m,iterations=4)
    lab,n=nd.label(m); best=None
    for i,sl in enumerate(nd.find_objects(lab)):
        s=(lab[sl]==i+1).sum(); h=sl[0].stop-sl[0].start; w=sl[1].stop-sl[1].start
        if s<60 or s>8000 or w>140 or h>140: continue
        ys,xs=np.where(lab[sl]==i+1)
        c=(xs.mean()+sl[1].start, ys.mean()+sl[0].start, int(s),(sl[1].start,sl[0].start,sl[1].stop,sl[0].stop))
        if best is None or s>best[2]: best=c
    return best
def find_box(a, floor_y, exclude=()):
    """紙（白・なめらか）と違う所の最大の塊 → 箱。外接 (x0,y0,x1,y1)"""
    gray=a.mean(2); sat=a.max(2)-a.min(2)
    gx=np.abs(nd.sobel(gray,1)); gy=np.abs(nd.sobel(gray,0)); ed=nd.uniform_filter(gx+gy,15)
    m=(ed>60)|(gray<120)|(sat>60)
    m[:floor_y]=False
    for (x0,y0,x1,y1) in exclude: m[max(0,y0):y1,max(0,x0):x1]=False
    m=nd.binary_closing(m,iterations=12); m=nd.binary_fill_holes(m); m=nd.binary_opening(m,iterations=6)
    lab,n=nd.label(m)
    if n==0: return None
    sz=nd.sum(m,lab,range(1,n+1)); i=int(np.argmax(sz)); sl=nd.find_objects(lab)[i]
    return (sl[1].start,sl[0].start,sl[1].stop,sl[0].stop,int(sz[i]))
if __name__=='__main__':
    import sys
    a=load(sys.argv[1]); c=find_cube(a,500); print('cube',c)
    ex=[(c[3][0]-60,c[3][1]-120,c[3][2]+60,c[3][3]+60)] if c else []
    bx=find_box(a,560,ex+[(700,0,1050,640)]); print('box',bx)
    im=Image.open(sys.argv[1]).convert('RGB'); d=ImageDraw.Draw(im)
    if c: d.ellipse((c[0]-30,c[1]-30,c[0]+30,c[1]+30),outline=(255,0,0),width=6)
    if bx: d.rectangle(bx[:4],outline=(0,120,255),width=6)
    im.resize((960,540)).save(sys.argv[2])
