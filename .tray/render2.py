import sys, json, base64, gzip, math
import numpy as np
sys.path.insert(0,'tools/gimbal')
from pathlib import Path
from PIL import Image
src=sys.argv[8] if len(sys.argv)>8 else 'tools/gimbal/cad.js'
text=Path(src).read_text(); chunks=json.loads(text[10:].strip()[:-1])
def unpack(ch):
    g,col,n,blob=ch
    raw=gzip.decompress(base64.b64decode(blob))
    pts=np.frombuffer(raw,'<i2',3*n).reshape(-1,3)/50
    faces=np.frombuffer(raw,'<u4',offset=n*6).reshape(-1,3)
    return g,col,np.asarray(pts,float),faces
az=float(sys.argv[1]); el=float(sys.argv[2]); scale=float(sys.argv[3]); cx=float(sys.argv[4]); cy=float(sys.argv[5]); cz=float(sys.argv[6]); out=sys.argv[7]
W,H=660,740
R=np.array([-math.sin(az),math.cos(az),0]); U=np.array([-math.sin(el)*math.cos(az),-math.sin(el)*math.sin(az),math.cos(el)])
D=np.array([math.cos(el)*math.cos(az),math.cos(el)*math.sin(az),math.sin(el)])
rng=np.random.default_rng(0)
allp=[];allc=[];alld=[]
for ch in chunks:
    g,col,pts,faces=unpack(ch)
    c=np.array([int(col[0:2],16),int(col[2:4],16),int(col[4:6],16)])
    tri=pts[faces]
    # gravity centers + midpoints
    samp=tri.mean(1)
    for w in [(1/3,1/3,1/3),(2/3,1/6,1/6),(1/6,2/3,1/6),(1/6,1/6,2/3)]:
        allp.append(w[0]*tri[:,0]+w[1]*tri[:,1]+w[2]*tri[:,2])
    allc.append(np.tile(c,(len(samp)*4,1)))
P=np.concatenate(allp)
sx=((P@R-cx)*scale+W/2).astype(int)
sy=(H/2-(P@U-cy)*scale).astype(int)
dep=P@D-cz
m=(sx>=0)&(sx<W)&(sy>=0)&(sy<H)
sx,sy,dep=sx[m],sy[m],dep[m]
C=np.concatenate(allc)[m]
order=np.argsort(-dep)
img=np.full((H,W,3),245,np.uint8)
zbuf=np.full((H,W),-1e9)
# splat 3x3
for dx in (-1,0,1):
  for dy in (-1,0,1):
    X=np.clip(sx+dx,0,W-1); Y=np.clip(sy+dy,0,H-1)
    # only update where depth closer
    idx=np.lexsort((dep,))
    pass
# vectorized z-buffer: process order sequentially in chunks via np.maximum.at won't give color; do loop
img[:]=245
zbuf[:]=-1e9
for i in order:
    y=sy[i];x=sx[i]
    if dep[i]>zbuf[y,x]:
        zbuf[y,x]=dep[i];img[y,x]=C[i]
    if x+1<W and dep[i]>zbuf[y,x+1]: zbuf[y,x+1]=dep[i];img[y,x+1]=C[i]
    if y+1<H and dep[i]>zbuf[y+1,x]: zbuf[y+1,x]=dep[i];img[y+1,x]=C[i]
Image.fromarray(img).save(out)
print('done')
