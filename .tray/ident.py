import sys, json, base64, gzip, math
import numpy as np
sys.path.insert(0,'tools/gimbal')
from build import solids
from pathlib import Path
from PIL import Image
text=Path('.tray/base.js').read_text(); chunks=json.loads(text[10:].strip()[:-1])
def unpack(ch):
    g,col,n,blob=ch
    raw=gzip.decompress(base64.b64decode(blob))
    return g,col,np.frombuffer(raw,'<i2',3*n).reshape(-1,3)/50,np.frombuffer(raw,'<u4',offset=n*6).reshape(-1,3)
az=float(sys.argv[1]); el=float(sys.argv[2]); scale=float(sys.argv[3]); cx=float(sys.argv[4]); cy=float(sys.argv[5]); cz=float(sys.argv[6]); out=sys.argv[7]
W,H=660,740
R=np.array([-math.sin(az),math.cos(az),0]); U=np.array([-math.sin(el)*math.cos(az),-math.sin(el)*math.sin(az),math.cos(el)])
D=np.array([math.cos(el)*math.cos(az),math.cos(el)*math.sin(az),math.sin(el)])
P=[];C=[];Dp=[]
def add(pts,col):
    P.append(pts);C.append(np.tile(col,(len(pts),1)))
for ch in chunks:
    g,col,pts,faces=unpack(ch)
    m=pts[faces]
    if (g,col)==(0,'3b7280'):
        ps=solids(m)
        add(ps[0].reshape(-1,3),(255,0,255)) # tray
        add(ps[1].reshape(-1,3),(255,0,0))   # ctrl
        add(ps[2].reshape(-1,3),(255,200,0)); add(ps[3].reshape(-1,3),(255,200,0)) # camera
        continue
    base=(int(col[0:2],16),int(col[2:4],16),int(col[4:6],16))
    if (g,col)==(0,'50647b'): base=(0,160,0)
    add(pts,base)
P=np.concatenate(P); C=np.concatenate(C)
sx=((P@R-cx)*scale+W/2).astype(int); sy=(H/2-(P@U-cy)*scale).astype(int); dep=P@D-cz
m=(sx>=0)&(sx<W)&(sy>=0)&(sy<H)
sx,sy,dep,C=sx[m],sy[m],dep[m],C[m]
order=np.argsort(-dep)
img=np.full((H,W,3),245,np.uint8); zb=np.full((H,W),-1e9)
for i in order:
    y,x=sy[i],sx[i]
    if dep[i]>zb[y,x]: zb[y,x]=dep[i]; img[y,x]=C[i]
Image.fromarray(img).save(out)
