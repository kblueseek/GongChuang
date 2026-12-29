import sys, json, base64, gzip, math
import numpy as np
sys.path.insert(0,'tools/gimbal')
from pathlib import Path
from PIL import Image
chunks=json.loads(Path('tools/gimbal/cad.js').read_text()[10:].strip()[:-1])
def unpack(ch):
    g,col,n,blob=ch
    raw=gzip.decompress(base64.b64decode(blob))
    pts=np.frombuffer(raw,'<i2',3*n).reshape(-1,3)/50
    faces=np.frombuffer(raw,'<u4',offset=n*6).reshape(-1,3)
    return g,col,np.asarray(pts),np.asarray(faces)
az=float(sys.argv[1]); el=float(sys.argv[2]); scale=float(sys.argv[3]); cx=float(sys.argv[4]); cy=float(sys.argv[5]); cz=float(sys.argv[6]); out=sys.argv[7]
W,H=660,740
R=np.array([-math.sin(az),math.cos(az),0]); U=np.array([-math.sin(el)*math.cos(az),-math.sin(el)*math.sin(az),math.cos(el)])
D=np.array([math.cos(el)*math.cos(az),math.cos(el)*math.sin(az),math.sin(el)])
px=[];py=[];pd=[];pc=[]
for ch in chunks:
    g,col,pts,faces=unpack(ch)
    c=np.array([int(col[0:2],16),int(col[2:4],16),int(col[4:6],16)])
    v=pts
    sx=(v@R-cx)*scale+W/2
    sy=H/2-(v@U-cy)*scale
    dep=v@D-cz
    m=(sx>=0)&(sx<W)&(sy>=0)&(sy<H)
    px.append(sx[m]);py.append(sy[m]);pd.append(dep[m]);pc.append(np.tile(c,(m.sum(),1)))
px=np.concatenate(px);py=np.concatenate(py);pd=np.concatenate(pd);pc=np.concatenate(pc)
order=np.argsort(-pd)
img=np.full((H,W,3),245,np.uint8)
for i in order:
    x=int(px[i]);y=int(py[i])
    img[y,x]=pc[i]
    if x+1<W: img[y,x+1]=pc[i]
    if y+1<H: img[y+1,x]=pc[i]
Image.fromarray(img).save(out)
print('rendered',len(px))
