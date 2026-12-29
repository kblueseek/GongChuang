import sys, json, base64, gzip
import numpy as np
sys.path.insert(0,'tools/gimbal')
from pathlib import Path
from PIL import Image, ImageDraw
text=Path('.tray/base.js').read_text(); chunks=json.loads(text[10:].strip()[:-1])
def unpack(ch):
    g,col,n,blob=ch
    raw=gzip.decompress(base64.b64decode(blob))
    return g,col,np.frombuffer(raw,'<i2',3*n).reshape(-1,3)/50,np.frombuffer(raw,'<u4',offset=n*6).reshape(-1,3)
S=6; ox,oy=-100,-80; W,H=260,220
img=Image.new('RGB',(W*S,H*S),(255,255,255)); d=ImageDraw.Draw(img)
tris=[]
for ch in chunks:
    g,col,pts,faces=unpack(ch)
    m=pts[faces]
    c=(int(col[0:2],16),int(col[2:4],16),int(col[4:6],16))
    for t in m:
        if t[:,2].max()<60 or t[:,2].min()>150: continue
        if t[:,0].min()>-60 and t[:,0].max()<70 and t[:,1].min()>-60 and t[:,1].max()<70:
            tris.append((t[:,2].max(),t,c,(g,col)))
tris.sort(key=lambda x:x[0])
for z,t,c,key in tris:
    d.polygon([((t[0,0]-ox)*S,(t[0,1]-oy)*S),((t[1,0]-ox)*S,(t[1,1]-oy)*S),((t[2,0]-ox)*S,(t[2,1]-oy)*S)],fill=c)
img.save('.tray/topall.png')
print('tris',len(tris))
