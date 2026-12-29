import sys, json, base64, gzip
import numpy as np
sys.path.insert(0,'tools/gimbal')
from build import solids
from pathlib import Path
chunks=json.loads(Path('.tray/base.js').read_text()[10:].strip()[:-1])
def unpack(ch):
    g,col,n,blob=ch
    raw=gzip.decompress(base64.b64decode(blob))
    return g,col,np.frombuffer(raw,'<i2',3*n).reshape(-1,3)/50,np.frombuffer(raw,'<u4',offset=n*6).reshape(-1,3)
for ch in chunks:
    g,col,pts,faces=unpack(ch)
    m=pts[faces]
    for i,p in enumerate(solids(m)):
        v=p.reshape(-1,3);lo=v.min(0);hi=v.max(0);s=hi-lo;c=(lo+hi)/2
        if 78<lo[2] and hi[2]<130 and 15<s[0]<48 and 15<s[1]<48 and s[2]>1.5 and s[2]<25 and abs(c[0])<80 and abs(c[1]-45)<80:
            print('g',g,col,'solid',i,'tris',len(p),'min',lo.round(1),'max',hi.round(1),'size',s.round(1),'center',c.round(1))
