import sys, json, base64, gzip
import numpy as np
sys.path.insert(0,'tools/gimbal')
from build import solids
from pathlib import Path
from shapely.geometry import Polygon
from shapely.ops import unary_union
text=Path('.tray/base.js').read_text(); chunks=json.loads(text[10:].strip()[:-1])
def unpack(ch):
    g,col,n,blob=ch
    raw=gzip.decompress(base64.b64decode(blob))
    return g,col,np.frombuffer(raw,'<i2',3*n).reshape(-1,3)/50,np.frombuffer(raw,'<u4',offset=n*6).reshape(-1,3)
for ch in chunks:
    g,col,pts,faces=unpack(ch)
    m=pts[faces]
    for i,p in enumerate(solids(m)):
        v=p.reshape(-1,3);lo=v.min(0);hi=v.max(0);s=hi-lo
        if 2<s[2]<14 and 38<s[0]<70 and 38<s[1]<70:
            print('g',g,col,'solid',i,'tris',len(p),'min',lo.round(1),'max',hi.round(1),'size',s.round(1),'center',((lo+hi)/2).round(1))
