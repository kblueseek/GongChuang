import sys, json, base64, gzip
import numpy as np
sys.path.insert(0,'tools/gimbal')
from build import solids
from pathlib import Path
chunks=json.loads(Path('tools/gimbal/cad.js').read_text()[10:].strip()[:-1])
def unpack(ch):
    g,col,n,blob=ch
    raw=gzip.decompress(base64.b64decode(blob))
    return np.frombuffer(raw,'<i2',3*n).reshape(-1,3)[np.frombuffer(raw,'<u4',offset=n*6).reshape(-1,3)]/50
for ch in chunks:
    g,col,n,blob=ch
    m=unpack(ch)
    for i,p in enumerate(solids(m)):
        v=p.reshape(-1,3);lo=v.min(0);hi=v.max(0);s=hi-lo
        if lo[2]<115 and hi[2]>80 and s[0]>35 and s[1]>35 and s[2]>5 and s[2]<40:
            print('g',g,col,'solid',i,'len',len(p),'min',lo.round(1),'max',hi.round(1),'size',s.round(1))
