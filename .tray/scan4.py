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
        if 70<lo[2]<115 and hi[2]<140 and s[2]<15 and s[0]>20 and s[1]>20 and s[0]<90 and s[1]<90:
            # check faces for large hole rings: find ring-like geometry by radial check: use faces at some z with holes
            zs=p[:,:,2]
            zlev=np.unique(zs.round(2))
            found=False
            for z in zlev[::max(1,len(zlev)//4)]:
                tri=p[np.all(np.abs(zs-z)<1e-3,axis=1)]
                if len(tri)<3: continue
                try: u=unary_union([Polygon(t[:,:2]) for t in tri])
                except Exception: continue
                gs=[u] if u.geom_type=='Polygon' else list(u.geoms)
                for gg in gs:
                    for h in gg.interiors:
                        hp=Polygon(h)
                        if hp.area>300 and hp.area<2500:
                            print('g',g,col,'solid',i,'z',z,'solid bbox',lo.round(1),hi.round(1),'hole center',np.round(hp.centroid.x,1),np.round(hp.centroid.y,1),'area',round(hp.area,1),'bounds',np.round(hp.bounds,1));found=True;break
                    if found:break
                if found:break
