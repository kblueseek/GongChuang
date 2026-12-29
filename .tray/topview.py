import sys, json, base64, gzip
import numpy as np
sys.path.insert(0,'tools/gimbal')
from build import solids
from pathlib import Path
from shapely.geometry import Polygon
from shapely.ops import unary_union
from PIL import Image, ImageDraw
text=Path(sys.argv[1]).read_text(); chunks=json.loads(text[10:].strip()[:-1])
def unpack(ch):
    g,col,n,blob=ch
    raw=gzip.decompress(base64.b64decode(blob))
    return g,col,np.frombuffer(raw,'<i2',3*n).reshape(-1,3)/50,np.frombuffer(raw,'<u4',offset=n*6).reshape(-1,3)
# render all group1 solids in XY top view + all group0 near origin, colored
S=8; ox,oy=-120,-120; W,H=240,240
img=Image.new('RGB',(W*S,H*S),'white'); d=ImageDraw.Draw(img)
def pt(x,y): return ((x-ox)*S,(y-oy)*S)
for sel,color in [((1,'3f607c'),(60,110,140)),((1,'6e8094'),(150,150,150)),((0,'287888'),(200,230,230))]:
    for ch in chunks:
        g,col,pts,faces=unpack(ch)
        if (g,col)!=sel: continue
        for p in solids(pts[faces]):
            for t in p:
                d.polygon([pt(t[0,0],t[0,1]),pt(t[1,0],t[1,1]),pt(t[2,0],t[2,1])],outline=color)
img.save('.tray/topview.png')
