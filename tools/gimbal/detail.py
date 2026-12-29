"""Build conservative CAD sub-boxes for the original 3B parent boxes."""
from pathlib import Path
import json
import numpy as np
from build import unpack

ROOT = Path(__file__).resolve().parent

def raster(tri, step, jaw=False):
    # Bisect long projected edges. Enclosing every resulting triangle, not
    # just its vertices, also covers vertical walls and narrow features.
    cells=[]
    while len(tri):
        dif=tri[:,:,:2]-np.roll(tri[:,:,:2],-1,1)
        length=np.max(abs(dif),axis=2)
        large=length.max(1)>2*step
        small=tri[~large]
        if len(small):
            cells.append((small.min(1),small.max(1)))
        t=tri[large]
        if not len(t): break
        i=np.arange(len(t))
        j=length[large].argmax(1)
        v,w,u=t[i,j],t[i,(j+1)%3],t[i,(j+2)%3]
        mid=(v+w)/2
        tri=np.concatenate([np.stack([v,mid,u],1),np.stack([mid,w,u],1)])
    lo,hi=(np.concatenate(k) for k in zip(*cells))
    # A point at <=68 mm from either hinge moves <1.13 mm through 0.0166 rad.
    pad=np.array([1.14,1.14,.02] if jaw else [.02]*3)
    lo-=pad
    hi+=pad
    a=np.floor(lo[:,:2]/step).astype(int)
    b=np.floor(hi[:,:2]/step).astype(int)
    origin=a.min(0)
    shape=b.max(0)-origin+1
    low=np.full(shape,np.inf)
    high=np.full(shape,-np.inf)
    a-=origin
    b-=origin
    for i in range(1+(b-a)[:,0].max()):
        for j in range(1+(b-a)[:,1].max()):
            m=(a[:,0]+i<=b[:,0])&(a[:,1]+j<=b[:,1])
            if not m.any():continue
            idx=(a[m,0]+i,a[m,1]+j)
            np.minimum.at(low,idx,lo[m,2])
            np.maximum.at(high,idx,hi[m,2])
    # Fill each occupied column between its extremes to contain the solid.
    xy=np.column_stack(np.where(low<=high))
    idx=tuple(xy.T)
    xy=(xy+origin)*step
    return np.c_[xy,low[idx],xy+step,high[idx]]

def split(points,count):
    # Greedy partition along occupied cell boundaries, minimizing total volume.
    def fit(p):
        return np.r_[p[:,:3].min(0),p[:,3:].max(0)]
    def proposal(p):
        box=fit(p)
        cost=np.prod(box[3:]-box[:3])
        best=cost
        children=None
        for axis in (0,1):
            a=p[p[:,axis].argsort()]
            choices=np.flatnonzero(np.diff(a[:,axis])>0)
            if not len(choices):continue
            def volumes(q):
                d=np.maximum.accumulate(q[:,3:],0)-np.minimum.accumulate(q[:,:3],0)
                return np.prod(d,1)
            costs=(volumes(a)[:-1]+volumes(a[::-1])[-2::-1])[choices]
            k=costs.argmin()
            if costs[k]<best:
                best=costs[k]
                children=np.split(a,[choices[k]+1])
        return cost-best,box,children
    leaves=[proposal(points)]
    while len(leaves)<count:
        k=max(range(len(leaves)),key=lambda i:leaves[i][0])
        gain,_,pair=leaves[k]
        if gain<.05: break
        leaves[k:k+1]=[proposal(p) for p in pair]
    return np.array([b for _,b,_ in leaves])

def generate():
    s=(ROOT/'plan.js').read_text(encoding='utf8')
    parents=json.loads(s.split('    boxes:',1)[1].split('  };',1)[0])
    chunks=json.loads((ROOT/'cad.js').read_text()[10:].strip()[:-1])
    grids={}
    for ch in chunks:
        g,color=ch[:2]
        step=.5 if g==4 or color in ('516478','d85838') else 1.
        grids[color]=raster(unpack(ch),step,color=='dc603c')
    sources=['6e8094','ed8c45',*['263449 394a60 344155 bd7439']*2,
        '19776e 475665','526ba0','287888',*['dc603c']*9,'8795a7',
        'ef9438 667c95','36475b','148b78','456fab',*['d85838']*5,'3f607c',
        '19776e 475665','19776e 475665','288960','627991','149689 688795',
        '385873','3f607c','bbcad7','8795a7','516478','667c95','516478','516478']
    counts=[4,12,36,36,20,24,32,6,3,3,3,3,3,8,12,8,22,10,6,12,8,
            6,8,10,12,20,8,24,4,12,8,26,14,12,6,10,10,6,8,4]
    result=[]
    assert len(sources)==len(counts)==len(parents)
    for parent,colors,n in zip(parents,sources,counts):
        a=np.concatenate([grids[color] for color in colors.split()])
        lo,hi=np.array(parent[2:5]),np.array(parent[5:])
        a[:,:3]=np.maximum(a[:,:3],lo)
        a[:,3:]=np.minimum(a[:,3:],hi)
        a=a[(a[:,:3]<a[:,3:]).all(axis=1)]
        assert len(a),parent
        if parent[0]=='悬挂上板':
            # The two motor openings have intact rims on every side. An
            # initial split along the openings exposes the empty intervals.
            strips=np.digitize(a[:,1],[-146,-116,-64,-34])
            boxes=np.concatenate([split(a[strips==i],3) for i in range(5)])
        else:
            boxes=split(a,n)
        boxes[:,:3]=np.maximum(lo,np.floor(boxes[:,:3]*100)/100)
        boxes[:,3:]=np.minimum(hi,np.ceil(boxes[:,3:]*100)/100)
        covered=np.zeros(len(a),bool)
        for b in boxes:
            covered|=((a[:,:3]>=b[:3]-1e-7)&(a[:,3:]<=b[3:]+1e-7)).all(1)
        assert covered.all(),parent
        ratio=np.prod(boxes[:,3:]-boxes[:,:3],1).sum()/np.prod(hi-lo)
        print(parent[0],len(boxes),round(ratio,3))
        result.append([parent,boxes.tolist()])
    content=json.dumps(result,ensure_ascii=False,separators=(',',':'))
    (ROOT/'detail.js').write_text('const CAD_DETAIL='+content+';\nif(typeof module!=="undefined")module.exports=CAD_DETAIL;\n',encoding='utf8')

if __name__=='__main__':
    generate()

