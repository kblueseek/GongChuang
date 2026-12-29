"""3B default assembly. Run python build3b.py export.stl (eDrawings, metres)."""
from build import Path, np, sys, hashlib, solids, pack, json

def basis(angle):
    c,s=np.cos(angle),np.sin(angle)
    return np.array([[c,-s,0],[s,c,0],[0,0,1]])

def finger_boxes(vs):
    """Bound each X slice throughout the modelled 0.0166 rad finger motion."""
    cuts=[173,193,196,199,202,204,206.1,215,241,250]
    labels=['齿轮','斜臂 1','斜臂 2','斜臂 3','斜臂 4','斜臂 5','圆环根部','圆环中段','圆环前端']
    samples=[]
    assert [len(v) for v in vs]==[3576*3,3226*3]
    for side,v in zip((1,-1),vs):
        center=np.array([186.443+side*.087,-2.093+side*11.25,0])
        v=np.rint(v*50)/50
        assert np.linalg.norm((v-center)[:,:2],axis=1).max()<68
        for angle in np.linspace(0,.0166,17):
            samples.append((v-center)@basis(side*angle)+center)
    # Nearest sample is <=68*.0166/32 mm away. Expand both the cutting
    # planes and the transverse bounds. Rotation about Z leaves Z unchanged.
    pad=.04
    a=np.concatenate(samples)
    assert a[:,0].min()-pad>cuts[0] and a[:,0].max()+pad<cuts[-1]
    b=np.roll(a.reshape(-1,3,3),1,axis=1).reshape(-1,3)
    for label,x,X in zip(labels,cuts,cuts[1:]):
        left,right=x-pad,X+pad
        points=[a[(a[:,0]>=left)&(a[:,0]<=right)]]
        for plane in (left,right):
            mask=(a[:,0]<plane)!=(b[:,0]<plane)
            p,q=a[mask],b[mask]
            points.append(p+(q-p)*((plane-p[:,0])/(q[:,0]-p[:,0]))[:,None])
        v=np.concatenate(points)
        y,z=np.floor((v[:,1:].min(0)-[pad,.01])*10)/10
        Y,Z=np.ceil((v[:,1:].max(0)+[pad,.01])*10)/10
        yield ['夹指·'+label,4,x,y,z,X,Y,Z]


def assemble(parts):
    # STL +Y is up. Use the bearing centre, wheel baseline and long rail edge.
    body=basis(np.arctan2(-.00463,1))
    arm=basis(np.arctan2(-256.33108616,-155.88378161))
    groups={}
    bounds={}
    yaw={568,569,586,587,692,715,718,719,*range(699,706),*range(770,781)}
    rods={576,595,714}
    plates={10:'526ba0',11:'287888',259:'148b78',265:'456fab'}
    for i,t in enumerate(parts):
        # Omit only the four curved motor leads. Keep connector 774–776.
        if 777 <= i <= 780: continue
        v=t.reshape(-1,3)[:,[2,0,1]]-[89.33021,283.33938,0]
        v=v@(arm if i in yaw or v[:,2].mean()>121 else body)
        x,y,z=(v.max(0)+v.min(0))/2
        g=0
        color='8795a7'
        if i in yaw:
            g=1
            color='385873' if i in (568,569) else '516478'
            name='旋转底架' if i in (568,569) else '升降驱动' if i in (586,587) else '电机接头' if i>=774 else '驱动尾部'
        elif i in rods or i in (575,277):
            g=1
            name={575:'顶架',277:'顶部支架'}.get(i,'立柱')
            color='bbcad7' if i in rods else '3f607c'
        elif i in (0,1,2,26,129,228):
            g=4
            color={2:'ed8c45',26:'dc603c',129:'dc603c',228:'36475b'}.get(i,'6e8094')
            name={2:'夹爪固定板',26:'左右夹指',129:'左右夹指',228:'夹爪舵机'}.get(i,'夹爪连接块')
        elif i in (137,146,673,716,781):
            g=3
            color='ef9438' if i in (137,146) else '667c95'
            name='横向导轨' if i in (137,146,781) else '配重'
        elif z>121:
            g=2
            name='升降滑台'
            color='149689' if len(t)>420 else '688795'
        elif i in plates:
            name={10:'下板',11:'上板',259:'悬挂上板',265:'悬挂下板'}[i]
            color=plates[i]
        elif i in (579,580,583):
            name='云台轴承座'
        elif i==276:
            name='物料转盘'
            color='d85838'
        elif i in (429,431):
            name='转盘舵机'
            color='627991'
        elif z>73:
            name='侧板电子件' if y<-145 else '中央电路板'
            color='19776e' if i in (12,291) else '475665'
        elif i in (376,377,424,427,428,430,444,445,448):
            name='悬挂连接件'
            color='288960'
        elif abs(x)>64:
            name='前轮组' if x>0 else '后轮组'
            if abs(y+90)>83:color='263449' if len(t)>800 else '394a60'
            elif i in (251,272,584,585):color='bd7439'
            else:color='344155'
        else:
            name='底盘附件'
        groups.setdefault((g,color),[]).append(v)
        bounds.setdefault((name,5 if name in ('上板','云台轴承座') else g),[]).append(v)
    boxes=[]
    for (name,g),vs in bounds.items():
        a=np.concatenate(vs)
        if name=='中央电路板':
            # Bound both sides of the rounded PCB corner, including edges crossing the cut.
            b=np.roll(a.reshape(-1,3,3),1,axis=1).reshape(-1,3)
            cut=-6.5
            mask=(a[:,0]<cut)!=(b[:,0]<cut)
            p,q=a[mask],b[mask]
            crossing=p[:,1]+(cut-p[:,0])*(q[:,1]-p[:,1])/(q[:,0]-p[:,0])
            if max(crossing.max(),a[a[:,0]>=cut,1].max())> -59.27:
                raise ValueError('Recheck PCB edge clearance')
            boxes.extend([[name,g,-78.7,-126.1,87.9,cut,-59.0,110.7],
                          [name+'边缘',g,cut,-126.1,87.9,-4.6,-59.25,110.7]])
            continue
        if name=='物料转盘':
            # Intersect the projected triangles with each strip. Endpoints
            # and edge crossings bound the whole mesh, including long faces.
            b=np.roll(a.reshape(-1,3,3),1,axis=1).reshape(-1,3)
            edges=[8,22,40,58,78,142]
            for k,(x,X) in enumerate(zip(edges,edges[1:])):
                ys=[a[(a[:,0]>=x)&(a[:,0]<=X),1]]
                for u in (x,X):
                    mask=((a[:,0]<u)!=(b[:,0]<u))
                    left,right=a[mask],b[mask]
                    ys.append(left[:,1]+(right[:,1]-left[:,1])*(u-left[:,0])/(right[:,0]-left[:,0]))
                y=np.concatenate(ys)
                boxes.append([name+str(k+1),0,x,np.floor(y.min()*10)/10,99.4,X,np.ceil(y.max()*10)/10,108.5])
            continue
        lo=np.floor(a.min(0)*10)/10
        hi=np.ceil(a.max(0)*10)/10
        if name=='左右夹指':
            boxes.extend(finger_boxes(vs))
            continue
        boxes.append([name,g,*lo,*hi])
    return groups,boxes

if __name__=='__main__':
    src=Path(sys.argv[1])
    if hashlib.sha256(src.read_bytes()[84:]).hexdigest()!='8f5eaa29bbfbb9e9c6265279757bd69762962cc35cd6400e1f0f0af7a24b5082':
        raise ValueError('Recheck 3B part mapping and datums before rebuilding')
    a=np.fromfile(src,'3f4,(3,3)f4,u2',offset=84)['f1'].astype(float)*1000
    groups,boxes=assemble(solids(a))
    print(json.dumps(boxes,ensure_ascii=False))
    Path(__file__).with_name('cad.js').write_text('const CAD='+json.dumps(pack(groups))+';\n')

