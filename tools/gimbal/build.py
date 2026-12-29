import numpy as np, base64, gzip, json, sys, hashlib
from pathlib import Path
from scipy.sparse import coo_matrix, csgraph

# eDrawings binary STL, metres, default configuration. Face order identifies parts.

def solids(a):
    v=np.rint(a.reshape(-1,3)*1000).astype('int64')
    _,idx=np.unique(v[:,0]*10**12+v[:,1]*10**6+v[:,2],return_inverse=True)
    idx=idx.reshape(-1,3)
    edge=np.sort(np.stack([idx,idx[:,[1,2,0]]],axis=2),axis=2); _,idx=np.unique(edge[:,:,0]*10000000+edge[:,:,1],return_inverse=True);idx=idx.reshape(-1,3)
    g=coo_matrix((np.ones(len(a)*3,dtype='int8'),(idx.flatten(),idx[:,[1,2,0]].flatten())))
    n,l=csgraph.connected_components(g,directed=False)
    s=l[idx[:,0]]
    keys=np.random.default_rng(42).integers(0,2**63,idx.max()+1,dtype=np.int64)
    # Split solids touching along an edge at closed surface boundaries.
    labels=s
    s=np.zeros(len(a),int)
    count=0
    for group in np.split(np.argsort(labels,kind="stable"),np.cumsum(np.bincount(labels))[:-1]):
        if not len(group):continue
        done=np.bitwise_xor.accumulate(np.bitwise_xor.reduce(keys[idx[group]],axis=1))==0
        s[group]=count+done.cumsum()-done
        count=s[group[-1]]+1
    return np.split(a[np.argsort(s,kind="stable")],np.cumsum(np.bincount(s))[:-1])

def vehicle(source):

    digest = hashlib.sha256(source.read_bytes()[84:]).hexdigest()
    if digest != "5900794e6ecee2580828ee826ef06945df5f1e87933bdaba5d2419cec8b2961c":
        raise ValueError("STL changed. Review origin and component IDs before rebuilding.")
    a=np.fromfile(source,'3f4,(3,3)f4,u2',offset=84)['f1'][:,:,[2,0,1]]*1000+[97.37725,3.45086,79.63648]
    rotation=np.array([[.86680549,.4986464,0],[-.4986464,.86680549,0],[0,0,1]])
    groups={}
    for i,part in enumerate(solids(a)):
        v=part.reshape(-1,3)
        w=v@rotation
        x,y,z=(w.min(0)+w.max(0))/2
        group=0
        if z>145:
            if x>180: group=4
            elif z>353 and x>150: group=1
            elif i in (342,377,392,393,396,398,401,405,406): group=2
            elif i in (40,41,42,44,45,83,85,87,112,115,116,126,136,139,140,176,184,194,204,224,235) or (y>41 and z>270): group=3
            elif i in (6,7,8,9,10,11,185,187,188) or z>351 and x<38 or z>314 and x<36 and y<28: group=1
            else: group=2
        elif i in (0,1,2,3,281,4,5,12,13,14,15,16,17,18,19,20,21,43,48,73,113,114,141,142,143,144,145,146,147,183,201) or (z>98 and np.hypot(x,y)<49):
            group=1
        if group: v=w
        # Retain CAD detail, share vertices within each material.
        color=['8795a7','3f607c','149689','ef9438','dc603c'][group]
        if group==0:
            if i in (46,47,587,588):color='263449'
            elif i in (22,531,532,533):color='50647b'
            elif i in (266,346,24,29):color='3b7280'
            elif z<63:color='394759'
        if group==1 and i in (6,7,8,188):color='b7c4d0'
        if len(part)<400:color='6e8094'
        groups.setdefault((group,color),[]).append(v)
    return groups

def pack(groups):
    chunks=[]
    for (group,color),vs in groups.items():
        pts=np.rint(np.concatenate(vs)*50).astype('<i2')
        _,ix,faces=np.unique(np.ascontiguousarray(pts).view('V6').ravel(),return_index=True,return_inverse=True)
        raw=pts[ix].tobytes()+faces.astype('<u4').tobytes()
        chunks.append([group,color,len(ix),base64.b64encode(gzip.compress(raw,6,mtime=0)).decode()])
    return chunks

def install_claw(chunks, source):
    # Keep only the two original mounting blocks and their rail/plate fasteners.
    original = []
    for group, _, n, blob in chunks:
        if group == 4:
            raw = gzip.decompress(base64.b64decode(blob))
            pts = np.frombuffer(raw, '<i2', n*3).reshape(-1,3) / 50
            original.append(pts[np.frombuffer(raw,'<u4',offset=n*6).reshape(-1,3)])
    keep = [p for p in solids(np.concatenate(original))
            if p[:,:,1].min() > 33 and p[:,:,2].min() > 275]
    if len(keep) != 18:
        raise ValueError('Verify the original two mounts and fasteners')
    if hashlib.sha256(source.read_bytes()[84:]).hexdigest() != '4f36299deb49162513c1942ba5a7b2f756f5699499cff076d779eebde3e2343f':
        raise ValueError('Recheck claw mounting holes and part assignment')
    mesh = np.fromfile(source,'3f4,(3,3)f4,u2',offset=84)['f1']*1000
    plate,right,left,servo = solids(mesh)
    # Local rail frame. Hole row has pitch 8 / 10 / 8. Plate bottom
    # at Z=283.29298, first hole (-58.08812, 1.88760, 34.904835).
    # Translation verified against the complete 装配体1.SLDASM assembly.
    def mount(part):
        v = part.reshape(-1,3)
        return v[:,[0,2,1]] * [-1,1,1] + [134.689462,2.890519,281.405385]
    tool = {(4,'6e8094'):[p.reshape(-1,3) for p in keep],
            (4,'ed8c45'):[mount(plate)], (4,'dc603c'):[mount(right),mount(left)],
            (4,'36475b'):[mount(servo)]}
    return [chunk for chunk in chunks if chunk[0]!=4] + pack(tool)


def build_payload(source):
    # User-supplied 2027 STL is in mm. Store a bottom-centred local mesh.
    if hashlib.sha256(source.read_bytes()).hexdigest() != '31761395671550ab150c35bb5e77eb17858286e4b3556c46c2dd6df8cfd3fd3f':
        raise ValueError('Review material orientation, top plane and collision bounds')
    material = np.fromfile(source,'3f4,(3,3)f4,u2',offset=84)['f1']
    points = material.reshape(-1,3) - [170.,160.,0.]
    mesh = pack({(4,'eab62e'):[points]})[0]
    Path(__file__).with_name('material.js').write_text('const MATERIAL='+json.dumps(mesh)+';\n')


def install_plates(chunks, upper, lower):
    # Both parts share an XY datum. The 55.5 mm hole is concentric with
    # the lower four-hole pattern. Assemble in the legacy frame here;
    # chassis.assemble then maps the front motor rows to +X.
    specs = [
        (upper, '50647b', 8640, 85.30, '287888',
         'debf130eca2d4fad4179eadc4e3f50add14df76dc6d845f98f77935a9f0fc634'),
        (lower, '394759', 3044, 21.30, '526ba0',
         '91fd632480f9e3966f59c33a35038c3874e231beeb3b8cf6dd94f7629761ecc6'),
    ]
    out = list(chunks)
    for source, color, count, top, new_color, digest in specs:
        if hashlib.sha256(source.read_bytes()[84:]).hexdigest() != digest:
            raise ValueError('Check plate alignment and thickness for revised STL')
        i, = [i for i,ch in enumerate(out) if ch[:2] == [0,color]]
        _,_,n,blob = out[i]
        raw = gzip.decompress(base64.b64decode(blob))
        vertices = np.frombuffer(raw,'<i2',n*3).reshape(-1,3)/50
        faces = np.frombuffer(raw,'<u4',offset=n*6).reshape(-1,3)
        components = solids(vertices[faces])
        old, = [t for t in components if len(t)==count and
                np.allclose(np.ptp(t,(0,1))[[0,2]],[270,4])]
        keep = [t.reshape(-1,3) for t in components if t is not old]
        out[i], = pack({(0,color):keep})
        xyz = np.fromfile(source,'3f4,(3,3)f4,u2',offset=84)['f1'].reshape(-1,3)
        mounted = xyz.astype(float)*[-1000,-1000,1000] + [90,0,top-(4 if source==upper else 5)]
        out.extend(pack({(0,new_color):[mounted]}))
    return out


def unpack(chunk):
    _,_,n,blob=chunk
    raw=gzip.decompress(base64.b64decode(blob))
    return np.frombuffer(raw,'<i2',3*n).reshape(-1,3)[np.frombuffer(raw,'<u4',offset=n*6).reshape(-1,3)]/50


def fit_tray(chunks):
    """Use the V3 servo with its output shaft toward the front of the car."""
    out=[]
    for ch in chunks:
        g,color=ch[:2]
        if g or color not in ('50647b','3b7280','8795a7','6e8094'):
            out.append(ch)
            continue
        if color=='50647b': continue
        parts=solids(unpack(ch))
        if len(parts)!={'3b7280':4,'8795a7':19,'6e8094':110}[color]:
            raise ValueError('Review V3 accessory IDs')
        groups={}
        for i,t in enumerate(parts):
            # Drop panel, controller, side camera, their mounts and screws.
            if color=='3b7280' and i!=0: continue
            if color=='8795a7' and i==8: continue
            if color=='6e8094' and (23<=i<=34 or i in (42,43) or 55<=i<=60
                    or 67<=i<=74 or 81<=i<=86 or i>=93): continue
            move=color=='3b7280' or (color=='8795a7' and i<3) or (color=='6e8094' and i<17)
            v=t.reshape(-1,3)
            key=color
            if move:
                # Centre the 49.5 mm bracket pattern on the 49.2 mm plate pattern.
                v=v+[195.02,-7,0]
                key='d85838' if color=='3b7280' else '627991'
                if color=='6e8094' and (i<6 or i>=11):
                    v[:,1]+=(85.1 if v[:,1].mean()<90 else 94.9)-(v[:,1].min()+v[:,1].max())/2
                    v[:,0]-=(v[:,0].min()+v[:,0].max())/2 - (70.8 if i<6 else 120)
            groups.setdefault((0,key),[]).append(v)
        out.extend(pack(groups))
    return out


if __name__ == '__main__':
    from chassis import assemble
    build_payload(Path(sys.argv[3]))
    chunks = install_claw(pack(vehicle(Path(sys.argv[1]))),Path(sys.argv[2]))
    chunks = install_plates(chunks,Path(sys.argv[4]),Path(sys.argv[5]))
    chunks = assemble(chunks,Path(sys.argv[6]),Path(sys.argv[7]),unpack,solids,pack)
    chunks = fit_tray(chunks)
    Path(__file__).with_name('cad-legacy.js').write_text('const CAD='+json.dumps(chunks)+';\n')

