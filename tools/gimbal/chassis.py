"""Regenerate the V4 running gear from eDrawings binary STLs (metres).
The front is +X. +Y points to the driver's left. Ground is at CAD Z=11.30.
"""
import hashlib
import numpy as np
from shapely import Polygon, Point, constrained_delaunay_triangles, orient_polygons


def extrude(poly, z, height):
    poly = orient_polygons(poly)
    faces = []
    for tri in constrained_delaunay_triangles(poly).geoms:
        xy = np.asarray(orient_polygons(tri).exterior.coords)[:3]
        faces.extend([np.c_[xy[::-1],np.full(3,z)], np.c_[xy,np.full(3,z+height)]])
    for ring in [poly.exterior, *poly.interiors]:
        for a,b in zip(ring.coords, list(ring.coords)[1:]):
            faces.extend([[[*a,z],[*b,z],[*b,z+height]],[[*a,z],[*b,z+height],[*a,z+height]]])
    return np.asarray(faces).reshape(-1,3)


def plate(x1,y1,x2,y2,z,h,bores=()):
    poly = Polygon([(x1,y1),(x2,y1),(x2,y2),(x1,y2)])
    for x,y,r in bores:
        poly = poly.difference(Point(x,y).buffer(r,quad_segs=8))
    return extrude(poly,z,h)


def cylinder(x,y,r,z,h):
    return extrude(Point(x,y).buffer(r,quad_segs=8),z,h)


def rotate(v):
    return v[:,[1,0,2]]*[-1,1,1]


def assemble(chunks, upper, lower, unpack, solids, pack):
    result = [ch for ch in chunks if ch[0]]
    groups = {}
    def add(color, vertices):
        groups.setdefault((0,color),[]).append(vertices)

    # Identify the drive components before replacing the old four-hole brackets.
    # Gear sizes and component order refer to the checked V3 assembly only.
    for ch in chunks:
        g,color = ch[:2]
        if g: continue
        mesh = unpack(ch)
        if color in ('287888','526ba0','50647b','3b7280'):
            add(color,rotate(mesh.reshape(-1,3)))
            continue
        for i,part in enumerate(solids(mesh)):
            v = part.reshape(-1,3)
            x,y,z = (v.min(0)+v.max(0))/2
            wheel = color=='263449'
            motor = False
            if color=='394759':
                if i in (2,4,59,61): continue
                wheel = i==0
                motor = i not in (0,1,6)
            elif color=='8795a7':
                wheel = i==31
                motor = 3<=i<=14 or 18<=i<=29
            elif color=='6e8094':
                wheel = i<41 or 53<=i<=76 or 238<=i<=302
                motor = i in (134,135,137,138,140,141) or 144<=i<=147 or 165<=i<=174
                if i in (82,83,236,237) or 108<=i<=119 or 189<=i<=203 or 309<=i<=314: continue
                if abs(y)>70 and 74<z<90 and min(abs(x-k) for k in (25,49,145,169))<.1: continue
            if wheel or motor:
                side = 1 if x>97 else -1
                axle = 108 if y<0 else -108
                if wheel:
                    center = [97+side*108,np.sign(y)*95,50.3]
                    # 78 mm OD and 220 mm track from RobotConfig.h.
                    w = rotate(v-center)*(39/50.3)+[axle,90+side*110,50.3]
                    add('263449' if color=='263449' else '70849a',w)
                else:
                    # Old motor face at 19/175, new face 72 mm from chassis centre.
                    origin = [97+side*78,np.sign(y)*95,50.3]
                    # Turn the cable end inboard instead of through the lower plate.
                    m = rotate(v-origin)
                    m[:,[0,2]]=m[:,[2,0]]*[np.sign(axle),-np.sign(axle)]
                    add('344155',m+[axle,90+side*72,50.3])
            else:
                add(color,rotate(v))

    # Both suspension plates align at X=-87 on their front edge.
    # Upper plate is asymmetric: the motor row is 8.5 mm forward of centre.
    for src, digest, color, offset in [
        (upper,'6435355946aeb3ffc87e1d84f592ab5d9e144f65a3fcbb37e19d7049cf3bbeb5',
         '148b78',[-116.5,90.3,82.3]),
        (lower,'4218c2f48be0c6a3060e8eb9af958a41c27245d48718878f630c931dee895b19',
         '456fab',[-108,90,16.3])]:
        if hashlib.sha256(src.read_bytes()[84:]).hexdigest()!=digest:
            raise ValueError('Verify the suspension plate datum and bolt pattern')
        a=np.fromfile(src,'3f4,(3,3)f4,u2',offset=84)['f1'].reshape(-1,3)
        add(color,a.astype(float)*1000+offset)

    # Connector outline is illustrative, preserving the two different four-hole patterns.
    bridge=[(x,90+s*r,2.54) for x,r in [(-51.5,14),(-72.5,14),(-97.5,16.176),(-118.5,16.176)] for s in (-1,1)]
    add('288960',plate(-125,68,-45,112,13.3,3,bridge))
    for x,y,_ in bridge:
        add('62b989',cylinder(x,y,2.45,13.3,9))
        add('62b989',cylinder(x,y,4,11.8,1.5))

    # U brackets are simplified around the 11 mm pitch rows. Keep each
    # mounting plane and the through-hole pattern, not the old L brackets.
    for axle in (108,-108):
        lo,hi = (21.3,81.3) if axle>0 else (19.3,82.3)
        for side in (-1,1):
            y=90+side*67.2
            holes=[(axle+d,y,1.54) for d in (-11,0,11)]
            for z in (lo,hi-3):
                add('bd7439',plate(axle-20,y-7,axle+20,y+7,z,3,holes))
            web=plate(axle-20,lo+3,axle+20,hi-3,0,2.2,[(axle,50.3,11.6)]+
                      [(axle+a,50.3+b,1.6) for a in (-15.5,15.5) for b in (-15.5,15.5)])
            web=web[:,[0,2,1]]
            web[:,1]=90+side*(72+web[:,1])
            if side==1:web=web.reshape(-1,3,3)[:,::-1].reshape(-1,3)
            add('bd7439',web)
            for x,y,_ in holes:
                for z in (14.3,85.3):
                    add('c84a3b',cylinder(x,y,2.6,z,2))
                for z in (16.3,hi-3):
                    add('818f9e',cylinder(x,y,1.45,z,lo+3-z if z==16.3 else 85.3-z))
            hub=cylinder(axle,50.3,6,0,17)[:,[0,2,1]]
            hub[:,1]=90+side*(74+hub[:,1])
            if side==1:hub=hub.reshape(-1,3,3)[:,::-1].reshape(-1,3)
            add('818f9e',hub)

    # Only the matching through-holes of the two main plates get spacers.
    for x,y in [(57,111),(-52,-119),(57,-119),(-52,121),(-21,121),(21,121),
                (21,59),(-21,59),(-52,-97),(-52,97),(57,-97),(57,97)]:
        add('8795a7',cylinder(x,90-y,2.5,21.3,60))
    return result + pack(groups)
