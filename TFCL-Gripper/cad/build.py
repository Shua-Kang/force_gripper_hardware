# SPDX-License-Identifier: CERN-OHL-S-2.0
"""Rebuild TFCL-Gripper with CadQuery 2.8.0. All dimensions in mm, X is jaw travel."""
import json
import math
from pathlib import Path
import cadquery as cq

CAD = Path(__file__).resolve().parent
PRINT = CAD.parent / "print"
BASE = CAD.parents[1] / "cad" / "force_gripper.step"
WIDTH = 25.8
SLOT = WIDTH + 2 * (0.5 + 0.1)  # washer + running clearance per side
FACE = 49.26692
CELL = 84.0
Z = 90.56469
CY = -0.6
CENTER = 0.2
PIN = CELL - 13.73308
FIX = [(FACE+x,z) for x,z in [(5,23.1),(35,23.1),(35,58.1)]]
POSTS = [Z+2.45,Z+21.45]
FIX_Z = [31.9354,42.1354]
END_Z = [Z-5.1,Z+5.1]
X,Y = (1,0,0),(0,1,0)

def box(x,y,z,w,d,h):
    return cq.Solid.makeBox(w,d,h,(x,y,z))

def cyl(x,y,z,r,h,axis=Y):
    return cq.Solid.makeCylinder(r,h,(x,y,z),axis)

def outline(points, y, thickness, radius=0):
    part = cq.Workplane("XZ",origin=(0,y+thickness,0)).polyline(points).close().extrude(thickness)
    if radius:
        part = part.edges("|Y").fillet(radius)
    return part.val()

def hexagon(x,y,z,r,h):
    return outline([(x+r*math.sin(i*math.pi/3),z+r*math.cos(i*math.pi/3)) for i in range(6)],y,h)

def finger():
    # V9 section sampled from the planar side, excluding the two analytic pin bores.
    loops = json.loads((CAD/"finray_profile.json").read_text())
    wires = [cq.Wire.makePolygon([(CELL+x,CENTER-WIDTH/2,Z+z) for x,z in p],close=True) for p in loops]
    part = cq.Solid.extrudeLinear(wires[0],wires[1:],(0,WIDTH,0))
    for z in POSTS:
        part = part.cut(cyl(PIN,-20,z,2,40))
    return part

def mount():
    profile = [(FACE,18.1),(89.1,18.1),(89.1,63.4),(82.5,63.4),(78.5,60.9),(FACE,28.8)]
    part = box(76.8,-7.5,26.4,7.2,15,21)
    for y in [-12.6,7.5]:
        part = part.fuse(outline(profile,y,5.1,1))
    for x,z in FIX:
        part = part.cut(cyl(x,-15,z,1.8,30))
        for y in [-10.5,7.4]:
            part = part.cut(hexagon(x,y,z,3.6,3.1))
    for z in FIX_Z:
        part = part.cut(cyl(76,CY,z,2.4,9,X),cyl(76,CY,z,5,1.8,X))
    return part.clean()

def fork():
    # Seats stay fixed as the two inner cheeks move inwards by 1.1 mm.
    low,high = CENTER-22.6,CENTER+22.6
    shape = [(CELL,Z-11.6),(CELL,Z+27.95),(CELL-20.23308,Z+27.95),
             (CELL-20.23308,Z-4.05),(CELL-6.8,Z-11.6)]
    part = outline(shape,low,45.2,1.5)
    part = part.cut(box(60,CENTER-SLOT/2,Z-15,15.2,SLOT,46))
    # Recess clears the gauge end of the beam.
    part = part.cut(box(82.6,-9,Z-14,2,18,3.24))
    for z in END_Z:
        part = part.cut(cyl(74,CY,z,2.4,12,X),cyl(74,CY,z,5,5.8,X))
    part = part.cut(box(74,CY-5,END_Z[0],5.8,10,10.2))
    for z in POSTS:
        part = part.cut(cyl(PIN,-24,z,1.8,48),cyl(PIN,low-1,z,4.1,5.4),
                        hexagon(PIN,high-5.3,z,3.6,6))
    return part.clean()

def beam():
    # Purchased item, nominal clearance reference. Ports represent threaded axes.
    part = box(CELL,CY-6.35,Z-64.28,12.7,12.7,75)
    for z in FIX_Z+END_Z:
        part = part.cut(cyl(83,CY,z,2,15,X))
    for z in [Z-30.8,Z-22.8]:
        part = part.cut(cyl(90.35,-8,z,5.3,16))
    return part

def fasteners():
    # Nominal shanks, plain heads, no thread detail.
    seat = 16.000010803  # measured counterbore plane in the original STEP
    for x,z in FIX:
        for side in (-1,1):
            axis = (0,side,0)
            yield cyl(x,seat*side,z,2.75,3,axis).fuse(cyl(x,(seat-8)*side,z,1.5,8,axis))
            yield hexagon(x,8.1 if side==1 else -10.5,z,3.175,2.4).cut(cyl(x,-12,z,1.5,24))
            yield cyl(x,12.6*side,z,3.5,.5,axis).cut(cyl(x,-14,z,1.6,28))
    for z in POSTS:
        yield cyl(PIN,-21,z,2.75,3).fuse(cyl(PIN,-18,z,1.5,40))
        yield hexagon(PIN,17.5,z,3.175,2.4).cut(cyl(PIN,17,z,1.5,4))
        for y in [-18,CENTER-WIDTH/2-.5,CENTER+WIDTH/2]:
            yield cyl(PIN,y,z,3.5,.5).cut(cyl(PIN,y,z,1.6,.5))
    for z in FIX_Z+END_Z:
        a,length=(77,12) if z in FIX_Z else (79,10)
        yield cyl(a-4,CY,z,3.5,4,X).fuse(cyl(a,CY,z,2,length,X))
        yield cyl(a,CY,z,4.5,.8,X).cut(cyl(a,CY,z,2.2,.8,X))

COLORS = dict(frame="394D62",rail="C7D1DD",motor="263444",belt="202936",holder="506780",
              mount="287FA7",fork="287FA7",cell="C5D0DA",finger="15AD9B",pad="F2AB42",hardware="7F91A3")

def build():
    ref = cq.importers.importStep(str(BASE)).val().Solids()
    assert len(ref)==48 and all(abs(ref[i].BoundingBox().xlen-WIDTH)<.001 for i in [36,39,43,44])
    def old(ids):
        # Original (X,Y,Z) -> (Y,Z,X) as a basis change, i.e. new coordinates (z,x,y).
        return cq.Compound.makeCompound([ref[i] for i in ids]).rotate((0,0,0),(1,1,1),120)
    # Omit source solid 12, a loose toothed segment that overlaps the right holder.
    fixed = dict(frame=old(range(13,19)),rail=old([0,32,*range(1,10),*range(21,30)]),
                 motor=old([10,11,19,20]),belt=old([33,40,41,42,45,46,47]))
    right = dict(holder=old([37,38]),mount=mount(),fork=fork(),cell=beam(),finger=finger(),
                 pad=box(FACE-.7,CENTER-WIDTH/2,Z+50.9-1-63.8,.7,WIDTH,63.8),
                 hardware=cq.Compound.makeCompound(list(fasteners())))
    return fixed,right

def export():
    fixed,right = build()
    assembly = cq.Assembly(name="TFCL-Gripper")
    for prefix,group in [('Base',fixed),('Right',right),('Left',right)]:
        sub=cq.Assembly(name=prefix)
        for name,part in group.items():
            if prefix=='Left':
                part=part.rotate((0,0,0),(0,0,1),180)
            color=cq.Color(*(v/255 for v in bytes.fromhex(COLORS[name])))
            sub.add(part,name=prefix+"_"+name,color=color)
        if prefix == 'Right':
            sub.export(str(CAD/'TFCL-Gripper-jaw.step'))
        assembly.add(sub)
    assembly.export(str(CAD/'TFCL-Gripper.step'))
    PRINT.mkdir(exist_ok=True)
    for name in ['mount','fork','finger']:
        s = right[name]
        assert len(s.Solids())==1 and s.isValid()
        # Outer side on bed for finger and fixed mount. Fork sits on its flat top.
        s=s.rotate((0,0,0),X,90 if name!='fork' else 180)
        b=s.BoundingBox()
        s=s.translate((-b.xmin,-b.ymin,-b.zmin))
        print(name, round(s.Volume(),3),[round(n,3) for n in (b.xlen,b.ylen,b.zlen)])
        s.exportStl(str(PRINT/(name+'.stl')),tolerance=.015,angularTolerance=.12)
    return fixed,right

if __name__=='__main__':
    export()
