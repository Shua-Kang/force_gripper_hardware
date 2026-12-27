"""Run from any directory after build.py. No Fusion or device connection needed."""
from itertools import combinations
import math
import trimesh
import cadquery as cq
from build import CAD, PRINT, WIDTH, SLOT, build

base, jaw = build()
belt = base["belt"].Solids()
assert len(belt) == 7
# Both continuous belt models in the reference STEP overlap their holder
# teeth slightly. Check that the two sides match and no loose insert remains.
for angle in (0, 180):
    holder = jaw["holder"].rotate((0,0,0), (0,0,1), angle)
    contacts = []
    for part in belt:
        volume = part.intersect(holder).Volume()
        if volume > 1e-6:
            contacts.append((part.BoundingBox().xlen, volume))
    assert len(contacts) == 1, (angle, contacts)
    length, volume = contacts[0]
    assert length > 190 and abs(volume - 24.07044) < .001, (angle, contacts)
    print(f"Holder at {angle} degrees: reference belt overlap {volume:.3f} mm^3")
assert math.isclose(WIDTH, 25.8) and math.isclose(SLOT, 27.0)
for name in ("finger", "pad"):
    assert abs(jaw[name].BoundingBox().ylen - WIDTH) < .001
for (a, s), (b, t) in combinations(jaw.items(), 2):
    overlap = s.intersect(t).Volume()
    assert overlap < 1e-6, (a, b, overlap)
for name in ("mount", "fork", "finger"):
    m = trimesh.load(PRINT / (name + ".stl"))
    assert m.is_volume and len(m.split(only_watertight=False)) == 1
    assert abs(m.volume / jaw[name].Volume() - 1) < .001
    if name == "finger":
        assert abs(m.extents[2] - WIDTH) < .001
model = cq.importers.importStep(str(CAD / "TFCL-Gripper.step")).val()
assert model.isValid() and len(model.Solids()) == 123
module = cq.importers.importStep(str(CAD / "TFCL-Gripper-jaw.step")).val()
assert module.isValid() and len(module.Solids()) == 43
print("Valid 123-solid STEP, three closed STLs, 25.8 mm faces and nominal jaw fit OK")
