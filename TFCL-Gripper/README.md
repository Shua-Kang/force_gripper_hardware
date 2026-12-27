# TFCL-Gripper · Hardware for closed-loop force control

The CL in TFCL-Gripper stands for closed-loop. This version of TF-Gripper adds a 5 kg beam load cell behind each TPU Fin Ray finger. Each FlexiTac pad records where the object touches the finger. The two beams measure the force transmitted through the left and right finger mounts. The included software reads the sensors and drives the motors. To regulate grip force, supply a controller that compares measured force with a target and adjusts the motor commands.

[Full STEP assembly](cad/TFCL-Gripper.step) · [Single jaw STEP](cad/TFCL-Gripper-jaw.step) · [Print files](print/) · [Parts and assembly](BUILD.md) · [Load cell purchase and test notes](BUILD.md#parts-for-both-jaws) · [Firmware and calibration](code/README.md) · [Sources and licensing](NOTICE.md)

![TFCL-Gripper assembly rendered from CAD with teal fingers, amber pads and blue adapters](images/assembly.webp)

**Hardware licence** · [CERN-OHL-S-2.0](LICENSES/CERN-OHL-S-2.0.txt) (strongly reciprocal). See [scope and third-party materials](NOTICE.md).

**Design review** · The CAD and firmware have been checked offline. Print fit, wiring, calibration and working force range still need a physical build. The 5 kg rating describes one component. It does not specify a grasp limit.

## What changed

The original [TF-Gripper assembly](../cad/force_gripper.step) has a 25.8 mm Fin Ray cross section and a 25.8 × 63.8 mm tactile pad. The instrumented V9 finger used a 28 mm extrusion. TFCL-Gripper retains its rib profile and two rear mounting bosses, bringing each side inward by 1.1 mm. The fork now has a 27.0 mm internal span, with its outer fastener seats unchanged.

| Interface | Nominal size |
|---|---|
| TPU width and FlexiTac outer width | 25.8 mm each |
| Pad envelope | 25.8 × 63.8 × 0.7 mm, 1 mm back from tip |
| Finger length and depth | 96.7 × 25.0 mm |
| Finger bores | Ø4.0 mm, 19.0 mm centres |
| Fork stack | 25.8 + 2 × 0.5 washers + 2 × 0.1 clearance = 27.0 mm |
| Beam model | 75 × 12.7 × 12.7 mm, M4 pairs on 10.2 mm centres |
| Open gap in this CAD pose | 97.13 mm between pad surfaces |

A 12 × 32 active electrode array can be smaller than its backing. Centre narrower film on the face. Keep the TPU width at 25.8 mm.

## Rebuild and check

Keep this directory inside the hardware repository. From TFCL-Gripper, run with Python 3.11 in a virtual environment.

```sh
python -m pip install -r cad/requirements.txt
python cad/build.py
python cad/verify.py
```

The script uses the original STEP at repository revision `16331e4` and the included section coordinates in millimetres. It rebuilds the named Base, Left and Right subassemblies and exports three bed-oriented STLs. The verifier checks the STEP round trip, print mesh volumes, widths and pairwise intersections on the nominal right jaw. The left module is the same assembly rotated 180°.

Open the STEP locally in Autodesk Fusion to inspect both modules. The load cells, pads and fasteners are placement references. The beam model omits wires, potting, threads and detailed strain-gauge features. Check the supplier drawing before machining or ordering. No physical deformation or force data is implied by the renders.
