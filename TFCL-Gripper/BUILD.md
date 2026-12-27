# Building TFCL-Gripper

Start with the [original BOM](../BOM.md), [base prints](../3D_printing_guide.md) and [assembly photos](../Assembly_guide.md). Keep the frame, drive pulleys, idlers, belt, rail, two sliders, two holder sets, motors and controller. Replace the original TPU fingertips and their long mounting screws with the parts below. A robot arm is optional for a bench build.

![One side separated into fixed mount, beam, fork, Fin Ray and pad](images/exploded.webp)

*One jaw, left to right in the render* — fixed mount, load cell, fork, TPU finger and FlexiTac. Fasteners are hidden. Both sides use the same prints.

## Parts for both jaws

| Qty | Part | Selection or location |
|---:|---|---|
| 2 each | [Fixed mount](print/mount.stl), [fork](print/fork.stl), [Fin Ray](print/finger.stl) | Rigid, rigid, TPU respectively |
| 2 | 5 kg full-bridge bar load cell · [Amazon kit with HX711](https://www.amazon.com/dp/B09K7G3477?ref=ppx_yo2ov_dt_b_fed_asin_title&th=1) | Modelled at 75 × 12.7 × 12.7 mm, two tapped M4 pairs at 10.2 mm pitch and 53.53 mm between pair midpoints. Confirm orientation, threads and hole centres on your part. |
| 4 + 4 | M4 × 12 and M4 × 10 socket screws | 12 mm at fixed end, 10 mm at fork. Both give about 5 mm nominal engagement. Verify thread depth. |
| 8 | M4 flat washers | 9 mm OD × 0.8 mm |
| 12 | M3 × 8 socket screws | Three per holder cheek, six per jaw |
| 4 | M3 × 40 socket screws | Two through each fork and finger |
| 16 | M3 nuts | 12 captive at mounts, four at forks |
| 24 | M3 flat washers, 7 mm OD × 0.5 mm | 12 at holder interfaces, eight against TPU, four under M3 × 40 heads |
| 2 sets | HX711 breakout and microcontroller | Use one bundled HX711 per jaw. Supply a separate microcontroller for each board (UNO on the left, Nano on the right). |
| 2 sets | [FlexiTac](https://flexitac.github.io/) pad, backing adhesive and Nano | 12 × 32 wired taxels, 25.8 mm outer pad envelope |
| 1 | CP2102 USB-to-UART adapter | OpenRB status stream. Also provide board cables, flexible leads and strain relief. |

### Load cell readout

> **Note from our tests** — The HX711 boards bundled with the linked kit delivered only **10 Hz** in our setup. We also observed substantial latency between applying force and seeing the reading change.
>
> For faster closed-loop force feedback, consider evaluating an [ADS1220](https://www.ti.com/product/ADS1220) board. The supplied firmware targets the HX711. Switching to the ADS1220 requires SPI wiring, a different driver and a fresh calibration. Measure the end-to-end latency in your setup before choosing a control rate.

## Printing

![Build plate orientations from the STL files](images/print-bed.webp)

*Left to right* — fixed mount on its outer cheek, fork on its flat end, Fin Ray on its broad side. The arrangement illustrates orientation. Print TPU separately.

1. Import in **millimetres at 100% scale**. Keep each supplied orientation. Slice one set and check fit before printing the second.
2. For the two rigid parts, start with PETG or PLA, 0.4 mm nozzle, 0.20 mm layers, four walls and 100% infill. Inspect the mount bridge and recessed seats in the layer preview. Use removable local support where the bridge sags. Clear support from every nut trap and bearing surface.
3. For the finger, start with dry TPU 95A, 0.4 mm nozzle, 0.20 mm layers, three walls, 100% infill and 20–30 mm/s. Use the filament maker’s temperatures. Print singly without support. The rib windows must remain open through all layers. Trim strings and check for fused ribs.
4. Measure the printed width and fork throat. The two 0.5 mm washers plus the finger should slide in with about 0.2 mm total spare room. Check the 19 mm hole spacing and test each nut seat. Correct first-layer flare or extrusion error before changing scale.

These are initial slicer settings. Validate them on your printer.

## Mechanical assembly

<img src="images/detail.webp" alt="Single assembled finger with fork, beam and upper holder" width="330">

1. **Build the carriage.** With power disconnected, complete the original drive and rail assembly. At the finger step, keep the two holder cheeks. Leave the new finger off while fastening the beam.
2. **Fit the fixed end.** Seat six M3 nuts in the mount’s inner hex pockets. Fasten the upper end of the beam to the bridge using two M4 × 12 screws and washers. The relieved middle section must remain free. Confirm which end is fixed from your beam drawing.
3. **Install the mount.** Align the triangular pattern with the holder holes. Place one M3 washer between mount and holder at each hole. Fit three M3 × 8 screws per side from outside. Check that all six nuts sit flush and the screw tips clear the beam.
4. **Fit the sensing end.** Secure the fork to the free end with two M4 × 10 screws and washers through its recessed channel. The open fork faces the opposing jaw. Check that wiring, plastic and screw ends cannot bridge the fixed and moving ends.
5. **Pin the TPU.** At each boss, insert an M3 × 40 through a head washer, first fork cheek, washer, TPU, washer and second cheek into a captive nut. Tighten only enough to retain the finger without crushing the bosses. Confirm the ribs can bend and return.
6. **Apply the film.** Dry-fit first. Centre the pad across the flat face with its distal edge 1 mm short of the tip. Bond it evenly and route the tail toward the carriage. Leave slack for bending and full travel. Keep it clear of the belt and beam cutouts.
7. **Repeat on the other side.** Rotate the second stack 180° around the gripper’s vertical axis. Both pads face inward. With the drive unpowered, check the travel, cable slack and all clearances. Stop if the jaws bind or the TPU touches the holder.

## First power-up

Follow the [wiring and calibration guide](code/README.md). Check the two load channels individually with the motors disconnected. A gentle press should change the corresponding reading and it should return near zero after release. Verify a separate known load before using newtons. Review stop positions and keep the workspace clear before enabling any motor test.
