# 3D printed parts for the ESP32 build

STL files are ready to print; the OpenSCAD sources are in `src/`. Everything is
parametric: change a value in the `.scad` file and export again, for example
`openscad -D 'part="half_block"' -o slit_half_block.stl src/slit_sandwich.scad`.
Shared values (lens thread, bolt pattern, grating) live in `src/common.scad`.

Print in black PETG or ASA (PLA lets light through and softens in the sun).
Use 0.1–0.15 mm layers for the slit parts and the lens threads.

![assembly](images/assembly.png)

## Light path

objective lens (S-mount) → slit → collimator lens (S-mount) → grating → OV9281 lens → sensor

## Two sizes of slit and grating, same parts

One slit block, one grating holder and one enclosure take both sizes. Only the slit carrier
changes, and the small grating sits in an adapter frame:

| | Small | Large |
|---|---|---|
| Slit | 12.7 mm unmounted foil, 50 µm: `slit_carrier_foil_*.stl` | 25.4 mm mounted slit, 2.5 mm thick: `slit_carrier_disk_*.stl` |
| Grating | 12.7 x 12.7 x 3 mm (Thorlabs GT13-03) in `grating_adapter_12mm.stl` | 25 x 25 x 3 mm, straight into the pocket |

Both carriers have the same outside (31 x 4.8 mm, handle marked F or D), so you swap slits by
sliding one carrier out and the other in. The adapter frame has the same outside and
thickness as the 25 mm grating, so you swap gratings by opening the grating holder.

## Parts

| File | Qty | What it is |
|---|---|---|
| `slit_half_block.stl` | 2 | Two identical halves bolted face to face. Each has an M12x0.5 thread for an S-mount lens and half of the carrier channel. |
| `slit_carrier_foil_base.stl` + `_cap.stl` | 1 each | Carrier for the 12.7 mm foil. The foil drops into a 0.3 mm pocket; the cap's 0.28 mm ring clamps only its rim. 2x M2x6 in the handle. |
| `slit_carrier_disk_base.stl` + `_cap.stl` | 1 each | Carrier for the 25.4 mm mounted slit. The disk sits in a 2.4 mm pocket (0.1 mm proud) and the flat cap clamps it. Turn the disk so the slit lines up with the window before tightening. |
| `slit_carrier_paper_base.stl` + `_cap.stl` | 1 each (optional) | Focusing target in place of the slit. A 19-20 mm disc of ordinary paper (0.1 mm; draw or print a fine pattern on it) drops into a 0.25 mm pocket and the cap's ring clamps its rim. The window is round and 11 mm across, the same as the lens bore. Back light it and focus the lenses on the paper; then swap in the slit carrier. Marked P on the handle. 2x M2x6. |
| `grating_camera_half.stl` | 1 | Bolts to the outside of the enclosure's front wall. The OV9281 board screws flat onto its back face (4x M2), with its lens holder in a 26 mm square opening that leaves 30 mm clear in front of the board. Holds the grating in a tilted pocket. |
| `grating_telescope_half.stl` | 1 | Screws over the camera half (4x M3) and clamps the grating. The slit block bolts to its front, turned by the diffraction angle. |
| `grating_adapter_12mm.stl` | 1 | Frame that holds the 12.7 mm grating in the 25 mm pocket. Four crush ribs grip it; add a dab of glue at a corner if it's loose. |
| `lens_holder_16mm.stl` | 1 | Taller M12 holder for the OV9281 board, 14 mm instead of the stock 9.42 mm, so the 16 mm lens can reach focus. Uses the stock holder's two screws, 20 mm apart. See below. |
| `lens_lock_ring.stl` | 2 | Lock ring for each S-mount lens on the slit block: M12x0.5 printed thread (same as the block), 15.4 mm across and 5 mm tall so it fits the telescope half's 16 mm lens recess. Four notches in the top rim for a small flat screwdriver or tweezers. Print notches up. |
| `enclosure_box.stl` | 1 | Box for the ESP32-P4 board, buck converter and motor driver board. |
| `enclosure_lid.stl` | 1 | Lid with vents, four 3.3 mm holes for the webcam pedestal and a cable hole. The top is flat, so it prints cleanly face down. Holes for the battery holder screws and the battery leads. Printed top face down. |
| `enclosure_webcam_mount.stl` | 1 | Pedestal that holds the webcam above the optics, aimed along the telescope. Print as exported (front face down), no supports. See below. |
| `enclosure_power_box.stl` + `enclosure_power_cover.stl` | 1 each | Enclosure on the lid for a 4x 18650 holder (76 x 81 mm), two rocker switches and an LED. Uses the 9V holder's four lid holes. Print both as exported, no supports. See below. |
| `enclosure_battery_holder.stl` | 1 | Older alternative to the power box. Holds two 9V batteries flat on top of the lid, terminals toward the back. Print base down, no supports. 4x M3x6 up through the lid. |
| `enclosure_insert_plate.stl` | 1 | 42 x 42 x 6 mm plate that screws under the box and traps the M6 insert so the bolt can't pull it out. Print as exported (counterbores up), no supports. See below. |
| `enclosure_brace.stl` | 1 | Holds the telescope rigidly: screws to the front wall (2x M3 + nuts inside) and to the bottom of both slit block halves (2x M3 through slots). Grooves along the arm let a screwdriver up to 6 mm thick reach both wall screws straight from the front. The box model has no holes for these two: hold the brace in place and drill 3.3 mm through it (14 mm either side of the camera axis, 6.5 mm up from the bottom). |
| `focus_stand.stl` | 1 (tool) | L-shaped bench stand for focusing the OV9281's own lens. The board screws to the back of a 5 mm upright with the same 4x M2x6 and 28.5 mm pattern as the camera half, and the lens holder pokes through a 26 mm opening, so the whole barrel sticks out the front where you can turn it. Gussets are behind, outside the board. A 1/4"-20 nut trap underneath fits a tripod or camera clamp. Print base down, no supports. Source `src/focus_stand.scad`. |

![exploded](images/exploded.png)

![focus stand](images/focus_stand.png)

- Focusing the OV9281 lens: in the spectrograph it looks at collimated light, so focus it at infinity. Put it on the stand, aim it at something at least 20-30 m away (out a window), watch the camera check image, and turn the lens until edges are sharpest. Then lock it (a dab of nail varnish or the lens's lock nut) and move the board back to the camera half.

## Slit block

- Slit runs vertically. The carrier slides in sideways and is pushed against the closed end of the channel, which sets the slit's position across the dispersion. Pushed home, the slit is centred on the lens bore. The handle stops 0.6 mm short of the block face so it never touches first. Sideways play only moves it along the slit, so reinserting it keeps the wavelength calibration (check it anyway).
- 4x M3x30 bolts: heads in the hex pockets of the objective half, through both halves, into the telescope half. Other screws: telescope half to camera half 4x M3x10; camera half to wall 4x M3x8 from inside; camera board 4x M2x6; battery holder to lid 4x M3x6 from inside; power box to lid 4x M3x8 from inside (the M3x6 also work). Don't over-tighten; the carrier must still slide.
- Focus each lens by screwing it in or out, then run a `lens_lock_ring.stl` down its barrel, notches out, and tighten it against the block face. Put the ring on the lens before you screw the lens in. (A metal M12x0.5 lock nut works too, if it is under 16 mm across.)

![lens lock ring](images/lens_lock_ring.png)
- The printed thread has 0.5 mm of clearance and an 11 mm bore behind it. If a lens is still tight, raise `thread_clear` in `common.scad`, or set `tapped = true` and cut the thread with an M12x0.5 tap.

![foil carrier](images/slit_sandwich.png)
![mounted slit carrier](images/slit_sandwich_disk.png)
![paper focusing carrier](images/slit_sandwich_paper.png)

## Grating holder

- The grating is tilted 10° to keep reflections off the slit.
- The telescope arm is turned so the camera axis follows 550 nm in first order (about 9.8° for 300 l/mm). Change `centre_nm`, `lines_per_mm`, `grating_tilt` or `order_side` in `common.scad`.
- The grating (or the adapter) sits on four small crush bumps in the pocket; the telescope half presses only its border. Put the grooved side toward the camera.
- The pocket is 0.6 mm bigger than the grating (0.3 mm a side), with relief holes in its corners, so the grating drops in and lifts out without pressing. Lift it by its edge at the notch on the top side. The telescope half's clamp holds it in place.
- Mount the OV9281 with its cable connector at the top, so the cable runs back over the driver board to the ESP32.

## Lens holder for the 16 mm lens

![lens holder](images/lens_holder.png)

- Print it as exported (cavity up, no supports), 0.1 mm layers, in black.
- To swap: work somewhere dust free with the board face down, undo the two screws from the back, lift the stock holder off and fit this one. Don't touch the sensor. The screw holes are 1.6 mm pilots for M2 self-tapping screws; for M1.6 screws set `screw_pilot = 1.3`.
- It is 24.6 mm across the ears, so it has 0.7 mm to spare on each side in the 26 mm openings of the focus stand and the grating camera half, whichever way round the ears sit.
- The foot is 16 x 16 mm with a 13 x 13 mm cavity, 3.5 mm deep. Check that no part on the board sits under the rim before tightening.
- If the lens stops on the holder before it focuses, lower `holder_h`; if it is nearly out of the thread at focus, raise it.
- The printed thread is a loose fit. Wrap the lens thread in a turn or two of PTFE tape to stop it wobbling, or use a `lens_lock_ring.stl` if the lens has 5 mm of thread to spare above the holder.
- Joe's lens is 18.44 mm long and comes into focus at the top of the stock 9.42 mm holder, so its front is about 27.9 mm from the board. The camera half is 30 mm deep for this (it was 25 mm, where a 16 mm wide lens touches the grating at 28 mm). It now takes a lens front up to 32 mm from the board, for lenses up to 20 mm wide.
- `enclosure_brace.stl` is 5 mm longer to match, so print it together with the deeper camera half. The telescope half, box and lid didn't change.

## Enclosure

![inside](images/enclosure_open.png)

- **ESP32-P4 DEV-KIT** (85 x 56 mm, M2.5 holes 58 x 49 mm, from Waveshare's drawing) sits in the back-left corner on 6 mm standoffs, components up. Seen from above it is Waveshare's drawing turned 180°: GPIO header toward the front, USB-A and Ethernet edge 3 mm from the left wall (so the ports clear it when you drop the board in), USB-C edge 2 mm from the back wall. The left wall has one open window (57 x 19.5 mm) for both USB-A stacks and the RJ45, and the back wall has one 42 x 11 mm window for both USB-C ports, so you can reprogram it with the lid on.
- **Buck converter**: LM2596 module, 43.5 x 20.5 mm, on 18 mm posts at the front left. It has two 3.2 mm holes on a diagonal 34 mm apart, 6.62 mm from the short edges and 2.5 mm from the long edges, from Joe's CAD drawing. There are standoffs for both diagonals, so it fits either way round.
- **Motor driver + switch board**: about 70 x 50 mm and 35 mm tall, with four 3.2 mm holes on a 66.2 x 46.76 mm rectangle (from Joe's drawing). It sits on 18 mm posts (parts are soldered on its underside) at the front right, about 13 mm in front of the ESP32. The buck converter stands lengthwise at the front left, also on 18 mm posts. The camera cable runs over the driver board to the ESP32.
- **OV9281 board**: M2 holes on the corners of a 28.5 mm square (`cam_hole_sq` in `grating_holder.scad`), lens assumed centred in the square. The board sits in a 36 mm square opening in the front wall, screwed flat against the camera half.
- Right wall (back half): one 40 x 20 mm port for the power and motor wires.
- Underneath, at the box centre: a 6 mm hole, 7 mm deep, for a heat-set insert to mount the box on the motor adapter (`insert_d`, `insert_depth`), plus 4x M3 pilots on a 30 mm square around it.
- **Insert retaining plate** (`enclosure_insert_plate.stl`): goes over the insert, flat face against the box, held by 4x M3x8 self-tapping screws in those pilots. Their heads sit below the face. Don't use M3x10: the pilots are 6 mm deep and the screw would bottom out. Put the M6 bolt through the plate into the insert first to centre it, then tighten the four screws. The bolt needs to be 6 mm longer than without the plate. The insert must be flush with or below the box, and wider than the 6.6 mm bolt hole (`ip_bolt_d`), or the plate can't hold it.

![insert plate](images/insert_plate.png)
- **9V batteries** (replaced by the power box below): two 9V blocks lie flat in the holder on the back half of the lid, terminals toward the back. Each one presses down past small lips on its front and side walls (the side walls are thin and free at the ends so they flex). To change one, pull off the snap clip, lift the terminal end (the wall there is only 6 mm high) and roll it out. The leads go into the box through a 10 mm hole just behind the holder. The ESP32 vents moved left of the holder.

![battery holder](images/battery_holder.png)

- The box is 70 mm tall with the lid. The lid's corner posts hang from the top (45° taper, prints without supports) so the board's corners fit under them.

## Power box (4x 18650)

![power box](images/power_box.png)

![power box floor, with the spare wire hole](images/power_box_floor.png)

- Screws to the same four lid holes as the 9V holder, from inside the lid, so the lid is not reprinted. Use M3x8 (5 mm of bite) or the old M3x6 (3 mm). It is 115 x 87 mm and stands 41.5 mm above the lid; it overhangs the box by 11 mm on the right and 8 mm at the back.
- It starts 16 mm behind the webcam pedestal's foot, so the pedestal, its screws and the webcam cable hole stay clear. All four lid corner screws can be reached with it fitted; the rear ones need a screwdriver shaft longer than 45 mm.
- **18650 holder**: 76 mm across, 81 mm front to back, held by two M3 screws (up to 5 mm into the floor) 57 mm apart on its centre line. Up to 28 mm tall with cells. **Check** that your holes are on the centre line (`hold_hole_sp`).
- **Switches**: two snap-in rockers, 13.2 x 19.2 mm hole (printed 13.4 x 19.4), 1.6 mm panel. There is 45 mm behind the panel for push-on connectors.
- **LED**: 5.2 mm hole above the left switch for a 5 mm LED (`led_d`), with a dab of glue behind. The resistor and spare wire go in the bay behind the switches. At 12-16.8 V, 2.2 kohm gives about 5-7 mA.
- **Power wires** drop through a 6.5 x 14 mm slot in the bay's floor. It is outside the box's right wall, above the power port, so they stay out of the electronics box. Zip-tie the wires to the anchor beside the slot.
- **Spare way into the electronics box**: a 10 mm hole in the floor lines up with the lid's 10 mm lead hole. It is under the 18650 holder; a 9 x 4.8 mm channel in the floor leads from it to the bay, so wires can be added later. Take out the holder's two screws to thread them. Cover the hole with tape until you need it.
- **Cover**: lay it on about 2 mm to the right, slide it left so its two tabs enter the wall, then fit two M3x8 screws on the right.
- Channels under the floor lead air from the lid's ESP32 vents out to the left.
- 18650 cells can deliver very large currents. Put a fuse in the positive lead next to the holder, before the switches.

## Webcam mount

![webcam mount](images/webcam_mount.png)

- The foot sits flat on the lid. Four M3x10 self-tapping screws come up from inside the lid, through its 3.3 mm holes, and bite 7 mm into 2.7 mm holes in the 8 mm foot. Snug is enough; too tight strips the plastic. If a hole ever strips, drill it to 3.3 mm and use an M3x16 machine screw with a nut on top of the foot.
- An older lid with the 1 mm recess also works; smooth the rough floor so the foot sits flat.
- Webcam (70 x 25 x 19 mm, flap 65 x 16 x 5 mm): drill two 3.3 mm holes in the flap, 36 mm apart, 18 mm either side of the lens and halfway across the 16 mm. Countersink them for M3 flat heads. Fasten with 2x M3x12 flat head screws; the nuts sit in pockets under the table and can't turn.
- Fold the flap so it points back, toward the batteries, with the webcam body in front of the table.
- The telescope looks out 9.8° to the side of the box, so the webcam does too: the hole pattern is turned by the same angle, and the lens sits directly above the telescope axis. That keeps the (vertical) slit line in the middle of the picture, left to right, at any distance. The groove on the table shows the axis.
- Fine aim: the right hole (seen from the front, facing the lens) is a pivot and the left one a curved slot, 7° each way. Swing the webcam until the scanned line is centred, then tighten both. Up and down is set by the flap's hinge.
- The lens is about 50 mm above the lid. The optics stay out of the picture as long as the webcam sees less than 35° below level.
- If you change `centre_nm`, `lines_per_mm` or `grating_tilt`, export the pedestal again.

## Transport chock

![motor chock](images/motor_chock.png)

`motor_chock.stl` (`src/motor_chock.scad`) stops the head swinging on the motor shaft while you carry it. It locks the arm (`models/MotorMount-EnclosureMount.stl`) to the motor's top cap (`models/MotorMount-MotorTop.stl`) and never touches the enclosure, so the enclosure can change size.

- With the power off, turn the arm to its centre, midway between the two switch arms. Push the chock up from below, between the cap's front face and the step under the arm's far end, until both clips snap over the arm. Pull the T handle straight down to remove it.
- It is held between two flat faces, so it can't turn. In the model the arm can still move about 1.5 to 2 degrees each way.
- **Measure first**: the gap from the cap's front face to the step under the arm, 23.64 mm in the models. If yours differs, set `slot_len` and export again.
- Print it as exported, no supports, preferably in PETG. The layers then run along the clips.
- Take it out before pressing Calibrate or Start scan, or the motor will stall against it. The 5 mm hole in the handle is for a "remove before scan" ribbon.
