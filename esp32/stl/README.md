# 3D printed parts for the ESP32 build

STL files are ready to print; the OpenSCAD sources are in `src/`. Everything is
parametric: change a value in the `.scad` file and export again, for example
`openscad -D 'part="half_block"' -o slit_half_block.stl src/slit_sandwich.scad`.
Shared values (lens thread, bolt pattern, grating) live in `src/common.scad`.

Print in black PETG or ASA (PLA lets light through and softens in the sun).
Use 0.1–0.15 mm layers for the slit parts and the lens threads.

![assembly](images/assembly.png)

## Light path

objective lens (S-mount) → slit → collimator lens (S-mount) → GT13-03 grating → OV9281 lens → sensor

## Parts

| File | Qty | What it is |
|---|---|---|
| `slit_half_block.stl` | 2 | Two identical halves bolted face to face. Each has an M12x0.5 thread for an S-mount lens and half of the slit carrier channel. |
| `slit_carrier_base.stl` | 1 | Slide-in slit carrier. The 12.7 mm foil disk drops into its 0.3 mm pocket. |
| `slit_carrier_cap.stl` | 1 | Clamps only the foil's outer rim (0.28 mm ring). 2x M2x6 into the base, in the handle. |
| `grating_camera_half.stl` | 1 | Bolts to the outside of the enclosure's front wall. Holds the grating in a tilted pocket; the OV9281 board hangs on M2 standoffs from its back. |
| `grating_telescope_half.stl` | 1 | Screws over the camera half (4x M3) and clamps the grating. The slit block bolts to its front, turned by the diffraction angle. |
| `enclosure_box.stl` | 1 | Box for the ESP32-P4 board, buck converter and stepper driver. |
| `enclosure_lid.stl` | 1 | Lid with vents and a 1 mm recess the webcam is glued into, plus a cable hole. Printed top face down. |
| `enclosure_brace.stl` | 1 | Holds the telescope rigidly: screws to the front wall (2x M3 + nuts inside) and to the bottom of both slit block halves (2x M3 through slots). |

![exploded](images/exploded.png)

## Slit block

- Slit runs vertically. The carrier slides in sideways and is pushed against the closed end of the channel, which sets the slit's position across the dispersion. Sideways play only moves it along the slit, so reinserting it keeps the wavelength calibration (check it anyway).
- 4x M3x25 bolts: heads in the hex pockets of the objective half, through both halves, into the telescope half. Other screws: telescope half to camera half 4x M3x10; camera half to wall 4x M3x8 from inside; camera board 4x M2 standoffs, 8 mm. Don't over-tighten; the carrier must still slide.
- Focus each lens by screwing it in or out, then lock it with an M12x0.5 lock nut.
- Printed threads work at 0.1 mm layers. For a cleaner thread, set `tapped = true` in `common.scad` and cut it with an M12x0.5 tap.

![slit sandwich](images/slit_sandwich.png)

## Grating holder

- Default grating: Thorlabs GT13-03 (300 l/mm, 17.5° blaze, 12.7 x 12.7 x 3 mm), tilted 10° to keep reflections off the slit.
- The telescope arm is turned so the camera axis follows 550 nm in first order (about 9.8° with these values). Change `centre_nm`, `grating_tilt` or `order_side` in `common.scad`.
- The grating sits on four small crush bumps in the pocket; the telescope half presses only its border. Put the grooved side toward the camera.

## Enclosure

![inside](images/enclosure_open.png)

- **ESP32-P4 DEV-KIT** (85 x 56 mm, M2.5 holes 58 x 49 mm, from Waveshare's drawing) sits in the back-right corner on 6 mm standoffs. The GPIO header faces the front, the USB-A and Ethernet edge is against the right wall and the USB-C edge is against the back wall. The right wall has openings for the two stacked USB-A ports (centres 8.95 and 26.95 mm from the header edge) and the RJ45 jack (45.82 mm). The back wall has openings for the two USB-C ports. Their positions (10 and 26 mm from the board's left edge) are scaled from a photo, so check them.
- **Buck converter**: LM2596 module, 43.5 x 20.5 mm, on 6 mm standoffs at the front left. It has two 3.2 mm holes on a diagonal 34 mm apart, 6.62 mm from the short edges and 2.5 mm from the long edges, from Joe's CAD drawing. There are standoffs for both diagonals, so it fits either way round.
- **Motor driver + switch board**: about 70 x 50 mm and 35 mm tall, with four 3.2 mm holes on a 66.2 x 46.76 mm rectangle (from Joe's drawing). It sits on 6 mm standoffs at the front right, between the camera board and the ESP32. The buck converter now stands lengthwise at the front left. The camera cable runs over the driver board to the ESP32.
- **OV9281 board**: M2 holes on the corners of a 28.5 mm square (`cam_hole_sq` in `grating_holder.scad`), on 8 mm M2 standoffs, lens assumed centred in the square. The front-wall opening is 34 mm square so the standoffs pass through.
- Left wall: 8 mm holes for a 5.5 x 2.1 mm panel DC jack and the motor cable.
- Underneath, at the box centre: a 6 mm hole, 7 mm deep, for a heat-set insert to mount the box on the motor adapter (`insert_d`, `insert_depth`), plus 4x M3 pilots on a 30 mm square around it.
- The lid's corner posts hang from the top (45° taper, prints without supports) so the board's corners fit under them.
