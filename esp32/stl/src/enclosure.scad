// Enclosure for the ESP32-P4 board, OV9281 camera, buck converter and stepper driver board.
// The camera half of the grating holder bolts to the outside of the front wall; the camera
// board hangs inside on M2 standoffs and looks out through the wall opening.
// The USB webcam screws onto a pedestal on the lid.
//
//   box   print open side up
//   lid   print flat; 4x M3 screws into the corner posts
//   power_box, power_cover   enclosure for a 4x 18650 holder, two switches and an LED; screws to
//            the same four lid holes as the 9V holder. Print the box base down, the cover as exported
//   battery  older holder for two 9V batteries, print base down; 4x M3x6 up through the lid
//   insert_plate  screws under the box to trap the M6 insert, print counterbores up (as exported)
//   webcam   pedestal for the webcam, print front face down (as exported)
// Export one part:  openscad -D 'part="box"' -o enclosure_box.stl enclosure.scad
//
// CHECK the board positions and port cutouts against your parts before printing.
// They are all parameters below.

include <common.scad>
use <grating_holder.scad>
use <slit_sandwich.scad>

part = "assembly";   // box | lid | brace | power_box | power_cover | battery | webcam | insert_plate | assembly | exploded | open (no lid)

wall  = 3;
floor_t = 3;
in_w  = 112;   // inside X
in_d  = 131;   // inside Y (front wall at Y=0)
in_h  = 64;    // inside Z
corner_post = 9;
lid_t = 3;

out_w = in_w + 2*wall;
out_d = in_d + 2*wall;
out_h = in_h + floor_t;

/* ---- camera position on the front wall ---- */
cam_x = out_w/2;          // optical axis, from the box's left outer face
cam_z = floor_t + 37;     // optical axis, from the bottom
cam_open = 36;            // square opening: the OV9281 board sits in it, flush on the camera half
wall_screws = [[21.5,0], [-21.5,0], [0,21.5], [0,-21.5]];
cam_board = 32;           // OV9281 board outline, for the preview only (CHECK)

/* ---- Waveshare ESP32-P4 DEV-KIT: 85 x 56 mm, holes 58 x 49 mm (Waveshare drawing) ----
   Seen from above, components up, the drawing is turned 180 degrees: GPIO header toward
   the front, USB-A + Ethernet edge against the LEFT wall, USB-C edge against the back wall.
   Here board x runs from the left (USB-A) edge, board y from the header edge toward the
   USB-C edge; drawing x (from the left edge in Waveshare's view) becomes 85 - x. */
esp_size  = [85, 56];
esp_holes = [[85-3.5,3.5], [85-61.5,3.5], [85-3.5,52.5], [85-61.5,52.5]];
esp_gap   = [3, 2];   // board edge -> left wall (ports stay clear of it), -> back wall
esp_pos   = [esp_gap[0], in_d - 56 - esp_gap[1]];   // board corner, inside coordinates
esp_standoff = 6;
esp_top   = floor_t + esp_standoff + 1.6;                 // top of the PCB, from the box bottom
usba_y    = [8.95, 26.95];   // stacked USB-A centres, board y (drawing)
eth_y     = 45.82;           // RJ45 centre, board y (drawing)
usbc_x    = [85-10, 85-26];  // USB-C centres, board x (drawing 10 and 26 mm from its left edge; scaled from the photo)
m25_pilot = 2.2;

/* ---- buck converter: LM2596 module, 43.5 x 20.5 mm, ~14 mm tall (Joe's CAD drawing) ----
   Two 3.2 mm holes on a diagonal 34 mm apart, 6.62 mm in from the short edges and 2.5 mm
   in from the long edges. Standoffs for both diagonals, so the board fits either way round. */
// Stood lengthwise along Y (front to back) at the front left.
buck_size  = [20.5, 43.5];
buck_holes = [[18.0, 6.62], [2.5, 36.88], [2.5, 6.62], [18.0, 36.88]];
buck_pos   = [4, 6];

/* ---- motor driver + switch board (Joe's drawing): about 70.2 x 50 mm, ~35 mm tall ----
   Four 3.2 mm holes on a 66.2 x 46.76 mm rectangle. Front right, between the camera
   board and the ESP32, clear of the front-right lid post. */
drv_size  = [70.2, 50];
drv_holes = [ for (x=[2, 2 + 66.2], y=[1.62, 1.62 + 46.76]) [x, y] ];
drv_h     = 35;
drv_pos   = [in_w - 70.2 - 2, 9.5];   // leaves ~13 mm to the ESP32
board_standoff = 18;   // tall posts: both boards have parts soldered on the bottom

/* ---- wall cutouts: [wall, centre along wall, centre height, width, height] ----
   wall: "back", "left", "right". Heights from the box bottom. */
// Right and left walls run along Y; back wall runs along X (all measured inside).
// One open window for all the USB-A/RJ45 ports (no ribs between them), and one wide window
// for both USB-C ports, so small differences in port position don't matter.
cutouts = [
    ["left", esp_pos[1] + 27.5, esp_top + 8.25, 57, 19.5],    // 2x stacked USB-A + RJ45
    ["back", esp_pos[0] + 67,   esp_top + 3.5,  42, 11],      // USB-C (PWR/UART and USB)
    ["right", 100, floor_t + 22, 40, 20],                    // power + motor wires (one 4 x 2 cm port)
];
round_holes = [];   // [wall, centre along wall, height, diameter]

/* ---- webcam pedestal's place on the lid (flat; four screws locate the foot) ---- */
cam_pad      = [45, 32];
cam_pad_pos  = [out_w/2, 26];   // centre, from the box's front-left corner, above the optics
cam_cable_d  = 10;
vent_rects   = [[3, 14, 28, 26], [84, 14, 24, 34], [3, 70, 40, 40]];   // [x, y, w, d] inside: buck/driver, front right, over the ESP32 (left of the battery holder)

/* ---- webcam pedestal ----
   An I-shaped bracket: foot on the lid, upright web, table on top. M3
   self-tapping screws come up through the lid into the foot. The table is notched and trimmed
   to leave the foot holes open from above, so nuts can be used if a hole ever strips. The webcam's
   fold-out flap screws to the table with two M3 countersunk screws side by side.
   The telescope looks out at an angle (dev) to the box, so the table's hole pattern is
   turned by dev and shifted to put the webcam's lens straight above the telescope axis.
   The slit's line then stays in the middle of the picture, left to right, at any distance.
   One hole is a pivot, the other a curved slot, to fine-tune the aim. */
wc_body      = [70, 19, 25];   // webcam width, depth, height; lens in the middle of the front
wc_flap      = [65, 16, 5];    // fold-out flap: along the webcam, front to back, thickness (Joe)
wc_h         = 38;             // table top above the lid
wc_hole_sp   = 36;             // between the two flap screws
wc_swing     = 7;              // deg each way
wc_table_x   = [-39, 13];     // table left and right ends, from the foot centre
wc_web_x     = [-12.5, 0];    // web, between the left foot screws and the pivot nut
wc_driver_d  = 7.5;           // clear width for a screwdriver over the foot screws
wc_table_t   = 6;
wc_foot_t    = 8;              // M3x10 through the 3 mm lid bites 7 mm
wc_foot_pilot = 2.7;           // for M3 self-tapping screws (printed sideways, so a little over m3_pilot)
wc_foot_clear = 0.4;           // total, foot smaller than cam_pad
wc_foot_holes = [ for (x=[-17,17], y=[-10,10]) [x, y] ];   // M3, from the foot centre
wc_nut_af    = 5.9;            // M3 nut across flats, loose
wc_nut_t     = 3;
// table centre: on the vertical plane through the telescope axis, at the foot's middle
wc_x = -tan(dev) * (zg + cam_pad_pos[1]);   // from the foot centre

/* ---- battery holder on the lid: two 9V blocks lying flat, terminals toward the back ----
   Each battery snaps in under small lips on its side and front walls. To change one: pull
   off the snap clip, lift the terminal end (the back wall there is low) and roll it out.
   9V block: 48.5 x 26.5 x 17.5 mm, terminals included. */
bat          = [26.5, 48.5, 17.5];
bat_pk       = [bat[0] + 0.5, bat[1] + 0.7];   // pocket
bat_wall     = 1.8;     // thin, so the side walls flex
bat_gap      = 5;       // between the two pockets
bat_base     = 5;       // M3 pilots 4 deep from below
bat_lip      = 0.9;     // lip overhang over the battery's top edge
bat_low      = 6;       // height of the terminal-end wall above the pocket floor
bat_size     = [2*(bat_pk[0] + 2*bat_wall) + bat_gap, bat_pk[1] + 2*bat_wall];
bat_pos      = [out_w - 4 - bat_size[0], 58];      // holder front-left corner on the lid (outside coords)
bat_screws   = [[7, 7], [bat_size[0] - 7, 7], [7, bat_size[1] - 7], [bat_size[0] - 7, bat_size[1] - 7]];
bat_wire_d   = 10;      // hole in the lid for the battery leads, behind the holder
bat_wire_pos = [bat_pos[0] + bat_size[0]/2, bat_pos[1] + bat_size[1] + 12];

/* ---- power box on the lid: a 4x 18650 holder, two rocker switches and an LED ----
   Uses the four screw holes of the 9V holder, so the lid doesn't change. The right-hand bay
   has the switches and LED in its front wall and hangs over the box's side; the power
   wires drop out through its floor there, outside the electronics box.
   All positions are from the power box's own front-left corner unless noted. */
pb_pos       = [14, 58];        // that corner on the lid (outside coords); clears the lid's corner screws
pb_wall      = 2.5;
pb_floor     = 6;
pb_h         = 39;              // top of the walls
pb_cover_t   = 2.5;
hold_size    = [76, 81];        // 18650 holder, across (cells run this way) x front to back (Joe)
hold_h       = 22;              // holder with cells, preview only (CHECK; up to 28 fits)
hold_clear   = 1;               // total
hold_hole_sp = 57;              // the holder's two screw holes, front to back, on its centre line
hold_pilot_h = 5;               // pilot depth from the floor's top
bay_in       = [33, 59];        // switch bay, inside
pb_in        = [hold_size[0] + hold_clear, hold_size[1] + hold_clear];
bay_x        = pb_wall + pb_in[0];                       // bay's inside left edge
pb_size      = [bay_x + bay_in[0] + pb_wall, pb_in[1] + 2*pb_wall];
bay_out_y    = bay_in[1] + 2*pb_wall;                    // the bay stops short of the rear lid screw
sw_hole      = [13.4, 19.4];    // mounting hole 13.2 x 19.2 (switch drawing) + print allowance
sw_bezel     = [15, 21];
sw_panel     = 1.6;             // wall thickness where the switches snap in
sw_x         = [bay_x + bay_in[0]/2 - 8.25, bay_x + bay_in[0]/2 + 8.25];
sw_z         = 17.5;
led_d        = 5.2;             // 5 mm LED; use 3.2 for a 3 mm one
led_pos      = [sw_x[0], 33.5]; // x, z: above the left switch
pb_exit      = [6.5, 14];       // power wire slot in the bay floor
pb_exit_pos  = [bay_x + bay_in[0] - 0.75 - pb_exit[0]/2, 45];
pb_tie_pos   = [pb_exit_pos[0] - 11, pb_exit_pos[1]];   // zip tie anchor beside the slot
// spare way into the electronics box: a hole over the lid's lead hole, under the 18650
// holder, with a channel in the floor that brings the wires out in the bay
pb_lead_pos  = [bat_wire_pos[0] - pb_pos[0], bat_wire_pos[1] - pb_pos[1]];
pb_lead_end  = [bay_x + 5, 52];
pb_lead_w    = 9;
pb_lead_t    = 1.2;             // floor left under the channel
pb_post      = 7;
pb_posts     = [ for (y=[pb_wall, pb_wall + bay_in[1] - pb_post]) [bay_x + bay_in[0] - pb_post, y] ];   // cover screws
pb_tabs_y    = [14, 66];        // cover tabs in the left wall
pb_tab_w     = 12;

/* ---- mounting holes under the box ---- */
base_holes = [[-15,-15], [15,-15], [-15,15], [15,15]];   // M3, around the box centre
base_hole_centre = [cam_x, out_d/2];
// centre hole for a 6 mm (OD) heat-set insert, to mount the box on the motor adapter
insert_d     = 6.0;   // hole diameter for the insert (check your insert's datasheet)
insert_depth = 7.0;   // from the bottom face; boss top (depth + 1.5) must stay under the boards at 9 mm
insert_boss  = 12;
// plate screwed over the insert so the bolt can't pull it out of the box
ip_size     = 42;     // square, 6 mm past the hole centres
ip_t        = 6;
ip_bolt_d   = 6.6;    // M6 clearance. Must be smaller than the insert's OD or it traps nothing
ip_screw_d  = 3.6;    // loose on M3, so the M6 bolt can centre the plate on the insert
ip_head_d   = 6.6;    // counterbore for M3 cap or pan heads, so they sit below the face
ip_head_h   = 3.4;    // leaves 2.6 mm under the head: M3x8 goes 5.4 mm into the 6 mm deep pilots

module rounded_box(size, r) {
    hull() for (x=[r, size[0]-r], y=[r, size[1]-r]) translate([x,y,0]) cylinder(r=r, h=size[2], $fn=32);
}

module standoffs(pos, holes, h, pilot) {
    for (p=holes) translate([wall + pos[0] + p[0], wall + pos[1] + p[1], floor_t - eps])
        difference() {
            union() {
                cylinder(d=7, h=h+eps, $fn=32);
                cylinder(d1=11, d2=7, h=min(4, h), $fn=32);   // wider foot for tall posts
            }
            translate([0,0,h-8]) cylinder(d=pilot, h=9, $fn=24);
        }
}

module box() {
    difference() {
        union() {
            difference() {
                rounded_box([out_w, out_d, out_h], 4);
                translate([wall, wall, floor_t]) cube([in_w, in_d, in_h + 1]);
            }
            // corner posts for the lid
            // corner posts hang from the top (45 deg taper, no supports) so the board's
            // corners and the Ethernet jack fit under them
            for (cx=[0,1], cy=[0,1]) {
                x = cx ? out_w - wall - corner_post : wall;
                y = cy ? out_d - wall - corner_post : wall;
                hull() {
                    translate([x, y, out_h - 12]) cube([corner_post, corner_post, 12]);
                    translate([cx ? out_w - wall - eps : wall, cy ? out_d - wall - eps : wall, out_h - 12 - corner_post])
                        cube([eps, eps, eps]);
                }
            }
            standoffs(esp_pos,  esp_holes,  esp_standoff,  m25_pilot);
            standoffs(buck_pos, buck_holes, board_standoff, m3_pilot);
            standoffs(drv_pos,  drv_holes,  board_standoff, m3_pilot);
            // bosses under the base mounting holes
            for (p=base_holes) translate([base_hole_centre[0]+p[0], base_hole_centre[1]+p[1], 0])
                cylinder(d=8, h=floor_t + 4, $fn=32);
            translate([base_hole_centre[0], base_hole_centre[1], 0])
                cylinder(d=insert_boss, h=insert_depth + 1.5, $fn=48);   // 1.5 mm of floor above the insert
        }
        // lid screw pilots
        for (x=[wall + corner_post/2, out_w - wall - corner_post/2], y=[wall + corner_post/2, out_d - wall - corner_post/2])
            translate([x, y, out_h - 10]) cylinder(d=m3_pilot, h=11, $fn=24);
        // camera opening and the 4 screws that hold the camera half
        translate([cam_x - cam_open/2, -1, cam_z - cam_open/2]) cube([cam_open, wall + 2, cam_open]);
        for (s=wall_screws) translate([cam_x + s[0], -1, cam_z + s[1]]) rotate([-90,0,0])
            cylinder(d=m3_clear, h=wall + 2, $fn=24);
        // port cutouts
        for (c=cutouts) wall_place(c[0], c[1], c[2])
            translate([-c[3]/2, -c[4]/2, -1]) cube([c[3], c[4], wall + 2]);
        for (c=round_holes) wall_place(c[0], c[1], c[2]) translate([0,0,-1]) cylinder(d=c[3], h=wall + 2);
        // base mounting holes (M3 pilots from below)
        for (p=base_holes) translate([base_hole_centre[0]+p[0], base_hole_centre[1]+p[1], -eps])
            cylinder(d=m3_pilot, h=floor_t + 3, $fn=24);
        // 6 mm insert hole from below, with a small lead-in chamfer
        translate([base_hole_centre[0], base_hole_centre[1], -eps]) {
            cylinder(d=insert_d, h=insert_depth, $fn=48);
            cylinder(d1=insert_d + 1, d2=insert_d, h=0.5, $fn=48);
        }
    }
}

// insert retaining plate, centred on the origin; the z = 0 face goes against the box
module insert_plate() {
    difference() {
        translate([-ip_size/2, -ip_size/2, 0]) rounded_box([ip_size, ip_size, ip_t], 5);
        translate([0, 0, -1]) cylinder(d=ip_bolt_d, h=ip_t + 2, $fn=64);
        for (p=base_holes) translate([p[0], p[1], 0]) {
            translate([0, 0, -1]) cylinder(d=ip_screw_d, h=ip_t + 2, $fn=32);
            translate([0, 0, ip_t - ip_head_h]) cylinder(d=ip_head_d, h=ip_head_h + 1, $fn=48);
        }
    }
}

// local frame on a wall: x along the wall, y up, z into the box
module wall_place(w, along, h) {
    if (w == "back")  translate([along + wall, out_d, h]) rotate([90, 0, 0]) children();
    if (w == "left")  translate([0, along + wall, h]) rotate([90, 0, 90]) children();
    if (w == "right") translate([out_w, along + wall, h]) rotate([90, 0, -90]) children();
}

module lid() {   // modelled in place: bottom face at z = out_h
    translate([0, 0, out_h]) difference() {
        union() {
            rounded_box([out_w, out_d, lid_t], 4);
            // lip that drops inside the walls
            translate([wall + 0.3, wall + corner_post + 0.3, -2]) cube([in_w - 0.6, in_d - 2*corner_post - 0.6, 2 + eps]);
            translate([wall + corner_post + 0.3, wall + 0.3, -2]) cube([in_w - 2*corner_post - 0.6, in_d - 0.6, 2 + eps]);
        }
        // hollow the lip so the lid stays light
        translate([wall + 2.3, wall + corner_post + 2.3, -3]) cube([in_w - 4.6, in_d - 2*corner_post - 4.6, 3]);
        translate([wall + corner_post + 2.3, wall + 2.3, -3]) cube([in_w - 2*corner_post - 4.6, in_d - 4.6, 3]);
        for (x=[wall + corner_post/2, out_w - wall - corner_post/2], y=[wall + corner_post/2, out_d - wall - corner_post/2])
            translate([x, y, -1]) { cylinder(d=m3_clear, h=10, $fn=24); translate([0,0,lid_t-1.6+1]) cylinder(d=6, h=3, $fn=32); }
        // webcam pedestal: 4 clearance holes, M3 self-tapping screws from inside
        for (p=wc_foot_holes) translate([cam_pad_pos[0] + p[0], cam_pad_pos[1] + p[1], -5]) cylinder(d=m3_clear, h=10, $fn=24);
        // webcam cable hole just behind the pedestal
        translate([cam_pad_pos[0], cam_pad_pos[1] + cam_pad[1]/2 + cam_cable_d/2 + 2, -5]) cylinder(d=cam_cable_d, h=10);
        // vents
        for (v=vent_rects) for (i=[0:floor((v[2]-2)/5)])
            translate([wall + v[0] + i*5, wall + v[1], -5]) cube([2, v[3], 10]);
        // battery holder screws (M3x6 from inside) and the battery lead hole
        for (p=bat_screws) translate([bat_pos[0] + p[0], bat_pos[1] + p[1], -5]) cylinder(d=m3_clear, h=10, $fn=24);
        translate([bat_wire_pos[0], bat_wire_pos[1], -5]) cylinder(d=bat_wire_d, h=10);
    }
}

// battery holder, front-left corner at the origin, base on z = 0
module battery_holder() {
    h = bat_base + bat[2] + 0.4;          // lip underside just above the battery
    difference() {
        union() {
            cube([bat_size[0], bat_size[1], bat_base]);
            for (i=[0,1]) translate([i*(bat_pk[0] + 2*bat_wall + bat_gap), 0, 0]) {
                // side walls (free at both ends so they flex) with lips
                for (sx=[0, bat_pk[0] + bat_wall]) translate([sx, 0, 0]) {
                    translate([0, bat_wall + 1, 0]) cube([bat_wall, bat_pk[1] - 2, h + 1.6]);
                    lx = sx == 0 ? bat_wall : -bat_lip;
                    translate([lx, bat_wall + 1, h]) lip(bat_pk[1] - 2, sx == 0);
                }
                // front wall, full height with a lip
                translate([bat_wall + 1, 0, 0]) cube([bat_pk[0] - 2, bat_wall, h + 1.6]);
                translate([bat_wall + bat_pk[0] - 1, bat_wall, h]) rotate([0, 0, 90]) lip(bat_pk[0] - 2, true);
                // low wall at the terminal end
                translate([bat_wall + 1, bat_size[1] - bat_wall, 0]) cube([bat_pk[0] - 2, bat_wall, bat_base + bat_low]);
            }
        }
        for (i=[0,1]) translate([i*(bat_pk[0] + 2*bat_wall + bat_gap) + bat_wall, bat_wall, bat_base])
            cube([bat_pk[0], bat_pk[1], 40]);
        for (p=bat_screws) translate([p[0], p[1], -eps]) cylinder(d=m3_pilot, h=4, $fn=24);
    }
}
// lip along +Y, length l; flat underside, sloped top so the battery pushes past it
module lip(l, inward_pos) {
    translate([0, l, 0]) rotate([90, 0, 0]) linear_extrude(l) polygon(inward_pos
        ? [[0, 0], [bat_lip, 0], [0, 1.6]]
        : [[0, 0], [bat_lip, 0], [bat_lip, 1.6]]);
}
module batteries() {
    for (i=[0,1]) color("gold", 0.9)
        translate([bat_pos[0] + i*(bat_pk[0] + 2*bat_wall + bat_gap) + bat_wall + 0.25, bat_pos[1] + bat_wall, out_h + lid_t + bat_base])
            cube(bat);
}

// outline of the power box, shrunk by i all round
module pb_outline(i=0) {
    translate([i, i]) square([bay_x + pb_wall - 2*i, pb_size[1] - 2*i]);
    translate([i, i]) square([pb_size[0] - 2*i, bay_out_y - 2*i]);
}
module pb_round(r=2.5) { offset(r) offset(-r) pb_outline(); }

module power_box() {
    difference() {
        union() {
            difference() {
                linear_extrude(pb_h, convexity=6) pb_round();
                translate([0, 0, pb_floor]) linear_extrude(pb_h) pb_outline(pb_wall);
            }
            // cover screw posts hang from the top corners of the bay (45 deg, no supports)
            for (i=[0,1]) hull() {
                translate([pb_posts[i][0], pb_posts[i][1], pb_h - 6]) cube([pb_post + eps, pb_post, 6]);
                translate([pb_posts[i][0] + pb_post, pb_posts[i][1] + i*(pb_post - eps), pb_h - 6 - pb_post]) cube(eps);
            }
            // stops that keep the holder out of the bay
            for (y=[22, 36]) translate([bay_x, y, pb_floor - eps]) cube([1.5, 8, 8]);
            // zip tie anchor for the power wires
            translate([pb_tie_pos[0] - 3, pb_tie_pos[1] - 6, pb_floor - eps]) cube([6, 12, 5]);
        }
        translate([pb_tie_pos[0] - 4, pb_tie_pos[1] - 3, pb_floor]) cube([8, 6, 2.4]);
        // switches and LED, in a thinner patch of the front wall
        translate([bay_x, sw_panel, pb_floor]) cube([bay_in[0], pb_wall, sw_z + sw_bezel[1]/2 + 0.5 - pb_floor]);
        for (x=sw_x) translate([x - sw_hole[0]/2, -1, sw_z - sw_hole[1]/2]) cube([sw_hole[0], pb_wall + 2, sw_hole[1]]);
        translate([led_pos[0], -1, led_pos[1]]) rotate([-90, 0, 0]) cylinder(d=led_d, h=pb_wall + 2, $fn=48);
        // power wires: straight down, outside the electronics box
        hull() for (s=[-1,1]) translate([pb_exit_pos[0], pb_exit_pos[1] + s*(pb_exit[1] - pb_exit[0])/2, -1])
            cylinder(d=pb_exit[0], h=pb_floor + 2, $fn=48);
        // spare wire hole and its channel
        translate([pb_lead_pos[0], pb_lead_pos[1], -1]) cylinder(d=bat_wire_d, h=pb_floor + 2, $fn=48);
        hull() for (p=[pb_lead_pos, pb_lead_end]) translate([p[0], p[1], pb_lead_t]) cylinder(d=pb_lead_w, h=pb_floor - pb_lead_t + eps, $fn=48);
        // the 9V holder's screw positions, from below
        for (p=bat_screws) translate([bat_pos[0] - pb_pos[0] + p[0], bat_pos[1] - pb_pos[1] + p[1], -eps])
            cylinder(d=m3_pilot, h=pb_floor - 0.8, $fn=24);
        // the 18650 holder's two screws, from above
        for (s=[-1,1]) translate([pb_wall + pb_in[0]/2, pb_wall + pb_in[1]/2 + s*hold_hole_sp/2, pb_floor - hold_pilot_h])
            cylinder(d=m3_pilot, h=hold_pilot_h + 1, $fn=24);
        // channels under the floor, out through the left side, so the lid's ESP32 vents still breathe
        for (y=[15:11:48]) translate([-1, y, -eps]) cube([33, 8, 3.2]);
        // vents in the back wall
        for (x=[12:6:pb_in[0] - 8]) translate([x, pb_size[1] - pb_wall - 1, 12]) cube([2.5, pb_wall + 2, 20]);
        // cover screws and tab slots
        for (p=pb_posts) translate([p[0] + pb_post/2, p[1] + pb_post/2, pb_h - 7]) cylinder(d=m3_pilot, h=8, $fn=24);
        for (y=pb_tabs_y) translate([pb_wall, y + pb_tab_w + 0.4, pb_h]) rotate([90, 0, 0]) linear_extrude(pb_tab_w + 0.8)
            polygon([[0.1, -2.1], [0, -2.1], [-2.6, -4.7], [-2.6, -5.5], [0.1, -5.5]]);
    }
}
// cover, in place on the power box: lay it on 2 mm to the right, slide it left, two M3x8
module power_cover() {
    translate([0, 0, pb_h]) difference() {
        union() {
            linear_extrude(pb_cover_t) pb_round();
            for (y=pb_tabs_y) translate([pb_wall, y + pb_tab_w, 0]) rotate([90, 0, 0]) linear_extrude(pb_tab_w)
                polygon([[0.3, eps], [3.3, eps], [3.3, -5], [-1.8, -5], [-1.8, -4.4], [0.3, -2.3]]);
        }
        for (p=pb_posts) translate([p[0] + pb_post/2, p[1] + pb_post/2, -1]) cylinder(d=m3_clear, h=10, $fn=24);
    }
}
// contents for the preview and the clearance checks
module power_holder() translate([pb_wall + hold_clear/2, pb_wall + hold_clear/2, pb_floor]) {
    color("black") cube([hold_size[0], hold_size[1], 8]);
    for (i=[0:3]) color("royalblue") translate([5.5, 11.2 + i*19.5, hold_h - 9.2]) rotate([0, 90, 0]) cylinder(d=18.4, h=65);
}
module power_switches(wires=20) for (x=sw_x) translate([x, 0, sw_z]) {
    color("black") translate([-sw_bezel[0]/2, -2, -sw_bezel[1]/2]) cube([sw_bezel[0], 2, sw_bezel[1]]);
    color("dimgray") translate([-5, -2, 0]) rotate([12, 0, 0]) translate([0, -2.5, -7.5]) cube([10, 4, 15]);
    color("black") translate([-6.35, 0, -9.4]) cube([12.7, 13.2, 18.8]);
    for (z=[0, 7.1]) color("silver") translate([-2.4, 13.2, z - 0.3]) cube([4.8, 8.2, 0.6]);
    for (z=[0, 7.1]) color("red") translate([-3, 14.5, z - 1.5]) cube([6, wires, 3]);   // push-on connectors
}
module power_led() color("red") translate([led_pos[0], 0, led_pos[1]]) rotate([90, 0, 0]) {
    translate([0, 0, -sw_panel]) cylinder(d=5, h=6);
    translate([0, 0, 4.4]) sphere(d=5);
    translate([0, 0, -pb_wall - 1]) cylinder(d=5.9, h=1);
}

// webcam pedestal; origin at the foot centre, on the lid, front toward -Y
module webcam_mount() {
    d  = cam_pad[1] - wc_foot_clear;
    fw = cam_pad[0] - wc_foot_clear;
    zt = wc_h - wc_table_t;
    f  = 1;    // chamfers where the web meets the foot and the table
    difference() {
        translate([0, d/2, 0]) rotate([90, 0, 0]) linear_extrude(d, convexity=6) union() {
            translate([-fw/2, 0]) square([fw, wc_foot_t]);
            translate([wc_table_x[0], zt]) square([wc_table_x[1] - wc_table_x[0], wc_table_t]);
            translate([wc_web_x[0], wc_foot_t - eps]) square([wc_web_x[1] - wc_web_x[0], zt - wc_foot_t + 2*eps]);
            for (e=[[wc_foot_t - eps, wc_foot_t + f], [zt + eps, zt - f]]) hull() {
                translate([wc_web_x[0] - f, min(e[0], zt)]) square([wc_web_x[1] - wc_web_x[0] + 2*f, eps]);
                translate([wc_web_x[0], e[1]]) square([wc_web_x[1] - wc_web_x[0], eps]);
            }
        }
        // straight screwdriver path down to every foot screw, open to the front or back edge
        for (p=wc_foot_holes) hull() for (y=[p[1], 2*p[1]])
            translate([p[0], y, wc_foot_t]) cylinder(d=wc_driver_d, h=wc_h, $fn=48);
        // foot screws: self-tapping, from inside the lid; lead-in so they start straight
        for (p=wc_foot_holes) translate([p[0], p[1], 0]) {
            translate([0, 0, -1]) cylinder(d=wc_foot_pilot, h=wc_foot_t + 2, $fn=32);
            translate([0, 0, -eps]) cylinder(d1=3.6, d2=wc_foot_pilot, h=0.8, $fn=32);
        }
        // flap screws, on a line square to the telescope axis; nuts underneath can't turn
        translate([wc_x, 0, 0]) rotate([0, 0, dev]) {
            translate([wc_hole_sp/2, 0, 0]) {
                translate([0, 0, zt - 1]) cylinder(d=m3_clear, h=wc_table_t + 2, $fn=24);   // pivot
                translate([0, 0, zt - eps]) cylinder(d=wc_nut_af/cos(30), h=wc_nut_t, $fn=6);
                wc_arc() translate([0, 0, zt - 1]) cylinder(d=m3_clear, h=wc_table_t + 2, $fn=24);
                wc_arc() translate([0, 0, zt - eps]) cylinder(d=wc_nut_af, h=wc_nut_t, $fn=48);
                // room for the nut's corners at the ends of the groove
                for (a=[-1,1]) rotate([0, 0, a*wc_swing]) translate([-wc_hole_sp, a*0.4, zt - eps])
                    cylinder(d=wc_nut_af/cos(30), h=wc_nut_t, $fn=6);
            }
            // sight line on the table: put the webcam's lens over it
            translate([-0.4, -cam_pad[1], wc_h - 0.6]) cube([0.8, 2*cam_pad[1], 1]);
        }
    }
}
module wc_arc() {   // sweeps a child along the slot, around the pivot
    n = 6;
    for (i=[0:n-1]) hull() for (k=[i, i+1])
        rotate([0, 0, -wc_swing + 2*wc_swing*k/n]) translate([-wc_hole_sp, 0, 0]) children();
}
// webcam in place on the pedestal (preview): body at the front, flap folded back
module webcam() {
    translate([wc_x, 0, wc_h]) rotate([0, 0, dev]) {
        translate([-wc_flap[0]/2, -wc_flap[1]/2, 0]) cube(wc_flap);
        translate([-wc_body[0]/2, -wc_flap[1]/2 - wc_body[1], 0]) cube(wc_body);
        translate([0, -wc_flap[1]/2 - wc_body[1], wc_body[2]/2]) rotate([90, 0, 0]) cylinder(d=10, h=2);
    }
}

// boards as plain blocks, for checking the fit
module boards() {
    color("green", 0.8) translate([wall + esp_pos[0], wall + esp_pos[1], floor_t + esp_standoff]) cube([esp_size[0], esp_size[1], 1.6]);
    for (y=usba_y) color("silver") translate([wall + esp_pos[0] - 2.5, wall + esp_pos[1] + y - 7.25, esp_top]) cube([17.5, 14.5, 15.6]);   // USB-A stacks
    color("silver") translate([wall + esp_pos[0] - 2.5, wall + esp_pos[1] + eth_y - 8, esp_top]) cube([21.5, 16, 13.5]);   // RJ45
    for (x=usbc_x) color("silver") translate([wall + esp_pos[0] + x - 4.5, wall + esp_pos[1] + esp_size[1] - 6.5, esp_top]) cube([9, 7.5, 3.2]);   // USB-C
    color("blue", 0.8)  translate([wall + buck_pos[0], wall + buck_pos[1], floor_t + board_standoff]) cube([buck_size[0], buck_size[1], 14]);
    color("red", 0.8)   translate([wall + drv_pos[0], wall + drv_pos[1], floor_t + board_standoff]) cube([drv_size[0], drv_size[1], drv_h]);
    color("purple", 0.8) translate([cam_x - cam_board/2, 0, cam_z - cam_board/2]) cube([cam_board, 1.6, cam_board]);   // flush on the camera half
}

// optics in place: camera frame -> enclosure (camera axis out through the front)
module optics(e=0) {
    translate([cam_x, -e*10, cam_z]) rotate([90, 0, 0]) {
        grating_holder(e);
        // slit sandwich bolted on the telescope half
        translate([0, 0, gz_c]) rotate([0, dev, 0]) translate([0, 0, tel_off + blk_t + e*14])
            rotate([180, 0, 0]) slit_sandwich(e);
    }
}

/* ---- brace: front wall -> bottom of the slit sandwich ---- */
// The sandwich's bottom face is horizontal at cam_z - blk_w/2; each half has an M3 pilot
// in it, at the middle of the half. The brace screws to the front wall (2x M3 + nuts inside)
// and to those two pilots through slots.
gz_c     = zg;       // grating centre above the wall
tel_off  = tel_len;  // grating centre -> slit block face
brace_w  = 30;
brace_t  = 8;      // stays under the grating holder
sand_bot = cam_z - blk_w/2;
function tel_pt(d) = [cam_x + sin(dev)*d, -(gz_c + cos(dev)*d)];
brace_wall_x = 14;       // wall screws, either side of the camera axis
brace_wall_z = floor_t + 3.5;
brace_driver_d = 7;      // clear path for a screwdriver along the arm to each wall screw
brace_holes = [tel_pt(tel_off + blk_t/2), tel_pt(tel_off + 1.5*blk_t)];
module brace() {
    difference() {
        union() {
            // flange against the front wall, under the camera half
            translate([cam_x - 20, -4, 0]) cube([40, 4, cam_z - gh_w/2 - 0.5]);
            // floor arm out to beyond the sandwich
            hull() {
                translate([cam_x - brace_w/2, -4, 0]) cube([brace_w, 4, brace_t]);
                for (p=brace_holes) translate([p[0], p[1], 0]) cylinder(d=brace_w*0.8, h=brace_t);
            }
            // tower up to the sandwich's bottom face
            hull() for (p=brace_holes) translate([p[0], p[1], 0])
                rotate([0,0,dev]) translate([-9, -6, 0]) cube([18, 12, sand_bot - 0.2]);
        }
        // wall screws
        for (sx=[-1,1]) translate([cam_x + sx*brace_wall_x, 0, brace_wall_z]) rotate([90,0,0]) {
            translate([0, 0, -1]) cylinder(d=m3_clear, h=10, $fn=24);
            translate([0, 0, 4]) cylinder(d=brace_driver_d, h=200, $fn=48);   // straight in from the front
        }
        // slotted M3 holes into the sandwich (slots along the optical axis), heads from below
        for (p=brace_holes) translate([p[0], p[1], -1]) rotate([0,0,dev]) {
            hull() for (dy=[-1,1]) translate([0, dy, 0]) cylinder(d=m3_clear, h=60, $fn=24);
            hull() for (dy=[-1,1]) translate([0, dy, 0]) cylinder(d=6.2, h=sand_bot - 6 + 1, $fn=32);
        }
    }
}

if (part == "brace") brace();
if (part == "box") box();
if (part == "battery") battery_holder();
if (part == "power_box") power_box();
if (part == "power_cover") translate([0, pb_size[1], pb_h + pb_cover_t]) rotate([180, 0, 0]) power_cover();   // printed top face down
if (part == "power_open") { color("darkslategray") power_box(); power_holder(); power_switches(); power_led(); }
if (part == "insert_plate") insert_plate();   // printed box side down
if (part == "webcam") translate([0, 0, (cam_pad[1] - wc_foot_clear)/2]) rotate([90, 0, 0]) webcam_mount();   // printed front face down
if (part == "lid") translate([0, out_d, out_h + lid_t]) rotate([180, 0, 0]) lid();   // printed top face down
if (part == "open") { color("dimgray") box(); boards(); optics(0); color("darkslategray") brace(); }
if (part == "assembly" || part == "exploded") {
    e = part == "exploded" ? 1 : 0;
    color("dimgray", 0.9) box();
    translate([0, 0, e*40]) { color("slategray", 0.9) lid();
        translate([pb_pos[0], pb_pos[1], out_h + lid_t + e*20]) {
            color("darkslategray") power_box();
            power_switches(); power_led();
            translate([0, 0, e*15]) power_holder();
            translate([0, 0, e*50]) color("darkslategray") power_cover(); }
        translate([cam_pad_pos[0], cam_pad_pos[1], out_h + lid_t + e*20]) {
            color("darkorange") webcam_mount();
            translate([0, 0, e*15]) color("gray") webcam(); } }
    boards();
    translate([base_hole_centre[0], base_hole_centre[1], -e*20]) mirror([0, 0, 1]) color("darkorange") insert_plate();
    optics(e);
    translate([0, -e*10, -e*20]) color("darkslategray") brace();
}
echo(str("Outside size ", out_w, " x ", out_d, " x ", out_h + lid_t, " mm"));
