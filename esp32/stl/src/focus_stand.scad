// Focusing stand for the OV9281 camera board.
//
// When the board is in the grating holder its lens holder is buried in the camera half, so
// the lens can't be turned. This L-shaped stand holds the board the same way (flat against a
// plate, 4x M2 into the same 28.5 mm square pattern) but the plate is only a few millimetres
// thick, so the whole lens barrel sticks out of the front and can be turned by hand.
//
// Layout: the upright plate stands on a flat base. The board screws to the back of the
// upright, its lens pointing forward through a 26 mm opening (the same opening as the camera
// half, so anything that fits there fits here). Two gussets brace the upright from behind,
// outside the board, so nothing is in the way at the front. A 1/4"-20 nut trap under the base
// lets it sit on a tripod or a camera clamp, to aim it at something far away.
//
// Frame: x across, z up, lens axis along -y (pointing forward). Origin at the centre of the
// base's underside, below the upright's front face.
//
// Print: base down, no supports. Export:
//   openscad -o focus_stand.stl src/focus_stand.scad

include <common.scad>

/* ---- OV9281 board (same values as grating_holder.scad) ---- */
cam_hole_sq = 28.5;   // M2 holes on the corners of this square, lens centred
board_max   = 38;     // the board must fit inside this square on the upright's back

/* ---- stand ---- */
up_w     = 62;        // upright width (gussets sit outside the board)
up_t     = 5;         // upright thickness: the lens holder's front clears it by ~20 mm
axis_h   = 34;        // lens axis above the base top: the board's lower edge clears the base
up_h     = axis_h + board_max/2 + 4;
base_t   = 8;
base_f   = 40;        // base reaches this far in front of the upright
base_b   = 38;        // and this far behind it (under the board and the gussets)
gus_t    = 4;
gus_d    = 32;        // gusset depth behind the upright
gus_h    = up_h - 6;

/* ---- tripod nut (1/4"-20 UNC) ---- */
tripod      = true;
nut14_af    = 11.3;   // 7/16" across flats + clearance
nut14_t     = 5.7;
bolt14_d    = 6.8;
tripod_y    = -10;    // in front of the upright, about under the board's weight balance

module rounded_sq(s, r) offset(r=r) square(s - 2*r, center=true);

module stand() {
    difference() {
        union() {
            // base
            translate([-up_w/2, -base_f, 0]) cube([up_w, base_f + up_t + base_b, base_t]);
            // upright
            translate([-up_w/2, 0, 0]) cube([up_w, up_t, base_t + up_h]);
            // gussets behind the upright, at its outer edges (outside the board)
            for (sx=[-1,1]) translate([sx*(up_w/2 - gus_t/2) - gus_t/2, up_t - eps, base_t - eps])
                rotate([90, 0, 90]) linear_extrude(gus_t)
                    polygon([[0,0], [gus_d,0], [0,gus_h]]);
        }
        // lens opening: 26 mm square with rounded corners, through the upright
        translate([0, -eps, base_t + axis_h]) rotate([-90, 0, 0])
            linear_extrude(up_t + 2*eps) rounded_sq(cam_hole, 1.5);
        // M2 pilot holes for the board, through the upright
        for (sx=[-1,1], sz=[-1,1])
            translate([sx*cam_hole_sq/2, -eps, base_t + axis_h + sz*cam_hole_sq/2])
                rotate([-90, 0, 0]) cylinder(d=m2_pilot, h=up_t + 2*eps, $fn=24);
        // tripod: hex nut trap from below, bolt hole up through the base
        if (tripod) translate([0, tripod_y, 0]) {
            translate([0, 0, -eps]) rotate([0, 0, 30]) cylinder(d=nut14_af/cos(30), h=nut14_t + eps, $fn=6);
            translate([0, 0, -eps]) cylinder(d=bolt14_d, h=base_t + 2*eps, $fn=32);
        }
        // light chamfer along the base's front edge
        translate([0, -base_f, base_t]) rotate([45, 0, 0]) cube([up_w + 2, 2, 2], center=true);
    }
}

stand();
