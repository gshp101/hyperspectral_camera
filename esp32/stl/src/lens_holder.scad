// Taller S-mount (M12x0.5) lens holder for the OV9281 board, replacing the stock one, which is
// too short to hold the 16 mm camera lens at its focus distance.
//
// The board's two holder screws come through from the back of the board and cut their own
// thread in the ears. Joe measured 20.1 mm between them (20 nominal), and 9.42 mm for the
// height of the stock holder.
//
// How tall: published 16 mm M12 lenses have a back focal length of 5.75 to 10.8 mm. With the
// sensor about 1 mm above the board, the back of the lens ends up 7 to 12 mm above the board,
// so a 14 mm holder still grips at least 2 mm (4 turns) of thread. The printed
// thread is loose: PTFE tape on the lens, or lens_lock_ring.stl on top, holds the focus.
//   lens stops on the holder before it focuses  -> lower holder_h
//   lens is nearly out of the thread at focus   -> raise holder_h
//
// Frame: origin on the board's front face, on the lens axis, +z = toward the lens.
// Print upside down (cavity up), no supports. Export:
//   openscad -o lens_holder_16mm.stl src/lens_holder.scad

include <common.scad>

screw_spacing = 20;    // the two holder screw holes in the board, centre to centre
holder_h      = 14;    // board face -> top of the holder
screw_pilot   = 1.6;   // M2 self-tapping (use 1.3 for M1.6 screws)
screw_depth   = 7;
body_sq       = 16;    // foot around the sensor
cavity_sq     = 13;    // room for the sensor and the small parts beside it
cavity_h      = 3.5;
ear_w         = 4.6;   // 24.6 mm across the ears: 0.7 mm clear each side in the 26 mm opening
max_w         = 25.4;  // must drop into the 26 mm opening (cam_hole)
chamfer       = 0.4;   // thread lead-in at the top

module rsq(s, r) offset(r=r) square(s - 2*r, center=true);

module outline() {
    rsq(body_sq, 1.5);
    intersection() {
        hull() for (s=[-1,1]) translate([s*screw_spacing/2, 0]) circle(d=ear_w);
        square([max_w, ear_w], center=true);
    }
}

module lens_holder() {
    r = (thread_d + thread_clear) / 2;
    difference() {
        linear_extrude(holder_h) outline();
        translate([0,0,-eps]) linear_extrude(cavity_h + eps) rsq(cavity_sq, 1);
        translate([0,0,cavity_h]) lens_thread(holder_h - cavity_h);
        translate([0,0,holder_h - chamfer - 0.1 + eps]) cylinder(r1=r - 0.1, r2=r + chamfer, h=chamfer + 0.1);
        for (s=[-1,1]) translate([s*screw_spacing/2, 0, -eps]) cylinder(d=screw_pilot, h=screw_depth, $fn=24);
    }
}

rotate([180,0,0]) translate([0,0,-holder_h]) lens_holder();   // print orientation
echo(str("Lens holder: ", holder_h, " mm tall, ", holder_h - cavity_h, " mm of thread, screws ", screw_spacing, " mm apart"));
