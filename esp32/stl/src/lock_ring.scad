// Lock ring for the S-mount (M12x0.5) lenses in the slit block. Screw the lens to focus,
// then run the ring down the lens barrel and tighten it against the block face.
// Same printed thread as the block (thread_d, thread_p, thread_clear in common.scad).
//
// The collimator lens sits in the telescope half's 16 mm lens-barrel recess (6 mm deep),
// so the ring stays under 16 mm across and 5 mm tall to fit inside it.
// Notches across the top rim take a small flat screwdriver or tweezers tips.
// Export:  openscad -o lens_lock_ring.stl lock_ring.scad   (print notches up, 2 off)

include <common.scad>

ring_h     = 5;
ring_od    = 15.4;   // 16 mm recess in the telescope half, minus 0.6 mm clearance
notch_n    = 4;
notch_w    = 1.6;
notch_d    = 1.5;
chamfer    = 0.4;    // lead-in on the thread at both ends

module lock_ring() {
    difference() {
        // outside, edges broken so it doesn't catch in the recess
        hull() {
            translate([0,0,chamfer]) cylinder(d=ring_od, h=ring_h - 2*chamfer);
            cylinder(d=ring_od - 2*chamfer, h=ring_h);
        }
        lens_thread(ring_h);
        // thread lead-ins
        r = (thread_d + thread_clear) / 2;
        translate([0,0,-eps]) cylinder(r1=r + chamfer, r2=r - 0.1, h=chamfer + 0.1);
        translate([0,0,ring_h - chamfer - 0.1 + eps]) cylinder(r1=r - 0.1, r2=r + chamfer, h=chamfer + 0.1);
        // spanner notches across the top rim
        for (i=[0:notch_n-1]) rotate(i*360/notch_n)
            translate([0, -notch_w/2, ring_h - notch_d]) cube([ring_od, notch_w, notch_d + 1]);
    }
}

lock_ring();
echo(str("Lock ring: ", ring_od, " mm OD, ", ring_h, " mm tall, wall ",
         (ring_od - thread_d - thread_clear)/2, " mm at the thread crest"));
