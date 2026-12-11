// S-mount slit sandwich with a slide-in slit carrier.
//   half_block    print TWICE. The two halves face each other and make a channel for the
//                 carrier. Each outer face has an M12x0.5 thread for an S-mount lens:
//                 objective on the front half, collimator on the back half.
//   carrier_base  the foil disk drops into its pocket
//   carrier_cap   clamps only the foil's rim; 2x M2 screws in the handle
// Export one part:  openscad -D 'part="half_block"' -o half_block.stl slit_sandwich.scad

include <common.scad>

part = "exploded";   // half_block | carrier_base | carrier_cap | assembly | exploded | section

/* ---- slit foil ---- */
foil_d       = 12.7;
foil_t       = 0.05;
slit_len     = 10;     // the slit runs along Y, across the slide direction
pocket_clear = 0.25;
pocket_depth = 0.30;
squeeze      = 0.03;
win_len      = 10.8;   // clear window at the foil, along the slit
win_w        = 2.5;    // clear window, across the slit

/* ---- carrier ---- */
base_t     = 2.0;
cap_t      = 1.2;
carrier_w  = 20;
handle_len = 14;
chan_clear = 0.15;
stop_wall  = 3;        // closed end of the channel (-X); the carrier is pushed against it
bore_d     = 10;

chan_depth    = (base_t + cap_t + chan_clear) / 2;
chan_w        = carrier_w + chan_clear;
carrier_in    = blk_w - stop_wall;
foil_x        = -blk_w/2 + stop_wall;
foil_from_end = -foil_x;   // foil centre is on the optical axis when pushed home

module flared_window(len, w, depth, angle=30) {
    grow = 2 * depth * tan(angle);
    hull() {
        translate([0,0,eps/2]) cube([w, len, eps], center=true);
        translate([0,0,depth]) cube([w+grow, len+grow, eps], center=true);
    }
}

// inner face at z=0, lens face at z=-blk_t
module half_block() {
    difference() {
        translate([-blk_w/2, -blk_w/2, -blk_t]) cube([blk_w, blk_w, blk_t]);
        translate([0,0,-blk_t]) lens_thread(thread_len);
        cylinder(d=bore_d, h=2*blk_t, center=true);
        translate([foil_x, -chan_w/2, -chan_depth]) cube([blk_w, chan_w, chan_depth+1]);
        for (sx=[-1,1], sy=[-1,1]) translate([sx*bolt_xy[0], sy*bolt_xy[1], 0]) {
            cylinder(d=m3_clear, h=3*blk_t, center=true, $fn=32);
            translate([0,0,-blk_t-eps]) nut_trap();
        }
        translate([blk_w/2-0.6, blk_w/2-4, -blk_t/2-0.4]) cube([1, 3, 0.8]);  // mark: open side
        // M3 pilots in the top and bottom faces for the support brace
        for (sy=[-1,1]) translate([0, sy*(blk_w/2 + eps), -blk_t/2]) rotate([sy*90,0,0])
            cylinder(d=m3_pilot, h=6, $fn=24);
    }
}

carrier_len = carrier_in + handle_len;
handle_w    = carrier_w + 6;
module carrier_outline(t) {
    translate([0, -carrier_w/2, 0]) cube([carrier_in + 1, carrier_w, t]);
    translate([carrier_in - 1, -handle_w/2, 0]) cube([handle_len + 1, handle_w, t]);
}
module handle_screws(d, h) {
    for (sy=[-1,1]) translate([carrier_in + handle_len/2 + 1, sy*(handle_w/2 - 3), -h/2])
        cylinder(d=d, h=h, $fn=32);
}

module carrier_base() {   // top face (foil plane side) at z=0
    difference() {
        translate([0,0,-base_t]) carrier_outline(base_t);
        translate([foil_from_end, 0, -pocket_depth]) cylinder(d=foil_d+pocket_clear, h=1);
        for (a=[0,180]) translate([foil_from_end,0,0]) rotate(a)
            translate([foil_d/2-1, -1, -pocket_depth-0.4]) cube([3, 2, 1]);
        translate([foil_from_end, 0, -pocket_depth]) mirror([0,0,1])
            flared_window(win_len, win_w, base_t);
        handle_screws(m2_pilot, 10);
        for (i=[0:3]) translate([carrier_in + 2 + i*2.4, -handle_w/2-1, -0.4]) cube([0.8, handle_w+2, 1]);
    }
}

ring_od = foil_d - 0.2;
ring_id = 11.4;
ring_h  = pocket_depth - foil_t + squeeze;
module carrier_cap() {
    difference() {
        union() {
            carrier_outline(cap_t);
            translate([foil_from_end, 0, -ring_h]) difference() {
                cylinder(d=ring_od, h=ring_h+eps);
                translate([0,0,-1]) cylinder(d=ring_id, h=ring_h+2);
            }
        }
        translate([foil_from_end, 0, -ring_h-eps]) flared_window(win_len, win_w+1, cap_t+ring_h+2*eps);
        handle_screws(m2_clear, 10);
    }
}

module foil() {
    color("silver") difference() {
        cylinder(d=foil_d, h=foil_t);
        translate([0,0,-1]) cube([0.05, slit_len, 3], center=true);
    }
}

// Whole sandwich, light along +z, front (objective) face at z=-blk_t, back face at z=+blk_t
module slit_sandwich(e=0) {
    color("dimgray") translate([0,0,-e*8]) half_block();
    color("slategray") translate([0,0,e*8]) rotate([180,0,0]) half_block();
    z0 = -(base_t + cap_t)/2 + base_t;
    translate([foil_x + e*45, 0, z0]) {
        color("gray") carrier_base();
        translate([foil_from_end, 0, -pocket_depth]) foil();
        translate([0,0,e*6]) color("darkgray") carrier_cap();
    }
}

if (part == "half_block")   translate([0,0,blk_t]) half_block();          // lens face down
if (part == "carrier_base") translate([0,0,base_t]) carrier_base();
if (part == "carrier_cap")  rotate([180,0,0]) translate([0,0,-cap_t]) carrier_cap();
if (part == "assembly")     slit_sandwich(0);
if (part == "exploded")     slit_sandwich(1);
if (part == "section")      difference() { slit_sandwich(0); translate([-100,0,-100]) cube(200); }
