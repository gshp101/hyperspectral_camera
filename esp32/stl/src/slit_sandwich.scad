// S-mount slit sandwich with a slide-in slit carrier.
//   half_block    print TWICE. The two halves face each other and make a channel for the
//                 carrier. Each outer face has an M12x0.5 thread for an S-mount lens:
//                 objective on the front half, collimator on the back half.
//   carrier_base  the slit drops into its pocket (slit_type "foil", "disk" or "paper")
//   carrier_cap   clamps the slit; 2x M2 screws in the handle
// Export one part:  openscad -D 'part="half_block"' -o half_block.stl slit_sandwich.scad
//   disk carrier:   openscad -D 'part="carrier_base"' -D 'slit_type="disk"' -o ... slit_sandwich.scad

include <common.scad>

part = "exploded";   // half_block | carrier_base | carrier_cap | assembly | exploded | section

/* ---- which slit the carrier is for ----
   "foil": 12.7 mm unmounted foil disk, 50 um thick (pocket 0.3 mm, clamped by a thin ring)
   "disk": 25.4 mm mounted slit, 2.5 mm thick (pocket 2.4 mm, clamped flat by the cap)
   "paper": focusing target. A 19-20 mm disc of paper (print a pattern on it), back lit,
            seen through a round window as wide as the lens bore. Clamped like the foil.
   All carriers have the same outside, so any of them slides into the same block. */
slit_type = "foil";
foil  = slit_type == "foil";
paper = slit_type == "paper";
thin  = foil || paper;   // clamped by a ring on the cap

item_d       = foil ? 12.7 : paper ? 20 : 25.4;
item_t       = foil ? 0.05 : paper ? 0.1 : 2.5;
slit_len     = 10;     // the slit runs along Y, across the slide direction
pocket_clear = 0.3;
pocket_depth = foil ? 0.30 : paper ? 0.25 : 2.4;   // the disk stands 0.1 mm proud so the cap clamps it
foil_squeeze = 0.03;
win_len      = foil ? 10.8 : 11.5;  // clear window at the slit, along the slit
win_w        = foil ? 2.5 : 4;      // clear window, across the slit
win_d        = 11;                  // paper carrier: round window, same as the lens bore (bore_d)

/* ---- carrier (same outside for both) ---- */
base_t     = 3.6;
cap_t      = 1.2;
carrier_w  = 31;
handle_len = 14;
chan_clear = 0.15;
stop_wall  = 3;        // closed end of the channel (-X); the carrier is pushed against it
bore_d     = 11;       // clear bore behind the lens thread

chan_depth    = (base_t + cap_t + chan_clear) / 2;
chan_w        = carrier_w + chan_clear;
carrier_in    = blk_w - stop_wall;
foil_x        = -blk_w/2 + stop_wall;
foil_from_end = -foil_x;   // slit centre is on the optical axis when pushed home

module flared_window(len, w, depth, angle=30) {
    grow = 2 * depth * tan(angle);
    hull() {
        translate([0,0,eps/2]) cube([w, len, eps], center=true);
        translate([0,0,depth]) cube([w+grow, len+grow, eps], center=true);
    }
}

module round_window(d, depth, angle=30) {
    cylinder(d1=d, d2=d + 2*depth*tan(angle), h=depth);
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
// The wider handle must start outside the block, or its shoulder hits the block face before
// the carrier's end reaches the stop wall and the slit ends up off the bore (it used to
// start 1 mm inside, so the slit sat 1 mm off centre). handle_gap keeps the stop in charge.
handle_gap  = 0.6;
module carrier_outline(t) {
    translate([0, -carrier_w/2, 0]) cube([carrier_in + handle_gap + 1, carrier_w, t]);
    translate([carrier_in + handle_gap, -handle_w/2, 0]) cube([handle_len, handle_w, t]);
}
module handle_screws(d, h) {
    for (sy=[-1,1]) translate([carrier_in + handle_gap + handle_len/2, sy*(handle_w/2 - 3), -h/2])
        cylinder(d=d, h=h, $fn=32);
}

module carrier_base() {   // top face (slit side) at z=0
    difference() {
        translate([0,0,-base_t]) carrier_outline(base_t);
        translate([foil_from_end, 0, -pocket_depth]) cylinder(d=item_d+pocket_clear, h=pocket_depth+1);
        for (a=[0,180]) translate([foil_from_end,0,0]) rotate(a)
            translate([item_d/2-1, -1.5, -pocket_depth-0.4]) cube([3.5, 3, pocket_depth+1]);
        translate([foil_from_end, 0, -pocket_depth]) mirror([0,0,1])
            if (paper) round_window(win_d, base_t); else flared_window(win_len, win_w, base_t);
        handle_screws(m2_pilot, 20);
        for (i=[0:3]) translate([carrier_in + handle_gap + 1.5 + i*2.4, -handle_w/2-1, -0.4]) cube([0.8, handle_w+2, 1]);
        // label on the handle: F = foil carrier, D = disk carrier
        translate([carrier_in + handle_gap + handle_len - 4, 0, -0.5]) linear_extrude(1)
            text(foil ? "F" : paper ? "P" : "D", size=5, halign="center", valign="center");
    }
}

ring_od = item_d - 0.2;
ring_id = 11.4;
ring_h  = thin ? pocket_depth - item_t + foil_squeeze : 0;   // the disk carrier's cap is flat
module carrier_cap() {
    difference() {
        union() {
            carrier_outline(cap_t);
            if (ring_h > 0) translate([foil_from_end, 0, -ring_h]) difference() {
                cylinder(d=ring_od, h=ring_h+eps);
                translate([0,0,-1]) cylinder(d=ring_id, h=ring_h+2);
            }
        }
        translate([foil_from_end, 0, -ring_h-eps])
            if (paper) round_window(win_d, cap_t+ring_h+2*eps);
            else flared_window(win_len, win_w+1, cap_t+ring_h+2*eps);
        handle_screws(m2_clear, 10);
    }
}

module slit_item() {
    color("silver") difference() {
        cylinder(d=item_d, h=item_t);
        translate([0,0,-1]) cube([0.05, slit_len, item_t + 2], center=true);
    }
}

// Whole sandwich, light along +z, front (objective) face at z=-blk_t, back face at z=+blk_t
module slit_sandwich(e=0) {
    color("dimgray") translate([0,0,-e*8]) half_block();
    color("slategray") translate([0,0,e*8]) rotate([180,0,0]) half_block();
    z0 = -(base_t + cap_t)/2 + base_t;
    translate([foil_x + e*45, 0, z0]) {
        color("gray") carrier_base();
        translate([foil_from_end, 0, -pocket_depth]) slit_item();
        translate([0,0,e*6]) color("darkgray") carrier_cap();
    }
}

if (part == "half_block")   translate([0,0,blk_t]) half_block();          // lens face down
if (part == "carrier_base") translate([0,0,base_t]) carrier_base();
if (part == "carrier_cap")  rotate([180,0,0]) translate([0,0,-cap_t]) carrier_cap();
if (part == "assembly")     slit_sandwich(0);
if (part == "exploded")     slit_sandwich(1);
if (part == "section")      difference() { slit_sandwich(0); translate([-100,0,-100]) cube(200); }
