// Grating holder in two halves. The grating is clamped between them.
//   camera_half     bolts to the outside of the enclosure's front wall (4x M3 from inside).
//                   The OV9281 board hangs on M2 standoffs from its back face, inside the box,
//                   and its M12 lens looks out through the camera half to the grating.
//   telescope_half  screws over the camera half (4x M3) and carries the slit sandwich,
//                   tilted by the diffraction angle so the camera sees the centre wavelength.
//
// Frame: origin at the centre of the camera half's back face (on the wall), +z = camera
// axis pointing out of the box. Light travels -z into the camera.
// Export one part:  openscad -D 'part="camera_half"' -o camera_half.stl grating_holder.scad

include <common.scad>

part = "exploded";   // camera_half | telescope_half | assembly | exploded | section

gh_w      = 50;    // square footprint of both halves at the split
zg        = 16;    // grating centre above the wall
tel_len   = 18;    // grating centre -> slit sandwich face, along the telescope axis
flange_t  = 5;     // telescope half flange thickness
bump_h    = 0.3;   // crush bumps under the grating's corners
squeeze   = 0.15;
pocket_d  = grating_t + bump_h - squeeze;

/* ---- OV9281 board: M2 holes on the corners of a 28.5 mm square (Joe's board) ----
   Assumes the lens is centred in the square. */
cam_hole_sq     = 28.5;
cam_holes       = [ for (sx=[-1,1], sy=[-1,1]) [sx*cam_hole_sq/2, sy*cam_hole_sq/2] ];  // relative to lens axis
cam_standoff    = 8;    // M2 standoff length: camera half back face -> board front
holder_sq       = 16;   // relief for the board's M12 lens holder
holder_depth    = 4;    // how far the relief goes into the camera half
lens_bore       = 14.5; // camera lens barrel
lens_bore_top   = 8;
wall_screws     = [[21.5,0], [-21.5,0], [0,21.5], [0,-21.5]];   // M3 from inside the box, outside the wall opening
half_screws     = [[21,21], [-21,21], [21,-21], [-21,-21]];  // telescope -> camera half

tel_ang = dev;                  // telescope axis, from the camera axis
gn_ang  = grating_tilt + dev;   // grating normal, from the camera axis

module grating_frame() { translate([0,0,zg]) rotate([0, gn_ang, 0]) children(); }
module telescope_frame() { translate([0,0,zg]) rotate([0, tel_ang, 0]) children(); }

module below_split() { grating_frame() translate([-100,-100,-200]) cube([200,200,200]); }
module above_split() { grating_frame() translate([-100,-100,0]) cube([200,200,200]); }

module camera_half() {
    difference() {
        intersection() {
            translate([-gh_w/2, -gh_w/2, 0]) cube([gh_w, gh_w, zg + 20]);
            below_split();
        }
        // grating pocket + crush bumps left standing
        grating_frame() difference() {
            translate([-(grating_sq+grating_clear)/2, -(grating_sq+grating_clear)/2, -pocket_d])
                cube([grating_sq+grating_clear, grating_sq+grating_clear, pocket_d + 5]);
            for (sx=[-1,1], sy=[-1,1]) translate([sx*5.4, sy*5.4, -pocket_d-eps])
                cylinder(d=1.2, h=bump_h+eps, $fn=16);
        }
        // light path to the camera
        translate([0,0,-eps]) cylinder(d=11, h=zg+10);
        translate([0,0,-eps]) cylinder(d=lens_bore, h=lens_bore_top);
        translate([-holder_sq/2, -holder_sq/2, -eps]) cube([holder_sq, holder_sq, holder_depth]);
        // camera board standoff screws (M2) from the back face
        for (h=cam_holes) translate([h[0], h[1], -eps]) cylinder(d=m2_pilot, h=7, $fn=24);
        // wall screws (M3, from inside the box)
        for (s=wall_screws) translate([s[0], s[1], -eps]) cylinder(d=m3_pilot, h=6, $fn=24);
        // telescope half screws (M3, from the outside)
        for (s=half_screws) grating_frame() translate([s[0], s[1], -7]) cylinder(d=m3_pilot, h=8, $fn=24);
        // slit-direction mark on the top edge
        translate([-0.4, gh_w/2-0.6, 2]) cube([0.8, 1, 4]);
    }
}

module telescope_half() {
    difference() {
        intersection() {
            union() {
                grating_frame() translate([-gh_w/2, -gh_w/2, -1]) cube([gh_w, gh_w, flange_t + 1]);
                telescope_frame() translate([-blk_w/2, -blk_w/2, -10]) cube([blk_w, blk_w, tel_len + 10]);
            }
            above_split();
        }
        telescope_frame() {
            translate([0,0,-20]) cylinder(d=11, h=tel_len + 30);
            translate([0,0,tel_len-6]) cylinder(d=16, h=7);            // collimator lens barrel
            for (sx=[-1,1], sy=[-1,1]) translate([sx*bolt_xy[0], sy*bolt_xy[1], tel_len-10])
                cylinder(d=m3_pilot, h=11, $fn=24);                     // slit sandwich bolts
        }
        grating_frame() {
            // relief so only the grating's border touches the clamp face
            translate([0,0,-eps]) cylinder(d=11.5, h=2);
            for (s=half_screws) translate([s[0], s[1], -1]) {
                cylinder(d=m3_clear, h=20, $fn=24);
                translate([0,0,flange_t-1.5+1]) cylinder(d=6.2, h=30, $fn=32);
            }
        }
    }
}

module grating() {
    grating_frame() translate([0,0,-pocket_d + bump_h + grating_t/2])
        color("lightblue", 0.8) cube([grating_sq, grating_sq, grating_t], center=true);
}

module grating_holder(e=0) {
    color("dimgray") camera_half();
    translate([0,0,e*10]) grating();
    translate([0,0,e*22]) color("slategray") telescope_half();
}

if (part == "camera_half")    camera_half();
if (part == "telescope_half") rotate([0, -gn_ang, 0]) translate([0,0,-zg]) telescope_half();
if (part == "assembly")       grating_holder(0);
if (part == "exploded")       grating_holder(1);
if (part == "section")        difference() { grating_holder(0); translate([-100,0,-100]) cube(200); }

echo(str("Camera sees ", centre_nm, " nm; telescope arm is turned ", tel_ang, " deg; grating normal ", gn_ang, " deg"));
