// Shared dimensions and helpers for the slit sandwich, grating holder and enclosure.
// Change a value here and re-export every part that uses it.

$fn = 96;
eps = 0.01;

/* One set of blocks takes both sizes of slit and grating, so they swap without changing
   anything else:
   - slit: 12.7 mm unmounted foil, or a 25.4 mm x 2.5 mm mounted slit disk. Each has its own
     slide-in carrier with the same outside shape.
   - grating: 25 x 25 x 3 mm directly, or a 12.7 x 12.7 x 3 mm (Thorlabs GT13-03) in an
     adapter frame with the same outside size as the 25 mm grating. */

/* ---- S-mount lens thread (M12 x 0.5) ---- */
tapped       = false;  // true: plain 11.5 mm bore, cut the thread with an M12x0.5 tap
thread_d     = 12;
thread_p     = 0.5;
thread_clear = 0.5;    // diametral clearance on a printed thread (0.25 was too tight)
thread_len   = 8;

/* ---- slit sandwich block ---- */
blk_w     = 44;              // square footprint
blk_t     = 12.5;            // each half
bolt_xy   = [18, 18.5];      // 4x M3 through bolts
m3_clear  = 3.3;
m3_pilot  = 2.6;             // M3 self-tapping into plastic (or 4.0 for heat-set inserts)
m2_pilot  = 1.7;
m2_clear  = 2.4;
nut_af    = 5.6;
nut_depth = 3.6;   // hex pocket for the M3x30 heads/nuts in the slit block lens face

/* ---- grating ---- */
grating_sq    = 25;    // pocket size; the 12.7 mm grating goes in an adapter frame
grating_t     = 3.0;   // both gratings and the adapter
small_grating = 12.7;
grating_clear = 0.6;   // total, so the grating drops in and lifts out (0.2 was a press fit)
grating_tilt  = 10;    // deg, in the dispersion plane
lines_per_mm  = 300;   // Thorlabs GT13-03: 300 l/mm, 17.5 deg blaze, 12.7 x 12.7 x 3 mm
centre_nm     = 550;   // camera axis follows this wavelength (first order)
order_side    = 1;     // 1 or -1: which first order the camera looks at

// deviation of the centre wavelength from the incoming axis
dev = order_side * (asin(centre_nm * 1e-6 * lines_per_mm + sin(grating_tilt)) - grating_tilt);

/* ---- grating holder geometry shared with the enclosure ---- */
gh_w      = 60;            // square footprint of both grating holder halves
tel_len   = 18;             // grating centre -> slit block face, along the telescope axis
cam_clear = 30;             // clear depth in front of the OV9281 board. The 16 mm lens in the 14 mm holder reaches 27.9 mm
cam_hole  = 26;             // square opening the camera's lens holder sits in; board flush
bump_h    = 0.3;            // crush bumps under the grating's corners
squeeze   = 0.15;
pocket_d  = grating_t + bump_h - squeeze;
tel_ang   = dev;                  // telescope axis, from the camera axis
gn_ang    = grating_tilt + dev;   // grating normal, from the camera axis
// grating centre above the wall: the pocket's lowest corner stays 1.5 mm above cam_clear
zg = cam_clear + (grating_sq/2) * sin(abs(gn_ang)) + pocket_d + 1.5;

/* ---- helpers ---- */
module thread_cutter(len) {   // external thread solid, used to cut the internal thread
    r_maj = (thread_d + thread_clear) / 2;
    r_min = (thread_d - 1.0825*thread_p + thread_clear) / 2;
    r_in  = r_min - 0.2;
    wr = 0.42; wc = 0.06;
    n = 48;
    N = ceil((len + 2) / thread_p) * n;
    pts = [ for (i=[0:N]) let(a=i*360/n, z=-1 + i*thread_p/n) each [
        [r_in*cos(a),  r_in*sin(a),  z - wr/2],
        [r_maj*cos(a), r_maj*sin(a), z - wc/2],
        [r_maj*cos(a), r_maj*sin(a), z + wc/2],
        [r_in*cos(a),  r_in*sin(a),  z + wr/2] ] ];
    faces = concat(
        [ for (i=[0:N-1], k=[0:3]) let(a=4*i, b=4*(i+1)) [a+k, b+k, b+(k+1)%4, a+(k+1)%4] ],
        [[0,1,2,3]], [[4*N+3, 4*N+2, 4*N+1, 4*N]] );
    intersection() {
        union() {
            polyhedron(pts, faces, convexity=10);
            translate([0,0,-1]) cylinder(r=r_min, h=len+2);
        }
        translate([0,0,-eps]) cylinder(r=r_maj+1, h=len+2*eps);
    }
}

module lens_thread(len) {
    if (tapped) translate([0,0,-eps]) cylinder(d=11.5, h=len+2*eps);
    else thread_cutter(len);
}

module nut_trap() { cylinder(d=nut_af/cos(30), h=nut_depth, $fn=6); }
