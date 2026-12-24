// Transport chock for the scan motor. Locks the swinging arm that carries the enclosure
// (models/MotorMount-EnclosureMount.stl) to the motor's top cap (models/MotorMount-MotorTop.stl),
// so the head can't swing on the motor shaft while it is carried.
//
// The chock pushes up from below, into the space between the cap's front face and the step
// under the arm's far end. Trapped between those two flat faces it can't turn, so the arm can't
// either. Two spring clips hold it on the arm. It never touches the enclosure, so the
// enclosure's size doesn't matter. Pull the T handle straight down to take it out.
//
// Print it as exported (the profile flat on the bed), no supports: the layers then run along the
// clips, which keeps them springy. PETG is better than PLA here.
// Export:  openscad -o motor_chock.stl motor_chock.scad

$fn = 48;
eps = 0.01;

/* ---- measured on the two motor mount STLs ---- */
slot_len = 23.64;   // cap front face -> step under the arm, along the arm. MEASURE THIS on yours
arm_w    = 42;      // width of the arm
arm_t    = 12;      // thickness of the arm where the clips go over it
cap_face = 28;      // motor axis -> cap front face (only used to place the part)

/* ---- fit ---- */
slot_clear = 0.5;   // total, along the arm. Less = less play, harder to push in
arm_clear  = 0.3;   // each side of the arm
clip_t     = 2.4;   // clip thickness
clip_hook  = 1.1;   // how far each clip reaches over the arm
ear_relief = 5;     // clips start this far from the cap end, to pass the cap's bolt ears going in

/* ---- body, heights from the arm's underside ---- */
bridge_top = -10.5; // the clips are free above this, so they flex over their whole length
bridge_t   = 4;
core_w     = 36;    // block between the clips
handle_w   = 14;
handle_h   = 14;    // finger room above the T
tee_w      = 34;
tee_t      = 5;

len = slot_len - slot_clear;
in  = arm_w/2 + arm_clear;
out = in + clip_t;

module clip() {   // right-hand side
    translate([in, bridge_top - bridge_t]) square([clip_t, arm_t + 0.3 - bridge_top + bridge_t]);
    // hook: 45 degrees underneath so a firm pull releases it, sloped on top so it pushes on
    y0 = arm_t + 0.3;
    polygon([[in - eps + clip_t, y0 - 0.5], [in, y0 - 0.5], [in - clip_hook - arm_clear, y0 + clip_hook + arm_clear - 0.5],
             [in - clip_hook - arm_clear, y0 + 1.6], [in + 0.8, y0 + 4.6], [out, y0 + 4.6]]);
}

module profile() {
    bot = bridge_top - bridge_t;
    // block under the arm, corners rounded so it finds its way in
    hull() {
        translate([-core_w/2, bot]) square([core_w, 1]);
        for (s=[-1,1]) translate([s*(core_w/2 - 1.5), -0.2 - 1.5]) circle(r=1.5);
    }
    translate([-out, bot]) square([2*out, bridge_t]);
    clip();
    mirror([1, 0]) clip();
    // T handle
    translate([-handle_w/2, bot - handle_h - eps]) square([handle_w, handle_h + 2*eps]);
    hull() for (s=[-1,1]) translate([s*(tee_w - tee_t)/2, bot - handle_h - tee_t/2]) circle(d=tee_t);
}

module chock() {
    linear_extrude(len, convexity=6) difference() {
        // offsets round the inside corners, where the clips would crack first
        offset(r=-0.8) offset(delta=0.8) profile();
        // hole for a "REMOVE BEFORE SCAN" ribbon
        translate([0, bridge_top - bridge_t - handle_h/2 - 2]) circle(d=5);
    }
}
// z = 0 is the end against the arm's step, z = len the end against the cap
module chock_relieved() {
    difference() {
        chock();
        for (s=[-1,1]) translate([s*(core_w/2 + 10), 0, len - ear_relief + 10]) cube([20, 100, 20], center=true);
    }
}

chock_relieved();
echo(str("Chock length ", len, " mm, clips ", 2*out, " mm wide outside"));
