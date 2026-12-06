// Aero Utility-8: parametric, non-weaponized large-UAV concept geometry.
// Presentation/space-claim model only. No structural, aerodynamic, propulsion,
// stability, flutter, manufacturing or flight validation has been performed.
$fn = 36;

wingspan = 8.0;
root_chord = 0.90;
tip_chord = 0.62;
fuselage_length = 4.20;
fuselage_diameter = 0.42;
wing_z = 0.28;
tail_span = 2.40;
boom_spacing = 2.40;
boom_diameter = 0.12;

module ellipsoid_station(x, y, z, sx, sy, sz) {
    translate([x, y, z]) scale([sx, sy, sz]) sphere(r=0.5);
}

module fuselage() {
    hull() {
        ellipsoid_station(-fuselage_length/2, 0, 0, 0.45, 0.12, 0.12);
        ellipsoid_station(-1.35, 0, 0, 0.95, 0.30, 0.30);
        ellipsoid_station(0.20, 0, 0, 1.30, fuselage_diameter, fuselage_diameter*0.82);
        ellipsoid_station(1.45, 0, 0, 0.90, 0.24, 0.24);
        ellipsoid_station(fuselage_length/2, 0, 0, 0.30, 0.09, 0.09);
    }
}

module half_wing(side=1) {
    // Planform only: uniform-thickness concept mesh, not an airfoil definition.
    points = [
        [-0.30, 0], [0.60, 0], [0.53, wingspan/2],
        [-0.02, wingspan/2]
    ];
    translate([0, 0, wing_z])
        linear_extrude(height=0.11, center=true)
            polygon(points=[for (p = points) [p[0], p[1]*side]]);
}

module wing() {
    half_wing(1);
    half_wing(-1);
}

module boom(y) {
    hull() {
        translate([0.35, y, 0.03]) rotate([0, 90, 0]) cylinder(h=1.75, d=boom_diameter);
        translate([2.05, y, 0.03]) sphere(d=boom_diameter);
    }
}

module tailplane() {
    translate([1.98, 0, 0.08])
        linear_extrude(height=0.09, center=true)
            polygon(points=[[-0.20, -tail_span/2], [0.28, -tail_span/2],
                            [0.18, tail_span/2], [-0.20, tail_span/2]]);
}

module vertical_fin(y) {
    translate([1.92, y, 0.12])
        rotate([90, 0, 0])
            linear_extrude(height=0.09, center=true)
                polygon(points=[[-0.25, 0], [0.28, 0], [0.08, 0.82], [-0.12, 0.70]]);
}

module payload_pod() {
    // Generic removable survey/cargo payload fairing; no weapon interface.
    hull() {
        translate([-0.15, 0, -0.38]) scale([0.20, 0.18, 0.15]) sphere(r=1);
        translate([0.55, 0, -0.38]) scale([0.62, 0.21, 0.17]) sphere(r=1);
        translate([0.98, 0, -0.38]) scale([0.18, 0.15, 0.13]) sphere(r=1);
    }
}

module landing_skids() {
    for (y = [-0.22, 0.22]) {
        translate([0.20, y, -0.48]) cylinder(h=0.42, d=0.035);
        translate([0.20, y, -0.48]) rotate([0, 90, 0]) cylinder(h=0.48, d=0.035, center=true);
    }
}

// Entire assembly is a conceptual outer-envelope illustration.
color("#d7dce2") fuselage();
color("#aeb9c4") wing();
color("#8c9ba8") {
    boom(boom_spacing/2);
    boom(-boom_spacing/2);
    tailplane();
    vertical_fin(boom_spacing/2);
    vertical_fin(-boom_spacing/2);
}
color("#c5cbd1") payload_pod();
color("#747f89") landing_skids();
