// UAV V2 - twin-boom electric pusher, tricycle landing gear
// Units: mm. Conceptual layout only; not flight-validated.
// Open with OpenSCAD. F5 preview, F6 render, then Export STL.

$fn=48;

// MAIN PARAMETERS
span=2500;
wing_area=720000;
taper=0.55;
root_chord=371.6;
tip_chord=root_chord*taper;
wing_thick=44;
wing_z=205;                 // wing lower reference height above ground
wing_x_le=500;              // root leading edge measured from nose
sweep_qc=3;                 // degrees
pod_z=155;
pod_len=1150;
pod_max_w=160;
pod_max_h=180;
boom_spacing=760;
boom_d=24;
boom_x0=820;
boom_x1=1740;
boom_z=190;
tail_span=900;
tail_chord=155;
tail_x_le=1640;
tail_z=195;
fin_height=250;
fin_chord=230;
prop_radius=180;            // visual placeholder only
prop_x=1780;
prop_z=190;
nose_gear_x=250;
main_gear_x=690;
gear_track=520;
wheel_r=42;
wheel_w=22;
gear_strut_r=7;

module ellipsoid(x,y,z,rx,ry,rz) {
    translate([x,y,z]) scale([rx,ry,rz]) sphere(r=1);
}
module link_capsule(p1,p2,r) {
    hull() {
        translate(p1) sphere(r=r);
        translate(p2) sphere(r=r);
    }
}
module wing_half() {
    y1=span/2;
    x_tip_le=wing_x_le+(root_chord-tip_chord)*0.25+y1*tan(sweep_qc);
    pts=[
      [wing_x_le,0,wing_z],[wing_x_le+root_chord,0,wing_z],
      [x_tip_le+tip_chord,y1,wing_z],[x_tip_le,y1,wing_z],
      [wing_x_le,0,wing_z+wing_thick*0.18],
      [wing_x_le+root_chord,0,wing_z+wing_thick*0.18],
      [x_tip_le+tip_chord,y1,wing_z+wing_thick*0.12],
      [x_tip_le,y1,wing_z+wing_thick*0.12]
    ];
    polyhedron(points=pts,faces=[
      [0,1,2,3],[4,7,6,5],[0,4,5,1],
      [1,5,6,2],[2,6,7,3],[3,7,4,0]
    ]);
}
module wing() {
    wing_half();
    mirror([0,1,0]) wing_half();
}
module fuselage() {
    hull() {
      ellipsoid(70,0,pod_z,75,48,48);
      ellipsoid(300,0,pod_z,135,80,90);
      ellipsoid(650,0,pod_z,125,75,85);
      ellipsoid(1030,0,pod_z,65,48,55);
      ellipsoid(1160,0,pod_z,35,32,35);
    }
}
module booms() {
    for (s=[-1,1])
      link_capsule([boom_x0,s*boom_spacing/2,boom_z],
                   [boom_x1,s*boom_spacing/2,boom_z],boom_d/2);
}
module tailplane_half() {
    translate([tail_x_le,0,tail_z])
      linear_extrude(height=12)
        polygon([[0,0],[tail_chord,0],
                 [tail_chord*0.78,tail_span/2],
                 [tail_chord*0.12,tail_span/2]]);
}
module tailplane() {
    tailplane_half();
    mirror([0,1,0]) tailplane_half();
}
module fins() {
    for (s=[-1,1])
      translate([tail_x_le+25,s*(boom_spacing/2-8),tail_z+8])
        rotate([90,0,0])
          linear_extrude(height=8,center=true)
            polygon([[0,0],[fin_chord,0],
                     [fin_chord*0.55,fin_height],
                     [fin_chord*0.12,fin_height]]);
}
module landing_gear() {
    link_capsule([nose_gear_x,0,pod_z-55],
                 [nose_gear_x-15,0,wheel_r+8],gear_strut_r);
    translate([nose_gear_x-15,0,wheel_r])
      rotate([90,0,0]) cylinder(h=wheel_w,r=wheel_r,center=true);
    for (s=[-1,1]) {
      link_capsule([main_gear_x,s*110,pod_z-55],
                   [main_gear_x-25,s*gear_track/2,wheel_r+8],gear_strut_r);
      translate([main_gear_x-25,s*gear_track/2,wheel_r])
        rotate([90,0,0]) cylinder(h=wheel_w,r=wheel_r,center=true);
    }
}
module pusher_motor_and_prop() {
    translate([prop_x-95,0,prop_z])
      rotate([0,90,0]) cylinder(h=105,r=34,center=true);
    translate([prop_x+5,0,prop_z])
      rotate([0,90,0]) cylinder(h=18,r=18,center=true);
    // Simplified two-blade propeller placeholder
    translate([prop_x+16,0,prop_z])
      cube([8,prop_radius*2,10],center=true);
}
module root_fairing() {
    hull() {
      translate([wing_x_le+120,0,wing_z-18])
        scale([1,0.8,0.45]) sphere(r=100);
      translate([wing_x_le+260,0,wing_z-10])
        scale([1,0.65,0.35]) sphere(r=80);
    }
}
module aircraft() {
    fuselage();
    wing();
    root_fairing();
    booms();
    tailplane();
    fins();
    landing_gear();
    pusher_motor_and_prop();
}
aircraft();
