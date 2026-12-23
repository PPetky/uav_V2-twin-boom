// UAV V2 - twin-boom electric pusher, tricycle landing gear
// Units: mm. Conceptual layout only; not flight-validated.
// Open with OpenSCAD. F5 preview, F6 render, then Export STL.

$fn=48;

// WING PARAMETERS (NACA 2412)
span         = 2500;
root_chord   = 371.5;   // 371.5 + 204.5 gives exactly 0.72 m^2
tip_chord    = 204.5;
sweep_qc     = 3;       // quarter-chord sweep, deg
dihedral     = 0;       // deg (vertical shear, keeps projected span/area)
washout      = 0;       // deg of nose-down twist at tip (try 2)
te_thickness = 0.8;     // trailing-edge thickness; 0 = sharp

// AIRFOIL (NACA 4-digit: 2412)
m = 0.02;               // max camber
p = 0.40;               // max camber position
t = 0.12;               // thickness ratio

// PLACEMENT (same datum as the V2 airframe)
wing_x_le = 500;        // root leading edge
wing_z    = 205;        // root chord line

// RESOLUTION
n_chord = 60;           // points per surface
n_span  = 20;           // stations per half wing

// DERIVED
half   = span/2;
taper  = tip_chord/root_chord;
area   = span*(root_chord+tip_chord)/2;
ar     = span*span/area;
mac    = 2/3*root_chord*(1+taper+taper*taper)/(1+taper);
y_mac  = span/6*(1+2*taper)/(1+taper);
x_le_mac = wing_x_le + root_chord/4 + y_mac*tan(sweep_qc) - mac/4;

echo(area_m2 = area/1e6, aspect_ratio = ar, taper = taper);
echo(MAC = mac, y_MAC = y_mac, x_LE_MAC = x_le_mac);
echo(CG_25pct = x_le_mac + 0.25*mac, CG_30pct = x_le_mac + 0.30*mac);

// AIRFOIL FUNCTIONS (x from 0 to 1)
function yt(x) = 5*t*(0.2969*sqrt(x) - 0.1260*x - 0.3516*pow(x,2)
                      + 0.2843*pow(x,3) - 0.1036*pow(x,4));
function yc(x)  = x < p ? m/(p*p)*(2*p*x - x*x)
                        : m/pow(1-p,2)*((1-2*p) + 2*p*x - x*x);
function dyc(x) = x < p ? 2*m/(p*p)*(p-x) : 2*m/pow(1-p,2)*(p-x);
function xc(i)  = (1 - cos(180*i/n_chord))/2;   // cosine spacing

// s = +1 upper, -1 lower; c = local chord, used for TE thickness
function surf(x, s, c) =
    let(th = atan(dyc(x)), h = yt(x) + x*te_thickness/(2*c))
    [x - s*h*sin(th), yc(x) + s*h*cos(th)];

// closed loop: upper TE -> LE, then lower LE -> TE
function profile(c) = concat(
    [for (i = [n_chord:-1:0]) surf(xc(i),  1, c)],
    [for (i = [1 : (te_thickness > 0 ? n_chord : n_chord-1)])
        surf(xc(i), -1, c)]);

// 3D section at span station y, twisted about the quarter chord
function station(y) =
    let(f = y/half,
        c = root_chord + (tip_chord-root_chord)*f,
        x_qc = wing_x_le + root_chord/4 + y*tan(sweep_qc),
        z0 = wing_z + y*tan(dihedral),
        a = washout*f - wing_incidence)
    [for (q = profile(c))
        let(dx = (q[0]-0.25)*c, dz = q[1]*c)
        [x_qc + dx*cos(a) - dz*sin(a), y, z0 + dx*sin(a) + dz*cos(a)]];

// AIRFRAME PARAMETERS
pod_z=155;
pod_len=1150;
pod_max_w=160;
pod_max_h=180;
boom_spacing=760;
boom_d=24;
boom_x0=600;                // starts under the wing
mount_x0=600;               // boom-to-wing mount, front
mount_len=200;
mount_w=32;
boom_x1=1740;
boom_z=190;
tail_span=900;
tail_chord=155;
tail_x_le=1640;
tail_z=195;
fin_height=250;
fin_chord=230;
prop_radius=180;            // visual placeholder only
motor_x=1185;               // motor front face, behind the pod
motor_len=60;
motor_r=34;
prop_x=1262;
prop_z=200;                 // thrust line
nose_gear_x=250;
main_gear_x=690;            // leg root on the pod
main_wheel_x=710;           // ground contact
gear_lift=100;              // airframe raised for prop clearance
gear_track=620;

// INCIDENCE (deg, nose-up positive)
wing_incidence=2;
tail_incidence=0;

// CONTROL SURFACES (deflection in deg, for preview)
aileron_defl=0;             // + = right trailing edge down, left up
elevator_defl=0;            // + = trailing edge down
rudder_defl=0;              // + = trailing edge toward +Y
hinge_gap=1.5;
ail_y0=750;  ail_y1=1190;  ail_frac=0.25;
elev_half=330;  elev_frac=0.35;
rud_frac=0.35;  rud_h0=20;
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
    N = len(profile(root_chord));
    pts = [for (j = [0:n_span]) each station(half*j/n_span)];
    sides = [for (j = [0:n_span-1], i = [0:N-1])
        let(a = j*N+i, b = j*N+(i+1)%N, c = b+N, d = a+N)
        each [[a,b,c], [a,c,d]]];
    root_cap = [[for (i = [N-1:-1:0]) i]];
    tip_cap  = [[for (i = [0:N-1]) n_span*N+i]];
    polyhedron(points = pts, faces = concat(sides, root_cap, tip_cap),
               convexity = 6);
}

function hinge_x(y) = let(c = root_chord+(tip_chord-root_chord)*y/half)
    wing_x_le + root_chord/4 + y*tan(sweep_qc) + (0.75-ail_frac)*c;
function hinge_z(y) = let(c = root_chord+(tip_chord-root_chord)*y/half)
    wing_z - (hinge_x(y)-(wing_x_le+root_chord/4+y*tan(sweep_qc)))*sin(-wing_incidence);
module aileron_region(g) {
    translate([0,0,wing_z-100]) linear_extrude(height=200)
      polygon([[hinge_x(ail_y0)+g,ail_y0+g],[hinge_x(ail_y1)+g,ail_y1-g],
               [1200,ail_y1-g],[1200,ail_y0+g]]);
}
module wing_side(d) {
    difference() { wing_half(); aileron_region(0); }
    p0=[hinge_x(ail_y0),ail_y0,hinge_z(ail_y0)];
    p1=[hinge_x(ail_y1),ail_y1,hinge_z(ail_y1)];
    translate(p0) rotate(a=d,v=p1-p0) translate(-p0)
      intersection() { wing_half(); aileron_region(hinge_gap); }
}
module wing() {
    wing_side(aileron_defl);
    mirror([0,1,0]) wing_side(-aileron_defl);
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
module boom_mounts() {
    // Fairing from each boom up to the wing chord line
    for (s=[-1,1]) hull() {
      link_capsule([mount_x0,s*boom_spacing/2,boom_z],
                   [mount_x0+mount_len,s*boom_spacing/2,boom_z],boom_d/2);
      translate([mount_x0,s*boom_spacing/2-mount_w/2,boom_z])
        cube([mount_len,mount_w,wing_z-boom_z]);
    }
}
module tail_planform() {
    for (m=[0,1]) mirror([0,m,0])
      polygon([[0,0],[tail_chord,0],
               [tail_chord*0.78,tail_span/2],
               [tail_chord*0.12,tail_span/2]]);
}
module elevator_region(g) {
    x=tail_chord*(1-elev_frac);
    translate([x+g,-elev_half+g]) square([tail_chord,2*(elev_half-g)]);
}
module tailplane() {
    hx=tail_chord*(1-elev_frac);
    translate([tail_x_le,0,tail_z+6]) rotate([0,-tail_incidence,0]) {
      linear_extrude(height=12,center=true)
        difference() { tail_planform(); elevator_region(0); }
      translate([hx,0,0]) rotate([0,elevator_defl,0]) translate([-hx,0,0])
        linear_extrude(height=12,center=true)
          intersection() { tail_planform(); elevator_region(hinge_gap); }
    }
}
module fin_profile() {
    polygon([[0,0],[fin_chord,0],
             [fin_chord*0.55,fin_height],
             [fin_chord*0.12,fin_height]]);
}
// Rudder hinge line in fin coordinates (x aft, y up)
function rud_x(h) = let(le=fin_chord*0.12*h/fin_height,
                        te=fin_chord*(1-0.45*h/fin_height))
    te - rud_frac*(te-le);
module rudder_region(g) {
    polygon([[rud_x(rud_h0)+g,rud_h0+g],[rud_x(fin_height)+g,fin_height+1],
             [fin_chord+1,fin_height+1],[fin_chord+1,rud_h0+g]]);
}
module fins() {
    for (s=[-1,1])
      translate([tail_x_le+25,s*(boom_spacing/2-8),tail_z+8]) {
        rotate([90,0,0]) linear_extrude(height=8,center=true)
          difference() { fin_profile(); rudder_region(0); }
        p0=[rud_x(rud_h0),0,rud_h0];
        p1=[rud_x(fin_height),0,fin_height];
        translate(p0) rotate(a=rudder_defl,v=p1-p0) translate(-p0)
          rotate([90,0,0]) linear_extrude(height=8,center=true)
            intersection() { fin_profile(); rudder_region(hinge_gap); }
      }
}
module landing_gear() {
    // Ground is Z=0
    link_capsule([nose_gear_x,0,gear_lift+pod_z-55],
                 [nose_gear_x-15,0,wheel_r+8],gear_strut_r);
    translate([nose_gear_x-15,0,wheel_r])
      rotate([90,0,0]) cylinder(h=wheel_w,r=wheel_r,center=true);
    for (s=[-1,1]) {
      link_capsule([main_gear_x,s*40,gear_lift+pod_z-55],
                   [main_wheel_x,s*gear_track/2,wheel_r],gear_strut_r);
      translate([main_wheel_x,s*gear_track/2,wheel_r])
        rotate([90,0,0]) cylinder(h=wheel_w,r=wheel_r,center=true);
    }
}
module pusher_motor_and_prop() {
    // Fairing from the rear of the pod to the motor face
    hull() {
      ellipsoid(1100,0,pod_z,50,40,45);
      translate([motor_x-1,0,prop_z])
        rotate([0,90,0]) cylinder(h=2,r=motor_r);
    }
    translate([motor_x,0,prop_z])
      rotate([0,90,0]) cylinder(h=motor_len,r=motor_r);
    // Shaft
    translate([motor_x+motor_len-1,0,prop_z])
      rotate([0,90,0]) cylinder(h=prop_x-motor_x-motor_len+1,r=9);
    // Simplified two-blade propeller placeholder
    translate([prop_x,0,prop_z])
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
    translate([0,0,gear_lift]) {
      fuselage();
      wing();
      root_fairing();
      booms();
      boom_mounts();
      tailplane();
      fins();
      pusher_motor_and_prop();
    }
    landing_gear();
}
clear=gear_lift+prop_z-prop_radius;
echo(prop_clearance_mm = clear,
     rotation_deg = atan(clear/(prop_x-main_wheel_x)),
     tipback_deg = atan((main_wheel_x-640)/(gear_lift+175)));
aircraft();
