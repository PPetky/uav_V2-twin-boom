// UAV V2 wing - NACA 2412, linear taper, one-piece outer mould line
// Units: mm. X = aft, Y = span, Z = up. Conceptual geometry, not flight-validated.
// Target: b = 2.5 m, S = 0.72 m^2, AR = 8.68, chords 372/205 mm (rounded)

// MAIN PARAMETERS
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
        a = washout*f)
    [for (q = profile(c))
        let(dx = (q[0]-0.25)*c, dz = q[1]*c)
        [x_qc + dx*cos(a) - dz*sin(a), y, z0 + dx*sin(a) + dz*cos(a)]];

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

module wing() {
    wing_half();
    mirror([0,1,0]) wing_half();
}

wing();
