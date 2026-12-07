// =====================================================================
//  Generic utilities (no airframe parameters used)
// =====================================================================

// math
function lerp(a, b, t) = a + (b - a)*t;
function clamp01(t)    = min(1, max(0, t));
function sumv(v)       = len(v) == 0 ? 0 : v * [for (i = v) 1];
function unit(v)      = v/norm(v);
// inverse of a rigid 4x4 transform (rotation + translation)
function minv(M) = let(R = [[M[0][0], M[1][0], M[2][0]], [M[0][1], M[1][1], M[2][1]], [M[0][2], M[1][2], M[2][2]]],
                       t = -(R*[M[0][3], M[1][3], M[2][3]]))
  [[R[0][0], R[0][1], R[0][2], t[0]], [R[1][0], R[1][1], R[1][2], t[1]], [R[2][0], R[2][1], R[2][2], t[2]], [0, 0, 0, 1]];

// Cubic Hermite on t in [0, 1]: p0 -> p1 with end slopes m0, m1 (per unit t)
function herm(p0, p1, m1, t, m0 = 0) = p0*(2*t*t*t - 3*t*t + 1) + p1*(3*t*t - 2*t*t*t) + m0*(t*t*t - 2*t*t + t) + m1*(t*t*t - t*t);

// C1 cubic through the points tab = [[u, v], ...] (u ascending): Hermite segments with Catmull-Rom slopes
// (one-sided at the ends), constant outside [u_first, u_last]; d for an empty table
function spline(tab, u, d = 0) = let(n = len(tab))
  n == 0 ? d : n == 1 || u <= tab[0][0] ? tab[0][1] : u >= tab[n - 1][0] ? tab[n - 1][1] :
  let(i = max([for (k = [0:n - 2]) if (tab[k][0] <= u) k]),
      m = function(k) let(a = max(0, k - 1), b = min(n - 1, k + 1)) (tab[b][1] - tab[a][1])/(tab[b][0] - tab[a][0]),
      h = tab[i + 1][0] - tab[i][0])
  herm(tab[i][1], tab[i + 1][1], m(i + 1)*h, (u - tab[i][0])/h, m(i)*h);

// Bisection for the sign change of fn on [lo, hi]; up = true: fn > 0 at hi (rising edge)
function bisect(fn, lo, hi, up, it = 14) =     // up: fn > 0 at hi (search the rising edge)
  it == 0 ? (up ? hi : lo) :
  let(m = (lo + hi)/2) (fn(m) > 0) == up ? bisect(fn, lo, m, up, it - 1) : bisect(fn, m, hi, up, it - 1);

// directions (upper half circle) for exact Minkowski erosion of y(x) profiles
ERODE_A = [for (a = [0:10:180]) [cos(a), sin(a)]];

module loft(rings) {
  nr = len(rings); n = len(rings[0]);
  pts = [for (r = rings) each r];
  faces = concat(
    [[for (i = [0:n-1]) i]],
    [[for (i = [n-1:-1:0]) (nr - 1)*n + i]],
    [for (r = [0:nr-2], i = [0:n-1]) let(j = (i + 1) % n)
       [(r + 1)*n + j, r*n + j, r*n + i, (r + 1)*n + i]]);
  polyhedron(pts, faces, convexity = 10);
}

function perim(r)   = let(n = len(r)) sumv([for (i = [0:n-1]) norm(r[(i + 1) % n] - r[i])]);
function area2d(r)  = let(n = len(r)) abs(sumv([for (i = [0:n-1])
                        r[i][0]*r[(i+1)%n][1] - r[(i+1)%n][0]*r[i][1]]))/2;
function bbox(pts)  = [[min([for (p = pts) p[0]]), min([for (p = pts) p[1]]), min([for (p = pts) p[2]])],
                       [max([for (p = pts) p[0]]), max([for (p = pts) p[1]]), max([for (p = pts) p[2]])]];

module cyl_between(p0, p1, d) {
  v = p1 - p0; L = norm(v);
  translate(p0) rotate([0, acos(v[2]/L), atan2(v[1], v[0])]) cylinder(h = L, d = d);
}

// Polyhedron between two height functions ftop(x, y) >= fbot(x, y) over a grid
module height_slab(x0, x1, y0, y1, nx, ny, ftop, fbot) {
  n = (nx + 1)*(ny + 1);
  function id(i, j, t) = t*n + j*(nx + 1) + i;
  pts = [for (t = [0, 1], j = [0:ny], i = [0:nx]) let(x = lerp(x0, x1, i/nx), y = lerp(y0, y1, j/ny))
           [x, y, t == 0 ? fbot(x, y) : ftop(x, y)]];
  faces = concat(
    [for (j = [0:ny-1], i = [0:nx-1]) [id(i, j, 0), id(i+1, j, 0), id(i+1, j+1, 0), id(i, j+1, 0)]],
    [for (j = [0:ny-1], i = [0:nx-1]) [id(i, j, 1), id(i, j+1, 1), id(i+1, j+1, 1), id(i+1, j, 1)]],
    [for (i = [0:nx-1]) [id(i, 0, 0), id(i, 0, 1), id(i+1, 0, 1), id(i+1, 0, 0)]],
    [for (i = [0:nx-1]) [id(i, ny, 0), id(i+1, ny, 0), id(i+1, ny, 1), id(i, ny, 1)]],
    [for (j = [0:ny-1]) [id(0, j, 0), id(0, j+1, 0), id(0, j+1, 1), id(0, j, 1)]],
    [for (j = [0:ny-1]) [id(nx, j, 0), id(nx, j, 1), id(nx, j+1, 1), id(nx, j+1, 0)]]);
  polyhedron(pts, faces, convexity = 6);
}

// ---------------------------------------------------------------------
//  Idioms
// ---------------------------------------------------------------------
// the children and their mirror image across the aircraft's centre plane (Y -> -Y): parts modelled on the right side
module both_sides() for (m = [0, 1]) mirror([0, m, 0]) children();
// report verdict: "OK" when the check c holds, else the failure text (the report parsers look for these words)
function ok(c, bad = "DOES NOT FIT") = c ? "OK" : bad;
