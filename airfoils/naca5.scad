// NACA 5-digit airfoils (standard and reflexed mean lines), generated
//
//   naca5("24112") -> rows [x %, upper y %, lower y %] (the slice format of the other
//   airfoils in this directory), thickness applied normal to the mean line, closed TE.
//
//   Digits L P Q TT: design lift coefficient 0.15 L, position of the maximum camber
//   0.05 P (as a fraction of the chord), Q = 0 normal / 1 reflexed mean line, TT thickness %.
//   Mean line constants (m, k1, k2/k1) for L = 2 (cl_i = 0.3) from Abbott & von Doenhoff
//   (normal) and Jacobs/Pinkerton (reflexed); other L scale the camber by L/2.

function naca5(code, n = 60) =
  let(d   = [for (i = [0:4]) ord(code[i]) - 48],
      L   = d[0], P = d[1], Q = d[2], t = (10*d[3] + d[4])/100,
      tab = Q == 0 ? [[0.0580, 361.400, 0], [0.1260, 51.640, 0], [0.2025, 15.957, 0], [0.2900, 6.643, 0], [0.3910, 3.230, 0]]
                   : [[0.0580, 361.400, 0], [0.1300, 51.990, 0.000764], [0.2170, 15.793, 0.00677],
                      [0.3180, 6.520, 0.0303], [0.4410, 3.191, 0.1355]],
      T   = tab[max(0, min(4, P - 1))], m = T[0], k1 = T[1], kk = T[2], sc = L/2*k1/6,
      yc  = function(x) sc*(Q == 0 ? (x < m ? x*x*x - 3*m*x*x + m*m*(3 - m)*x : m*m*m*(1 - x))
                                   : (x < m ? pow(x - m, 3) - kk*pow(1 - m, 3)*x - m*m*m*x + m*m*m
                                            : kk*pow(x - m, 3) - kk*pow(1 - m, 3)*x - m*m*m*x + m*m*m)),
      dyc = function(x) sc*(Q == 0 ? (x < m ? 3*x*x - 6*m*x + m*m*(3 - m) : -m*m*m)
                                   : (x < m ? 3*pow(x - m, 2) - kk*pow(1 - m, 3) - m*m*m
                                            : 3*kk*pow(x - m, 2) - kk*pow(1 - m, 3) - m*m*m)),
      yt  = function(x) 5*t*(0.2969*sqrt(x) - 0.1260*x - 0.3516*x*x + 0.2843*x*x*x - 0.1036*x*x*x*x),
      xs  = [for (i = [0:n]) (1 - cos(180*i/n))/2],
      up0 = [for (x = xs) let(th = atan(dyc(x))) [100*(x - yt(x)*sin(th)), 100*(yc(x) + yt(x)*cos(th))]],
      lo  = [for (x = xs) let(th = atan(dyc(x))) [100*(x + yt(x)*sin(th)), 100*(yc(x) - yt(x)*cos(th))]],
      // the upper surface runs slightly ahead of x = 0 at the nose: keep it monotonic for lookup()
      up  = [for (i = [0:n]) if (i == 0 || up0[i][0] > max([for (j = [0:i - 1]) up0[j][0]])) up0[i]])
  [for (x = xs) [100*x, max(lookup(100*x, up), lookup(100*x, lo)), lookup(100*x, lo)]];
