/* Calibration maths for the Calibrate Camera web tool.
   Copyright (c) 2026 Tico Hannan. BSD-3-Clause.
   The linear solver, the orthocenter and the projection are ported line for line from calibrateCamera.m
   and findOrthocenter.m ("Calibrate Camera with one Photo", v1.2.0, Copyright (c) 2024 Aaron T. Becker's
   Robot Swarm Lab, BSD; see sample/LICENSE-original.txt).
   Pixel coordinates follow MATLAB: pixel centres at 1..W (x, columns) and 1..H (y, rows).
   Camera frame (as in the original): x down the image, y to the left, z forward. */
var CC = (function () {
  'use strict';
  function zeros(m, n) { var a = []; for (var i = 0; i < m; i++) { a.push(new Array(n).fill(0)); } return a; }
  function transpose(A) { return A[0].map(function (_, j) { return A.map(function (r) { return r[j]; }); }); }
  function matmul(A, B) {
    var m = A.length, n = B[0].length, p = B.length, C = zeros(m, n);
    for (var i = 0; i < m; i++) for (var j = 0; j < n; j++) { var s = 0; for (var k = 0; k < p; k++) s += A[i][k] * B[k][j]; C[i][j] = s; }
    return C;
  }
  function matvec(A, v) { return A.map(function (r) { return r[0] * v[0] + r[1] * v[1] + r[2] * v[2]; }); }
  function cross(a, b) { return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]; }

  /* One-sided Jacobi SVD. Returns singular values S and V (columns); U on request. */
  function svd(Ain) {
    var n = Ain[0].length, A = Ain.map(function (r) { return r.slice(); });
    while (A.length < n) A.push(new Array(n).fill(0));           // pad so the null space is found when m < n
    var m = A.length, V = zeros(n, n), i, j, k;
    for (i = 0; i < n; i++) V[i][i] = 1;
    for (var sweep = 0; sweep < 100; sweep++) {
      var off = 0;
      for (i = 0; i < n - 1; i++) for (j = i + 1; j < n; j++) {
        var a = 0, b = 0, c = 0;
        for (k = 0; k < m; k++) { a += A[k][i] * A[k][i]; b += A[k][j] * A[k][j]; c += A[k][i] * A[k][j]; }
        if (c === 0) continue;
        off = Math.max(off, Math.abs(c) / Math.sqrt(a * b + 1e-300));
        var zeta = (b - a) / (2 * c);
        var t = (zeta >= 0 ? 1 : -1) / (Math.abs(zeta) + Math.sqrt(1 + zeta * zeta));
        var cs = 1 / Math.sqrt(1 + t * t), sn = cs * t;
        for (k = 0; k < m; k++) { var p = A[k][i], q = A[k][j]; A[k][i] = cs * p - sn * q; A[k][j] = sn * p + cs * q; }
        for (k = 0; k < n; k++) { var p2 = V[k][i], q2 = V[k][j]; V[k][i] = cs * p2 - sn * q2; V[k][j] = sn * p2 + cs * q2; }
      }
      if (off < 1e-15) break;
    }
    var S = [], U = zeros(m, n);
    for (j = 0; j < n; j++) {
      var s = 0; for (k = 0; k < m; k++) s += A[k][j] * A[k][j];
      s = Math.sqrt(s); S.push(s);
      for (k = 0; k < m; k++) U[k][j] = s > 0 ? A[k][j] / s : 0;
    }
    return { U: U, S: S, V: V };
  }

  /* orthogonalize(Rest): U*V' from the SVD */
  function orthogonalize(R) { var d = svd(R); return matmul(d.U.slice(0, 3), transpose(d.V)); }

  /* LineIntersectionPoint(a1,a2,b1,b2) */
  function lineIntersection(a1, a2, b1, b2) {
    var dax = a1[0] - a2[0], day = a1[1] - a2[1], dbx = b1[0] - b2[0], dby = b1[1] - b2[1];
    var denom = dax * dby - day * dbx;
    if (denom === 0) return [NaN, NaN];
    var da = a1[0] * a2[1] - a1[1] * a2[0], db = b1[0] * b2[1] - b1[1] * b2[0];
    return [(da * dbx - db * dax) / denom, (da * dby - db * day) / denom];
  }

  /* orthocenterTri(t1,t2,t3): also returns the two altitude segments the original plots */
  function orthocenter(t1, t2, t3) {
    var s23 = [t2[1] - t3[1], t3[0] - t2[0]], s13 = [t1[1] - t3[1], t3[0] - t1[0]];
    var e1 = [t1[0] + s23[0], t1[1] + s23[1]], e2 = [t2[0] + s13[0], t2[1] + s13[1]];
    return { orthoc: lineIntersection(t1, e1, t2, e2), alt: [[t1, e1], [t2, e2]] };
  }

  /* Solve C*y = d for two unknowns (MATLAB C\d), by modified Gram-Schmidt QR */
  function lstsq2(c1, c2, d) {
    var n = c1.length, i, r11 = 0, r12 = 0, r22 = 0, q1 = [], q2 = [], y1 = 0, y2 = 0;
    for (i = 0; i < n; i++) r11 += c1[i] * c1[i];
    r11 = Math.sqrt(r11);
    for (i = 0; i < n; i++) { q1.push(c1[i] / r11); r12 += q1[i] * c2[i]; }
    for (i = 0; i < n; i++) { q2.push(c2[i] - r12 * q1[i]); r22 += q2[i] * q2[i]; }
    r22 = Math.sqrt(r22);
    for (i = 0; i < n; i++) { q2[i] /= r22; y1 += q1[i] * d[i]; y2 += q2[i] * d[i]; }
    var b = y2 / r22;
    return [(y1 - r12 * b) / r11, b];
  }

  /* calibrateCamera.m, section "Solve for the missing parameters".
     rc: [[x(col), y(row)]...], xyz: [[X,Y,Z]...], orthoc: [x(col), y(row)] */
  function calibrate(rc, xyz, orthoc) {
    var n = Math.min(rc.length, xyz.length), i;
    var or = orthoc[1], oc = orthoc[0];
    var rP = [], cP = [], A = [];
    for (i = 0; i < n; i++) {
      var r = -rc[i][1] + or, c = rc[i][0] - oc, x = xyz[i][0], y = xyz[i][1], z = xyz[i][2];
      rP.push(r); cP.push(c);
      A.push([r * x, r * y, r * z, r, -c * x, -c * y, -c * z, -c]);
    }
    var d = svd(A), jmin = 0;
    for (i = 1; i < 8; i++) if (d.S[i] < d.S[jmin]) jmin = i;
    var xbar = d.V.map(function (row) { return row[jmin]; });
    var kAbs = Math.sqrt(xbar[0] * xbar[0] + xbar[1] * xbar[1] + xbar[2] * xbar[2]);
    var alpha = Math.sqrt(xbar[4] * xbar[4] + xbar[5] * xbar[5] + xbar[6] * xbar[6]) / kAbs;
    var sum = 0;
    for (i = 0; i < n; i++) sum += rP[i] / (xbar[4] * xyz[i][0] + xbar[5] * xyz[i][1] + xbar[6] * xyz[i][2] + xbar[7]);
    var k = sum > 0 ? -kAbs : kAbs;
    var r1 = [xbar[4] / (alpha * k), xbar[5] / (alpha * k), xbar[6] / (alpha * k)];
    var r2 = [xbar[0] / k, xbar[1] / k, xbar[2] / k];
    var R = orthogonalize([r1, r2, cross(r1, r2)]);
    var Ty = xbar[3] / k, Tx = xbar[7] / (alpha * k);
    var c2 = [], dd = [];
    for (i = 0; i < n; i++) {
      var p = xyz[i];
      c2.push(R[0][0] * p[0] + R[0][1] * p[1] + R[0][2] * p[2] + Tx);
      dd.push(-rP[i] * (R[2][0] * p[0] + R[2][1] * p[1] + R[2][2] * p[2]));
    }
    var yb = lstsq2(rP, c2, dd), Tz = yb[0], fxe = yb[1], fye = fxe / alpha;
    var Rt = transpose(R), T = matvec(Rt, [Tx, Ty, Tz]).map(function (v) { return -v; });
    return { R_est: R, T_est: T, Tc: [Tx, Ty, Tz], fxe: fxe, fye: fye, alpha: alpha, k: k, oc: oc, or: or, n: n };
  }

  /* World point -> pixel [x(col), y(row)].
     swapFix=false reproduces calibrateCamera.m exactly:  col = oc - fxe*Yc/Zc, row = or + fye*Xc/Zc.
     swapFix=true pairs each focal length with the axis it was solved for: col uses fye, row uses fxe. */
  function project(P, w, swapFix) {
    var d = [w[0] - P.T_est[0], w[1] - P.T_est[1], w[2] - P.T_est[2]], c = matvec(P.R_est, d);
    var fc = swapFix ? P.fye : P.fxe, fr = swapFix ? P.fxe : P.fye;
    return [P.oc - fc * c[1] / c[2], P.or + fr * c[0] / c[2]];
  }

  /* Reprojection error of every point: per-axis RMSE, vector RMSE, variance of distance */
  function errors(P, rc, xyz, swapFix) {
    var n = Math.min(rc.length, xyz.length), sr = 0, sc = 0, sd = 0, dist = [];
    for (var i = 0; i < n; i++) {
      var q = project(P, xyz[i], swapFix), dc = q[0] - rc[i][0], dr = q[1] - rc[i][1], dd = Math.sqrt(dc * dc + dr * dr);
      sr += dr * dr; sc += dc * dc; sd += dd; dist.push(dd);
    }
    var mean = sd / n, v = 0;
    dist.forEach(function (x) { v += (x - mean) * (x - mean); });
    return { rmseR: Math.sqrt(sr / n), rmseC: Math.sqrt(sc / n), rmseD: Math.sqrt((sr + sc) / n),
             varD: n > 1 ? v / (n - 1) : 0, meanD: mean, n: n };
  }

  function evenSizes(lo, hi, count) {
    var out = [];
    count = Math.max(2, Math.min(count, hi - lo + 1));
    for (var i = 0; i < count; i++) { var v = Math.round(lo + i * (hi - lo) / (count - 1)); if (out.indexOf(v) < 0) out.push(v); }
    return out;
  }
  function rng(seed) { var s = seed >>> 0; return function () { s += 0x6D2B79F5; var t = s; t = Math.imul(t ^ t >>> 15, t | 1); t ^= t + Math.imul(t ^ t >>> 7, t | 61); return ((t ^ t >>> 14) >>> 0) / 4294967296; }; }
  function median(a) { var b = a.filter(isFinite).sort(function (x, y) { return x - y; }); if (!b.length) return NaN; var h = b.length >> 1; return b.length % 2 ? b[h] : (b[h - 1] + b[h]) / 2; }

  /* Calibrate on subsets of the points, score each calibration on all points.
     mode 'first': the first n points in table order. mode 'random': median over `trials` random subsets. */
  function sensitivity(rc, xyz, orthoc, sizes, opt) {
    opt = opt || {};
    var N = Math.min(rc.length, xyz.length), rand = rng(opt.seed || 1), rows = [];
    sizes.forEach(function (n) {
      var runs = [], T = (opt.mode === 'random' && n < N) ? (opt.trials || 20) : 1;
      for (var t = 0; t < T; t++) {
        var idx = []; for (var i = 0; i < N; i++) idx.push(i);
        if (opt.mode === 'random' && n < N) { for (i = N - 1; i > 0; i--) { var j = Math.floor(rand() * (i + 1)), tmp = idx[i]; idx[i] = idx[j]; idx[j] = tmp; } }
        idx = idx.slice(0, n);
        var P = calibrate(idx.map(function (q) { return rc[q]; }), idx.map(function (q) { return xyz[q]; }), orthoc);
        runs.push(errors(P, rc, xyz, opt.swapFix));
      }
      var row = { n: n, trials: T };
      ['rmseR', 'rmseC', 'rmseD', 'varD'].forEach(function (key) { row[key] = median(runs.map(function (e) { return e[key]; })); });
      rows.push(row);
    });
    return rows;
  }

  /* ======================= extensions (not in the MATLAB original) ======================= */
  function eye3() { return [[1, 0, 0], [0, 1, 0], [0, 0, 1]]; }
  function det3(M) { return M[0][0] * (M[1][1] * M[2][2] - M[1][2] * M[2][1]) - M[0][1] * (M[1][0] * M[2][2] - M[1][2] * M[2][0]) + M[0][2] * (M[1][0] * M[2][1] - M[1][1] * M[2][0]); }
  function inv3(M) {
    var d = det3(M), a = M;
    return [[(a[1][1] * a[2][2] - a[1][2] * a[2][1]) / d, (a[0][2] * a[2][1] - a[0][1] * a[2][2]) / d, (a[0][1] * a[1][2] - a[0][2] * a[1][1]) / d],
            [(a[1][2] * a[2][0] - a[1][0] * a[2][2]) / d, (a[0][0] * a[2][2] - a[0][2] * a[2][0]) / d, (a[0][2] * a[1][0] - a[0][0] * a[1][2]) / d],
            [(a[1][0] * a[2][1] - a[1][1] * a[2][0]) / d, (a[0][1] * a[2][0] - a[0][0] * a[2][1]) / d, (a[0][0] * a[1][1] - a[0][1] * a[1][0]) / d]];
  }
  function sub(a, b) { return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]; }
  function dot(a, b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
  function norm(a) { return Math.sqrt(dot(a, a)); }
  function unit(a) { var n = norm(a); return [a[0] / n, a[1] / n, a[2] / n]; }

  /* rotation vector (axis * angle, radians) <-> rotation matrix */
  function rodrigues(w) {
    var th = norm(w), K;
    if (th < 1e-12) return [[1, -w[2], w[1]], [w[2], 1, -w[0]], [-w[1], w[0], 1]];
    var k = [w[0] / th, w[1] / th, w[2] / th], s = Math.sin(th), c = 1 - Math.cos(th);
    K = [[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]];
    var K2 = matmul(K, K), R = eye3();
    for (var i = 0; i < 3; i++) for (var j = 0; j < 3; j++) R[i][j] += s * K[i][j] + c * K2[i][j];
    return R;
  }
  function rotvec(R) {
    var c = Math.max(-1, Math.min(1, (R[0][0] + R[1][1] + R[2][2] - 1) / 2)), th = Math.acos(c);
    var v = [R[2][1] - R[1][2], R[0][2] - R[2][0], R[1][0] - R[0][1]];
    if (th < 1e-9) return [v[0] / 2, v[1] / 2, v[2] / 2];
    if (Math.PI - th < 1e-6) {                                   // near half a turn: axis from the diagonal
      var a = [Math.sqrt(Math.max(0, (R[0][0] + 1) / 2)), Math.sqrt(Math.max(0, (R[1][1] + 1) / 2)), Math.sqrt(Math.max(0, (R[2][2] + 1) / 2))];
      var m = a[0] >= a[1] && a[0] >= a[2] ? 0 : (a[1] >= a[2] ? 1 : 2);
      for (var i = 0; i < 3; i++) if (i !== m && (R[m][i] + R[i][m]) < 0) a[i] = -a[i];
      if (dot(a, v) < 0) a = [-a[0], -a[1], -a[2]];
      return [a[0] * th, a[1] * th, a[2] * th];
    }
    var f = th / (2 * Math.sin(th));
    return [v[0] * f, v[1] * f, v[2] * f];
  }

  /* Camera model M = { R, C, fr, fc, or, oc, k1, k2 }.
     R: world -> camera rotation (rows: image-down, image-left, forward). C: camera position in the world.
     fr, fc: focal length in pixels along rows and along columns. k1, k2: radial distortion, OpenCV's definition.
       cam = R (w - C);  x = cam_x / cam_z;  y = cam_y / cam_z;  s = 1 + k1 r^2 + k2 r^4,  r^2 = x^2 + y^2
       row = or + fr x s;   column = oc - fc y s                                                         */
  function modelFromLinear(P) {
    /* the solver pairs fxe with rows and fye with columns (see the design document, "focal lengths") */
    return { R: P.R_est, C: P.T_est.slice(), fr: P.fxe, fc: P.fye, or: P.or, oc: P.oc, k1: 0, k2: 0 };
  }
  function projectM(M, w) {
    var c = matvec(M.R, sub(w, M.C)), x = c[0] / c[2], y = c[1] / c[2], r2 = x * x + y * y, s = 1 + M.k1 * r2 + M.k2 * r2 * r2;
    return [M.oc - M.fc * y * s, M.or + M.fr * x * s];
  }
  function residuals(M, rc, xyz) {
    var out = [];
    for (var i = 0; i < Math.min(rc.length, xyz.length); i++) { var q = projectM(M, xyz[i]), dc = q[0] - rc[i][0], dr = q[1] - rc[i][1]; out.push({ dc: dc, dr: dr, d: Math.sqrt(dc * dc + dr * dr), p: q }); }
    return out;
  }
  function errorsM(M, rc, xyz) {
    var res = residuals(M, rc, xyz), n = res.length, sr = 0, sc = 0, sd = 0, v = 0;
    res.forEach(function (e) { sr += e.dr * e.dr; sc += e.dc * e.dc; sd += e.d; });
    var mean = sd / n; res.forEach(function (e) { v += (e.d - mean) * (e.d - mean); });
    return { rmseR: Math.sqrt(sr / n), rmseC: Math.sqrt(sc / n), rmseD: Math.sqrt((sr + sc) / n), varD: n > 1 ? v / (n - 1) : 0, meanD: mean, n: n, res: res };
  }
  /* pixel -> viewing ray in the world (unit vector), distortion removed */
  function pixelRay(M, px) {
    var xd = (px[1] - M.or) / M.fr, yd = -(px[0] - M.oc) / M.fc, x = xd, y = yd;
    for (var i = 0; i < 20; i++) { var r2 = x * x + y * y, s = 1 + M.k1 * r2 + M.k2 * r2 * r2; x = xd / s; y = yd / s; }
    return unit(matvec(transpose(M.R), [x, y, 1]));
  }
  /* pixel -> world point on the horizontal plane z = h */
  function pixelToPlaneZ(M, px, h) {
    var d = pixelRay(M, px), t = (h - M.C[2]) / d[2];
    if (!(t > 0)) return [NaN, NaN, h];
    return [M.C[0] + t * d[0], M.C[1] + t * d[1], h];
  }

  /* Solve A x = b (Gaussian elimination, partial pivoting). Returns null if singular. */
  function solve(Ain, bin) {
    var n = bin.length, A = Ain.map(function (r) { return r.slice(); }), b = bin.slice(), i, j, k;
    for (i = 0; i < n; i++) {
      var p = i; for (j = i + 1; j < n; j++) if (Math.abs(A[j][i]) > Math.abs(A[p][i])) p = j;
      if (Math.abs(A[p][i]) < 1e-300) return null;
      var t = A[i]; A[i] = A[p]; A[p] = t; var tb = b[i]; b[i] = b[p]; b[p] = tb;
      for (j = i + 1; j < n; j++) { var f = A[j][i] / A[i][i]; if (!f) continue; for (k = i; k < n; k++) A[j][k] -= f * A[i][k]; b[j] -= f * b[i]; }
    }
    var x = new Array(n);
    for (i = n - 1; i >= 0; i--) { var s = b[i]; for (k = i + 1; k < n; k++) s -= A[i][k] * x[k]; x[i] = s / A[i][i]; }
    return x;
  }

  /* Non-linear refinement (Levenberg-Marquardt) of the reprojection error, starting from model M0.
     opt: { square: fr = fc, pp: principal point free, k1: bool, k2: bool } */
  function refine(M0, rc, xyz, opt) {
    opt = opt || {};
    var n = Math.min(rc.length, xyz.length), names = ['w1', 'w2', 'w3', 'C1', 'C2', 'C3', 'fr'];
    if (!opt.square) names.push('fc');
    if (opt.pp) { names.push('or'); names.push('oc'); }
    if (opt.k1) names.push('k1');
    if (opt.k2) names.push('k2');
    if (2 * n < names.length + 2) throw new Error('Too few points: ' + n + ' points cannot fix ' + names.length + ' unknowns.');
    var Rb = M0.R, x = names.map(function (nm) { return nm[0] === 'w' ? 0 : nm[0] === 'C' ? M0.C[+nm[1] - 1] : M0[nm] || 0; });
    if (opt.square) x[6] = (M0.fr + M0.fc) / 2;
    function build(v, R0) {
      var M = { R: matmul(rodrigues([v[0], v[1], v[2]]), R0), C: [v[3], v[4], v[5]], fr: v[6], fc: v[6], or: M0.or, oc: M0.oc, k1: 0, k2: 0 };
      for (var i = 7; i < names.length; i++) M[names[i]] = v[i];
      return M;
    }
    function resid(v, R0) { var M = build(v, R0), r = []; for (var i = 0; i < n; i++) { var q = projectM(M, xyz[i]); r.push(q[0] - rc[i][0]); r.push(q[1] - rc[i][1]); } return r; }
    function cost(r) { var s = 0; for (var i = 0; i < r.length; i++) s += r[i] * r[i]; return s; }
    var r = resid(x, Rb), c = cost(r), c0 = c, lam = 1e-3, m = names.length, it, ok = true, i, j, k;
    for (it = 0; it < 200; it++) {
      var J = [];
      for (j = 0; j < m; j++) {
        var h = 1e-6 * Math.max(1e-2, Math.abs(x[j])), xp = x.slice(), xm = x.slice(); xp[j] += h; xm[j] -= h;
        var rp = resid(xp, Rb), rm = resid(xm, Rb); J.push(rp.map(function (v, q) { return (v - rm[q]) / (2 * h); }));
      }
      var A = zeros(m, m), g = new Array(m).fill(0);
      for (i = 0; i < m; i++) { for (j = i; j < m; j++) { var s = 0; for (k = 0; k < r.length; k++) s += J[i][k] * J[j][k]; A[i][j] = s; A[j][i] = s; } for (k = 0; k < r.length; k++) g[i] += J[i][k] * r[k]; }
      var accepted = false;
      for (var tries = 0; tries < 30 && !accepted; tries++) {
        var Al = A.map(function (row, q) { var rr = row.slice(); rr[q] += lam * (row[q] + 1e-12); return rr; });
        var dx = solve(Al, g.map(function (v) { return -v; }));
        if (dx) {
          var xn = x.map(function (v, q) { return v + dx[q]; }), rn = resid(xn, Rb), cn = cost(rn);
          if (isFinite(cn) && cn < c) {
            Rb = matmul(rodrigues([xn[0], xn[1], xn[2]]), Rb); xn[0] = xn[1] = xn[2] = 0;
            var rel = (c - cn) / Math.max(c, 1e-300); x = xn; r = rn; c = cn; lam = Math.max(lam * 0.3, 1e-12); accepted = true;
            if (rel < 1e-12) { it = 1e9; }
          }
        }
        if (!accepted) lam *= 4;
      }
      if (!accepted) break;
    }
    var M = build(x, Rb); M.R = orthogonalize(M.R);
    if (!(M.fr > 0) || !(M.fc > 0) || !isFinite(c)) ok = false;
    return { M: M, rmse0: Math.sqrt(c0 / n), rmse: Math.sqrt(c / n), unknowns: names.length, ok: ok, opt: { square: !!opt.square, pp: !!opt.pp, k1: !!opt.k1, k2: !!opt.k2 } };
  }

  /* ---------- planes and homographies ---------- */
  /* Least-squares plane through points: centroid P0, in-plane unit axes e1, e2, normal n = e1 x e2,
     rms distance of the points from the plane, and the largest in-plane extent. */
  function planeFit(pts) {
    var n = pts.length, c = [0, 0, 0], i;
    pts.forEach(function (p) { c[0] += p[0] / n; c[1] += p[1] / n; c[2] += p[2] / n; });
    var d = svd(pts.map(function (p) { return sub(p, c); })), order = [0, 1, 2].sort(function (a, b) { return d.S[b] - d.S[a]; });
    var jm = order[2], nv = [d.V[0][jm], d.V[1][jm], d.V[2][jm]], e1, e2, P0 = c;
    if (Math.abs(nv[2]) > 1 - 1e-9) { nv = [0, 0, 1]; e1 = [1, 0, 0]; e2 = [0, 1, 0]; P0 = [0, 0, c[2]]; }   // horizontal: keep world x, y
    else {
      var seed = Math.abs(nv[0]) < 0.9 ? [1, 0, 0] : [0, 1, 0], k = dot(seed, nv);
      e1 = unit([seed[0] - k * nv[0], seed[1] - k * nv[1], seed[2] - k * nv[2]]); e2 = cross(nv, e1);
      if (e2[2] < -1e-12) { nv = [-nv[0], -nv[1], -nv[2]]; e2 = [-e2[0], -e2[1], -e2[2]]; }                    // second axis points up
    }
    var s = Math.sqrt(n);
    return { P0: P0, e1: e1, e2: e2, n: nv, rms: d.S[order[2]] / s, extent: d.S[order[0]] / s, second: d.S[order[1]] / s };
  }
  function planeUV(pl, p) { var q = sub(p, pl.P0); return [dot(q, pl.e1), dot(q, pl.e2)]; }
  function planeXYZ(pl, uv) { return [pl.P0[0] + uv[0] * pl.e1[0] + uv[1] * pl.e2[0], pl.P0[1] + uv[0] * pl.e1[1] + uv[1] * pl.e2[1], pl.P0[2] + uv[0] * pl.e1[2] + uv[1] * pl.e2[2]]; }
  function normalise2(pts) {
    var n = pts.length, cx = 0, cy = 0, s = 0;
    pts.forEach(function (p) { cx += p[0] / n; cy += p[1] / n; });
    pts.forEach(function (p) { s += Math.hypot(p[0] - cx, p[1] - cy) / n; });
    s = s > 0 ? Math.SQRT2 / s : 1;
    return { T: [[s, 0, -s * cx], [0, s, -s * cy], [0, 0, 1]], pts: pts.map(function (p) { return [(p[0] - cx) * s, (p[1] - cy) * s]; }) };
  }
  /* Homography H with dst ~ H src (normalised direct linear transform), at least 4 points */
  function homography(src, dst) {
    if (src.length < 4) throw new Error('A homography needs at least 4 points.');
    var a = normalise2(src), b = normalise2(dst), A = [], i;
    for (i = 0; i < src.length; i++) {
      var x = a.pts[i][0], y = a.pts[i][1], u = b.pts[i][0], v = b.pts[i][1];
      A.push([-x, -y, -1, 0, 0, 0, u * x, u * y, u]); A.push([0, 0, 0, -x, -y, -1, v * x, v * y, v]);
    }
    var d = svd(A), jm = 0; for (i = 1; i < 9; i++) if (d.S[i] < d.S[jm]) jm = i;
    var h = d.V.map(function (r) { return r[jm]; }), Hn = [[h[0], h[1], h[2]], [h[3], h[4], h[5]], [h[6], h[7], h[8]]];
    var H = matmul(inv3(b.T), matmul(Hn, a.T)), s = H[2][2];
    if (Math.abs(s) > 1e-12) H = H.map(function (r) { return r.map(function (v) { return v / s; }); });
    return H;
  }
  function applyH(H, p) { var w = H[2][0] * p[0] + H[2][1] * p[1] + H[2][2]; return [(H[0][0] * p[0] + H[0][1] * p[1] + H[0][2]) / w, (H[1][0] * p[0] + H[1][1] * p[1] + H[1][2]) / w]; }

  /* Map between a plane in the world and the photo from clicked points on that plane.
     Returns the plane, H (plane u,v -> pixel), its inverse and the fit error in pixels. */
  function planeMap(rc, xyz) {
    var pl = planeFit(xyz);
    if (pl.second < 1e-9 * Math.max(1, pl.extent) || !(pl.second > 0)) throw new Error('These points lie on one line. A plane map needs 4 points that are not in a line.');
    var uv = xyz.map(function (p) { return planeUV(pl, p); }), H = homography(uv, rc), s = 0;
    uv.forEach(function (q, i) { var p = applyH(H, q); s += Math.pow(p[0] - rc[i][0], 2) + Math.pow(p[1] - rc[i][1], 2); });
    return { plane: pl, H: H, Hinv: inv3(H), rmse: Math.sqrt(s / uv.length), n: uv.length };
  }
  function mapPixelToWorld(pm, px) { return planeXYZ(pm.plane, applyH(pm.Hinv, px)); }

  /* Camera from ONE flat target: square pixels and a known principal point are assumed.
     Returns a result shaped like calibrate() so the same figures can be drawn. */
  function planarCalibrate(rc, xyz, orthoc) {
    var n = Math.min(rc.length, xyz.length); rc = rc.slice(0, n); xyz = xyz.slice(0, n);
    var pm = planeMap(rc, xyz), oc = orthoc[0], orr = orthoc[1];
    var Hc = matmul([[1, 0, -oc], [0, 1, -orr], [0, 0, 1]], pm.H), h1 = [Hc[0][0], Hc[1][0], Hc[2][0]], h2 = [Hc[0][1], Hc[1][1], Hc[2][1]], h3 = [Hc[0][2], Hc[1][2], Hc[2][2]];
    /* r1 . r2 = 0 and |r1| = |r2| give two equations u / f^2 + v = 0 */
    var u1 = h1[0] * h2[0] + h1[1] * h2[1], v1 = h1[2] * h2[2], u2 = h1[0] * h1[0] + h1[1] * h1[1] - h2[0] * h2[0] - h2[1] * h2[1], v2 = h1[2] * h1[2] - h2[2] * h2[2];
    var sc = Math.max(Math.abs(h1[2]), Math.abs(h2[2])) * Math.max(norm(h1), norm(h2));
    if (Math.abs(v1) + Math.abs(v2) < 1e-7 * sc) throw new Error('The flat target is seen almost straight on, so the focal length cannot be found from it. Tilt the camera 20 degrees or more, or add points off the plane.');
    var f2 = -(u1 * v1 + u2 * v2) / (v1 * v1 + v2 * v2);
    if (!(f2 > 0)) throw new Error('The flat target does not give a valid focal length. Check the click order, the principal point and that the photo is not mirrored.');
    var f = Math.sqrt(f2), a1 = [h1[0] / f, h1[1] / f, h1[2]], a2 = [h2[0] / f, h2[1] / f, h2[2]], a3 = [h3[0] / f, h3[1] / f, h3[2]];
    var lam = 2 / (norm(a1) + norm(a2)); if (a3[2] < 0) lam = -lam;
    var r1 = a1.map(function (v) { return v * lam; }), r2 = a2.map(function (v) { return v * lam; }), t = a3.map(function (v) { return v * lam; }), r3 = cross(r1, r2);
    var Rp = orthogonalize([[r1[0], r2[0], r3[0]], [r1[1], r2[1], r3[1]], [r1[2], r2[2], r3[2]]]);     // plane axes -> camera (x right, y down, z forward)
    var pl = pm.plane, E = [pl.e1, pl.e2, pl.n], Rcv = matmul(Rp, E);                                    // world -> camera
    var C = sub(pl.P0, matvec(transpose(Rcv), t)), R = [Rcv[1], Rcv[0].map(function (v) { return -v; }), Rcv[2]];
    return { R_est: R, T_est: C, Tc: matvec(R, C).map(function (v) { return -v; }), fxe: f, fye: f, alpha: 1, k: NaN, oc: oc, or: orr, n: n, method: 'planar', planeRmse: pm.rmse };
  }
  /* are all the points in one plane (so the linear method cannot work)? */
  function coplanar(xyz) { if (xyz.length < 4) return true; var pl = planeFit(xyz); return pl.rms < 1e-6 * Math.max(pl.extent, 1e-12) || pl.rms < 1e-9; }

  /* Share of the points that the model puts behind the camera. A mirrored photo, or world axes that do not
     follow the right-hand rule, is fitted exactly by a camera with the whole scene behind it. */
  function behind(M, xyz) {
    var b = 0; xyz.forEach(function (w) { if (dot(M.R[2], sub(w, M.C)) < 0) b++; });
    return xyz.length ? b / xyz.length : 0;
  }

  /* ---------- camera summary, OpenCV convention, robot mount ---------- */
  function fov(M, W, H) {
    var d = 180 / Math.PI;
    return { h: 2 * Math.atan(W / (2 * M.fc)) * d, v: 2 * Math.atan(H / (2 * M.fr)) * d, d: 2 * Math.atan(Math.sqrt(Math.pow(W / (2 * M.fc), 2) + Math.pow(H / (2 * M.fr), 2))) * d,
             pxPerDegC: M.fc / d, pxPerDegR: M.fr / d };
  }
  /* OpenCV: camera x right, y down, z forward; pixel centres at 0..W-1; x_cam = R x_world + t */
  function toOpenCV(M) {
    var R = [M.R[1].map(function (v) { return -v; }), M.R[0].slice(), M.R[2].slice()], t = matvec(R, M.C).map(function (v) { return -v; });
    return { K: [[M.fc, 0, M.oc - 1], [0, M.fr, M.or - 1], [0, 0, 1]], dist: [M.k1, M.k2, 0, 0, 0], R: R, rvec: rotvec(R), tvec: t, camera_position: M.C.slice() };
  }
  /* Forward kinematics of the ROT3U (Spong DH: A_i = Rot(z,theta) Trans(z,d) Trans(x,r) Rot(x,alpha)),
     alpha = [90,0,0,90,0], theta4 = theta4* + 90. Lengths in mm, angles in degrees. Returns T0_5 (4x4). */
  function rot3uFK(dh, q) {
    var al = [90, 0, 0, 90, 0], off = [0, 0, 0, 90, 0], r = [0, dh.r2, dh.r3, 0, 0], d = [dh.d1, 0, 0, 0, dh.d5], T = [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]];
    for (var i = 0; i < 5; i++) {
      var t = (q[i] + off[i]) * Math.PI / 180, a = al[i] * Math.PI / 180, ct = Math.cos(t), st = Math.sin(t), ca = Math.cos(a), sa = Math.sin(a);
      T = matmul(T, [[ct, -st * ca, st * sa, r[i] * ct], [st, ct * ca, -ct * sa, r[i] * st], [0, sa, ca, d[i]], [0, 0, 0, 1]]);
    }
    return T;
  }
  /* Camera in DH frame 5 from a calibration made with the arm held at joint angles q.
     frame: where the world frame of the calibration sits in the robot base frame: origin x, y, z in mm and
     yaw in degrees (world x measured counter-clockwise from base x, seen from above; z axes parallel).
     mmPerUnit: 1, 10 or 25.4. Returns the fields of rot3u_demo4.geometry.CameraMount. */
  function cameraMount(M, W, dh, q, frame, mmPerUnit, refWidth) {
    var T = rot3uFK(dh, q), R05 = [T[0].slice(0, 3), T[1].slice(0, 3), T[2].slice(0, 3)], o5 = [T[0][3], T[1][3], T[2][3]];
    var y = frame.yaw * Math.PI / 180, Rz = [[Math.cos(y), -Math.sin(y), 0], [Math.sin(y), Math.cos(y), 0], [0, 0, 1]];
    var toBase = function (p) { var s = matvec(Rz, p.map(function (v) { return v * mmPerUnit; })); return [s[0] + frame.x, s[1] + frame.y, s[2] + frame.z]; };
    var dir5 = function (v) { return matvec(transpose(R05), matvec(Rz, v)); };
    var Cb = toBase(M.C);
    return { pos_5: matvec(transpose(R05), sub(Cb, o5)), up_5: dir5(M.R[0].map(function (v) { return -v; })), right_5: dir5(M.R[1].map(function (v) { return -v; })),
             axis_5: dir5(M.R[2]), f_px: M.fc * refWidth / W, ref_width: refWidth, camera_base: Cb, grasp_base: o5 };
  }

  /* ---------- printable AprilTag checkerboard (tools/apriltag-checkerboard v1.0.0) ---------- */
  /* World frame: origin at the board's bottom-left corner (the corner next to tag ID 3), x to the right,
     y toward the top edge (tags 1 and 0), z up. All points have z = 0. Values in cm. */
  function boardPoints(o) {
    o = o || {};
    var B = 20, L = o.tag_cm || 2.4, bw = o.border === false ? L : (o.border_w_cm || 3.6), bh = o.border === false ? L : (o.border_h_cm || 4.0), out = [];
    function rect(name, x0, y0, x1, y1) { [[x0, y0, 'bottom left'], [x1, y0, 'bottom right'], [x1, y1, 'top right'], [x0, y1, 'top left']].forEach(function (c) { out.push([+c[0].toFixed(4), +c[1].toFixed(4), 0, name + ', ' + c[2]]); }); }
    rect('board', 0, 0, B, B);
    rect('middle 4 x 4 squares', 5, 5, 15, 15);
    var mx = (bw - L) / 2, my = (bh - L) / 2;
    rect('tag 3 (bottom left)', -bw + mx, -bh + my, -bw + mx + L, -bh + my + L);
    rect('tag 2 (bottom right)', B + mx, -bh + my, B + mx + L, -bh + my + L);
    rect('tag 0 (top right)', B + mx, B + my, B + mx + L, B + my + L);
    rect('tag 1 (top left)', -bw + mx, B + my, -bw + mx + L, B + my + L);
    return out;
  }

  /* ---------- checks on the data, in plain words ---------- */
  function diagnose(rc, xyz, labels, M, W, H) {
    var out = [], n = Math.min(rc.length, xyz.length), i, j;
    function add(code, level, text) { out.push({ code: code, level: level, text: text }); }
    var key = xyz.map(function (p) { return p.join(','); }), dup = 0, seen = {};
    key.forEach(function (k) { if (seen[k]) dup++; seen[k] = 1; });
    if (dup) add('shared', 'warn', dup + ' world points repeat the coordinates of an earlier point (shared corners). The method works best with distinct points; where a corner is shared, click the same pixel both times.');
    var ls = {}, dl = 0; (labels || []).forEach(function (l) { if (ls[l]) dl++; ls[l] = 1; });
    if (dl) add('labels', 'info', dl + ' labels are used more than once. This does not change the result, but it makes the click prompts easy to misread.');
    if (xyz.length >= 4) {
      var pl = planeFit(xyz);
      if (coplanar(xyz)) add('coplanar', 'warn', 'All the world points lie in one plane. The linear method cannot work with that; the flat-target method is used instead.');
      else if (pl.rms < 0.05 * pl.extent) add('flat', 'warn', 'The points are nearly flat: they spread ' + pl.extent.toPrecision(3) + ' along the scene but only ' + pl.rms.toPrecision(2) + ' out of their common plane. Add points at other heights.');
    }
    if (n >= 4 && W && H) {
      var x0 = Infinity, x1 = -Infinity, y0 = Infinity, y1 = -Infinity;
      for (i = 0; i < n; i++) { x0 = Math.min(x0, rc[i][0]); x1 = Math.max(x1, rc[i][0]); y0 = Math.min(y0, rc[i][1]); y1 = Math.max(y1, rc[i][1]); }
      var cover = (x1 - x0) * (y1 - y0) / (W * H);
      if (cover < 0.3) add('coverage', 'warn', 'The clicked points cover only ' + Math.round(cover * 100) + '% of the photo. Spread points toward the edges and corners.');
    }
    if (M && n >= 4) {
      var e = errorsM(M, rc.slice(0, n), xyz.slice(0, n)), ratio = M.fr / M.fc;
      var flatUp = coplanar(xyz) && Math.abs(planeFit(xyz).n[2]) > 1 - 1e-9 && M.C[2] < planeFit(xyz).P0[2];
      if (behind(M, xyz.slice(0, n)) > 0.5 || flatUp) add('mirrored', 'bad', 'The solution puts ' + (flatUp ? 'the camera underneath the flat target' : 'the scene behind the camera') + '. That happens when the photo is mirrored (one flip, or a selfie camera), or when the world axes do not follow the right-hand rule (x to y to z, counter-clockwise seen from above with z up).');
      if (!(M.fr > 0) || !(M.fc > 0)) add('focal', 'bad', 'The focal length came out negative or undefined. Check the click order and the principal point.');
      else if (ratio < 0.9 || ratio > 1.1) add('aspect', 'warn', 'The two focal lengths differ by ' + Math.round(Math.abs(ratio - 1) * 100) + '%. Camera pixels are square, so this points to a measuring or clicking error, or to a wrong principal point.');
      /* does the error grow with distance from the principal point? */
      var rad = e.res.map(function (q, k) { return Math.hypot(rc[k][0] - M.oc, rc[k][1] - M.or); }), mr = 0, md = 0, srr = 0, sdd = 0, srd = 0;
      rad.forEach(function (v, k) { mr += v / n; md += e.res[k].d / n; });
      rad.forEach(function (v, k) { srr += (v - mr) * (v - mr); sdd += Math.pow(e.res[k].d - md, 2); srd += (v - mr) * (e.res[k].d - md); });
      var corr = srd / Math.sqrt(srr * sdd + 1e-300);
      if (corr > 0.4 && e.rmseD > 2.5 && !M.k1) add('radial', 'info', 'The error grows toward the edges of the photo (correlation ' + corr.toFixed(2) + '). That is the pattern of lens distortion: try Refine with radial distortion k1.');
      /* rectangles that fit much worse than the rest */
      var g = [], med;
      for (i = 0; i + 3 < n; i += 4) g.push({ i: i / 4, d: (e.res[i].d + e.res[i + 1].d + e.res[i + 2].d + e.res[i + 3].d) / 4 });
      if (g.length >= 4) {
        med = g.map(function (q) { return q.d; }).sort(function (a, b) { return a - b; })[Math.floor(g.length / 2)];
        var bad = g.filter(function (q) { return q.d > 2.5 * med && q.d > 5; });
        if (bad.length) add('outliers', 'warn', 'Rectangles that fit much worse than the rest: ' + bad.map(function (q) { return (labels && labels[4 * q.i] ? labels[4 * q.i].split(',')[0] : 'rectangle ' + (q.i + 1)) + ' (' + q.d.toFixed(0) + ' px)'; }).join(', ') + '. Check their measurements and their clicks.');
      }
    }
    return out;
  }

  return { svd: svd, orthogonalize: orthogonalize, lineIntersection: lineIntersection, orthocenter: orthocenter,
           calibrate: calibrate, project: project, errors: errors, evenSizes: evenSizes, sensitivity: sensitivity,
           transpose: transpose, matvec: matvec, matmul: matmul, cross: cross, inv3: inv3, det3: det3,
           rodrigues: rodrigues, rotvec: rotvec, modelFromLinear: modelFromLinear, projectM: projectM, residuals: residuals,
           errorsM: errorsM, pixelRay: pixelRay, pixelToPlaneZ: pixelToPlaneZ, refine: refine, planeFit: planeFit,
           planeUV: planeUV, planeXYZ: planeXYZ, homography: homography, applyH: applyH, planeMap: planeMap,
           mapPixelToWorld: mapPixelToWorld, planarCalibrate: planarCalibrate, coplanar: coplanar, behind: behind,
           fov: fov, toOpenCV: toOpenCV, rot3uFK: rot3uFK, cameraMount: cameraMount, boardPoints: boardPoints, diagnose: diagnose };
})();
if (typeof module !== 'undefined') module.exports = CC;
