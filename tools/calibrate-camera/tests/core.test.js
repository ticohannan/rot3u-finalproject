/* Node tests of the maths (src/core.js). Run through tests/run_tests.py, or: node tests/core.test.js [outdir] */
const CC = require('../src/core.js');
const fs = require('fs'), path = require('path');
const out = process.argv[2];
const W = require('../sample/sample_points.json'), xyz = W.map(r => r.slice(0, 3)), labels = W.map(r => r[3]);
let fail = 0;
const ok = (id, name, cond, extra) => { console.log((cond ? 'PASS ' : 'FAIL ') + id + ' ' + name + (extra ? '  [' + extra + ']' : '')); if (!cond) fail++; };
const norm = v => { const n = Math.hypot(...v); return v.map(x => x / n); };
const maxdiff = (A, B) => Math.max(...A.flat().map((v, i) => Math.abs(v - B.flat()[i])));
function lcg(seed) { let s = seed; return () => { s = (s * 16807) % 2147483647; return s / 2147483647 - 0.5; }; }
/* a camera looking from pos at target; fr, fc focal lengths (rows, columns); model with distortion */
function camera(pos, target, fr, fc, oc, or, k1 = 0, k2 = 0, rollDeg = 0) {
  const Z = norm(target.map((t, i) => t - pos[i])), dn = [0, 0, -1], dz = dn[0] * Z[0] + dn[1] * Z[1] + dn[2] * Z[2];
  let X = norm(dn.map((v, i) => v - dz * Z[i])), Y = CC.cross(Z, X);
  if (rollDeg) { const a = rollDeg * Math.PI / 180, c = Math.cos(a), s = Math.sin(a); const X2 = X.map((v, i) => c * v + s * Y[i]); Y = Y.map((v, i) => -s * X[i] + c * v); X = X2; }
  return { R: [X, Y, Z], C: pos.slice(), fr, fc, or, oc, k1, k2 };
}

// ---- CAL-1..3: the ported linear method ------------------------------------------------------
let M = camera([40, -120, 150], [50, 100, 0], 2000, 2000, 1280, 720), rc = xyz.map(p => CC.projectM(M, p));
let P = CC.calibrate(rc, xyz, [1280, 720]);
ok('CAL-1', 'linear method recovers R, T, f on exact data', maxdiff(P.R_est, M.R) < 1e-8 && maxdiff([P.T_est], [M.C]) < 1e-6 && Math.abs(P.fxe - 2000) < 1e-6 && Math.abs(P.fye - 2000) < 1e-6);
ok('CAL-1', 'original drawing formula reprojects exactly (square pixels)', CC.errors(P, rc, xyz, false).rmseD < 1e-6);
let vp = d => { const c = CC.matvec(M.R, d); return [M.oc - M.fc * c[1] / c[2], M.or + M.fr * c[0] / c[2]]; };
let o = CC.orthocenter(vp([1, 0, 0]), vp([0, 1, 0]), vp([0, 0, 1])).orthoc;
ok('CAL-2', 'orthocenter of three vanishing points is the principal point', Math.hypot(o[0] - 1280, o[1] - 720) < 1e-6);
let Mns = camera([40, -120, 150], [50, 100, 0], 2200, 1800, 1280, 720), rcn = xyz.map(p => CC.projectM(Mns, p)), Pn = CC.calibrate(rcn, xyz, [1280, 720]);
ok('CAL-3', 'fxe is the row focal length, fye the column one', Math.abs(Pn.fxe - 2200) < 1e-6 && Math.abs(Pn.fye - 1800) < 1e-6);
ok('CAL-3', 'modelFromLinear pairs them correctly; the original drawing does not', CC.errorsM(CC.modelFromLinear(Pn), rcn, xyz).rmseD < 1e-6 && CC.errors(Pn, rcn, xyz, false).rmseD > 50 && CC.errors(Pn, rcn, xyz, true).rmseD < 1e-6);
const sens = CC.sensitivity(rc.map((p, i) => [p[0] + 4 * lcg(7 + i)(), p[1] + 4 * lcg(99 + i)()]), xyz, [1280, 720], CC.evenSizes(8, 52, 8), { mode: 'random', trials: 20 });
ok('CAL-4', 'sensitivity: 8 sizes from 8 to all points, finite errors', sens.length === 8 && sens[0].n === 8 && sens[7].n === 52 && sens.every(r => isFinite(r.rmseD)));

// ---- REF: refinement with lens distortion -----------------------------------------------------
let Md = camera([150, -110, 150], [45, 110, 0], 1900, 1900, 1300, 700, -0.18, 0.05), rcd = xyz.map(p => CC.projectM(Md, p));
let Pd = CC.calibrate(rcd, xyz, [1280, 720]), lin = CC.errorsM(CC.modelFromLinear(Pd), rcd, xyz).rmseD;
let rf = CC.refine(CC.modelFromLinear(Pd), rcd, xyz, { square: true, pp: true, k1: true, k2: true });
ok('REF-1', 'refine recovers focal length, principal point, k1, k2 and pose from distorted data', rf.rmse < 1e-4 && Math.abs(rf.M.fr - 1900) < 0.05 && Math.abs(rf.M.oc - 1300) < 0.05 && Math.abs(rf.M.or - 700) < 0.05 && Math.abs(rf.M.k1 + 0.18) < 1e-4 && Math.abs(rf.M.k2 - 0.05) < 1e-3 && maxdiff([rf.M.C], [Md.C]) < 0.01,
  'linear ' + lin.toFixed(2) + ' px -> refined ' + rf.rmse.toExponential(1) + ' px, k1 ' + rf.M.k1.toFixed(5));
const rn = lcg(11), rcdn = rcd.map(p => [p[0] + 3 * rn(), p[1] + 3 * rn()]);
let rf2 = CC.refine(CC.modelFromLinear(CC.calibrate(rcdn, xyz, [1280, 720])), rcdn, xyz, { square: true, k1: true });
ok('REF-2', 'refine never makes the fit worse; with noise it lands near the noise level', rf2.rmse <= rf2.rmse0 && rf2.rmse < 3, rf2.rmse0.toFixed(2) + ' -> ' + rf2.rmse.toFixed(2) + ' px');
let threw = false; try { CC.refine(CC.modelFromLinear(Pd), rcd.slice(0, 5), xyz.slice(0, 5), { pp: true, k1: true, k2: true }); } catch (e) { threw = true; }
ok('REF-3', 'refine refuses when there are too few points for the unknowns', threw);
const px = [900, 500], ray = CC.pixelRay(Md, px), far = Md.C.map((c, i) => c + 200 * ray[i]), back = CC.projectM(Md, far);
ok('REF-4', 'pixel -> ray undoes projection with distortion', Math.hypot(back[0] - px[0], back[1] - px[1]) < 1e-6);
const onPlane = CC.pixelToPlaneZ(Md, CC.projectM(Md, [60, 90, 12.5]), 12.5);
ok('REF-4', 'pixel -> world on the plane z = h', Math.hypot(onPlane[0] - 60, onPlane[1] - 90) < 1e-6);

// ---- PLN: planes, homography, flat-target calibration ------------------------------------------
const board = CC.boardPoints(), bxyz = board.map(r => r.slice(0, 3));
ok('PLN-1', 'board preset: 6 rectangles, all z = 0, tags centred in 3.6 x 4.0 cm borders', board.length === 24 && bxyz.every(p => p[2] === 0) && Math.abs(bxyz[8][0] + 3.0) < 1e-9 && Math.abs(bxyz[8][1] + 3.2) < 1e-9 && Math.abs(bxyz[18][0] - 23.0) < 1e-9 && Math.abs(bxyz[18][1] - 23.2) < 1e-9);
let Mb = camera([10, -35, 30], [10, 10, 0], 720, 720, 320.5, 240.5, 0, 0, 7), rcb = bxyz.map(p => CC.projectM(Mb, p));
ok('PLN-2', 'coplanar points are recognised; the sample points are not coplanar', CC.coplanar(bxyz) && !CC.coplanar(xyz));
const pm = CC.planeMap(rcb, bxyz), w0 = CC.mapPixelToWorld(pm, CC.projectM(Mb, [7.5, 12.5, 0]));
ok('PLN-3', 'plane map: pixel -> board coordinates', pm.rmse < 1e-8 && Math.hypot(w0[0] - 7.5, w0[1] - 12.5) < 1e-8 && Math.abs(w0[2]) < 1e-12);
let Pb = CC.planarCalibrate(rcb, bxyz, [320.5, 240.5]);
ok('PLN-4', 'flat-target method recovers focal length and pose', Math.abs(Pb.fxe - 720) < 1e-5 && maxdiff(Pb.R_est, Mb.R) < 1e-7 && maxdiff([Pb.T_est], [Mb.C]) < 1e-5 && CC.errors(Pb, rcb, bxyz, false).rmseD < 1e-6);
const wall = [[0, 0, 0], [40, 0, 0], [40, 0, 30], [0, 0, 30], [10, 0, 5], [30, 0, 5], [30, 0, 25], [10, 0, 25]], Mw = camera([20, -80, 40], [20, 0, 10], 900, 900, 400, 300), rcw = wall.map(p => CC.projectM(Mw, p));
const Pw = CC.planarCalibrate(rcw, wall, [400, 300]), ww = CC.mapPixelToWorld(CC.planeMap(rcw, wall), CC.projectM(Mw, [25, 0, 12]));
ok('PLN-5', 'works on a vertical plane too (a wall)', Math.abs(Pw.fxe - 900) < 1e-5 && maxdiff([Pw.T_est], [Mw.C]) < 1e-5 && Math.hypot(ww[0] - 25, ww[1], ww[2] - 12) < 1e-8);
const Mtop = { R: [[0, -1, 0], [-1, 0, 0], [0, 0, -1]], C: [10, 10, 60], fr: 720, fc: 720, or: 240.5, oc: 320.5, k1: 0, k2: 0 };
threw = false; try { CC.planarCalibrate(bxyz.map(p => CC.projectM(Mtop, p)), bxyz, [320.5, 240.5]); } catch (e) { threw = /straight on/.test(e.message); }
ok('PLN-6', 'flat target seen straight on is refused with a reason', threw);
const rfb = CC.refine(CC.modelFromLinear(Pb), rcb, bxyz, { square: true });
ok('PLN-7', 'refine accepts a flat-target start', rfb.rmse < 1e-6);

// ---- CHK: checks ------------------------------------------------------------------------------
const rcm = rc.map(p => [2561 - p[0], p[1]]), Pm = CC.calibrate(rcm, xyz, [2561 - 1280, 720]);
const dm = CC.diagnose(rcm, xyz, labels, CC.modelFromLinear(Pm), 2560, 1440).map(d => d.code), dn0 = CC.diagnose(rc, xyz, labels, CC.modelFromLinear(P), 2560, 1440).map(d => d.code);
const rcbm = rcb.map(p => [641 - p[0], p[1]]), dbm = CC.diagnose(rcbm, bxyz, [], CC.modelFromLinear(CC.planarCalibrate(rcbm, bxyz, [641 - 320.5, 240.5])), 640, 480).map(d => d.code);
ok('CHK-1', 'a mirrored photo is detected (scene behind the camera, or camera under a flat target); a normal one is not', dm.includes('mirrored') && dbm.includes('mirrored') && !dn0.includes('mirrored') && CC.behind(CC.modelFromLinear(Pm), xyz) === 1 && CC.behind(CC.modelFromLinear(P), xyz) === 0);
const Mwide = camera([150, -110, 150], [45, 110, 0], 1300, 1300, 1280, 720, -0.25), rcw2 = xyz.map(p => CC.projectM(Mwide, p)), Pw2 = CC.calibrate(rcw2, xyz, [1280, 720]);
const dg = CC.diagnose(rcw2, xyz, labels, CC.modelFromLinear(Pw2), 2560, 1440).map(d => d.code);
const dupXyz = xyz.concat([xyz[0], xyz[1], xyz[2], xyz[3]]), dg2 = CC.diagnose(rc.concat(rc.slice(0, 4)), dupXyz, labels.concat(labels.slice(0, 4)), null, 2560, 1440).map(d => d.code);
ok('CHK-2', 'checks: distortion pattern, shared corners, repeated labels, flat scene', dg.includes('radial') && dg2.includes('shared') && dg2.includes('labels') && CC.diagnose(rcb, bxyz, [], null, 640, 480).map(d => d.code).includes('coplanar'), dg.join(','));
const rcBad = rc.map((p, i) => (i >= 16 && i < 20) ? [p[0] + 60, p[1] - 40] : p);
ok('CHK-3', 'a rectangle clicked in the wrong place is named', CC.diagnose(rcBad, xyz, labels, CC.modelFromLinear(CC.calibrate(rcBad, xyz, [1280, 720])), 2560, 1440).some(d => d.code === 'outliers' && /paper 3/.test(d.text)));

// ---- ROB: camera summary, OpenCV convention, mount on the gripper -------------------------------
const f = CC.fov({ fr: 720, fc: 720 }, 640, 480);
ok('ROB-1', 'field of view and pixels per degree', Math.abs(f.h - 2 * Math.atan(320 / 720) * 180 / Math.PI) < 1e-9 && Math.abs(f.pxPerDegC - 720 * Math.PI / 180) < 1e-9);
const cv = CC.toOpenCV(Md), Rcv2 = CC.rodrigues(cv.rvec);
const pcv = (w) => { const c = CC.matvec(cv.R, w).map((v, i) => v + cv.tvec[i]), x = c[0] / c[2], y = c[1] / c[2], r2 = x * x + y * y, s = 1 + cv.dist[0] * r2 + cv.dist[1] * r2 * r2; return [cv.K[0][0] * x * s + cv.K[0][2], cv.K[1][1] * y * s + cv.K[1][2]]; };
ok('ROB-2', 'OpenCV K, dist, R, t reproduce the projection (0-based pixels); rvec round trip', xyz.every(p => { const a = pcv(p), b = CC.projectM(Md, p); return Math.hypot(a[0] - (b[0] - 1), a[1] - (b[1] - 1)) < 1e-9; }) && maxdiff(Rcv2, cv.R) < 1e-12 && Math.abs(CC.det3(cv.R) - 1) < 1e-12);
[[0, 0, 0], [3.1, 0.2, -0.1], [0, Math.PI, 0], [1e-10, 0, 0], [2.2, -2.2, 0.01]].forEach(w => { const R = CC.rodrigues(w); if (maxdiff(CC.rodrigues(CC.rotvec(R)), R) > 1e-9) { fail++; console.log('FAIL ROB-2 rotvec round trip', w); } });
// a camera mounted on the gripper: known mount -> calibration -> mount recovered
const dh = { d1: 113, r2: 104, r3: 97, d5: 170 }, q = [20, 70, -70, -60, 0], T05 = CC.rot3uFK(dh, q), R05 = T05.slice(0, 3).map(r => r.slice(0, 3)), o5 = T05.slice(0, 3).map(r => r[3]);
const home = CC.rot3uFK(dh, [0, 0, 0, 0, 0]);
ok('ROB-3', 'forward kinematics: home pose puts the grasp point at (r2 + r3 + d5, 0, d1), approach along base x', Math.abs(home[0][3] - 371) < 1e-9 && Math.abs(home[1][3]) < 1e-9 && Math.abs(home[2][3] - 113) < 1e-9 && Math.abs(home[0][2] - 1) < 1e-9);
const col = (j) => R05.map(r => r[j]), add3 = (a, b, s) => a.map((v, i) => v + s * b[i]);
const mount = { pos_5: [29.5, 0, -55], up_5: [1, 0, 0], right_5: [0, 1, 0] };
const camBase = add3(add3(add3(o5, col(0), mount.pos_5[0]), col(1), mount.pos_5[1]), col(2), mount.pos_5[2]);
const frame = { x: 150, y: -60, z: 0, yaw: 25 }, yy = frame.yaw * Math.PI / 180, Rz = [[Math.cos(yy), -Math.sin(yy), 0], [Math.sin(yy), Math.cos(yy), 0], [0, 0, 1]];
const toWorldDir = v => CC.matvec(CC.transpose(Rz), v), toWorld = p => toWorldDir(p.map((v, i) => v - [frame.x, frame.y, frame.z][i])).map(v => v / 10);   // world in cm
const Mg = { R: [toWorldDir(col(0)).map(v => -v), toWorldDir(col(1)).map(v => -v), toWorldDir(col(2))], C: toWorld(camBase), fr: 720, fc: 720, or: 240.5, oc: 320.5, k1: 0, k2: 0 };
const cm = CC.cameraMount(Mg, 640, dh, q, frame, 10, 640);
ok('ROB-4', 'camera mount in DH frame 5 recovered (position, image up, image right, optical axis)', maxdiff([cm.pos_5], [mount.pos_5]) < 1e-9 && maxdiff([cm.up_5], [mount.up_5]) < 1e-12 && maxdiff([cm.right_5], [mount.right_5]) < 1e-12 && maxdiff([cm.axis_5], [[0, 0, 1]]) < 1e-12 && cm.f_px === 720);

if (out) {
  fs.mkdirSync(out, { recursive: true });
  fs.writeFileSync(path.join(out, 'js_case.json'), JSON.stringify({ M: Md, opencv: cv, xyz, rc: rcd, orthoc: [1280, 720], linear: Pd, plane_pts: [[60, 90, 12.5], [10, 20, 12.5]], plane_px: [[60, 90, 12.5], [10, 20, 12.5]].map(p => CC.projectM(Md, p)) }));
}
console.log(fail ? fail + ' FAILED' : 'all core tests passed');
process.exit(fail ? 1 : 0);
