/* Node tests of the MAT-file reader/writer (src/matfile.js) and the exports (src/io.js). node tests/io.test.js <dir> */
const fs = require('fs'), path = require('path');
const CC = require('../src/core.js'), MAT = require('../src/matfile.js'), CCIO = require('../src/io.js');
const dir = process.argv[2];
let fail = 0;
const ok = (id, name, cond, extra) => { console.log((cond ? 'PASS ' : 'FAIL ') + id + ' ' + name + (extra ? '  [' + extra + ']' : '')); if (!cond) fail++; };
const W = require('../sample/sample_points.json');
(async () => {
  const expect = JSON.parse(fs.readFileSync(path.join(dir, 'scipy_expect.json')));
  for (const f of ['scipy_Data.mat', 'scipy_Data_plain.mat']) {
    const v = await MAT.read(fs.readFileSync(path.join(dir, f))), rc = MAT.rows(v.rcVal), dw = MAT.rows(v.DataW);
    ok('MAT-1', 'reads ' + f + ' (rcVal, DataXYZ, DataW cell, imageFilename)', rc.length === 52 && rc.every((r, i) => r[0] === expect.rcVal[i][0] && r[1] === expect.rcVal[i][1]) &&
      MAT.rows(v.DataXYZ).every((r, i) => r.every((x, j) => x === W[i][j])) && dw.length === 52 && dw.every((r, i) => r[0] === W[i][0] && r[2] === W[i][2] && r[3] === W[i][3]) && v.imageFilename.text === 'CameraCalP1.jpg');
  }
  const o = await MAT.read(fs.readFileSync(path.join(dir, 'scipy_Ortho.mat')));
  ok('MAT-2', 'reads a column vector, an int16 matrix; skips a struct without failing', JSON.stringify(MAT.rows(o.orthoc)) === '[[1319.8],[781.6]]' && JSON.stringify(MAT.rows(o.small)) === '[[1,2,3],[4,5,6]]' && (!o.st || o.st.kind === 'unsupported'));
  let threw = false; try { await MAT.read(new TextEncoder().encode('MATLAB 7.3 MAT-file, Platform: PCWIN64' + ' '.repeat(200))); } catch (e) { threw = /v7\.3/.test(e.message); }
  ok('MAT-3', 'a -v7.3 file is refused with the way to fix it', threw);

  // a full data object, as the page builds it
  const c = JSON.parse(fs.readFileSync(path.join(dir, 'js_case.json'))), pm = CC.planeMap(c.rc.slice(0, 20), c.xyz.slice(0, 20).map(p => [p[0], p[1], 0]));
  const sh = [[1, 0, -1], [0, 1, -1], [0, 0, 1]], H0 = CC.matmul(sh, pm.H);
  const d = { version: '1.0.0', imageFilename: "it's.jpg", W: 2560, H: 1440, units: 'cm', DataW: W, rcVal: c.rc, orthoc: c.orthoc, linear: c.linear, M: c.M, modelName: 'refined', rmse: 0.5, orientation: null,
    plane: { note: 'z = 0 cm', H: pm.H, H0: H0, H0inv: CC.inv3(H0), P0: pm.plane.P0, e1: pm.plane.e1, e2: pm.plane.e2, n: pm.plane.n, rmse: pm.rmse } };
  const files = CCIO.matFiles(d);
  ok('MAT-4', 'writes Data, Ortho and Param files', files.length === 3 && files.map(f => f[0]).join() === "it'sData.mat,it'sOrtho.mat,it'sParam.mat");
  for (const [name, vars] of files) fs.writeFileSync(path.join(dir, 'js_' + name.replace("it's", '')), MAT.write(vars));
  const back = await MAT.read(MAT.write(files[0][1])), bw = MAT.rows(back.DataW);
  ok('MAT-5', 'own files read back unchanged', MAT.rows(back.rcVal).every((r, i) => r[0] === c.rc[i][0] && r[1] === c.rc[i][1]) && bw.every((r, i) => r[3] === W[i][3] && r[1] === W[i][1]) && back.imageFilename.text === "it's.jpg");
  const cam = CCIO.cameraJSON(d, CC.toOpenCV(c.M), CC.fov(c.M, 2560, 1440));
  fs.writeFileSync(path.join(dir, 'js_camera.json'), JSON.stringify(cam));
  fs.writeFileSync(path.join(dir, 'js_session.json'), JSON.stringify({ format: 'calibrate-camera-web', version: 2, imageFilename: d.imageFilename, imageSize: [2560, 1440], units: 'cm', DataW: W, DataXYZ: c.xyz, rcVal: c.rc, orthoc: c.orthoc, camera: cam }));
  fs.writeFileSync(path.join(dir, 'js_snippet.py'), CCIO.pythonSnippet(d, CC.toOpenCV(c.M)));
  const m = CCIO.matlabScript(d);
  fs.writeFileSync(path.join(dir, 'js_script.m'), m);
  ok('EXP-1', 'MATLAB script: escaped quotes, the three save lines, 52 DataW rows, model block', m.includes("imageFilename = 'it''s.jpg';") && (m.match(/^save\(/gm) || []).length === 3 && (m.match(/\{'/g) || []).length === 52 && m.includes('cam.k1 = -0.18') && m.includes('H_plane_to_pixel'));
  ok('EXP-2', 'points CSV has a row per point with its error', CCIO.pointsCSV(d, CC.residuals(c.M, c.rc, c.xyz)).trim().split('\n').length === 53);
  const half = Object.assign({}, d, { rcVal: c.rc.slice(0, 10), linear: null, M: null, plane: null });
  ok('EXP-3', 'unfinished data: no Data.mat, script says why', CCIO.matFiles(half).length === 1 && /only 10 of 52/.test(CCIO.matlabScript(half)));
  console.log(fail ? fail + ' FAILED' : 'all io tests passed');
  process.exit(fail ? 1 : 0);
})();
