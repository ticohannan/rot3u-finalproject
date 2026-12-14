/* Text and file exports for MATLAB and Python.
   Copyright (c) 2026 Tico Hannan. BSD-3-Clause.
   Every function takes one plain "data" object:
   { version, imageFilename, W, H, units, DataW: [[x,y,z,label]...], rcVal: [[col,row]...], orthoc: [col,row] | null,
     linear: result of CC.calibrate | null, M: active camera model | null, modelName, rmse, orientation, plane: {...} | null } */
var CCIO = (function () {
  'use strict';
  function num(v) { return (typeof v === 'number' && isFinite(v)) ? String(+v.toPrecision(15)) : 'NaN'; }
  function mrow(r) { return r.map(num).join(', '); }
  function mmat(M, indent) { return '[' + M.map(mrow).join(';\n' + (indent || '    ')) + ']'; }
  function q(s) { return String(s).replace(/'/g, "''"); }
  function stem(d) { return (d.imageFilename || 'photo.jpg').replace(/\.[^.]+$/, ''); }

  /* the DataW block exactly as gather3Ddata.m holds it */
  function dataWBlock(d) {
    return 'DataW = [... % x, y, z in world coordinates (' + d.units + '), a text description\n' +
      d.DataW.map(function (r, i) { return '    ' + num(r[0]) + ',' + num(r[1]) + ',' + num(r[2]) + ", {'" + q(r[3]) + "'};" + (i % 4 === 3 ? '\n' : ''); }).join('\n') + '    ];\n';
  }
  /* a script that rebuilds the variables and saves the three files calibrateCamera.m looks for */
  function matlabScript(d) {
    var s = stem(d), L = [];
    L.push('% Written by the Calibrate Camera web tool ' + d.version + ' for ' + d.imageFilename + ' (' + d.W + ' x ' + d.H + ' pixels).');
    L.push('% World units: ' + d.units + '. Pixel coordinates: MATLAB (first pixel centre at 1). rcVal is [column, row].');
    L.push('% Run it in the folder that holds the photo; calibrateCamera(imageFilename) then needs no clicking.');
    L.push("imageFilename = '" + q(d.imageFilename) + "';");
    L.push(dataWBlock(d).trimEnd());
    L.push('DataXYZ = cell2mat(DataW(:,1:3));');
    L.push('rcVal = ' + mmat(d.rcVal.slice(0, d.DataW.length)) + ';');
    if (d.rcVal.length < d.DataW.length) L.push('% NOTE: only ' + d.rcVal.length + ' of ' + d.DataW.length + ' points were clicked; calibrateCamera.m needs them all.');
    else L.push("save([imageFilename(1:end-4),'Data'], 'rcVal','DataXYZ','DataW','imageFilename')");
    if (d.orthoc) { L.push('orthoc = [' + num(d.orthoc[0]) + '; ' + num(d.orthoc[1]) + '];   % [column; row] of the orthocenter'); L.push("save([imageFilename(1:end-4),'Ortho'], 'orthoc','imageFilename')"); }
    if (d.linear) {
      var P = d.linear;
      L.push('% Result of the linear method in the web tool (same variables as calibrateCamera.m saves):');
      L.push('T_est = [' + P.T_est.map(num).join('; ') + '];'); L.push('R_est = ' + mmat(P.R_est) + ';');
      L.push('fxe = ' + num(P.fxe) + '; fye = ' + num(P.fye) + '; oc = ' + num(P.oc) + '; or = ' + num(P.or) + ';');
      L.push("save([imageFilename(1:end-4),'Param'], 'T_est','R_est','fxe','fye','oc','or','imageFilename')");
    }
    if (d.M) {
      var M = d.M;
      L.push('% Camera model in use in the web tool (' + d.modelName + ', RMSE ' + num(+d.rmse.toFixed(3)) + ' px):');
      L.push('cam.R = ' + mmat(M.R, '         ') + ';   % world -> camera; rows: image-down, image-left, forward');
      L.push('cam.C = [' + M.C.map(num).join('; ') + '];   % camera position in the world (' + d.units + ')');
      L.push('cam.fr = ' + num(M.fr) + '; cam.fc = ' + num(M.fc) + ';   % focal length along rows and along columns (pixels)');
      L.push('cam.or = ' + num(M.or) + '; cam.oc = ' + num(M.oc) + '; cam.k1 = ' + num(M.k1) + '; cam.k2 = ' + num(M.k2) + ';');
      L.push('% Project world points (one per row) to [column, row]:');
      L.push('camXYZ = (cam.R * (DataXYZ'  + "'" + ' - cam.C))' + "'" + '; xn = camXYZ(:,1)./camXYZ(:,3); yn = camXYZ(:,2)./camXYZ(:,3);');
      L.push('r2 = xn.^2 + yn.^2; s = 1 + cam.k1*r2 + cam.k2*r2.^2;');
      L.push('rcModel = [cam.oc - cam.fc*yn.*s, cam.or + cam.fr*xn.*s];');
      L.push("fprintf('RMSE %.2f px\\n', sqrt(mean(sum((rcModel - rcVal).^2, 2))));");
    }
    if (d.plane) {
      L.push('% Plane map (' + d.plane.note + '): [column; row; 1] ~ H_plane_to_pixel * [u; v; 1]');
      L.push('H_plane_to_pixel = ' + mmat(d.plane.H) + ';'); L.push('H_pixel_to_plane = inv(H_plane_to_pixel);');
    }
    return L.join('\n') + '\n';
  }

  /* camera file for Python (and anything else that reads JSON) */
  function cameraJSON(d, cv, fov) {
    var out = { format: 'calibrate-camera-web camera', version: 1, tool_version: d.version,
      image: { filename: d.imageFilename, width: d.W, height: d.H, orientation: d.orientation || null }, units: d.units,
      model: d.modelName, rmse_px: d.rmse, points_used: Math.min(d.rcVal.length, d.DataW.length),
      conventions: { becker: 'pixels 1-based [column,row]; camera x down the image, y left, z forward; R is world->camera; C camera position',
                     opencv: 'pixels 0-based (u right, v down); camera x right, y down, z forward; x_cam = R x_world + tvec' },
      becker: d.M ? { R: d.M.R, C: d.M.C, fr: d.M.fr, fc: d.M.fc, 'or': d.M.or, oc: d.M.oc, k1: d.M.k1, k2: d.M.k2 } : null,
      linear: d.linear ? { T_est: d.linear.T_est, R_est: d.linear.R_est, fxe: d.linear.fxe, fye: d.linear.fye, oc: d.linear.oc, 'or': d.linear.or } : null,
      opencv: cv || null, fov_deg: fov ? { horizontal: fov.h, vertical: fov.v, diagonal: fov.d } : null, plane: null };
    if (d.plane) out.plane = { note: d.plane.note, origin: d.plane.P0, u_axis: d.plane.e1, v_axis: d.plane.e2, normal: d.plane.n,
      H_plane_to_pixel_1based: d.plane.H, H_plane_to_pixel0: d.plane.H0, H_pixel0_to_plane: d.plane.H0inv, rmse_px: d.plane.rmse };
    return out;
  }
  function parr(M) { return 'np.array(' + JSON.stringify(M) + ')'; }
  function pythonSnippet(d, cv) {
    var L = ['# Written by the Calibrate Camera web tool ' + d.version + ' for ' + d.imageFilename + ' (' + d.W + ' x ' + d.H + ' pixels).',
      '# Model: ' + d.modelName + ', RMSE ' + (+d.rmse.toFixed(3)) + ' px. World units: ' + d.units + '.',
      '# OpenCV conventions: pixels are 0-based (u right, v down); camera x right, y down, z forward; x_cam = R @ x_world + t.',
      'import numpy as np', '',
      'IMAGE_SIZE = (' + d.W + ', ' + d.H + ')          # width, height; these numbers are for this size only',
      'K = ' + parr(cv.K), 'dist = ' + parr(cv.dist) + '   # k1, k2, p1, p2, k3',
      'R = ' + parr(cv.R), 'rvec = ' + parr(cv.rvec), 't = ' + parr(cv.tvec), 'camera_position = ' + parr(cv.camera_position) + '   # in the world frame', '',
      'def project(xyz):', '    """World points (N, 3) -> pixels (N, 2), 0-based. Same as cv2.projectPoints(xyz, rvec, t, K, dist)."""',
      '    c = np.atleast_2d(xyz) @ R.T + t', '    x, y = c[:, 0] / c[:, 2], c[:, 1] / c[:, 2]', '    r2 = x * x + y * y', '    s = 1 + dist[0] * r2 + dist[1] * r2 * r2',
      '    return np.column_stack([K[0, 0] * x * s + K[0, 2], K[1, 1] * y * s + K[1, 2]])', '',
      'def pixel_to_plane(uv, z=0.0):', '    """Pixels (N, 2), 0-based -> world points on the horizontal plane at height z."""',
      '    uv = np.atleast_2d(uv).astype(float)', '    xd, yd = (uv[:, 0] - K[0, 2]) / K[0, 0], (uv[:, 1] - K[1, 2]) / K[1, 1]', '    x, y = xd.copy(), yd.copy()',
      '    for _ in range(20):', '        r2 = x * x + y * y', '        s = 1 + dist[0] * r2 + dist[1] * r2 * r2', '        x, y = xd / s, yd / s',
      '    rays = np.column_stack([x, y, np.ones_like(x)]) @ R', '    k = (z - camera_position[2]) / rays[:, 2]', '    return camera_position + k[:, None] * rays', ''];
    if (d.plane) { L.push('# Plane map (' + d.plane.note + '): [u_px, v_px, 1] ~ H_plane_to_pixel @ [u, v, 1], pixels 0-based'); L.push('H_plane_to_pixel = ' + parr(d.plane.H0)); L.push('H_pixel_to_plane = np.linalg.inv(H_plane_to_pixel)'); L.push(''); }
    L.push('world_points = ' + parr(d.DataW.map(function (r) { return r.slice(0, 3); })));
    L.push('clicked_pixels = ' + parr(d.rcVal.map(function (p) { return [p[0] - 1, p[1] - 1]; })) + '   # 0-based');
    L.push(''); L.push('if __name__ == "__main__":'); L.push('    n = min(len(world_points), len(clicked_pixels))');
    L.push('    e = project(world_points[:n]) - clicked_pixels[:n]'); L.push('    print("RMSE %.2f px" % np.sqrt((e ** 2).sum(1).mean()))');
    return L.join('\n') + '\n';
  }
  function pointsCSV(d, res) {
    var L = ['index,label,x,y,z,clicked_col,clicked_row,model_col,model_row,error_px'];
    d.DataW.forEach(function (r, i) {
      var c = d.rcVal[i], e = res && res[i];
      L.push([i + 1, '"' + String(r[3]).replace(/"/g, '""') + '"', r[0], r[1], r[2], c ? c[0] : '', c ? c[1] : '', e ? e.p[0] : '', e ? e.p[1] : '', e ? e.d : ''].join(','));
    });
    return L.join('\n') + '\n';
  }
  /* the three MAT-files calibrateCamera.m reads and writes; returns [[filename, variables]...] */
  function matFiles(d) {
    var s = stem(d), out = [], n = d.DataW.length;
    if (d.rcVal.length >= n && n) out.push([s + 'Data.mat', [['rcVal', d.rcVal.slice(0, n)], ['DataXYZ', d.DataW.map(function (r) { return r.slice(0, 3); })], ['DataW', { cell: d.DataW }], ['imageFilename', d.imageFilename]]]);
    if (d.orthoc) out.push([s + 'Ortho.mat', [['orthoc', [[d.orthoc[0]], [d.orthoc[1]]]], ['imageFilename', d.imageFilename]]]);
    if (d.linear) out.push([s + 'Param.mat', [['T_est', d.linear.T_est.map(function (v) { return [v]; })], ['R_est', d.linear.R_est], ['fxe', d.linear.fxe], ['fye', d.linear.fye], ['oc', d.linear.oc], ['or', d.linear.or], ['imageFilename', d.imageFilename]]]);
    return out;
  }
  return { dataWBlock: dataWBlock, matlabScript: matlabScript, cameraJSON: cameraJSON, pythonSnippet: pythonSnippet, pointsCSV: pointsCSV, matFiles: matFiles };
})();
if (typeof module !== 'undefined') module.exports = CCIO;
