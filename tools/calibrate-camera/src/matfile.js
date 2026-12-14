/* Minimal reader and writer for MATLAB Level 5 MAT-files (what `save` writes by default, "-v7" and "-v6").
   Copyright (c) 2026 Tico Hannan. BSD-3-Clause.
   Reads: numeric arrays (any stored type), char arrays, cell arrays of those; compressed or not.
   Writes: double matrices, strings, cell arrays of numbers and strings; not compressed.
   Not supported: "-v7.3" files (HDF5), structs, objects, sparse and complex arrays (skipped when reading). */
var MAT = (function () {
  'use strict';
  var SIZE = { 1: 1, 2: 1, 3: 2, 4: 2, 5: 4, 6: 4, 7: 4, 9: 8, 12: 8, 13: 8, 16: 1, 17: 2, 18: 4 };

  async function inflate(u8) {
    if (typeof DecompressionStream === 'undefined') throw new Error('This browser cannot unpack compressed MAT-files. In MATLAB, save with the option \'-v6\' and try again.');
    var s = new Blob([u8]).stream().pipeThrough(new DecompressionStream('deflate'));
    return new Uint8Array(await new Response(s).arrayBuffer());
  }
  function tag(dv, pos) {
    var w = dv.getUint32(pos, true);
    if (w >>> 16) return { type: w & 0xffff, n: w >>> 16, data: pos + 4, next: pos + 8 };          // small data element
    var n = dv.getUint32(pos + 4, true);
    return { type: w, n: n, data: pos + 8, next: pos + 8 + (w === 15 ? n : Math.ceil(n / 8) * 8) };
  }
  function numbers(dv, t) {
    var sz = SIZE[t.type], out = [], i, p = t.data;
    if (!sz) throw new Error('Unsupported data type ' + t.type + ' in the MAT-file.');
    for (i = 0; i < t.n / sz; i++, p += sz) {
      switch (t.type) {
        case 1: out.push(dv.getInt8(p)); break;
        case 2: case 16: out.push(dv.getUint8(p)); break;
        case 3: out.push(dv.getInt16(p, true)); break;
        case 4: case 17: out.push(dv.getUint16(p, true)); break;
        case 5: out.push(dv.getInt32(p, true)); break;
        case 6: case 18: out.push(dv.getUint32(p, true)); break;
        case 7: out.push(dv.getFloat32(p, true)); break;
        case 9: out.push(dv.getFloat64(p, true)); break;
        case 12: out.push(Number(dv.getBigInt64(p, true))); break;
        case 13: out.push(Number(dv.getBigUint64(p, true))); break;
      }
    }
    return out;
  }
  /* one miMATRIX element whose payload is [pos, end) */
  function matrix(dv, pos, end) {
    if (end <= pos) return { name: '', value: { kind: 'double', dims: [0, 0], data: [] } };
    var t = tag(dv, pos), flags = dv.getUint32(t.data, true), cls = flags & 0xff, complex = !!(flags & 0x800);
    t = tag(dv, t.next); var dims = numbers(dv, t);
    t = tag(dv, t.next); var name = String.fromCharCode.apply(null, numbers(dv, t));
    var count = dims.reduce(function (a, b) { return a * b; }, 1), p = t.next, value;
    if (cls === 1) {                                                           // cell
      var cells = [];
      for (var i = 0; i < count; i++) { var c = tag(dv, p); cells.push(matrix(dv, c.data, c.data + c.n).value); p = c.next; }
      value = { kind: 'cell', dims: dims, data: cells };
    } else if (cls === 4) {                                                    // char
      t = tag(dv, p); var codes = numbers(dv, t), text;
      if (t.type === 16) text = new TextDecoder('utf-8').decode(new Uint8Array(dv.buffer, dv.byteOffset + t.data, t.n));
      else text = codes.map(function (c) { return String.fromCharCode(c); }).join('');
      if (dims.length === 2 && dims[0] > 1 && text.length === count) {         // several rows: column-major -> one string per row
        var rows = []; for (var r = 0; r < dims[0]; r++) { var s = ''; for (var k = 0; k < dims[1]; k++) s += text[r + k * dims[0]]; rows.push(s); }
        value = { kind: 'char', dims: dims, text: rows.join('\n'), rows: rows };
      } else value = { kind: 'char', dims: dims, text: text };
    } else if (cls >= 6 && cls <= 15 && !complex) {                            // numeric
      value = { kind: 'double', dims: dims, data: count ? numbers(dv, tag(dv, p)) : [] };
    } else value = { kind: 'unsupported', dims: dims, cls: cls };
    return { name: name, value: value };
  }
  /* Read a MAT-file (ArrayBuffer or Uint8Array). Returns { name: value }, value = { kind, dims, data | text }. */
  async function read(buf) {
    var u8 = buf instanceof Uint8Array ? buf : new Uint8Array(buf), head = String.fromCharCode.apply(null, u8.subarray(0, 116));
    if (/^MATLAB 7\.3/.test(head)) throw new Error('This MAT-file was saved with -v7.3, which this page cannot read. In MATLAB: load it, then save(name, \'-v7\').');
    if (!/^MATLAB 5\.0 MAT-file/.test(head)) throw new Error('This is not a MATLAB MAT-file.');
    if (!(u8[126] === 73 && u8[127] === 77)) throw new Error('This MAT-file was written on a big-endian machine, which this page cannot read.');
    var dv = new DataView(u8.buffer, u8.byteOffset, u8.byteLength), pos = 128, out = {};
    while (pos + 8 <= u8.length) {
      var t = tag(dv, pos), m;
      if (t.type === 15) { var raw = await inflate(u8.subarray(t.data, t.data + t.n)), d2 = new DataView(raw.buffer, raw.byteOffset, raw.byteLength), t2 = tag(d2, 0); m = t2.type === 14 ? matrix(d2, t2.data, t2.data + t2.n) : null; }
      else m = t.type === 14 ? matrix(dv, t.data, t.data + t.n) : null;
      if (m && m.name) out[m.name] = m.value;
      pos = t.next;
    }
    return out;
  }
  /* numeric value -> array of rows; cell -> array of rows of plain values (numbers, strings, arrays) */
  function rows(v) {
    var r = v.dims[0] || 0, c = v.dims.length > 1 ? v.dims.slice(1).reduce(function (a, b) { return a * b; }, 1) : 1, out = [];
    for (var i = 0; i < r; i++) { var row = []; for (var j = 0; j < c; j++) row.push(v.kind === 'cell' ? plain(v.data[i + j * r]) : v.data[i + j * r]); out.push(row); }
    return out;
  }
  function plain(v) {
    if (!v) return null;
    if (v.kind === 'char') return v.text;
    if (v.kind === 'double') return v.data.length === 1 ? v.data[0] : rows(v);
    if (v.kind === 'cell') return rows(v);
    return null;
  }

  /* ---------- writer ---------- */
  function Buf() { this.parts = []; this.n = 0; }
  Buf.prototype.push = function (u8) { this.parts.push(u8); this.n += u8.length; };
  Buf.prototype.bytes = function () { var o = new Uint8Array(this.n), p = 0; this.parts.forEach(function (q) { o.set(q, p); p += q.length; }); return o; };
  function element(type, payload) {                                           // tag + payload + padding to 8 bytes
    var n = payload.length, pad = (8 - n % 8) % 8, o = new Uint8Array(8 + n + pad), dv = new DataView(o.buffer);
    dv.setUint32(0, type, true); dv.setUint32(4, n, true); o.set(payload, 8); return o;
  }
  function u32(a) { var o = new Uint8Array(4 * a.length), dv = new DataView(o.buffer); a.forEach(function (v, i) { dv.setUint32(4 * i, v, true); }); return o; }
  function i32(a) { var o = new Uint8Array(4 * a.length), dv = new DataView(o.buffer); a.forEach(function (v, i) { dv.setInt32(4 * i, v, true); }); return o; }
  function f64(a) { var o = new Uint8Array(8 * a.length), dv = new DataView(o.buffer); a.forEach(function (v, i) { dv.setFloat64(8 * i, v, true); }); return o; }
  function u16(a) { var o = new Uint8Array(2 * a.length), dv = new DataView(o.buffer); a.forEach(function (v, i) { dv.setUint16(2 * i, v, true); }); return o; }
  function ascii(s) { var o = new Uint8Array(s.length); for (var i = 0; i < s.length; i++) o[i] = s.charCodeAt(i) & 0xff; return o; }
  /* value: number | string | array of rows (numbers) | { cell: array of rows of values } */
  function matrixBytes(name, value) {
    var b = new Buf(), cls, dims, body = [];
    if (typeof value === 'string') { cls = 4; dims = [value.length ? 1 : 0, value.length]; body.push(element(4, u16(value.split('').map(function (c) { return c.charCodeAt(0); })))); }
    else if (value && value.cell) {
      var R = value.cell.length, C = R ? value.cell[0].length : 0; cls = 1; dims = [R, C];
      for (var j = 0; j < C; j++) for (var i = 0; i < R; i++) body.push(matrixBytes('', value.cell[i][j]));
    } else {
      var m = typeof value === 'number' ? [[value]] : (value.length && !Array.isArray(value[0]) ? [value] : value), r = m.length, c = r ? m[0].length : 0, flat = [];
      for (var q = 0; q < c; q++) for (var p = 0; p < r; p++) flat.push(m[p][q]);
      cls = 6; dims = [r, c]; body.push(element(9, f64(flat)));
    }
    b.push(element(6, u32([cls, 0]))); b.push(element(5, i32(dims))); b.push(element(1, ascii(name)));
    body.forEach(function (x) { b.push(x); });
    return element(14, b.bytes());
  }
  /* vars: [[name, value], ...] -> Uint8Array of a MAT-file */
  function write(vars, note) {
    var b = new Buf(), head = new Uint8Array(128).fill(32), text = 'MATLAB 5.0 MAT-file, Platform: web, Created by: ' + (note || 'calibrate-camera');
    head.set(ascii(text.slice(0, 116))); head.fill(0, 116, 124); head[124] = 0x00; head[125] = 0x01; head[126] = 73; head[127] = 77;
    b.push(head); vars.forEach(function (v) { b.push(matrixBytes(v[0], v[1])); });
    return b.bytes();
  }
  return { read: read, write: write, rows: rows, plain: plain };
})();
if (typeof module !== 'undefined') module.exports = MAT;
