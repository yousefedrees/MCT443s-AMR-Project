// Lightweight zero-dependency Binary & ASCII STL loader for Three.js ES modules.
import * as THREE from './lib/three.module.min.js';

export async function loadSTL(url) {
  const res = await fetch(url);
  if (!res.ok) throw new Error(`Failed to fetch STL ${url}: ${res.status}`);
  const buf = await res.arrayBuffer();
  return parseSTL(buf);
}

export function parseSTL(buffer) {
  const view = new DataView(buffer);
  const isBinary = checkBinary(buffer, view);
  return isBinary ? parseBinary(view) : parseASCII(new TextDecoder().decode(buffer));
}

function checkBinary(buffer, view) {
  if (buffer.byteLength < 84) return false;
  const faces = view.getUint32(80, true);
  if (84 + faces * 50 === buffer.byteLength) return true;
  // Fallback header check
  const head = new Uint8Array(buffer, 0, Math.min(80, buffer.byteLength));
  let str = '';
  for (let i = 0; i < head.length; i++) str += String.fromCharCode(head[i]);
  return !str.trim().startsWith('solid');
}

function parseBinary(view) {
  const faces = view.getUint32(80, true);
  const positions = new Float32Array(faces * 9);
  const normals = new Float32Array(faces * 9);
  let off = 84;
  let ptr = 0;
  for (let i = 0; i < faces; i++) {
    const nx = view.getFloat32(off, true);
    const ny = view.getFloat32(off + 4, true);
    const nz = view.getFloat32(off + 8, true);
    off += 12;
    for (let v = 0; v < 3; v++) {
      positions[ptr] = view.getFloat32(off, true);
      positions[ptr + 1] = view.getFloat32(off + 4, true);
      positions[ptr + 2] = view.getFloat32(off + 8, true);
      normals[ptr] = nx;
      normals[ptr + 1] = ny;
      normals[ptr + 2] = nz;
      off += 12;
      ptr += 3;
    }
    off += 2; // attribute byte count
  }
  const geom = new THREE.BufferGeometry();
  geom.setAttribute('position', new THREE.BufferAttribute(positions, 3));
  geom.setAttribute('normal', new THREE.BufferAttribute(normals, 3));
  geom.computeBoundingBox();
  return geom;
}

function parseASCII(text) {
  const verts = [];
  const norms = [];
  let nx = 0, ny = 0, nz = 1;
  const lines = text.split(/\r?\n/);
  for (const raw of lines) {
    const line = raw.trim();
    if (line.startsWith('facet normal')) {
      const p = line.split(/\s+/);
      nx = parseFloat(p[2]) || 0;
      ny = parseFloat(p[3]) || 0;
      nz = parseFloat(p[4]) || 1;
    } else if (line.startsWith('vertex')) {
      const p = line.split(/\s+/);
      verts.push(parseFloat(p[1]) || 0, parseFloat(p[2]) || 0, parseFloat(p[3]) || 0);
      norms.push(nx, ny, nz);
    }
  }
  const geom = new THREE.BufferGeometry();
  geom.setAttribute('position', new THREE.Float32BufferAttribute(verts, 3));
  geom.setAttribute('normal', new THREE.Float32BufferAttribute(norms, 3));
  geom.computeBoundingBox();
  return geom;
}
