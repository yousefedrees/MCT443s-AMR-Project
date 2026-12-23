// Hyper-detailed Realistic Sculpted 3D Doctor Doom & Battleworld Castle Doom Throne.
// Uses custom 512x512 procedural PBR albedo/bump/roughness textures (battle-scarred forged steel,
// woven wool/velvet with gold embroidery, carved obsidian granite, glowing Latverian arcane sigils)
// and anatomically sculpted multi-fold geometry with live cloth-wave animation.
import * as THREE from './lib/three.module.min.js';

// ================= PROCEDURAL HIGH-RES PBR TEXTURES =================
function makeForgedSteelTextures() {
  const c = document.createElement('canvas');
  const b = document.createElement('canvas');
  c.width = b.width = 512; c.height = b.height = 512;
  const g = c.getContext('2d');
  const bg = b.getContext('2d');

  // Brushed dark titanium base
  const grad = g.createLinearGradient(0, 0, 512, 512);
  grad.addColorStop(0, '#9aa5ad');
  grad.addColorStop(0.5, '#c4cfd6');
  grad.addColorStop(1, '#7c8790');
  g.fillStyle = grad;
  g.fillRect(0, 0, 512, 512);
  bg.fillStyle = '#808080';
  bg.fillRect(0, 0, 512, 512);

  // Fine brushed directional metal micro-grain
  for (let i = 0; i < 4500; i++) {
    const x = Math.random() * 512, y = Math.random() * 512;
    const len = 10 + Math.random() * 40;
    const bright = Math.random() > 0.5;
    g.fillStyle = bright ? 'rgba(255,255,255,0.08)' : 'rgba(18,24,28,0.10)';
    g.fillRect(x, y, len, 1);
    bg.fillStyle = bright ? 'rgba(210,210,210,0.16)' : 'rgba(40,40,40,0.16)';
    bg.fillRect(x, y, len, 1);
  }
  // Engraved armor seam lines & battle scratches
  g.strokeStyle = 'rgba(20, 26, 30, 0.45)';
  bg.strokeStyle = '#262626';
  g.lineWidth = bg.lineWidth = 2;
  for (let i = 0; i < 18; i++) {
    const x = Math.random() * 512, y = Math.random() * 512;
    const dx = (Math.random() - 0.5) * 90, dy = (Math.random() - 0.5) * 50;
    g.beginPath(); g.moveTo(x, y); g.lineTo(x + dx, y + dy); g.stroke();
    bg.beginPath(); bg.moveTo(x, y); bg.lineTo(x + dx, y + dy); bg.stroke();
  }
  // Forged iron rivets along plate edges
  for (let x = 32; x < 512; x += 64) {
    for (const y of [24, 488]) {
      g.fillStyle = '#d8e3ea';
      g.beginPath(); g.arc(x, y, 5, 0, Math.PI * 2); g.fill();
      g.strokeStyle = '#1d2428'; g.lineWidth = 1.5; g.stroke();
      bg.fillStyle = '#efefef';
      bg.beginPath(); bg.arc(x, y, 5, 0, Math.PI * 2); bg.fill();
    }
  }
  const map = new THREE.CanvasTexture(c);
  const bump = new THREE.CanvasTexture(b);
  map.colorSpace = THREE.SRGBColorSpace;
  map.wrapS = map.wrapT = bump.wrapS = bump.wrapT = THREE.RepeatWrapping;
  return { map, bump };
}

function makeRoyalCloakTextures() {
  const c = document.createElement('canvas');
  const b = document.createElement('canvas');
  c.width = b.width = 512; c.height = b.height = 512;
  const g = c.getContext('2d');
  const bg = b.getContext('2d');

  // Deep weathered Latverian forest-emerald wool gradient (darker shadows in folds, weathered hem)
  const grad = g.createLinearGradient(0, 0, 0, 512);
  grad.addColorStop(0.0, '#0c4324');
  grad.addColorStop(0.55, '#0a381e');
  grad.addColorStop(0.88, '#082916');
  grad.addColorStop(1.0, '#051a0e');
  g.fillStyle = grad;
  g.fillRect(0, 0, 512, 512);
  bg.fillStyle = '#808080';
  bg.fillRect(0, 0, 512, 512);

  // Heavy medieval twill weave
  for (let y = 0; y < 512; y += 4) {
    for (let x = 0; x < 512; x += 4) {
      const n = ((x + y) % 8 === 0) ? 1 : 0;
      g.fillStyle = n ? 'rgba(26, 98, 55, 0.14)' : 'rgba(2, 10, 5, 0.16)';
      g.fillRect(x, y, 3, 3);
      bg.fillStyle = n ? '#a8a8a8' : '#585858';
      bg.fillRect(x, y, 3, 3);
    }
  }
  // Ornate antique-gold embroidered Latverian trim along lower hem & sides
  g.strokeStyle = '#c5993b';
  g.lineWidth = 7;
  g.strokeRect(10, 10, 492, 486);
  g.strokeStyle = 'rgba(218, 174, 78, 0.55)';
  g.lineWidth = 2;
  g.strokeRect(22, 22, 468, 462);

  const map = new THREE.CanvasTexture(c);
  const bump = new THREE.CanvasTexture(b);
  map.colorSpace = THREE.SRGBColorSpace;
  return { map, bump };
}

function makeDoomMaskTexture() {
  const c = document.createElement('canvas');
  c.width = 256; c.height = 256;
  const g = c.getContext('2d');
  // Forged steel shading: shadowed brow, bright sculpted cheekbones, riveted perimeter
  const grad = g.createLinearGradient(0, 0, 256, 256);
  grad.addColorStop(0, '#cfd9df');
  grad.addColorStop(0.45, '#aebac2');
  grad.addColorStop(1, '#6f7b84');
  g.fillStyle = grad;
  g.fillRect(0, 0, 256, 256);

  // Dark recessed angular brow & cheek contour lines
  g.strokeStyle = 'rgba(18, 24, 28, 0.65)';
  g.lineWidth = 4;
  g.beginPath(); g.moveTo(40, 88); g.lineTo(128, 106); g.lineTo(216, 88); g.stroke();
  g.beginPath(); g.moveTo(64, 146); g.lineTo(128, 134); g.lineTo(192, 146); g.stroke();

  // Deep shadow eye sockets
  g.fillStyle = '#070b09';
  g.beginPath(); g.moveTo(56, 98); g.lineTo(112, 112); g.lineTo(106, 130); g.lineTo(62, 122); g.closePath(); g.fill();
  g.beginPath(); g.moveTo(200, 98); g.lineTo(144, 112); g.lineTo(150, 130); g.lineTo(194, 122); g.closePath(); g.fill();

  // Menacing riveted mouthplate grill
  g.fillStyle = '#1b2226';
  g.fillRect(74, 158, 108, 56);
  g.strokeStyle = '#dfe8ee';
  g.lineWidth = 3;
  g.strokeRect(74, 158, 108, 56);
  g.fillStyle = '#050807';
  for (let i = 0; i < 6; i++) {
    g.fillRect(83 + i * 16, 166, 9, 40);
  }
  // Micro-rivets along mask border
  g.fillStyle = '#e8f0f5';
  for (let y = 32; y <= 224; y += 38) {
    for (const x of [24, 232]) {
      g.beginPath(); g.arc(x, y, 4.5, 0, Math.PI * 2); g.fill();
    }
  }
  const tex = new THREE.CanvasTexture(c);
  tex.colorSpace = THREE.SRGBColorSpace;
  return tex;
}

function makeArcaneRuneTex() {
  const c = document.createElement('canvas');
  c.width = 512; c.height = 512;
  const g = c.getContext('2d');
  g.clearRect(0, 0, 512, 512);
  g.translate(256, 256);

  // Soft emerald arcane aura
  const rad = g.createRadialGradient(0, 0, 20, 0, 0, 240);
  rad.addColorStop(0.0, 'rgba(180, 255, 220, 0.85)');
  rad.addColorStop(0.35, 'rgba(42, 255, 145, 0.35)');
  rad.addColorStop(0.85, 'rgba(20, 180, 95, 0.12)');
  rad.addColorStop(1.0, 'rgba(0, 0, 0, 0)');
  g.fillStyle = rad;
  g.beginPath(); g.arc(0, 0, 240, 0, Math.PI * 2); g.fill();

  // Concentric Doctor Doom geometric mystic rings + hexagram
  g.strokeStyle = '#9dffcf';
  g.lineWidth = 6;
  g.beginPath(); g.arc(0, 0, 215, 0, Math.PI * 2); g.stroke();
  g.lineWidth = 3;
  g.beginPath(); g.arc(0, 0, 192, 0, Math.PI * 2); g.stroke();
  g.beginPath(); g.arc(0, 0, 128, 0, Math.PI * 2); g.stroke();

  // Intersecting mystic squares/triangles
  g.strokeStyle = '#52ffa6';
  g.lineWidth = 4;
  for (let rot = 0; rot < 2; rot++) {
    g.save();
    g.rotate(rot * Math.PI / 4);
    g.strokeRect(-135, -135, 270, 270);
    g.restore();
  }
  // Arcane radial glyphs between outer rings
  g.fillStyle = '#c8ffe5';
  for (let i = 0; i < 24; i++) {
    const a = (i / 24) * Math.PI * 2;
    g.save();
    g.rotate(a);
    g.fillRect(-3, -210, 6, 14);
    g.restore();
  }

  const tex = new THREE.CanvasTexture(c);
  tex.colorSpace = THREE.SRGBColorSpace;
  return tex;
}

function makeCarvedObsidianTextures() {
  const c = document.createElement('canvas');
  const b = document.createElement('canvas');
  c.width = b.width = 512; c.height = b.height = 512;
  const g = c.getContext('2d');
  const bg = b.getContext('2d');

  g.fillStyle = '#141918';
  g.fillRect(0, 0, 512, 512);
  bg.fillStyle = '#808080';
  bg.fillRect(0, 0, 512, 512);

  for (let i = 0; i < 5500; i++) {
    const v = 14 + Math.floor(Math.random() * 26);
    g.fillStyle = `rgb(${v},${v + 3},${v + 2})`;
    g.fillRect(Math.random() * 512, Math.random() * 512, 4, 4);
    const bv = 75 + Math.floor(Math.random() * 105);
    bg.fillStyle = `rgb(${bv},${bv},${bv})`;
    bg.fillRect(Math.random() * 512, Math.random() * 512, 4, 4);
  }
  // Subtle Battleworld glowing green mineral veins in obsidian stone
  g.strokeStyle = 'rgba(56, 235, 142, 0.28)';
  g.lineWidth = 2;
  for (let i = 0; i < 8; i++) {
    let x = Math.random() * 512, y = Math.random() * 512;
    g.beginPath(); g.moveTo(x, y);
    for (let s = 0; s < 5; s++) {
      x += (Math.random() - 0.5) * 90;
      y += (Math.random() - 0.5) * 90;
      g.lineTo(x, y);
    }
    g.stroke();
  }
  const map = new THREE.CanvasTexture(c);
  const bump = new THREE.CanvasTexture(b);
  map.colorSpace = THREE.SRGBColorSpace;
  map.wrapS = map.wrapT = bump.wrapS = bump.wrapT = THREE.RepeatWrapping;
  return { map, bump };
}

let _shared = null;
function getSharedTextures() {
  if (!_shared) {
    _shared = {
      steel: makeForgedSteelTextures(),
      cloak: makeRoyalCloakTextures(),
      mask: makeDoomMaskTexture(),
      rune: makeArcaneRuneTex(),
      obsidian: makeCarvedObsidianTextures(),
    };
  }
  return _shared;
}

// ================= REALISTIC SCULPTED 3D DOCTOR DOOM =================
export function createDoctorDoom(fabricBump, flareTex) {
  const tex = getSharedTextures();
  const root = new THREE.Group();

  const steelMat = new THREE.MeshStandardMaterial({
    map: tex.steel.map, bumpMap: tex.steel.bump, bumpScale: 0.004,
    color: '#c8d4dc', roughness: 0.24, metalness: 0.94,
  });
  const gunmetalMat = new THREE.MeshStandardMaterial({
    map: tex.steel.map, bumpMap: tex.steel.bump, bumpScale: 0.005,
    color: '#465159', roughness: 0.36, metalness: 0.86,
  });
  const cloakMat = new THREE.MeshStandardMaterial({
    map: tex.cloak.map, bumpMap: tex.cloak.bump, bumpScale: 0.008,
    roughness: 0.84, metalness: 0.06, side: THREE.DoubleSide,
  });
  const tunicMat = new THREE.MeshStandardMaterial({
    color: '#0b4525', bumpMap: tex.cloak.bump, bumpScale: 0.006,
    roughness: 0.80, metalness: 0.10,
  });
  const leatherMat = new THREE.MeshStandardMaterial({ color: '#241811', roughness: 0.72, metalness: 0.12 });
  const goldMat = new THREE.MeshStandardMaterial({ color: '#cfa03c', roughness: 0.26, metalness: 0.94 });
  const maskMat = new THREE.MeshStandardMaterial({
    map: tex.mask, bumpMap: tex.steel.bump, bumpScale: 0.003,
    color: '#d8e4ec', roughness: 0.20, metalness: 0.96,
  });
  const eyeMat = new THREE.MeshBasicMaterial({ color: '#8effc8' });

  const pelvis = new THREE.Group();
  pelvis.position.z = 0.168;
  root.add(pelvis);

  // ---------------- ANATOMICALLY SCULPTED ARMORED LEGS ----------------
  function makeLeg(sideY) {
    const hip = new THREE.Group();
    hip.position.set(0, sideY, 0);

    // Sculpted Lathe armored thigh
    const thighPts = [
      new THREE.Vector2(0.018, -0.084), new THREE.Vector2(0.023, -0.055),
      new THREE.Vector2(0.026, -0.020), new THREE.Vector2(0.022, 0.0),
    ];
    const thighGeo = new THREE.LatheGeometry(thighPts, 14);
    thighGeo.rotateX(Math.PI / 2);
    const thigh = new THREE.Mesh(thighGeo, gunmetalMat);
    thigh.castShadow = true;
    hip.add(thigh);

    // Sculpted gothic knee poleyn
    const knee = new THREE.Group();
    knee.position.z = -0.084;
    const poleyn = new THREE.Mesh(new THREE.OctahedronGeometry(0.023, 1), steelMat);
    poleyn.scale.set(1.15, 0.95, 1.1);
    poleyn.position.x = 0.009;
    knee.add(poleyn);

    // Tapered forged-steel shin greave
    const shinPts = [
      new THREE.Vector2(0.016, -0.076), new THREE.Vector2(0.019, -0.045),
      new THREE.Vector2(0.023, -0.015), new THREE.Vector2(0.020, 0.0),
    ];
    const shinGeo = new THREE.LatheGeometry(shinPts, 14);
    shinGeo.rotateX(Math.PI / 2);
    const shin = new THREE.Mesh(shinGeo, steelMat);
    shin.castShadow = true;
    knee.add(shin);

    // Sculpted armored sabaton boot
    const boot = new THREE.Mesh(new THREE.BoxGeometry(0.062, 0.034, 0.024), gunmetalMat);
    boot.position.set(0.016, 0, -0.076);
    boot.castShadow = true;
    knee.add(boot);
    const toeCap = new THREE.Mesh(new THREE.SphereGeometry(0.017, 10, 8), steelMat);
    toeCap.scale.set(1.3, 0.95, 0.72);
    toeCap.position.set(0.045, 0, -0.079);
    knee.add(toeCap);

    hip.add(knee);
    pelvis.add(hip);
    return { hip, knee };
  }

  const leftLeg = makeLeg(0.034);
  const rightLeg = makeLeg(-0.034);

  // ---------------- BROAD SCULPTED TORSO & BATTLE ARMOR ----------------
  const torso = new THREE.Group();
  pelvis.add(torso);

  // Tapered heroic torso core (narrow waist -> broad muscular chest)
  const torsoPts = [
    new THREE.Vector2(0.036, 0.0), new THREE.Vector2(0.044, 0.035),
    new THREE.Vector2(0.056, 0.088), new THREE.Vector2(0.052, 0.125),
    new THREE.Vector2(0.028, 0.142),
  ];
  const torsoGeo = new THREE.LatheGeometry(torsoPts, 16);
  torsoGeo.rotateX(Math.PI / 2);
  torsoGeo.scale(0.68, 1.14, 1.0);
  const torsoMesh = new THREE.Mesh(torsoGeo, tunicMat);
  torsoMesh.castShadow = true;
  torso.add(torsoMesh);

  // Forged-steel layered breastplate cuirass
  const plateGeo = new THREE.LatheGeometry([
    new THREE.Vector2(0.045, 0.042), new THREE.Vector2(0.060, 0.095), new THREE.Vector2(0.052, 0.126),
  ], 16);
  plateGeo.rotateX(Math.PI / 2);
  plateGeo.scale(0.72, 1.12, 1.0);
  const cuirass = new THREE.Mesh(plateGeo, steelMat);
  cuirass.castShadow = true;
  torso.add(cuirass);

  // Heavy studded leather belt, holster pouches & antique gold Latverian buckle
  const belt = new THREE.Mesh(new THREE.CylinderGeometry(0.048, 0.049, 0.026, 16), leatherMat);
  belt.rotation.x = Math.PI / 2;
  belt.scale.set(0.74, 1.14, 1.0);
  belt.position.z = 0.012;
  torso.add(belt);

  const buckle = new THREE.Mesh(new THREE.BoxGeometry(0.014, 0.030, 0.024), goldMat);
  buckle.position.set(0.036, 0, 0.012);
  torso.add(buckle);

  // Draped multi-fold emerald battle tunic skirt / tabards (front & back)
  for (const [sx, rotY] of [[0.031, -0.10], [-0.031, 0.10]]) {
    const tabGeo = new THREE.PlaneGeometry(0.068, 0.115, 5, 5);
    const tp = tabGeo.attributes.position;
    for (let i = 0; i < tp.count; i++) {
      const u = tp.getX(i), v = tp.getY(i);
      const t = (0.0575 - v) / 0.115;
      tp.setZ(i, 0.005 * Math.sin(u * 90) * t);
    }
    tabGeo.computeVertexNormals();
    const tab = new THREE.Mesh(tabGeo, cloakMat);
    tab.rotation.x = Math.PI / 2;
    tab.rotation.z = Math.PI / 2;
    tab.rotation.y = rotY;
    tab.position.set(sx, 0, -0.052);
    torso.add(tab);
  }

  // Layered Gothic Steel Shoulder Pauldrons + Ornate Gold Cloak Medallions & Chain
  for (const sy of [-1, 1]) {
    const pGrp = new THREE.Group();
    for (let lame = 0; lame < 2; lame++) {
      const shell = new THREE.Mesh(
        new THREE.SphereGeometry(0.032 - lame * 0.004, 14, 10, 0, Math.PI * 2, 0, Math.PI * 0.58),
        lame === 0 ? steelMat : gunmetalMat
      );
      shell.rotation.x = Math.PI / 2 + sy * 0.35;
      shell.position.set(0, sy * (0.068 + lame * 0.008), 0.122 - lame * 0.014);
      shell.castShadow = true;
      pGrp.add(shell);
    }
    torso.add(pGrp);

    // Sculpted gold medallion clasp
    const clasp = new THREE.Mesh(new THREE.CylinderGeometry(0.017, 0.019, 0.009, 16), goldMat);
    clasp.rotation.z = Math.PI / 2;
    clasp.position.set(0.041, sy * 0.045, 0.112);
    torso.add(clasp);
  }
  const chain = new THREE.Mesh(new THREE.TorusGeometry(0.046, 0.0036, 8, 22, Math.PI), goldMat);
  chain.rotation.y = Math.PI / 2;
  chain.rotation.x = Math.PI;
  chain.position.set(0.043, 0, 0.112);
  torso.add(chain);

  // ---------------- HIGH-RES MULTI-FOLD DRAPED VELVET CAPE (LIVE CLOTH WAVE!) ----------------
  const capePivot = new THREE.Group();
  capePivot.position.set(-0.036, 0, 0.128);
  const capeGeo = new THREE.PlaneGeometry(0.18, 0.27, 14, 14);
  const baseCapePos = new Float32Array(capeGeo.attributes.position.array);
  const capeMesh = new THREE.Mesh(capeGeo, cloakMat);
  capeMesh.castShadow = true;
  capePivot.add(capeMesh);
  torso.add(capePivot);

  function updateCapeCloth(nowSec, speed, seated) {
    const pos = capeGeo.attributes.position;
    const wind = seated ? 0.12 : (0.28 + Math.min(1.1, Math.abs(speed) * 1.15));
    for (let i = 0; i < pos.count; i++) {
      const u = baseCapePos[i * 3];     // -0.09..+0.09 width
      const v = baseCapePos[i * 3 + 1]; // +0.135 top .. -0.135 hem
      const t = (0.135 - v) / 0.27;     // 0 shoulders -> 1 bottom hem
      const flareY = u * (1.0 + t * 0.78);
      // Natural vertical royal cloth pleats + travelling wind wave!
      const pleat = 0.011 * Math.cos(u * 68) * (0.25 + 0.75 * t);
      const wave = 0.018 * Math.sin(t * 7.0 - nowSec * (4.5 + wind * 3.0) + u * 16) * t * wind;
      const sweepBack = seated
        ? (-0.025 * t - 0.015 * t * t)
        : (-0.048 * t - (0.045 + wind * 0.055) * t * t);
      pos.setXYZ(i, sweepBack + pleat + wave, flareY, -t * 0.265);
    }
    pos.needsUpdate = true;
    capeGeo.computeVertexNormals();
  }
  updateCapeCloth(0, 0, false);

  // ---------------- SCULPTED DOCTOR DOOM IRON MASK & SHADOWED MEDIEVAL HOOD ----------------
  const head = new THREE.Group();
  head.position.set(0.005, 0, 0.160);
  torso.add(head);

  // Deep pitch-black inner hood shadow cavity (so ONLY the iron mask & glowing green eyes emerge!)
  const innerShadow = new THREE.Mesh(
    new THREE.SphereGeometry(0.036, 14, 12),
    new THREE.MeshBasicMaterial({ color: '#040806' })
  );
  head.add(innerShadow);

  // Sculpted contoured forged-chrome Latverian Mask facing +X (clearly visible from front!)
  const maskGeo = new THREE.CylinderGeometry(0.032, 0.025, 0.058, 22, 1, true, -Math.PI * 0.42, Math.PI * 0.84);
  maskGeo.rotateX(Math.PI / 2);
  maskGeo.rotateZ(Math.PI / 2); // Open arc faces +X (forward)!
  const maskMesh = new THREE.Mesh(maskGeo, maskMat);
  maskMesh.position.set(0.011, 0, -0.002);
  head.add(maskMesh);

  // Piercing glowing emerald eyes peering from beneath shadowed iron brow (facing +X)
  for (const sy of [-0.011, 0.011]) {
    const eye = new THREE.Mesh(new THREE.BoxGeometry(0.009, 0.012, 0.005), eyeMat);
    eye.position.set(0.041, sy, 0.006);
    eye.rotation.x = sy > 0 ? -0.18 : 0.18;
    head.add(eye);
  }

  // Sculpted Pointed Medieval Cowl Hood: gap centered at phi=PI/2 -> rotates to +X (front) so iron mask & eyes shine out!
  const hoodGeo = new THREE.SphereGeometry(0.049, 18, 14, Math.PI * 0.72, Math.PI * 1.56, 0.08, Math.PI * 0.86);
  const hp = hoodGeo.attributes.position;
  for (let i = 0; i < hp.count; i++) {
    let x = hp.getX(i), y = hp.getY(i), z = hp.getZ(i);
    // Pointed gothic hood peak trailing backward (-X after rotation)
    if (z < 0) z *= 1.32;
    if (y < -0.015) {
      x *= 1.22;
      z *= 1.15;
    }
    hp.setXYZ(i, x, y, z);
  }
  hoodGeo.computeVertexNormals();
  hoodGeo.rotateX(Math.PI / 2);
  hoodGeo.rotateZ(Math.PI / 2); // Gap at phi=0 now faces +X (front) so Doom's iron mask shines out!
  const hoodMesh = new THREE.Mesh(hoodGeo, cloakMat);
  hoodMesh.position.set(-0.003, 0, 0.006);
  hoodMesh.castShadow = true;
  head.add(hoodMesh);

  // Draped green collar mantle seamlessly joining hood to shoulders
  const mantle = new THREE.Mesh(
    new THREE.CylinderGeometry(0.044, 0.068, 0.038, 16, 1, true),
    cloakMat
  );
  mantle.rotation.x = Math.PI / 2;
  mantle.position.set(-0.004, 0, -0.024);
  head.add(mantle);

  // ---------------- ARTICULATED ARMORED ARMS & ELDRITCH PLASMA GAUNTLET ----------------
  function makeArm(sideY, isShooter) {
    const shoulder = new THREE.Group();
    shoulder.position.set(0, sideY, 0.118);

    const upper = new THREE.Mesh(new THREE.CylinderGeometry(0.019, 0.016, 0.072, 12), gunmetalMat);
    upper.rotation.x = Math.PI / 2;
    upper.position.z = -0.036;
    upper.castShadow = true;
    shoulder.add(upper);

    const elbow = new THREE.Group();
    elbow.position.z = -0.072;

    const elbowCap = new THREE.Mesh(new THREE.SphereGeometry(0.017, 10, 8), steelMat);
    elbow.add(elbowCap);

    // Flared sculpted titanium gauntlet vambrace
    const gauntGeo = new THREE.LatheGeometry([
      new THREE.Vector2(0.014, -0.068), new THREE.Vector2(0.016, -0.035), new THREE.Vector2(0.020, 0.0),
    ], 12);
    gauntGeo.rotateX(Math.PI / 2);
    const gaunt = new THREE.Mesh(gauntGeo, steelMat);
    gaunt.castShadow = true;
    elbow.add(gaunt);

    const fist = new THREE.Mesh(new THREE.SphereGeometry(0.016, 10, 8), steelMat);
    fist.scale.set(1.1, 0.9, 1.15);
    fist.position.z = -0.072;
    elbow.add(fist);

    let handMuzzle = null, handRune = null, handFlare = null;
    if (isShooter) {
      handMuzzle = new THREE.Object3D();
      handMuzzle.position.set(0, 0, -0.092);
      elbow.add(handMuzzle);

      // Detailed glowing Doctor Doom mystic geometric spell sigil spinning around his palm!
      handRune = new THREE.Mesh(
        new THREE.PlaneGeometry(0.14, 0.14),
        new THREE.MeshBasicMaterial({
          map: tex.rune, transparent: true, opacity: 0.0,
          side: THREE.DoubleSide, blending: THREE.AdditiveBlending, depthWrite: false,
        })
      );
      handRune.position.set(0, 0, -0.088);
      elbow.add(handRune);

      handFlare = new THREE.Sprite(new THREE.SpriteMaterial({
        map: flareTex, color: '#5effb0', transparent: true, opacity: 0.0,
        blending: THREE.AdditiveBlending, depthWrite: false,
      }));
      handFlare.scale.set(0.22, 0.22, 1);
      handFlare.position.set(0, 0, -0.094);
      elbow.add(handFlare);
    }

    shoulder.add(elbow);
    torso.add(shoulder);
    return { shoulder, elbow, handMuzzle, handRune, handFlare };
  }

  const leftArm = makeArm(0.072, false);
  const rightArm = makeArm(-0.072, true);

  const doomAura = new THREE.PointLight('#38ff9c', 0.85, 1.5);
  doomAura.position.set(0.08, 0, 0.26);
  root.add(doomAura);

  function setRidingPose(nowSec, speed, aimAlpha, aimYawOffset) {
    pelvis.position.set(0, 0, 0.165);
    torso.rotation.set(0, 0.07, 0);
    leftLeg.hip.rotation.set(0.14, -0.08, 0);
    leftLeg.knee.rotation.set(0, 0.14, 0);
    rightLeg.hip.rotation.set(-0.14, 0.08, 0);
    rightLeg.knee.rotation.set(0, 0.10, 0);

    leftArm.shoulder.rotation.set(0.26, -0.22, 0);
    leftArm.elbow.rotation.set(-0.34, -0.58, 0);

    const idlePitch = -0.32;
    const shootPitch = -Math.PI / 2 + 0.06;
    rightArm.shoulder.rotation.set(
      -0.14 * (1 - aimAlpha),
      idlePitch + (shootPitch - idlePitch) * aimAlpha,
      aimYawOffset * aimAlpha
    );
    rightArm.elbow.rotation.set(0, -0.35 * (1 - aimAlpha), 0);

    if (rightArm.handRune) {
      rightArm.handRune.material.opacity = aimAlpha * 0.96;
      rightArm.handRune.rotation.z = nowSec * 5.2;
      rightArm.handRune.scale.setScalar(0.55 + aimAlpha * 0.65);
    }
    if (rightArm.handFlare) {
      rightArm.handFlare.material.opacity = aimAlpha * 0.96;
      rightArm.handFlare.scale.setScalar(0.14 + aimAlpha * 0.20);
    }
    head.rotation.set(0, 0, aimYawOffset * 0.45 * aimAlpha);
    updateCapeCloth(nowSec, speed, false);
  }

  function setWalkingPose(phase, nowSec) {
    const sw = Math.sin(phase) * 0.52;
    pelvis.position.set(0, 0, 0.166 + Math.abs(Math.cos(phase)) * 0.012);
    torso.rotation.set(0, 0.08, Math.sin(phase) * 0.04);
    leftLeg.hip.rotation.set(0, sw, 0);
    leftLeg.knee.rotation.set(0, Math.max(0, -sw * 0.72), 0);
    rightLeg.hip.rotation.set(0, -sw, 0);
    rightLeg.knee.rotation.set(0, Math.max(0, sw * 0.72), 0);

    leftArm.shoulder.rotation.set(0.12, -sw * 0.42, 0);
    leftArm.elbow.rotation.set(0, -0.24, 0);
    rightArm.shoulder.rotation.set(-0.12, sw * 0.42, 0);
    rightArm.elbow.rotation.set(0, -0.24, 0);
    if (rightArm.handRune) rightArm.handRune.material.opacity = 0;
    if (rightArm.handFlare) rightArm.handFlare.material.opacity = 0;
    head.rotation.set(0, 0, 0);
    updateCapeCloth(nowSec, 0.45, false);
  }

  function setSittingPose(sitAlpha, nowSec) {
    const s = Math.max(0, Math.min(1, sitAlpha));
    pelvis.position.set(0, 0, 0.166 - s * 0.052);
    torso.rotation.set(0, -0.06 * s, 0);

    leftLeg.hip.rotation.set(0.08 * s, -1.48 * s, 0);
    leftLeg.knee.rotation.set(0, 1.46 * s, 0);
    rightLeg.hip.rotation.set(-0.08 * s, -1.48 * s, 0);
    rightLeg.knee.rotation.set(0, 1.46 * s, 0);

    leftArm.shoulder.rotation.set(0.28 * s, -0.45 * s, 0);
    leftArm.elbow.rotation.set(-0.18 * s, -0.88 * s, 0);
    rightArm.shoulder.rotation.set(-0.28 * s, -0.45 * s, 0);
    rightArm.elbow.rotation.set(0.18 * s, -0.88 * s, 0);

    head.rotation.set(0, -0.05 * s, 0.07 * Math.sin(nowSec * 1.0) * s);
    if (rightArm.handRune) {
      rightArm.handRune.material.opacity = s * 0.55;
      rightArm.handRune.rotation.z = nowSec * 2.0;
      rightArm.handRune.scale.setScalar(0.65);
    }
    if (rightArm.handFlare) {
      rightArm.handFlare.material.opacity = s * 0.45;
      rightArm.handFlare.scale.setScalar(0.11);
    }
    updateCapeCloth(nowSec, 0.0, true);
  }

  return { root, rightArm, setRidingPose, setWalkingPose, setSittingPose };
}

// ================= BATTLEWORLD CASTLE DOOM OBSIDIAN & YGGDRASIL THRONE =================
export function createLatverianThrone(fabricBump, flareTex) {
  const tex = getSharedTextures();
  const group = new THREE.Group();

  const stoneMat = new THREE.MeshStandardMaterial({
    map: tex.obsidian.map, bumpMap: tex.obsidian.bump, bumpScale: 0.012,
    roughness: 0.72, metalness: 0.24,
  });
  const ironMat = new THREE.MeshStandardMaterial({
    map: tex.steel.map, bumpMap: tex.steel.bump, bumpScale: 0.005,
    color: '#2a3330', roughness: 0.34, metalness: 0.88,
  });
  const velvetMat = new THREE.MeshStandardMaterial({
    map: tex.cloak.map, bumpMap: tex.cloak.bump, bumpScale: 0.008,
    roughness: 0.84, metalness: 0.08,
  });
  const goldMat = new THREE.MeshStandardMaterial({ color: '#d4a43f', roughness: 0.24, metalness: 0.94 });
  const rootGlowMat = new THREE.MeshStandardMaterial({
    color: '#183d28', emissive: '#22e883', emissiveIntensity: 0.65, roughness: 0.4, metalness: 0.6,
  });

  // 3-tier carved obsidian stone dais with glowing emerald hairline inlay trim
  const tiers = [
    [1.02, 1.20, 0.044, 0.08, 0.022],
    [0.78, 0.94, 0.044, 0.16, 0.066],
    [0.54, 0.70, 0.044, 0.24, 0.110],
  ];
  for (const [dx, dy, dz, ox, oz] of tiers) {
    const step = new THREE.Mesh(new THREE.BoxGeometry(dx, dy, dz), stoneMat);
    step.position.set(ox, 0, oz);
    step.receiveShadow = true;
    step.castShadow = true;
    group.add(step);

    // Thin glowing Battleworld energy seam on front lip of each obsidian step
    const seam = new THREE.Mesh(
      new THREE.BoxGeometry(0.008, dy * 0.92, 0.006),
      new THREE.MeshBasicMaterial({ color: '#42ff9e' })
    );
    seam.position.set(ox - dx / 2, 0, oz + dz / 2 - 0.004);
    group.add(seam);
  }

  // Throne seated on top of the 3rd obsidian step (z = 0.132)
  const throne = new THREE.Group();
  throne.position.set(0.26, 0, 0.132);
  group.add(throne);

  // Carved obsidian & forged iron pedestal + royal tufted emerald cushion
  const base = new THREE.Mesh(new THREE.BoxGeometry(0.26, 0.30, 0.108), stoneMat);
  base.position.z = 0.054;
  base.castShadow = true;
  throne.add(base);

  const cushion = new THREE.Mesh(new THREE.BoxGeometry(0.22, 0.24, 0.032), velvetMat);
  cushion.position.set(-0.005, 0, 0.118);
  throne.add(cushion);

  // Sculpted Gothic Iron Armrests with antique gold finial caps
  for (const sy of [-0.155, 0.155]) {
    const arm = new THREE.Mesh(new THREE.BoxGeometry(0.28, 0.048, 0.19), ironMat);
    arm.position.set(-0.01, sy, 0.138);
    arm.castShadow = true;
    throne.add(arm);

    const goldTop = new THREE.Mesh(new THREE.BoxGeometry(0.29, 0.054, 0.015), goldMat);
    goldTop.position.set(-0.01, sy, 0.236);
    throne.add(goldTop);
  }

  // Towering Gothic Forged-Iron Backrest + Tufted Velvet + Jagged Crown Spires
  const backMain = new THREE.Mesh(new THREE.BoxGeometry(0.06, 0.33, 0.62), ironMat);
  backMain.position.set(0.11, 0, 0.35);
  backMain.castShadow = true;
  throne.add(backMain);

  const backVelvet = new THREE.Mesh(new THREE.BoxGeometry(0.018, 0.24, 0.48), velvetMat);
  backVelvet.position.set(0.074, 0, 0.35);
  throne.add(backVelvet);

  const spireSpecs = [[-0.15, 0.74, 0.22], [-0.08, 0.80, 0.28], [0, 0.88, 0.36], [0.08, 0.80, 0.28], [0.15, 0.74, 0.22]];
  for (const [sy, sz, sh] of spireSpecs) {
    const spire = new THREE.Mesh(new THREE.ConeGeometry(0.025, sh, 4), ironMat);
    spire.rotation.x = Math.PI / 2;
    spire.position.set(0.11, sy, sz);
    spire.castShadow = true;
    throne.add(spire);
  }

  // Battleworld Yggdrasil-inspired twisted glowing emerald energy branches arching behind the throne!
  for (const sy of [-1, 1]) {
    const curve = new THREE.CatmullRomCurve3([
      new THREE.Vector3(0.15, sy * 0.10, 0.05),
      new THREE.Vector3(0.18, sy * 0.32, 0.34),
      new THREE.Vector3(0.12, sy * 0.46, 0.68),
      new THREE.Vector3(0.06, sy * 0.24, 0.96),
    ]);
    const branch = new THREE.Mesh(new THREE.TubeGeometry(curve, 18, 0.018, 8, false), rootGlowMat);
    throne.add(branch);
  }

  // Spinning Holographic Latverian Mystic Halo behind the Throne Crown
  const throneHalo = new THREE.Mesh(
    new THREE.PlaneGeometry(0.72, 0.72),
    new THREE.MeshBasicMaterial({
      map: tex.rune, transparent: true, opacity: 0.45,
      side: THREE.DoubleSide, blending: THREE.AdditiveBlending, depthWrite: false,
    })
  );
  throneHalo.rotation.y = Math.PI / 2;
  throneHalo.position.set(0.16, 0, 0.56);
  throne.add(throneHalo);

  // Engraved Gold Latverian Crest Emblem above Doom's head
  const crest = new THREE.Mesh(new THREE.OctahedronGeometry(0.052, 0), goldMat);
  crest.scale.set(0.35, 1.0, 1.3);
  crest.position.set(0.068, 0, 0.54);
  throne.add(crest);

  // Twin Obsidian Fire Braziers with soft realistic glowing arcane fire sprites (zero blocky cones!)
  const braziers = [];
  for (const sy of [-0.52, 0.52]) {
    const bGrp = new THREE.Group();
    const ped = new THREE.Mesh(new THREE.CylinderGeometry(0.058, 0.088, 0.30, 10), stoneMat);
    ped.rotation.x = Math.PI / 2;
    ped.position.z = 0.15;
    bGrp.add(ped);

    const bowl = new THREE.Mesh(new THREE.CylinderGeometry(0.105, 0.052, 0.075, 12), ironMat);
    bowl.rotation.x = Math.PI / 2;
    bowl.position.z = 0.32;
    bGrp.add(bowl);

    // Hot white-emerald core flame sprite + outer volumetric emerald fire plume
    const flame = new THREE.Sprite(new THREE.SpriteMaterial({
      map: flareTex, color: '#d6ffea', transparent: true, opacity: 0.92,
      blending: THREE.AdditiveBlending, depthWrite: false,
    }));
    flame.scale.set(0.18, 0.30, 1);
    flame.position.z = 0.43;
    bGrp.add(flame);

    const glow = new THREE.Sprite(new THREE.SpriteMaterial({
      map: flareTex, color: '#28ff92', transparent: true, opacity: 0.72,
      blending: THREE.AdditiveBlending, depthWrite: false,
    }));
    glow.scale.set(0.46, 0.52, 1);
    glow.position.z = 0.46;
    bGrp.add(glow);

    bGrp.position.set(-0.08, sy, 0);
    group.add(bGrp);
    braziers.push({ flame, glow });
  }

  // Dramatic front-key + overhead royal spotlight lighting up Doctor Doom's chrome mask on the throne!
  const throneLight = new THREE.PointLight('#6effb8', 1.8, 3.6);
  throneLight.position.set(-0.38, 0, 0.88);
  group.add(throneLight);

  const maskKeyLight = new THREE.PointLight('#eef8ff', 1.25, 2.2);
  maskKeyLight.position.set(-0.42, 0.18, 0.58);
  group.add(maskKeyLight);

  return {
    group,
    braziers,
    throneLight,
    throneHalo,
    seatLocal: new THREE.Vector3(0.22, 0, 0.258),
  };
}
