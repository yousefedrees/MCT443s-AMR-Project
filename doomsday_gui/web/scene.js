// Realistic Avengers: Doomsday 3D Arena + Real 4WD SolidWorks CAD Robot + Cinematic Doctor Doom Laser VFX.
// Features:
//  - Photorealistic 360° Latverian Citadel stormy twilight skybox + PMREM PBR reflections
//  - Weathered wet basalt asphalt road & stone courtyard with procedural bump & roughness maps
//  - Actual 4WD SolidWorks STL CAD meshes with realistic metallic/rubber PBR + sculpted Doom iron mask & velvet cloak
//  - Live-action Avengers: Doomsday characters grounded on the road with contact shadows & camera-facing tracking
//  - Cinematic volumetric plasma laser beam, lightning filaments, lens flares, smoke clouds & bouncing sparks!
import * as THREE from './lib/three.module.min.js';
import { OrbitControls } from './lib/OrbitControls.js';
import { loadSTL } from './stl_loader.js';
import { createHeroObstacle, getHeroById, ROSTER } from './characters.js';
import { createDoctorDoom, createLatverianThrone } from './doom_rider.js';

const WHEEL_R = 0.042;
const WHEEL_SEP = 0.257;
const WHEEL_X = 0.090;
const WHEEL_Y = 0.1285;
const CAM_PIVOT = [0.1565, 0.0, 0.1765];
const CAM_TILT = (30 * Math.PI) / 180;
const DOOM_DECK_Z = 0.1695; // Exact top acrylic plate Z above ground from URDF properties.xacro

// ================= REALISTIC PROCEDURAL PBR TEXTURES =================
function makeBasaltFloorTextures(doomsday) {
  const size = 512;
  const colC = document.createElement('canvas');
  const bumpC = document.createElement('canvas');
  const emC = document.createElement('canvas');
  colC.width = bumpC.width = emC.width = size;
  colC.height = bumpC.height = emC.height = size;
  const g = colC.getContext('2d');
  const bg = bumpC.getContext('2d');
  const eg = emC.getContext('2d');

  eg.fillStyle = '#000000';
  eg.fillRect(0, 0, size, size);

  if (doomsday) {
    // Battleworld fractured volcanic obsidian crust with glowing emerald reality fissures!
    g.fillStyle = '#0b100e';
    g.fillRect(0, 0, size, size);
    bg.fillStyle = '#808080';
    bg.fillRect(0, 0, size, size);

    for (let i = 0; i < 7500; i++) {
      const x = Math.random() * size, y = Math.random() * size;
      const w = 1 + Math.random() * 5, h = 1 + Math.random() * 5;
      const v = 10 + Math.floor(Math.random() * 20);
      g.fillStyle = `rgb(${v}, ${v + 4}, ${v + 2})`;
      g.fillRect(x, y, w, h);
      const bv = 85 + Math.floor(Math.random() * 90);
      bg.fillStyle = `rgb(${bv},${bv},${bv})`;
      bg.fillRect(x, y, w, h);
    }
    // Deep volcanic basalt fractures + subtle glowing emerald reality seams
    const fissures = [
      [[0, 64], [110, 92], [210, 48], [340, 118], [512, 64]],
      [[0, 290], [140, 240], [275, 325], [410, 265], [512, 290]],
      [[180, 0], [150, 145], [220, 295], [160, 420], [180, 512]],
      [[390, 0], [420, 160], [360, 310], [415, 440], [390, 512]],
    ];
    for (const pts of fissures) {
      // Dark canyon crack
      g.strokeStyle = '#030504';
      g.lineWidth = 7;
      bg.strokeStyle = '#101010';
      bg.lineWidth = 9;
      g.beginPath(); bg.beginPath();
      pts.forEach(([x, y], i) => {
        if (i === 0) { g.moveTo(x, y); bg.moveTo(x, y); }
        else { g.lineTo(x, y); bg.lineTo(x, y); }
      });
      g.stroke(); bg.stroke();

      // Glowing molten emerald multiversal vein inside crack
      eg.strokeStyle = 'rgba(42, 245, 138, 0.72)';
      eg.lineWidth = 2.5;
      eg.beginPath();
      pts.forEach(([x, y], i) => (i === 0 ? eg.moveTo(x, y) : eg.lineTo(x, y)));
      eg.stroke();
    }
  } else {
    g.fillStyle = '#d4d9dc';
    g.fillRect(0, 0, size, size);
    bg.fillStyle = '#808080';
    bg.fillRect(0, 0, size, size);
    for (let i = 0; i < 3000; i++) {
      const v = 200 + Math.floor(Math.random() * 20);
      g.fillStyle = `rgb(${v},${v + 2},${v + 4})`;
      g.fillRect(Math.random() * size, Math.random() * size, 3, 3);
    }
    g.strokeStyle = 'rgba(95, 108, 118, 0.22)';
    g.lineWidth = 2;
    for (let i = 0; i <= size; i += 128) {
      g.beginPath(); g.moveTo(i, 0); g.lineTo(i, size); g.stroke();
      g.beginPath(); g.moveTo(0, i); g.lineTo(size, i); g.stroke();
    }
  }

  const map = new THREE.CanvasTexture(colC);
  const bump = new THREE.CanvasTexture(bumpC);
  const emissive = new THREE.CanvasTexture(emC);
  for (const t of [map, bump, emissive]) {
    t.wrapS = t.wrapT = THREE.RepeatWrapping;
    t.repeat.set(22, 22);
    t.anisotropy = 8;
  }
  map.colorSpace = THREE.SRGBColorSpace;
  emissive.colorSpace = THREE.SRGBColorSpace;
  return { map, bump, emissive };
}

function makeAsphaltTextures(doomsday) {
  const c = document.createElement('canvas');
  const b = document.createElement('canvas');
  c.width = b.width = 512;
  c.height = b.height = 512;
  const g = c.getContext('2d');
  const bg = b.getContext('2d');

  g.fillStyle = doomsday ? '#151918' : '#e6eaec';
  g.fillRect(0, 0, 512, 512);
  bg.fillStyle = '#808080';
  bg.fillRect(0, 0, 512, 512);

  // Realistic asphalt aggregate grit
  for (let i = 0; i < 12000; i++) {
    const x = Math.random() * 512, y = Math.random() * 512;
    const v = doomsday ? (14 + Math.floor(Math.random() * 28)) : (215 + Math.floor(Math.random() * 25));
    g.fillStyle = `rgb(${v},${v + (doomsday ? 2 : 0)},${v + (doomsday ? 1 : 0)})`;
    g.fillRect(x, y, 2, 2);
    const bv = 75 + Math.floor(Math.random() * 110);
    bg.fillStyle = `rgb(${bv},${bv},${bv})`;
    bg.fillRect(x, y, 2, 2);
  }
  // Subtle wheel wear tracks along +X
  if (doomsday) {
    for (const ty of [110, 175, 335, 400]) {
      const grad = g.createLinearGradient(0, ty - 28, 0, ty + 28);
      grad.addColorStop(0, 'rgba(0,0,0,0)');
      grad.addColorStop(0.5, 'rgba(40, 62, 52, 0.14)');
      grad.addColorStop(1, 'rgba(0,0,0,0)');
      g.fillStyle = grad;
      g.fillRect(0, ty - 28, 512, 56);
    }
  }
  const map = new THREE.CanvasTexture(c);
  const bump = new THREE.CanvasTexture(b);
  for (const t of [map, bump]) {
    t.wrapS = t.wrapT = THREE.RepeatWrapping;
    t.repeat.set(12, 1);
    t.anisotropy = 8;
  }
  map.colorSpace = THREE.SRGBColorSpace;
  return { map, bump };
}

function makeFabricBumpTexture() {
  const c = document.createElement('canvas');
  c.width = 128; c.height = 128;
  const g = c.getContext('2d');
  g.fillStyle = '#808080';
  g.fillRect(0, 0, 128, 128);
  for (let y = 0; y < 128; y += 3) {
    for (let x = 0; x < 128; x += 3) {
      const v = ((x + y) % 6 === 0) ? 165 : 95;
      g.fillStyle = `rgb(${v},${v},${v})`;
      g.fillRect(x, y, 2, 2);
    }
  }
  const tex = new THREE.CanvasTexture(c);
  tex.wrapS = tex.wrapT = THREE.RepeatWrapping;
  tex.repeat.set(6, 6);
  return tex;
}

function makeSoftGlowTex(innerHex, midHex) {
  const c = document.createElement('canvas');
  c.width = 128; c.height = 128;
  const g = c.getContext('2d');
  const r = g.createRadialGradient(64, 64, 2, 64, 64, 62);
  r.addColorStop(0.0, innerHex);
  r.addColorStop(0.32, midHex);
  r.addColorStop(1.0, 'rgba(0, 0, 0, 0)');
  g.fillStyle = r;
  g.fillRect(0, 0, 128, 128);
  const tex = new THREE.CanvasTexture(c);
  tex.colorSpace = THREE.SRGBColorSpace;
  return tex;
}

function makeFinishBannerTex(doomsday) {
  const c = document.createElement('canvas');
  c.width = 512; c.height = 112;
  const g = c.getContext('2d');
  g.fillStyle = doomsday ? '#0b120f' : '#1f2328';
  g.fillRect(0, 0, 512, 112);
  g.strokeStyle = doomsday ? '#34d484' : '#f3c21b';
  g.lineWidth = 6;
  g.strokeRect(5, 5, 502, 102);
  g.fillStyle = doomsday ? '#b8ffdb' : '#f3c21b';
  g.font = '700 44px "Barlow Semi Condensed", sans-serif';
  g.textAlign = 'center';
  g.textBaseline = 'middle';
  g.fillText(doomsday ? 'LATVERIA · DOOMSDAY FINISH' : 'FINISH · 10.02 M', 256, 58);
  const tex = new THREE.CanvasTexture(c);
  tex.colorSpace = THREE.SRGBColorSpace;
  return tex;
}

function makeDistanceBadge(label, doomsday) {
  const c = document.createElement('canvas');
  c.width = 128; c.height = 56;
  const g = c.getContext('2d');
  g.fillStyle = doomsday ? 'rgba(12, 18, 15, 0.88)' : 'rgba(245, 248, 250, 0.92)';
  g.fillRect(4, 4, 120, 48);
  g.strokeStyle = doomsday ? 'rgba(72, 224, 146, 0.55)' : '#444';
  g.lineWidth = 2;
  g.strokeRect(4, 4, 120, 48);
  g.fillStyle = doomsday ? '#a8ffd0' : '#1b1f23';
  g.font = '700 26px "JetBrains Mono", monospace';
  g.textAlign = 'center';
  g.textBaseline = 'middle';
  g.fillText(label, 64, 30);
  const tex = new THREE.CanvasTexture(c);
  tex.colorSpace = THREE.SRGBColorSpace;
  return new THREE.Mesh(
    new THREE.PlaneGeometry(0.24, 0.11),
    new THREE.MeshBasicMaterial({ map: tex, transparent: true })
  );
}

export class DoomsdayScene {
  constructor(canvas, onLaserKill, onThroneSeated) {
    this.canvas = canvas;
    this.onLaserKill = onLaserKill || (() => {});
    this.onThroneSeated = onThroneSeated || (() => {});
    this.theme = 'doomsday';
    this.view = 'behind';
    this.heroSlots = ['thor', 'cap'];
    this.goal = 10.02;
    this.task = 2;

    this.gl = new THREE.WebGLRenderer({ canvas, antialias: true, powerPreference: 'high-performance' });
    this.gl.shadowMap.enabled = false; // Disable heavy 110k-tri STL shadow pass for silky 60 FPS!
    this.gl.toneMapping = THREE.ACESFilmicToneMapping;
    this.gl.toneMappingExposure = 1.12;

    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color('#09110e');
    this.scene.fog = new THREE.FogExp2('#0c1713', 0.036);

    // Load photorealistic 360° Latverian Citadel twilight panorama & generate PBR environment reflections!
    this.pmrem = new THREE.PMREMGenerator(this.gl);
    this.doomSkyTex = null;
    this.doomEnvTex = null;
    new THREE.TextureLoader().load('/assets/skybox_doomsday.jpg', tex => {
      tex.mapping = THREE.EquirectangularReflectionMapping;
      tex.colorSpace = THREE.SRGBColorSpace;
      this.doomSkyTex = tex;
      this.doomEnvTex = this.pmrem.fromEquirectangular(tex).texture;
      if (this.theme === 'doomsday') {
        this.scene.background = this.doomSkyTex;
        this.scene.environment = this.doomEnvTex;
      }
    });

    this.cam = new THREE.PerspectiveCamera(42, 1.6, 0.05, 130);
    this.controls = new OrbitControls(this.cam, canvas);
    this.controls.enableDamping = true;
    this.controls.dampingFactor = 0.08;
    this.controls.maxPolarAngle = Math.PI * 0.482;
    this.controls.minDistance = 0.45;
    this.controls.maxDistance = 32;

    // ROS Z-up root container
    this.world = new THREE.Group();
    this.world.rotation.x = -Math.PI / 2;
    this.scene.add(this.world);

    // Cinematic 3-point + storm rim lighting
    this.hemi = new THREE.HemisphereLight('#82c8b0', '#0c1411', 1.05);
    this.scene.add(this.hemi);

    this.sun = new THREE.DirectionalLight('#e6f5ee', 2.4);
    this.sun.position.set(-2.5, 6.5, 3.5);
    this.sun.castShadow = true;
    this.sun.shadow.mapSize.set(2048, 2048);
    this.sun.shadow.bias = -0.0004;
    this.sun.shadow.camera.left = -4.5;
    this.sun.shadow.camera.right = 4.5;
    this.sun.shadow.camera.top = 4.5;
    this.sun.shadow.camera.bottom = -4.5;
    this.sun.shadow.camera.near = 0.5;
    this.sun.shadow.camera.far = 22;
    this.scene.add(this.sun);
    this.scene.add(this.sun.target);

    this.rimLight = new THREE.DirectionalLight('#42e897', 1.1);
    this.rimLight.position.set(16, 4.5, -5);
    this.scene.add(this.rimLight);

    // Textured Basalt / Lab Courtyard Floor
    this.doomFloor = makeBasaltFloorTextures(true);
    this.labFloor = makeBasaltFloorTextures(false);
    this.doomAsphalt = makeAsphaltTextures(true);
    this.labAsphalt = makeAsphaltTextures(false);
    this.fabricBump = makeFabricBumpTexture();
    this.flareTex = makeSoftGlowTex('rgba(230,255,244,1)', 'rgba(42,255,148,0.55)');
    this.smokeTex = makeSoftGlowTex('rgba(36,48,42,0.65)', 'rgba(14,22,18,0.28)');

    this.floor = new THREE.Mesh(
      new THREE.PlaneGeometry(95, 95),
      new THREE.MeshStandardMaterial({
        map: this.doomFloor.map,
        bumpMap: this.doomFloor.bump,
        bumpScale: 0.022,
        emissive: new THREE.Color('#28f08a'),
        emissiveMap: this.doomFloor.emissive,
        emissiveIntensity: 0.85,
        roughness: 0.56,
        metalness: 0.20,
      })
    );
    this.floor.receiveShadow = true;
    this.world.add(this.floor);

    this.sceneryGroup = new THREE.Group();
    this.world.add(this.sceneryGroup);
    this.trackGroup = new THREE.Group();
    this.world.add(this.trackGroup);
    this.obstacleGroup = new THREE.Group();
    this.world.add(this.obstacleGroup);
    this.wallGroup = new THREE.Group();
    this.world.add(this.wallGroup);
    this.vfxGroup = new THREE.Group();
    this.world.add(this.vfxGroup);

    this.at = { x: 0, y: -0.2, th: 0 };
    this.want = { x: 0, y: -0.2, th: 0 };
    this.jump = true;
    this.robotV = 0;

    // Glowing path ribbon
    this.trailGeom = new THREE.BufferGeometry();
    this.trailLine = new THREE.Line(
      this.trailGeom,
      new THREE.LineBasicMaterial({ color: '#45ffa2', transparent: true, opacity: 0.85 })
    );
    this.world.add(this.trailLine);

    this.gotoBeacon = this._buildGotoBeacon();
    this.gotoBeacon.visible = false;
    this.world.add(this.gotoBeacon);

    this.obsMap = new Map();
    this.lastObsKey = '';
    this.lastLaserSeq = 0;
    this.lastWallCount = -1;

    this.activeLasers = [];
    this.activeBursts = [];
    this.activeSmoke = [];
    this.shakeTime = 0;

    // Articulated Doctor Doom rider + Latverian Throne state
    this.doom = createDoctorDoom(this.fabricBump, this.flareTex);
    this.world.add(this.doom.root);
    this.throne = createLatverianThrone(this.fabricBump, this.flareTex);
    this.world.add(this.throne.group);

    this.doomMode = 'riding'; // 'riding' | 'throne'
    this.doomAimTimer = 0;
    this.doomAimTarget = null;
    this.throneT = 0;
    this.throneSeatedFired = false;
    this.throneStart = null;
    this.lastRunState = 'IDLE';

    this._buildScenery();
    this._buildTrack(2, 10.02);
    this._buildRobot();
    this.setTheme('doomsday');
    this.setView('behind');
    this.resize();
  }

  _buildGotoBeacon() {
    const g = new THREE.Group();
    const ring = new THREE.Mesh(
      new THREE.RingGeometry(0.07, 0.11, 28),
      new THREE.MeshBasicMaterial({ color: '#45ffa2', side: THREE.DoubleSide, transparent: true, opacity: 0.85 })
    );
    ring.position.z = 0.01;
    g.add(ring);
    const pillar = new THREE.Mesh(
      new THREE.CylinderGeometry(0.01, 0.01, 0.45, 10),
      new THREE.MeshBasicMaterial({ color: '#45ffa2', transparent: true, opacity: 0.45 })
    );
    pillar.rotation.x = Math.PI / 2;
    pillar.position.z = 0.23;
    g.add(pillar);
    return g;
  }

  _buildScenery() {
    this.sceneryGroup.clear();
    this.floatingMonoliths = [];
    this.skyRifts = [];
    this.emberField = null;

    const iron = new THREE.MeshStandardMaterial({ color: '#1b2220', roughness: 0.44, metalness: 0.80 });
    const stone = new THREE.MeshStandardMaterial({
      map: this.doomFloor.map, bumpMap: this.doomFloor.bump, bumpScale: 0.018,
      color: '#202825', roughness: 0.82, metalness: 0.16,
    });
    const monolithMat = new THREE.MeshStandardMaterial({
      map: this.doomFloor.map, bumpMap: this.doomFloor.bump, bumpScale: 0.025,
      emissive: '#22e883', emissiveMap: this.doomFloor.emissive, emissiveIntensity: 0.95,
      color: '#1b2421', roughness: 0.72, metalness: 0.30,
    });
    const lanternMat = new THREE.MeshBasicMaterial({ color: '#8effc8' });

    // 1. Weathered Iron & Obsidian Causeway Lantern Bollards
    for (let x = 0; x <= 10; x += 2.5) {
      for (const sy of [-1.42, 1.42]) {
        const grp = new THREE.Group();
        const plinth = new THREE.Mesh(new THREE.BoxGeometry(0.22, 0.22, 0.14), stone);
        plinth.position.z = 0.07;
        plinth.castShadow = true;
        grp.add(plinth);

        const shaft = new THREE.Mesh(new THREE.CylinderGeometry(0.030, 0.046, 0.56, 8), iron);
        shaft.rotation.x = Math.PI / 2;
        shaft.position.z = 0.42;
        shaft.castShadow = true;
        grp.add(shaft);

        const lantern = new THREE.Mesh(new THREE.CylinderGeometry(0.040, 0.034, 0.09, 6), lanternMat);
        lantern.rotation.x = Math.PI / 2;
        lantern.position.z = 0.74;
        grp.add(lantern);

        const cap = new THREE.Mesh(new THREE.ConeGeometry(0.068, 0.09, 6), iron);
        cap.rotation.x = Math.PI / 2;
        cap.position.z = 0.82;
        grp.add(cap);

        const halo = new THREE.Sprite(new THREE.SpriteMaterial({
          map: this.flareTex, color: '#38ff9c', transparent: true, opacity: 0.52,
          blending: THREE.AdditiveBlending, depthWrite: false,
        }));
        halo.scale.set(0.32, 0.32, 1);
        halo.position.z = 0.74;
        grp.add(halo);

        grp.position.set(x, sy, 0);
        this.sceneryGroup.add(grp);
      }
    }

    // 2. Jagged Battleworld Shattered Basalt Spires & Castle Doom Cathedral Buttresses flanking the valley
    const cliffSpires = [
      [-1.5, 4.2, 2.8, 0.9], [2.2, 4.6, 4.2, 1.1], [6.4, 4.4, 5.2, 1.2], [11.8, 4.0, 6.4, 1.3],
      [-1.2, -4.4, 2.6, 0.9], [3.0, -4.8, 3.8, 1.0], [7.4, -4.5, 4.9, 1.2], [12.4, -3.9, 6.0, 1.3],
      [15.2, 2.4, 7.2, 1.5], [15.2, -2.4, 7.2, 1.5],
    ];
    for (const [cx, cy, h, r] of cliffSpires) {
      const spire = new THREE.Mesh(new THREE.ConeGeometry(r, h, 5), monolithMat);
      spire.rotation.x = Math.PI / 2;
      spire.rotation.z = (cx * 1.7) % Math.PI;
      spire.position.set(cx, cy, h * 0.45);
      this.sceneryGroup.add(spire);
    }

    // 3. Floating Shattered Multiversal Obsidian Monoliths suspended in Battleworld gravity!
    const floaters = [
      [1.8, 2.7, 2.1, 0.42], [4.8, -2.9, 2.5, 0.52], [7.6, 3.1, 2.8, 0.48],
      [9.4, -2.6, 2.3, 0.40], [13.2, 2.9, 3.4, 0.65], [13.6, -3.1, 3.1, 0.58],
    ];
    for (const [fx, fy, fz, sc] of floaters) {
      const rock = new THREE.Mesh(new THREE.DodecahedronGeometry(sc, 0), monolithMat);
      rock.scale.set(0.85, 0.95, 1.65);
      rock.position.set(fx, fy, fz);
      rock.userData = { baseZ: fz, phase: fx * 0.9 + fy };
      this.sceneryGroup.add(rock);
      this.floatingMonoliths.push(rock);
    }

    // 4. Multiversal Reality Rift Tears pulsing in the stormy sky behind Castle Doom!
    function makeRiftTex() {
      const c = document.createElement('canvas');
      c.width = 512; c.height = 256;
      const g = c.getContext('2d');
      g.clearRect(0, 0, 512, 256);
      // Soft emerald outer tear aura
      g.shadowColor = '#38ff9c';
      g.shadowBlur = 32;
      g.strokeStyle = 'rgba(72, 255, 165, 0.78)';
      g.lineWidth = 14;
      g.beginPath();
      g.moveTo(30, 145); g.lineTo(130, 108); g.lineTo(220, 134); g.lineTo(315, 86); g.lineTo(410, 118); g.lineTo(485, 96);
      g.stroke();
      // Blinding white-mint reality tear core
      g.shadowBlur = 12;
      g.strokeStyle = '#eefff7';
      g.lineWidth = 4;
      g.stroke();
      const t = new THREE.CanvasTexture(c);
      t.colorSpace = THREE.SRGBColorSpace;
      return t;
    }
    const riftTex = makeRiftTex();
    const rifts = [
      [17.5, -2.2, 5.2, 5.6, 2.4, 0.14],
      [18.2, 2.8, 6.0, 6.2, 2.6, -0.18],
    ];
    for (const [rx, ry, rz, rw, rh, tilt] of rifts) {
      const sp = new THREE.Mesh(
        new THREE.PlaneGeometry(rw, rh),
        new THREE.MeshBasicMaterial({
          map: riftTex, transparent: true, opacity: 0.78,
          side: THREE.DoubleSide, blending: THREE.AdditiveBlending, depthWrite: false,
        })
      );
      sp.rotation.x = Math.PI / 2;
      sp.rotation.y = Math.PI / 2;
      sp.rotation.z = tilt;
      sp.position.set(rx, ry, rz);
      this.sceneryGroup.add(sp);
      this.skyRifts.push(sp);
    }

    // 5. Low-Lying Battleworld Volumetric Mist Drifting Across the Fractured Basalt Valley
    for (let i = 0; i < 18; i++) {
      const side = i % 2 === 0 ? 1 : -1;
      const mx = -1 + (i * 0.82);
      const my = side * (1.8 + (i % 3) * 0.9);
      const mist = new THREE.Sprite(new THREE.SpriteMaterial({
        map: this.smokeTex, color: '#244d38', transparent: true, opacity: 0.28, depthWrite: false,
      }));
      mist.position.set(mx, my, 0.35 + (i % 3) * 0.18);
      mist.scale.set(2.4 + (i % 3) * 0.8, 1.2, 1);
      this.sceneryGroup.add(mist);
    }

    // 6. 260 Floating Battleworld Ash & Emerald Dimensional Ember Particles drifting through the air!
    const eCount = 260;
    const ePos = new Float32Array(eCount * 3);
    const eSpd = [];
    for (let i = 0; i < eCount; i++) {
      ePos[i * 3] = -2 + Math.random() * 17;
      ePos[i * 3 + 1] = (Math.random() - 0.5) * 9.0;
      ePos[i * 3 + 2] = 0.15 + Math.random() * 4.2;
      eSpd.push([(Math.random() - 0.5) * 0.12, (Math.random() - 0.5) * 0.12, 0.08 + Math.random() * 0.16]);
    }
    const eGeo = new THREE.BufferGeometry();
    eGeo.setAttribute('position', new THREE.BufferAttribute(ePos, 3));
    const ePts = new THREE.Points(eGeo, new THREE.PointsMaterial({
      color: '#6effb5', size: 0.036, transparent: true, opacity: 0.65,
      blending: THREE.AdditiveBlending, depthWrite: false,
    }));
    this.sceneryGroup.add(ePts);
    this.emberField = { pts: ePts, spd: eSpd };
  }

  _buildTrack(task, goal) {
    this.task = task;
    this.goal = goal;
    this.trackGroup.clear();

    const doom = this.theme === 'doomsday';
    const two = task === 2;
    const roadW = two ? 0.90 : 0.50;
    const roadLen = goal + 1.5;

    // Realistic weathered asphalt track bed with curb shoulders
    const asp = doom ? this.doomAsphalt : this.labAsphalt;
    const road = new THREE.Mesh(
      new THREE.PlaneGeometry(roadLen, roadW),
      new THREE.MeshStandardMaterial({
        map: asp.map,
        bumpMap: asp.bump,
        bumpScale: 0.008,
        roughness: doom ? 0.42 : 0.85,
        metalness: doom ? 0.16 : 0.02,
      })
    );
    road.position.set(goal / 2, 0, 0.003);
    road.receiveShadow = true;
    this.trackGroup.add(road);

    // Metallic concrete curb strips framing road edges
    const curbMat = new THREE.MeshStandardMaterial({
      color: doom ? '#232c29' : '#9aa3a8', roughness: 0.7, metalness: 0.35,
    });
    for (const sy of [-(roadW / 2 + 0.03), (roadW / 2 + 0.03)]) {
      const curb = new THREE.Mesh(new THREE.BoxGeometry(roadLen, 0.06, 0.024), curbMat);
      curb.position.set(goal / 2, sy, 0.012);
      curb.receiveShadow = true;
      this.trackGroup.add(curb);
    }

    // Crisp lane tape markings (exact MCT443s 0.40 m lane width)
    const tapeYs = two ? [-0.40, 0.0, 0.40] : [-0.20, 0.20];
    const outerMat = doom
      ? new THREE.MeshStandardMaterial({ color: '#d8f5e5', emissive: '#22c975', emissiveIntensity: 0.55, roughness: 0.4 })
      : new THREE.MeshBasicMaterial({ color: '#1b1f23' });
    const midMat = doom
      ? new THREE.MeshStandardMaterial({ color: '#a8ffd2', emissive: '#38ff9c', emissiveIntensity: 0.35, roughness: 0.45 })
      : new THREE.MeshBasicMaterial({ color: '#2b3036' });

    for (const ty of tapeYs) {
      const isMid = two && Math.abs(ty) < 0.01;
      const line = new THREE.Mesh(new THREE.PlaneGeometry(goal + 0.6, isMid ? 0.020 : 0.028), isMid ? midMat : outerMat);
      line.position.set(goal / 2, ty, 0.005);
      this.trackGroup.add(line);
    }

    // Start line
    const startLine = new THREE.Mesh(
      new THREE.PlaneGeometry(0.045, roadW),
      new THREE.MeshBasicMaterial({ color: doom ? '#5effb0' : '#1c5fb0' })
    );
    startLine.position.set(0, 0, 0.006);
    this.trackGroup.add(startLine);

    // Distance badges every 2 m
    for (let x = 2; x <= Math.floor(goal); x += 2) {
      const badge = makeDistanceBadge(`${x}m`, doom);
      badge.position.set(x, -(roadW / 2 + 0.24), 0.006);
      this.trackGroup.add(badge);
    }

    // Realistic Metallic Finish Portal Gantry at x = goal
    const gateW = roadW + 0.28;
    const steelMat = new THREE.MeshStandardMaterial({
      color: doom ? '#1a2320' : '#2a2f34',
      metalness: 0.85, roughness: 0.32,
    });
    for (const sy of [-gateW / 2, gateW / 2]) {
      const p = new THREE.Mesh(new THREE.BoxGeometry(0.09, 0.09, 0.92), steelMat);
      p.position.set(goal, sy, 0.46);
      p.castShadow = true;
      this.trackGroup.add(p);
    }
    const banner = new THREE.Mesh(
      new THREE.BoxGeometry(0.07, gateW + 0.16, 0.22),
      new THREE.MeshStandardMaterial({ map: makeFinishBannerTex(doom), roughness: 0.35, metalness: 0.35 })
    );
    banner.position.set(goal, 0, 0.94);
    this.trackGroup.add(banner);

    // Position the Latverian Throne majestically just past the finish gate facing back down the track!
    if (this.throne) {
      this.throne.group.position.set(goal + 1.05, 0, 0);
      this.throne.group.visible = doom;
    }
  }

  _buildRobot() {
    this.robot = new THREE.Group();
    this.world.add(this.robot);

    // Soft contact shadow directly under the 4WD robot (zero GPU cost vs 110k-tri shadow map!)
    const rShad = new THREE.Mesh(
      new THREE.PlaneGeometry(0.48, 0.38),
      new THREE.MeshBasicMaterial({ map: this.smokeTex, color: '#000000', transparent: true, opacity: 0.72, depthWrite: false })
    );
    rShad.position.z = 0.006;
    this.robot.add(rShad);

    this.baseLink = new THREE.Group();
    this.baseLink.position.z = WHEEL_R;
    this.robot.add(this.baseLink);

    // Realistic PBR materials reflecting the Latverian environment map!
    this.mats = {
      sides: new THREE.MeshStandardMaterial({ color: '#0c522d', roughness: 0.36, metalness: 0.55 }),
      plates: new THREE.MeshStandardMaterial({ color: '#1b2126', roughness: 0.26, metalness: 0.78 }),
      acc: new THREE.MeshStandardMaterial({ color: '#171b1e', roughness: 0.45, metalness: 0.60 }),
      mount: new THREE.MeshStandardMaterial({ color: '#293238', roughness: 0.40, metalness: 0.65 }),
      tof: new THREE.MeshStandardMaterial({ color: '#42ff9e', emissive: '#1de07c', emissiveIntensity: 0.85, roughness: 0.2 }),
      camPcb: new THREE.MeshStandardMaterial({ color: '#125c35', roughness: 0.40, metalness: 0.25 }),
      wheel: new THREE.MeshStandardMaterial({ color: '#151719', roughness: 0.88, metalness: 0.06 }),
      coupler: new THREE.MeshStandardMaterial({ color: '#d4ac54', roughness: 0.22, metalness: 0.94 }),
    };

    this.wheelPivots = {
      fl: this._makeWheelPivot(WHEEL_X, WHEEL_Y),
      fr: this._makeWheelPivot(WHEEL_X, -WHEEL_Y),
      rl: this._makeWheelPivot(-WHEEL_X, WHEEL_Y),
      rr: this._makeWheelPivot(-WHEEL_X, -WHEEL_Y),
    };

    this.camTiltPivot = new THREE.Group();
    this.camTiltPivot.position.set(...CAM_PIVOT);
    this.camTiltPivot.rotation.y = CAM_TILT;
    this.baseLink.add(this.camTiltPivot);

    this.fallbackBox = new THREE.Mesh(new THREE.BoxGeometry(0.36, 0.24, 0.14), this.mats.plates);
    this.fallbackBox.position.z = 0.08;
    this.baseLink.add(this.fallbackBox);

    this._loadRealCADMeshes();

    // Subtle Latverian emerald accent trim on robot (Doctor Doom himself rides on top!)
    this.doomArmor = this._buildDoomCarTrim();
    this.baseLink.add(this.doomArmor);

    // Subtle realistic ToF lidar scanning cone
    const coneGeom = new THREE.ConeGeometry(0.095, 1.0, 20, 1, true);
    coneGeom.rotateZ(Math.PI / 2);
    coneGeom.translate(0.5, 0, 0);
    this.tofBeam = new THREE.Mesh(
      coneGeom,
      new THREE.MeshBasicMaterial({
        color: '#38ff9c', transparent: true, opacity: 0.14,
        side: THREE.DoubleSide, blending: THREE.AdditiveBlending, depthWrite: false,
      })
    );
    this.tofBeam.position.set(0.195, 0, 0.133);
    this.tofBeam.visible = false;
    this.baseLink.add(this.tofBeam);

    // Soft emerald plasma glow casting reflections onto the wet asphalt under the robot
    this.doomGlow = new THREE.PointLight('#2dff95', 1.4, 2.0);
    this.doomGlow.position.set(0.22, 0, 0.16);
    this.baseLink.add(this.doomGlow);
  }

  _makeWheelPivot(x, y) {
    const p = new THREE.Group();
    p.position.set(x, y, 0);
    this.baseLink.add(p);
    return p;
  }

  async _loadRealCADMeshes() {
    const addMesh = (geom, mat, parent) => {
      const m = new THREE.Mesh(geom, mat);
      m.castShadow = true;
      m.receiveShadow = true;
      parent.add(m);
      return m;
    };
    const urls = [
      '/meshes/chassis_sides.stl', '/meshes/chassis_plates.stl', '/meshes/chassis_accessories.stl',
      '/meshes/camera_mount_base.stl', '/meshes/tof_holder.stl', '/meshes/camera_tilt_frame.stl',
      '/meshes/camera_module.stl', '/meshes/left_wheel.stl', '/meshes/right_wheel.stl',
      '/meshes/left_coupler.stl', '/meshes/right_coupler.stl',
    ];
    try {
      const [sides, plates, acc, camBase, tofH, camFrame, camMod, lWheel, rWheel, lCoup, rCoup] = await Promise.all(urls.map(loadSTL));
      this.fallbackBox.visible = false;
      addMesh(sides, this.mats.sides, this.baseLink);
      addMesh(plates, this.mats.plates, this.baseLink);
      addMesh(acc, this.mats.acc, this.baseLink);
      addMesh(camBase, this.mats.mount, this.baseLink);
      addMesh(tofH, this.mats.tof, this.baseLink);
      addMesh(camFrame, this.mats.tof, this.camTiltPivot);
      addMesh(camMod, this.mats.camPcb, this.camTiltPivot);
      for (const k of ['fl', 'rl']) {
        addMesh(lWheel, this.mats.wheel, this.wheelPivots[k]);
        addMesh(lCoup, this.mats.coupler, this.wheelPivots[k]);
      }
      for (const k of ['fr', 'rr']) {
        addMesh(rWheel, this.mats.wheel, this.wheelPivots[k]);
        addMesh(rCoup, this.mats.coupler, this.wheelPivots[k]);
      }
    } catch (err) {
      console.warn('STL CAD load fallback:', err);
    }
  }

  _buildDoomCarTrim() {
    // Sleek Latverian armored chariot trim on our 4WD chassis (leaves full view of our real CAD + Doom riding on top!)
    const g = new THREE.Group();
    const goldMat = new THREE.MeshStandardMaterial({ color: '#cfa342', roughness: 0.28, metalness: 0.92 });
    const glowMat = new THREE.MeshBasicMaterial({ color: '#5effb0' });

    // Subtle gold Latverian crest grille & emerald headlights on the front bumper
    const crest = new THREE.Mesh(new THREE.OctahedronGeometry(0.018, 0), goldMat);
    crest.scale.set(0.4, 1.0, 1.3);
    crest.position.set(0.194, 0, 0.088);
    g.add(crest);

    for (const sy of [-0.072, 0.072]) {
      const lamp = new THREE.Mesh(new THREE.BoxGeometry(0.008, 0.028, 0.010), glowMat);
      lamp.position.set(0.193, sy, 0.086);
      g.add(lamp);
    }
    return g;
  }

  setHeroRoster(slot0, slot1) {
    this.heroSlots = [slot0 || 'thor', slot1 || 'cap'];
    this.lastObsKey = '';
    if (this.lastTwin) this._syncObstacles(this.lastTwin.obstacles || []);
  }

  setTheme(name) {
    this.theme = name === 'lab' ? 'lab' : 'doomsday';
    const doom = this.theme === 'doomsday';

    if (doom) {
      this.scene.background = this.doomSkyTex || new THREE.Color('#09110e');
      this.scene.environment = this.doomEnvTex;
      this.scene.fog = new THREE.FogExp2('#0c1713', 0.036);
    } else {
      this.scene.background = new THREE.Color('#dfe4e6');
      this.scene.environment = null;
      this.scene.fog = new THREE.Fog('#dfe4e6', 14, 48);
    }

    const fl = doom ? this.doomFloor : this.labFloor;
    this.floor.material.map = fl.map;
    this.floor.material.bumpMap = fl.bump;
    this.floor.material.emissiveMap = fl.emissive;
    this.floor.material.emissiveIntensity = doom ? 0.85 : 0.0;
    this.floor.material.roughness = doom ? 0.56 : 0.88;
    this.floor.material.metalness = doom ? 0.20 : 0.02;
    this.floor.material.needsUpdate = true;

    this.sceneryGroup.visible = doom;
    this.doomArmor.visible = doom;
    this.doom.root.visible = doom;
    this.throne.group.visible = doom;
    this.doomGlow.visible = doom;
    this.rimLight.intensity = doom ? 1.1 : 0.2;
    this.hemi.color.set(doom ? '#82c8b0' : '#ffffff');
    this.hemi.groundColor.set(doom ? '#0c1411' : '#9aa3a8');
    this.hemi.intensity = doom ? 1.05 : 1.85;
    this.sun.color.set(doom ? '#e6f5ee' : '#fff8ec');
    this.sun.intensity = doom ? 2.4 : 2.2;

    // Robot CAD paints
    this.mats.sides.color.set(doom ? '#0c522d' : '#1f5ea8');
    this.mats.plates.color.set(doom ? '#1b2126' : '#cfd6dc');
    this.mats.tof.color.set(doom ? '#42ff9e' : '#e69b24');
    this.mats.tof.emissive.set(doom ? '#1de07c' : '#000000');
    this.mats.tof.emissiveIntensity = doom ? 0.85 : 0.0;
    this.trailLine.material.color.set(doom ? '#45ffa2' : '#1c5fb0');

    for (const grp of this.obsMap.values()) {
      grp.userData.labBox.visible = !doom && grp.userData.state !== 'vaporized';
      grp.userData.heroGroup.visible = doom && grp.userData.state !== 'vaporized';
    }

    this._buildTrack(this.task, this.goal);
    this.setView(this.view);
  }

  _syncObstacles(list) {
    const key = JSON.stringify(list.map(o => [o.id, o.x, o.y, o.slot])) + '|' + this.heroSlots.join(',');
    if (key !== this.lastObsKey) {
      this.lastObsKey = key;
      this.obstacleGroup.clear();
      this.obsMap.clear();
      list.forEach((o, i) => {
        const heroId = this.heroSlots[i % this.heroSlots.length] || ROSTER[i % ROSTER.length].id;
        const mesh = createHeroObstacle(heroId, this.theme);
        mesh.position.set(o.x, o.y, 0);
        if (o.status === 'vaporized') {
          mesh.userData.state = 'vaporized';
          mesh.userData.heroGroup.visible = false;
          mesh.userData.labBox.visible = false;
          mesh.userData.crater.visible = true;
        }
        this.obstacleGroup.add(mesh);
        this.obsMap.set(o.id, mesh);
      });
    } else {
      for (const o of list) {
        const grp = this.obsMap.get(o.id);
        if (!grp) continue;
        if (o.status === 'alive' && grp.userData.state === 'vaporized') {
          grp.userData.state = 'alive';
          grp.userData.dissolve = 0;
          grp.userData.heroGroup.scale.setScalar(1);
          grp.userData.heroGroup.position.set(0, 0, 0);
          grp.userData.charMat.opacity = 1.0;
          grp.userData.charMat.color.set('#ffffff');
          grp.userData.heroGroup.visible = this.theme === 'doomsday';
          grp.userData.labBox.visible = this.theme === 'lab';
          grp.userData.crater.visible = false;
        }
      }
    }
  }

  startThroneCutscene(forceTeleportNearFinish = false) {
    if (this.theme !== 'doomsday') return;
    if (forceTeleportNearFinish) {
      // Preview helper: park robot cleanly at the finish line so user can watch the full dismount!
      this.at.x = this.goal - 0.05;
      this.at.y = 0.0;
      this.at.th = 0.0;
      this.want.x = this.at.x;
      this.want.y = this.at.y;
      this.want.th = 0.0;
      this.robot.position.set(this.at.x, this.at.y, 0);
      this.robot.rotation.z = 0;
    }
    this.doomMode = 'throne';
    this.throneT = 0;
    this.throneSeatedFired = false;
    this.throneStart = {
      x: this.at.x,
      y: this.at.y,
      z: DOOM_DECK_Z,
      th: this.at.th,
    };
  }

  remountDoom() {
    this.doomMode = 'riding';
    this.throneT = 0;
    this.throneSeatedFired = false;
    this.doomAimTimer = 0;
  }

  fireDoomLaser(ev) {
    // Doctor Doom raises his right titanium gauntlet and fires straight from his outstretched palm!
    const end = new THREE.Vector3(ev.tx, ev.ty, 0.30);
    this.doomAimTimer = 1.15;
    this.doomAimTarget = end.clone();

    // Immediately pose Doom's outstretched shooting arm & read the exact world position of his palm
    const aimYaw = Math.atan2(end.y - this.at.y, end.x - this.at.x) - this.at.th;
    const clampedYaw = Math.max(-0.9, Math.min(0.9, Math.atan2(Math.sin(aimYaw), Math.cos(aimYaw))));
    if (this.doomMode === 'riding') {
      this.doom.root.position.set(this.at.x, this.at.y, DOOM_DECK_Z);
      this.doom.root.rotation.z = this.at.th;
      this.doom.setRidingPose(performance.now() / 1000, this.robotV, 1.0, clampedYaw);
    }
    this.world.updateMatrixWorld(true);
    const palmWorld = new THREE.Vector3();
    this.doom.rightArm.handMuzzle.getWorldPosition(palmWorld);
    const start = this.world.worldToLocal(palmWorld);

    const dir = end.clone().sub(start);
    const len = Math.max(0.2, dir.length());
    const dirNorm = dir.clone().normalize();

    const beamGroup = new THREE.Group();
    beamGroup.position.copy(start.clone().add(end).multiplyScalar(0.5));
    beamGroup.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), dirNorm);

    // 1. Blinding super-heated white-mint plasma core
    const core = new THREE.Mesh(
      new THREE.CylinderGeometry(0.012, 0.019, len, 12),
      new THREE.MeshBasicMaterial({ color: '#f4fff9', transparent: true, opacity: 1.0 })
    );
    beamGroup.add(core);

    // 2. Volumetric outer emerald plasma glow sheath
    const sheath = new THREE.Mesh(
      new THREE.CylinderGeometry(0.036, 0.056, len, 16, 1, true),
      new THREE.MeshBasicMaterial({
        color: '#22ff88', transparent: true, opacity: 0.65,
        side: THREE.DoubleSide, blending: THREE.AdditiveBlending, depthWrite: false,
      })
    );
    beamGroup.add(sheath);

    // 3. Twin crackling high-voltage plasma filaments wrapping the beam
    const arcs = [];
    for (let a = 0; a < 2; a++) {
      const pts = [];
      for (let i = 0; i <= 16; i++) {
        const t = i / 16;
        const j = (i === 0 || i === 16) ? 0 : 0.048;
        pts.push(new THREE.Vector3((Math.random() - 0.5) * j * 2, (t - 0.5) * len, (Math.random() - 0.5) * j * 2));
      }
      const line = new THREE.Line(
        new THREE.BufferGeometry().setFromPoints(pts),
        new THREE.LineBasicMaterial({ color: a === 0 ? '#ccffe5' : '#35ff96', transparent: true, opacity: 0.92 })
      );
      beamGroup.add(line);
      arcs.push(line);
    }

    // 4. Optical lens-flare sprites at muzzle and impact chest
    const muzzleFlare = new THREE.Sprite(new THREE.SpriteMaterial({
      map: this.flareTex, color: '#8dffcb', transparent: true, opacity: 1.0,
      blending: THREE.AdditiveBlending, depthWrite: false,
    }));
    muzzleFlare.scale.set(0.36, 0.36, 1);
    muzzleFlare.position.copy(start);
    this.vfxGroup.add(muzzleFlare);

    const hitFlare = new THREE.Sprite(new THREE.SpriteMaterial({
      map: this.flareTex, color: '#6effb8', transparent: true, opacity: 1.0,
      blending: THREE.AdditiveBlending, depthWrite: false,
    }));
    hitFlare.scale.set(0.75, 0.75, 1);
    hitFlare.position.copy(end);
    this.vfxGroup.add(hitFlare);

    // 5. Intense impact flash lighting up wet asphalt & surrounding corridor
    const flash = new THREE.PointLight('#45ff9e', 11.0, 5.5);
    flash.position.copy(end);
    this.vfxGroup.add(flash);

    const shock = new THREE.Mesh(
      new THREE.RingGeometry(0.05, 0.11, 32),
      new THREE.MeshBasicMaterial({
        color: '#80ffc0', transparent: true, opacity: 0.85,
        side: THREE.DoubleSide, blending: THREE.AdditiveBlending, depthWrite: false,
      })
    );
    shock.position.set(ev.tx, ev.ty, 0.02);
    this.vfxGroup.add(shock);

    this.vfxGroup.add(beamGroup);
    this.activeLasers.push({ beamGroup, core, sheath, arcs, muzzleFlare, hitFlare, flash, shock, end, age: 0, life: 0.65 });

    // 6. 140 glowing molten sparks bouncing off the asphalt!
    const count = 140;
    const pos = new Float32Array(count * 3);
    const vel = [];
    for (let i = 0; i < count; i++) {
      pos[i * 3] = end.x + (Math.random() - 0.5) * 0.10;
      pos[i * 3 + 1] = end.y + (Math.random() - 0.5) * 0.10;
      pos[i * 3 + 2] = 0.08 + Math.random() * 0.38;
      const ang = Math.random() * Math.PI * 2;
      const spd = 0.5 + Math.random() * 2.6;
      vel.push([Math.cos(ang) * spd, Math.sin(ang) * spd, 0.5 + Math.random() * 2.4]);
    }
    const pGeom = new THREE.BufferGeometry();
    pGeom.setAttribute('position', new THREE.BufferAttribute(pos, 3));
    const pts = new THREE.Points(pGeom, new THREE.PointsMaterial({
      color: '#8dffcb', size: 0.042, transparent: true, opacity: 1.0,
      blending: THREE.AdditiveBlending, depthWrite: false,
    }));
    this.vfxGroup.add(pts);
    this.activeBursts.push({ pts, vel, age: 0, life: 1.45 });

    // 7. Volumetric rising dark blast smoke puffs
    for (let s = 0; s < 8; s++) {
      const sp = new THREE.Sprite(new THREE.SpriteMaterial({
        map: this.smokeTex, transparent: true, opacity: 0.62, depthWrite: false,
      }));
      sp.position.set(end.x + (Math.random() - 0.5) * 0.18, end.y + (Math.random() - 0.5) * 0.18, 0.12 + Math.random() * 0.18);
      sp.scale.setScalar(0.22 + Math.random() * 0.14);
      this.vfxGroup.add(sp);
      this.activeSmoke.push({
        sp,
        vx: (Math.random() - 0.5) * 0.15,
        vy: (Math.random() - 0.5) * 0.15,
        vz: 0.25 + Math.random() * 0.22,
        age: 0,
        life: 1.8 + Math.random() * 0.6,
      });
    }

    // Trigger hero vaporization
    let killedHero = getHeroById(this.heroSlots[ev.slot % this.heroSlots.length] || 'thor');
    const targetGrp = this.obsMap.get(ev.target_id);
    if (targetGrp) {
      targetGrp.userData.state = 'dissolving';
      targetGrp.userData.dissolve = 0;
      targetGrp.userData.crater.visible = true;
      killedHero = targetGrp.userData.hero;
    }

    this.shakeTime = 0.34;
    this.onLaserKill({ hero: killedHero, ev });
  }

  update(t) {
    this.lastTwin = t;
    if (t.task !== this.task || Math.abs((t.goal || 10.02) - this.goal) > 0.05) {
      this._buildTrack(t.task, t.goal || 10.02);
    }
    this._syncObstacles(t.obstacles || []);

    this.want = { x: t.x || 0, y: t.y || 0, th: t.th || 0 };
    this.robotV = t.v || 0;
    if (Math.hypot(this.want.x - this.at.x, this.want.y - this.at.y) > 0.75) {
      this.jump = true;
    }

    if (t.laser_event === null) {
      // No laser fired yet in this fresh run
    } else if (t.laser_event && t.laser_event.seq > this.lastLaserSeq) {
      this.lastLaserSeq = t.laser_event.seq;
      this.fireDoomLaser(t.laser_event);
    }

    // Trigger Doctor Doom stepping down & sitting on his Latverian Throne when arriving at destination!
    const st = t.state || 'IDLE';
    if (st === 'FINISHED' && this.lastRunState !== 'FINISHED') {
      this.startThroneCutscene(false);
    } else if (st !== 'FINISHED' && st !== 'IDLE' && this.doomMode === 'throne') {
      this.remountDoom();
      this.setView(this.view);
    }
    this.lastRunState = st;

    const d = t.tof_m;
    const showBeam = t.live && d !== null && d !== undefined && d > 0.04 && d < 1.8;
    this.tofBeam.visible = showBeam;
    if (showBeam) {
      this.tofBeam.scale.set(d, Math.max(0.25, d), Math.max(0.25, d));
      this.tofBeam.material.color.set(t.obs_det ? '#ff3b4a' : (this.theme === 'doomsday' ? '#38ff9c' : '#f3c21b'));
      this.tofBeam.material.opacity = t.obs_det ? 0.28 : 0.12;
    }

    if (Array.isArray(t.trail) && t.trail.length >= 2) {
      if (t.trail.length !== this._lastTrailLen) {
        this._lastTrailLen = t.trail.length;
        this.trailGeom.setFromPoints(t.trail.map(p => new THREE.Vector3(p[0], p[1], 0.014)));
      }
      this.trailLine.visible = true;
    } else {
      this._lastTrailLen = 0;
      this.trailLine.visible = false;
    }

    if (t.goto_goal && t.goto_goal.length >= 2) {
      this.gotoBeacon.visible = true;
      this.gotoBeacon.position.set(t.goto_goal[0], t.goto_goal[1], 0);
    } else {
      this.gotoBeacon.visible = false;
    }

    const walls = t.walls || [];
    if (walls.length !== this.lastWallCount) {
      this.lastWallCount = walls.length;
      this.wallGroup.clear();
      if (walls.length > 0) {
        const g = new THREE.BoxGeometry(0.055, 0.055, 0.18);
        const m = new THREE.MeshStandardMaterial({ color: '#38ff9c', emissive: '#17a85c', emissiveIntensity: 0.45 });
        for (const [wx, wy] of walls) {
          const b = new THREE.Mesh(g, m);
          b.position.set(wx, wy, 0.09);
          this.wallGroup.add(b);
        }
      }
    }
  }

  _target() {
    if (this.view === 'all') return new THREE.Vector3(this.goal / 2, 0.20, 0);
    return new THREE.Vector3(this.at.x + 0.45, 0.30, -this.at.y);
  }

  setView(name) {
    this.view = name;
    const t = this._target();
    const wide = Math.max(1, 1.85 / (this.cam.aspect || 1.85));
    const offsets = {
      behind: [-1.42, 0.46, 0.36],
      side:   [0.25, 0.54, 1.55],
      above:  [-0.02, 2.35, 0.02],
      all:    [0.0, 3.6 * wide, 6.9 * wide],
    };
    const o = offsets[name] || offsets.behind;
    this.controls.target.copy(t);
    this.cam.position.set(t.x + o[0], t.y + o[1], t.z + o[2]);
    this.controls.update();
  }

  resize() {
    const parent = this.canvas.parentElement;
    if (!parent) return;
    const w = parent.clientWidth, h = parent.clientHeight;
    if (!w || !h) return;
    this.gl.setPixelRatio(Math.min(window.devicePixelRatio || 1, 1.25));
    this.gl.setSize(w, h, false);
    this.cam.aspect = w / h;
    this.cam.updateProjectionMatrix();
    if (this.view === 'all') this.setView('all');
  }

  frame(dt, nowSec) {
    // 1. Interpolate 4WD robot pose & spin all 4 wheels
    const k = this.jump ? 1 : 1 - Math.exp(-dt * 11);
    this.jump = false;
    const mx = (this.want.x - this.at.x) * k;
    const my = (this.want.y - this.at.y) * k;
    const dth = Math.atan2(Math.sin(this.want.th - this.at.th), Math.cos(this.want.th - this.at.th)) * k;

    this.at.x += mx;
    this.at.y += my;
    this.at.th += dth;
    this.robot.position.set(this.at.x, this.at.y, 0);
    this.robot.rotation.z = this.at.th;

    const fwd = mx * Math.cos(this.at.th) + my * Math.sin(this.at.th);
    const dLeft = (fwd - dth * (WHEEL_SEP / 2)) / WHEEL_R;
    const dRight = (fwd + dth * (WHEEL_SEP / 2)) / WHEEL_R;
    this.wheelPivots.fl.rotation.y += dLeft;
    this.wheelPivots.rl.rotation.y += dLeft;
    this.wheelPivots.fr.rotation.y += dRight;
    this.wheelPivots.rr.rotation.y += dRight;

    // 2. Animate Articulated Doctor Doom (Riding & Shooting on Car -> Stepping Down & Sitting on Throne!)
    const throneBaseX = this.goal + 1.05;
    const smooth = u => u * u * (3 - 2 * u);

    if (this.doomMode === 'riding') {
      this.doom.root.position.set(this.at.x, this.at.y, DOOM_DECK_Z);
      this.doom.root.rotation.z = this.at.th;
      if (this.doomAimTimer > 0) this.doomAimTimer = Math.max(0, this.doomAimTimer - dt);
      const aimAlpha = this.doomAimTimer > 0 ? Math.min(1, this.doomAimTimer / 0.35) : 0;
      let aimYaw = 0;
      if (this.doomAimTarget && aimAlpha > 0) {
        const raw = Math.atan2(this.doomAimTarget.y - this.at.y, this.doomAimTarget.x - this.at.x) - this.at.th;
        aimYaw = Math.max(-0.9, Math.min(0.9, Math.atan2(Math.sin(raw), Math.cos(raw))));
      }
      this.doom.setRidingPose(nowSec, this.robotV, aimAlpha, aimYaw);
    } else if (this.doomMode === 'throne' && this.throneStart) {
      this.throneT += dt;
      const t = this.throneT;
      const s0 = this.throneStart;
      // Landing spot right in front of the parked robot
      const landX = Math.min(throneBaseX - 0.55, s0.x + 0.32);
      const landY = s0.y * 0.65;
      // Top of stone dais directly in front of the throne seat
      const seatX = throneBaseX + 0.21;
      const seatY = 0.0;
      const daisZ = 0.126;

      if (t < 0.85) {
        // Phase 1: Step / leap down gracefully from the 4WD robot onto the wet basalt road!
        const u = smooth(t / 0.85);
        const arc = Math.sin(u * Math.PI) * 0.13;
        this.doom.root.position.set(
          s0.x + (landX - s0.x) * u,
          s0.y + (landY - s0.y) * u,
          s0.z * (1 - u) + arc
        );
        const targetYaw = Math.atan2(seatY - landY, seatX - landX);
        const dyaw = Math.atan2(Math.sin(targetYaw - s0.th), Math.cos(targetYaw - s0.th));
        this.doom.root.rotation.z = s0.th + dyaw * u;
        this.doom.setWalkingPose(u * Math.PI * 1.4, nowSec);
      } else if (t < 2.35) {
        // Phase 2: Regal walk across the finish line & up the 3 stone dais steps to the throne!
        const u = smooth((t - 0.85) / 1.50);
        const wx = landX + (seatX - landX) * u;
        const wy = landY + (seatY - landY) * u;
        // Climb the 3 stone steps progressively in the second half of the walk
        const stepU = Math.max(0, (u - 0.38) / 0.62);
        const wz = daisZ * smooth(stepU);
        this.doom.root.position.set(wx, wy, wz);
        this.doom.root.rotation.z = Math.atan2(seatY - landY, seatX - landX);
        this.doom.setWalkingPose(t * 7.2, nowSec);
      } else if (t < 3.10) {
        // Phase 3: Pivot 180° imperiously to face down the conquered track (-X)!
        const u = smooth((t - 2.35) / 0.75);
        const startYaw = Math.atan2(seatY - landY, seatX - landX);
        const dyaw = Math.atan2(Math.sin(Math.PI - startYaw), Math.cos(Math.PI - startYaw));
        this.doom.root.position.set(seatX, seatY, daisZ);
        this.doom.root.rotation.z = startYaw + dyaw * u;
        this.doom.setWalkingPose(Math.PI + u * 1.4, nowSec);
      } else {
        // Phase 4: Lower onto the emerald velvet Latverian Throne & reign supreme!
        const u = smooth(Math.min(1, (t - 3.10) / 0.80));
        this.doom.root.position.set(seatX + 0.03 * u, seatY, daisZ + 0.018 * u);
        this.doom.root.rotation.z = Math.PI;
        this.doom.setSittingPose(u, nowSec);
        if (u >= 1.0 && !this.throneSeatedFired) {
          this.throneSeatedFired = true;
          this.onThroneSeated();
        }
      }

      // Smoothly swing camera INSIDE the finish archway (cleanly past the gate pillars!)
      // for an unobstructed royal hero angle of Doctor Doom taking his Latverian Throne!
      const heroTarget = new THREE.Vector3(throneBaseX + 0.20, 0.34, 0.0);
      const heroCam = new THREE.Vector3(throneBaseX - 0.82, 0.56, 0.26);
      const ck = 1 - Math.exp(-dt * 2.8);
      this.controls.target.lerp(heroTarget, ck);
      this.cam.position.lerp(heroCam, ck);
    }

    // Animate Latverian Throne twin emerald braziers + spinning mystic halo + Battleworld atmosphere!
    if (this.throne && this.throne.group.visible) {
      const reignBoost = this.throneSeatedFired ? 1.65 : 1.0;
      this.throne.braziers.forEach((b, idx) => {
        const flick = 0.88 + 0.18 * Math.sin(nowSec * (7.5 + idx * 2.1));
        b.flame.scale.set(0.18 * reignBoost, 0.30 * flick * reignBoost, 1);
        b.glow.scale.set(0.46 * flick * reignBoost, 0.52 * flick * reignBoost, 1);
      });
      this.throne.throneLight.intensity = (this.throneSeatedFired ? 3.4 : 1.8) * (0.94 + 0.06 * Math.sin(nowSec * 6));
      if (this.throne.throneHalo) {
        this.throne.throneHalo.rotation.x = nowSec * 0.45;
        this.throne.throneHalo.material.opacity = this.throneSeatedFired ? 0.78 : 0.38;
      }
    }
    if (this.sceneryGroup.visible) {
      // Bob & rotate floating shattered Battleworld monoliths
      for (const m of this.floatingMonoliths || []) {
        m.position.z = m.userData.baseZ + 0.18 * Math.sin(nowSec * 0.85 + m.userData.phase);
        m.rotation.z += dt * 0.12;
      }
      // Pulse sky multiversal reality rifts
      for (let i = 0; i < (this.skyRifts || []).length; i++) {
        this.skyRifts[i].material.opacity = 0.62 + 0.24 * Math.sin(nowSec * (1.8 + i * 0.9));
      }
      // Drift Battleworld ash & emerald reality embers upward
      if (this.emberField) {
        const arr = this.emberField.pts.geometry.attributes.position.array;
        const spd = this.emberField.spd;
        for (let i = 0; i < spd.length; i++) {
          arr[i * 3] += spd[i][0] * dt;
          arr[i * 3 + 1] += spd[i][1] * dt;
          arr[i * 3 + 2] += spd[i][2] * dt;
          if (arr[i * 3 + 2] > 4.4) arr[i * 3 + 2] = 0.15;
        }
        this.emberField.pts.geometry.attributes.position.needsUpdate = true;
      }
    }

    // 3. Real Avengers characters: cylindrical camera-yaw tracking (stay upright & grounded on the road!) + vaporization
    const camRosX = this.cam.position.x;
    const camRosY = -this.cam.position.z;
    for (const grp of this.obsMap.values()) {
      const ud = grp.userData;
      if (ud.state === 'alive') {
        // Rotate hero plane around Z so they always face the camera cleanly without tilting off the ground
        const ang = Math.atan2(camRosY - grp.position.y, camRosX - grp.position.x);
        ud.billboard.rotation.z = ang + Math.PI / 2;
        // Subtle heroic breathing scale
        const breath = 1.0 + 0.008 * Math.sin(nowSec * 2.6 + grp.position.x);
        ud.charPlane.scale.set(1.0, breath, 1.0);
      } else if (ud.state === 'dissolving') {
        ud.dissolve += dt * 1.4;
        const p = Math.min(1, ud.dissolve);
        // Flash blinding hot emerald-white then dissolve upward into embers
        ud.charMat.color.setRGB(1.0 - p * 0.3, 1.0 + (1 - p) * 1.4, 1.0 - p * 0.1);
        ud.charMat.opacity = Math.max(0, 1 - p * p);
        ud.billboard.position.x = (Math.random() - 0.5) * 0.045 * (1 - p);
        ud.billboard.position.z = p * 0.16;
        ud.billboard.scale.set(1 - p * 0.35, 1 - p * 0.35, 1 + p * 0.45);
        ud.labBox.scale.setScalar(Math.max(0.01, 1 - p));
        if (p >= 1) {
          ud.state = 'vaporized';
          ud.heroGroup.visible = false;
          ud.labBox.visible = false;
        }
      }
    }

    // 4. Update active plasma laser beams (keep beam anchored to Doctor Doom's outstretched palm as car drives!)
    const _palmW = new THREE.Vector3();
    for (let i = this.activeLasers.length - 1; i >= 0; i--) {
      const L = this.activeLasers[i];
      L.age += dt;
      const p = L.age / L.life;
      if (p >= 1) {
        this.vfxGroup.remove(L.beamGroup, L.muzzleFlare, L.hitFlare, L.flash, L.shock);
        this.activeLasers.splice(i, 1);
        continue;
      }
      if (this.doomMode === 'riding' && L.end) {
        this.world.updateMatrixWorld(true);
        this.doom.rightArm.handMuzzle.getWorldPosition(_palmW);
        const sPos = this.world.worldToLocal(_palmW);
        const dVec = L.end.clone().sub(sPos);
        const dLen = Math.max(0.2, dVec.length());
        L.beamGroup.position.copy(sPos).add(L.end).multiplyScalar(0.5);
        L.beamGroup.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), dVec.normalize());
        L.beamGroup.scale.y = dLen / (L.core.geometry.parameters.height || 1);
        L.muzzleFlare.position.copy(sPos);
      }
      const fade = 1 - p;
      const pulse = 1 + 0.32 * Math.sin(L.age * 70);
      L.core.scale.set(fade * pulse, 1, fade * pulse);
      L.sheath.scale.set(fade * 1.35 * pulse, 1, fade * 1.35 * pulse);
      L.core.material.opacity = fade;
      L.sheath.material.opacity = fade * 0.68;
      L.arcs.forEach((a, idx) => {
        a.material.opacity = fade;
        a.rotation.y += dt * (idx === 0 ? 22 : -18);
      });
      L.muzzleFlare.scale.setScalar(0.36 * (1 + p * 1.4));
      L.muzzleFlare.material.opacity = fade;
      L.hitFlare.scale.setScalar(0.75 * (1 + p * 1.8));
      L.hitFlare.material.opacity = fade;
      L.shock.scale.setScalar(1 + p * 6.5);
      L.shock.material.opacity = fade * 0.8;
      L.flash.intensity = fade * 11.0;
    }

    // 5. Update molten sparks (bounce realistically off Z = 0.01 asphalt!)
    for (let i = this.activeBursts.length - 1; i >= 0; i--) {
      const B = this.activeBursts[i];
      B.age += dt;
      const p = B.age / B.life;
      if (p >= 1) {
        this.vfxGroup.remove(B.pts);
        B.pts.geometry.dispose();
        this.activeBursts.splice(i, 1);
        continue;
      }
      const arr = B.pts.geometry.attributes.position.array;
      for (let j = 0; j < B.vel.length; j++) {
        B.vel[j][2] -= 4.2 * dt;
        arr[j * 3] += B.vel[j][0] * dt;
        arr[j * 3 + 1] += B.vel[j][1] * dt;
        let nz = arr[j * 3 + 2] + B.vel[j][2] * dt;
        if (nz < 0.012) {
          nz = 0.012;
          B.vel[j][2] = -B.vel[j][2] * 0.42;
          B.vel[j][0] *= 0.72;
          B.vel[j][1] *= 0.72;
        }
        arr[j * 3 + 2] = nz;
      }
      B.pts.geometry.attributes.position.needsUpdate = true;
      B.pts.material.opacity = Math.max(0, 1 - p * p);
    }

    // 6. Update rising volumetric blast smoke clouds
    for (let i = this.activeSmoke.length - 1; i >= 0; i--) {
      const S = this.activeSmoke[i];
      S.age += dt;
      const p = S.age / S.life;
      if (p >= 1) {
        this.vfxGroup.remove(S.sp);
        this.activeSmoke.splice(i, 1);
        continue;
      }
      S.sp.position.x += S.vx * dt;
      S.sp.position.y += S.vy * dt;
      S.sp.position.z += S.vz * dt;
      S.sp.scale.addScalar(dt * 0.28);
      S.sp.material.opacity = (1 - p) * 0.55;
    }

    // 7. Follow camera (skipped during throne victory cutscene so cinematic camera stays locked on throne!)
    if (this.view !== 'all' && this.doomMode !== 'throne') {
      const tgt = this._target();
      const step = tgt.clone().sub(this.controls.target);
      this.controls.target.copy(tgt);
      this.cam.position.add(step);
    }
    this.controls.update();

    if (this.shakeTime > 0) {
      this.shakeTime = Math.max(0, this.shakeTime - dt);
      const amp = this.shakeTime * 0.07;
      this.cam.position.x += (Math.random() - 0.5) * amp;
      this.cam.position.y += (Math.random() - 0.5) * amp;
    }

    this.sun.target.position.set(this.at.x + 0.5, 0, -this.at.y);
    this.sun.position.set(this.at.x - 1.8, 5.8, -this.at.y + 2.8);

    this.gl.render(this.scene, this.cam);
  }
}
