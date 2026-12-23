// Photorealistic live-action Avengers: Doomsday character obstacles + realistic Lab cardboard box.
// Uses studio-lit chroma-keyed transparent PNG plates grounded on the track with soft contact
// shadows, rim glow, realistic scorch crater, and molten emerald laser-vaporization animation.
import * as THREE from './lib/three.module.min.js';

export const ROSTER = [
  {
    id: 'thor',
    name: 'THOR',
    subtitle: 'God of Thunder',
    img: '/assets/heroes/thor.png',
    aspect: 512 / 768,
    height: 0.56,
    accent: '#56d6ff',
    quip: 'THUNDER SILENCED BY DOOM!',
  },
  {
    id: 'cap',
    name: 'CAPTAIN AMERICA',
    subtitle: 'Sam Wilson',
    img: '/assets/heroes/cap.png',
    aspect: 679 / 768,
    height: 0.55,
    accent: '#ff4b58',
    quip: 'SHIELD SHATTERED! DOOM PREVAILS!',
  },
  {
    id: 'reed',
    name: 'MISTER FANTASTIC',
    subtitle: 'Reed Richards',
    img: '/assets/heroes/reed.png',
    aspect: 285 / 768,
    height: 0.54,
    accent: '#3b9dff',
    quip: 'RICHARDS... OUTMATCHED AGAIN!',
  },
];

const texLoader = new THREE.TextureLoader();
const heroTexCache = new Map();

export function getHeroById(id) {
  return ROSTER.find(h => h.id === id) || ROSTER[0];
}

function getHeroTexture(hero) {
  if (!heroTexCache.has(hero.id)) {
    const tex = texLoader.load(hero.img);
    tex.colorSpace = THREE.SRGBColorSpace;
    tex.anisotropy = 8;
    heroTexCache.set(hero.id, tex);
  }
  return heroTexCache.get(hero.id);
}

let _contactShadowTex = null;
function getContactShadowTex() {
  if (_contactShadowTex) return _contactShadowTex;
  const c = document.createElement('canvas');
  c.width = 128; c.height = 128;
  const g = c.getContext('2d');
  const grad = g.createRadialGradient(64, 64, 6, 64, 64, 60);
  grad.addColorStop(0.0, 'rgba(0, 0, 0, 0.78)');
  grad.addColorStop(0.45, 'rgba(0, 0, 0, 0.42)');
  grad.addColorStop(1.0, 'rgba(0, 0, 0, 0.0)');
  g.fillStyle = grad;
  g.fillRect(0, 0, 128, 128);
  _contactShadowTex = new THREE.CanvasTexture(c);
  return _contactShadowTex;
}

let _craterTex = null;
function getCraterTexture() {
  if (_craterTex) return _craterTex;
  const c = document.createElement('canvas');
  c.width = 256; c.height = 256;
  const g = c.getContext('2d');

  // Realistic charred basalt blast mark with glowing molten emerald embers at core
  const rad = g.createRadialGradient(128, 128, 4, 128, 128, 120);
  rad.addColorStop(0.0, 'rgba(130, 255, 195, 0.92)');
  rad.addColorStop(0.14, 'rgba(32, 165, 95, 0.80)');
  rad.addColorStop(0.32, 'rgba(12, 16, 14, 0.92)');
  rad.addColorStop(0.68, 'rgba(8, 10, 9, 0.65)');
  rad.addColorStop(1.0, 'rgba(0, 0, 0, 0.0)');
  g.fillStyle = rad;
  g.fillRect(0, 0, 256, 256);

  // Subtle jagged fracture fissures glowing faint emerald
  g.strokeStyle = 'rgba(72, 255, 165, 0.55)';
  g.lineWidth = 2;
  for (let i = 0; i < 12; i++) {
    const a = (i / 12) * Math.PI * 2 + (i % 3) * 0.14;
    g.beginPath();
    g.moveTo(128 + Math.cos(a) * 14, 128 + Math.sin(a) * 14);
    const midR = 45 + (i % 4) * 10;
    g.lineTo(128 + Math.cos(a + 0.08) * midR, 128 + Math.sin(a + 0.08) * midR);
    g.lineTo(128 + Math.cos(a - 0.04) * (midR + 34), 128 + Math.sin(a - 0.04) * (midR + 34));
    g.stroke();
  }
  _craterTex = new THREE.CanvasTexture(c);
  _craterTex.colorSpace = THREE.SRGBColorSpace;
  return _craterTex;
}

let _cardboardTex = null;
function getCardboardTexture() {
  if (_cardboardTex) return _cardboardTex;
  const c = document.createElement('canvas');
  c.width = 256; c.height = 256;
  const g = c.getContext('2d');
  g.fillStyle = '#b48a5a';
  g.fillRect(0, 0, 256, 256);
  // Subtle corrugated paper grain
  for (let i = 0; i < 1200; i++) {
    g.fillStyle = i % 2 ? 'rgba(90, 62, 34, 0.08)' : 'rgba(255, 232, 200, 0.06)';
    g.fillRect(Math.random() * 256, Math.random() * 256, 8, 2);
  }
  // Packing tape strip & 40 cm engineering label
  g.fillStyle = 'rgba(225, 205, 168, 0.55)';
  g.fillRect(108, 0, 40, 256);
  g.fillStyle = '#f2f4f6';
  g.fillRect(26, 36, 70, 44);
  g.fillStyle = '#1b1f23';
  g.font = '700 16px "Barlow Semi Condensed", sans-serif';
  g.fillText('40 cm', 38, 62);
  _cardboardTex = new THREE.CanvasTexture(c);
  _cardboardTex.colorSpace = THREE.SRGBColorSpace;
  return _cardboardTex;
}

function makeNameplate(name, subtitle, accent) {
  const c = document.createElement('canvas');
  c.width = 384; c.height = 88;
  const g = c.getContext('2d');

  // Sleek cinematic glass HUD bar
  g.fillStyle = 'rgba(6, 12, 10, 0.80)';
  g.fillRect(8, 8, 368, 72);
  g.fillStyle = accent;
  g.fillRect(8, 8, 6, 72);
  g.strokeStyle = 'rgba(255, 255, 255, 0.18)';
  g.lineWidth = 2;
  g.strokeRect(8, 8, 368, 72);

  g.fillStyle = '#f4fff9';
  g.font = '700 30px "Barlow Semi Condensed", sans-serif';
  g.textAlign = 'left';
  g.textBaseline = 'middle';
  g.fillText(name, 28, 34);

  g.fillStyle = accent;
  g.font = '600 18px Barlow, sans-serif';
  g.fillText(subtitle.toUpperCase(), 28, 62);

  const tex = new THREE.CanvasTexture(c);
  tex.colorSpace = THREE.SRGBColorSpace;
  const sp = new THREE.Sprite(new THREE.SpriteMaterial({ map: tex, transparent: true, depthTest: false, opacity: 0.92 }));
  sp.scale.set(0.40, 0.092, 1);
  sp.position.set(0, 0, 0.65);
  sp.renderOrder = 20;
  return sp;
}

export function createHeroObstacle(heroId, theme = 'doomsday') {
  const hero = getHeroById(heroId);
  const group = new THREE.Group();
  group.userData = { heroId: hero.id, hero, state: 'alive', dissolve: 0 };

  // 1. Realistic 40 cm Cardboard Obstacle Box (shown only in Lab engineering theme)
  const labBox = new THREE.Group();
  const boxMesh = new THREE.Mesh(
    new THREE.BoxGeometry(0.24, 0.38, 0.28),
    new THREE.MeshStandardMaterial({ map: getCardboardTexture(), roughness: 0.88, metalness: 0.02 })
  );
  boxMesh.position.z = 0.14;
  boxMesh.castShadow = true;
  boxMesh.receiveShadow = true;
  labBox.add(boxMesh);
  labBox.visible = theme === 'lab';
  group.add(labBox);

  // 2. Photorealistic Live-Action Avengers Character Standing on the Road
  const heroGroup = new THREE.Group();

  // Soft realistic contact shadow directly under boots
  const shadow = new THREE.Mesh(
    new THREE.PlaneGeometry(0.38, 0.30),
    new THREE.MeshBasicMaterial({ map: getContactShadowTex(), transparent: true, depthWrite: false })
  );
  shadow.position.z = 0.004;
  heroGroup.add(shadow);

  // Subtle rim-light aura disc under hero feet
  const aura = new THREE.Mesh(
    new THREE.RingGeometry(0.11, 0.14, 32),
    new THREE.MeshBasicMaterial({
      color: hero.accent, transparent: true, opacity: 0.32,
      side: THREE.DoubleSide, blending: THREE.AdditiveBlending, depthWrite: false,
    })
  );
  aura.position.z = 0.005;
  heroGroup.add(aura);

  // Photorealistic upright character cutout mesh (pivot rotated around Z to smoothly face viewer!)
  const h = hero.height;
  const w = h * hero.aspect;
  const charMat = new THREE.MeshBasicMaterial({
    map: getHeroTexture(hero),
    transparent: true,
    alphaTest: 0.06,
    side: THREE.DoubleSide,
    color: new THREE.Color('#ffffff'),
  });
  const charPlane = new THREE.Mesh(new THREE.PlaneGeometry(w, h), charMat);
  // Stand vertically in ROS Z-up: PlaneGeometry lies in XY, rotate +90deg around X so it stands in XZ,
  // then rotate -90deg around Z so front faces -X (toward the approaching robot)!
  charPlane.rotation.x = Math.PI / 2;
  charPlane.position.z = h / 2 + 0.004;

  const billboard = new THREE.Group();
  billboard.rotation.z = -Math.PI / 2;
  billboard.add(charPlane);
  heroGroup.add(billboard);

  // Subtle colored ground-bounce spotlight matching hero
  const rimLight = new THREE.PointLight(hero.accent, 0.85, 1.3);
  rimLight.position.set(-0.18, 0, 0.30);
  heroGroup.add(rimLight);

  const nameplate = makeNameplate(hero.name, hero.subtitle, hero.accent);
  heroGroup.add(nameplate);

  heroGroup.visible = theme !== 'lab';
  group.add(heroGroup);

  // 3. Realistic Charred Scorch Crater (revealed after Doctor Doom laser impact!)
  const crater = new THREE.Mesh(
    new THREE.PlaneGeometry(0.46, 0.46),
    new THREE.MeshBasicMaterial({ map: getCraterTexture(), transparent: true, depthWrite: false })
  );
  crater.position.z = 0.006;
  crater.visible = false;
  group.add(crater);

  group.userData.labBox = labBox;
  group.userData.heroGroup = heroGroup;
  group.userData.billboard = billboard;
  group.userData.charPlane = charPlane;
  group.userData.charMat = charMat;
  group.userData.rimLight = rimLight;
  group.userData.crater = crater;
  group.userData.nameplate = nameplate;

  return group;
}
