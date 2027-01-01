/**
 * Pacifica Hybrid — Tesla FSD v13-style 3D Reality View v2 (Three.js r170, 100% offline).
 *
 * Uses real artist-sculpted CC-BY .glb vehicle models (Kia Carnival minivan, Audi Q3 SUV,
 * Toyota Camry sedan via GLTFLoader + MeshoptDecoder), official RoomEnvironment PBR studio
 * reflections, real-time PCFSoftShadowMap ground shadows, plus CarrotHUD 3D touches:
 *   - Electric-blue active ego-lane glow when steering assist is engaged
 *   - Forward-flowing chevron FSD path ribbon
 *   - Floating 3D-projected distance/speed pill above the locked primary lead car
 *
 * Normalized scene input (from /api/scene or built-in garage demo):
 *   x = forward meters (+ ahead of front bumper)
 *   y = lateral meters (+ to the RIGHT of ego lane center)
 * Mapped cleanly into Three.js right-handed world:
 *   world.x = y (right), world.y = up, world.z = -x (forward)
 */

import * as THREE from 'three';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import { MeshoptDecoder } from 'three/addons/libs/meshopt_decoder.module.js';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';

const MODEL_SPECS = {
  ego: {
    url: '/static/models/ego_minivan.glb',
    targetLength: 5.18,
    yawOffset: 0, // Rear tailgate & taillights point +Z (toward chase camera)
    scaleBias: [1.08, 0.86, 1.0], // Wider, sleeker 2023 Chrysler Pacifica proportions
    paintMats: ['Meshescarnivalkcvl05411Mtl.003'],
    blackoutMats: [
      'meshescarnivalkcvl01011mtl.003',
      'meshescarnivalkcvl05611mtl.003',
      'meshescarnivalkcvl06111mtl.003',
      'meshescarnivalkcvl05311mtl.016',
      'meshescarnivalkcvl05311mtl.020',
      'meshescarnivalkcvl05311mtl.021',
      'meshescarnivalkcvl05311mtl.019',
      'meshescarnivalkcvl26211mtl.006',
    ],
    hideMats: ['logo.002'],
    smokedTailMats: [
      'meshescarnivalkcvl01511mtl.003',
      'tailight_glass.001',
      'taillight.002',
      'reverse.002',
      'blinker.002',
    ],
  },
  suv: {
    url: '/static/models/traffic_suv.glb',
    targetLength: 4.65,
    yawOffset: Math.PI,
    paintMats: ['Carpaint_Pearl_Orange'],
  },
  sedan: {
    url: '/static/models/traffic_sedan.glb',
    targetLength: 4.75,
    yawOffset: Math.PI,
    paintMats: ['CAMRY'],
  },
  truck: {
    url: '/static/models/traffic_truck.glb',
    targetLength: 6.2,
    yawOffset: Math.PI,
    paintMats: ['Color_A10'],
  },
};

const THEMES = {
  dark: {
    bg: 0x0c0f15,
    fog: 0x0c0f15,
    fogDensity: 0.010,
    asphaltBase: new THREE.Color('#1a202c'),
    asphaltEdge: new THREE.Color('#0c0f15'),
    laneColor: new THREE.Color('#cbd5e1'),
    laneActiveColor: new THREE.Color('#38bdf8'),
    edgeColor: new THREE.Color('#64748b'),
    pathCore: new THREE.Color('#60a5fa'),
    pathGlow: new THREE.Color('#2563eb'),
    pathAccel: new THREE.Color('#10b981'),
    pathAccelGlow: new THREE.Color('#059669'),
    pathStop: new THREE.Color('#ef4444'),
    pathStopGlow: new THREE.Color('#b91c1c'),
    pathWarn: new THREE.Color('#f59e0b'),
    egoPaint: 0x3b3f46,      // True Chrysler PAU Granite Crystal Metallic charcoal
    trafficPaint: 0xaab3c2,  // Tesla ghost-silver
    leadPaint: 0xd0e3fb,     // Locked primary lead highlight
    hemiSky: 0xdbeafe,
    hemiGround: 0x0f172a,
    hemiInt: 0.72,
    keyInt: 2.35,
    rimInt: 1.0,
    envInt: 0.92,
    shadowOpacity: 0.56,
    gridAlpha: 0.05,
    headlightAlpha: 0.22,
  },
  light: {
    bg: 0xeef1f6,
    fog: 0xeef1f6,
    fogDensity: 0.0088,
    asphaltBase: new THREE.Color('#ced5e0'),
    asphaltEdge: new THREE.Color('#eef1f6'),
    laneColor: new THREE.Color('#ffffff'),
    laneActiveColor: new THREE.Color('#2563eb'),
    edgeColor: new THREE.Color('#94a3b8'),
    pathCore: new THREE.Color('#60a5fa'),
    pathGlow: new THREE.Color('#2563eb'),
    pathAccel: new THREE.Color('#059669'),
    pathAccelGlow: new THREE.Color('#047857'),
    pathStop: new THREE.Color('#dc2626'),
    pathStopGlow: new THREE.Color('#991b1b'),
    pathWarn: new THREE.Color('#d97706'),
    egoPaint: 0x454a52,      // True Chrysler PAU Granite Crystal Metallic charcoal
    trafficPaint: 0xf4f6f9,  // Tesla crisp alabaster-silver
    leadPaint: 0xdbeafe,
    hemiSky: 0xffffff,
    hemiGround: 0xcbd5e1,
    hemiInt: 0.95,
    keyInt: 1.85,
    rimInt: 0.65,
    envInt: 0.85,
    shadowOpacity: 0.28,
    gridAlpha: 0.055,
    headlightAlpha: 0.0,
  },
};

function clamp(v, lo, hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

function lerp(a, b, t) {
  return a + (b - a) * t;
}

function makeHeadlightTexture() {
  const c = document.createElement('canvas');
  c.width = 128;
  c.height = 256;
  const ctx = c.getContext('2d');
  const g = ctx.createLinearGradient(0, 256, 0, 0);
  g.addColorStop(0.0, 'rgba(219, 234, 254, 0.50)');
  g.addColorStop(0.35, 'rgba(191, 219, 254, 0.18)');
  g.addColorStop(1.0, 'rgba(191, 219, 254, 0.0)');
  ctx.fillStyle = g;
  ctx.beginPath();
  ctx.moveTo(42, 256);
  ctx.lineTo(86, 256);
  ctx.lineTo(126, 0);
  ctx.lineTo(2, 0);
  ctx.closePath();
  ctx.fill();
  const tex = new THREE.CanvasTexture(c);
  tex.needsUpdate = true;
  return tex;
}

function makeUnderglowTexture() {
  const c = document.createElement('canvas');
  c.width = 256;
  c.height = 512;
  const ctx = c.getContext('2d');
  ctx.clearRect(0, 0, 256, 512);
  ctx.save();
  ctx.translate(128, 256);
  ctx.scale(0.58, 1.0);
  const g = ctx.createRadialGradient(0, 0, 18, 0, 0, 220);
  g.addColorStop(0.0, 'rgba(255,255,255,0.42)');
  g.addColorStop(0.5, 'rgba(255,255,255,0.14)');
  g.addColorStop(1.0, 'rgba(255,255,255,0.0)');
  ctx.fillStyle = g;
  ctx.beginPath();
  ctx.arc(0, 0, 220, 0, Math.PI * 2);
  ctx.fill();
  ctx.restore();
  const tex = new THREE.CanvasTexture(c);
  tex.needsUpdate = true;
  return tex;
}

function makeBrakeGlowTexture() {
  const c = document.createElement('canvas');
  c.width = 128;
  c.height = 128;
  const ctx = c.getContext('2d');
  const g = ctx.createRadialGradient(64, 34, 4, 64, 52, 60);
  g.addColorStop(0.0, 'rgba(255, 42, 42, 0.72)');
  g.addColorStop(0.45, 'rgba(239, 68, 68, 0.28)');
  g.addColorStop(1.0, 'rgba(239, 68, 68, 0.0)');
  ctx.fillStyle = g;
  ctx.fillRect(0, 0, 128, 128);
  const tex = new THREE.CanvasTexture(c);
  tex.needsUpdate = true;
  return tex;
}

const BRAKE_GLOW_TEX = makeBrakeGlowTexture();

function makePedestrianGroup() {
  const g = new THREE.Group();
  const mat = new THREE.MeshStandardMaterial({ color: 0xe2e8f0, roughness: 0.55, metalness: 0.1 });
  const accentMat = new THREE.MeshStandardMaterial({ color: 0xfb923c, roughness: 0.45, metalness: 0.1 });
  const head = new THREE.Mesh(new THREE.SphereGeometry(0.16, 12, 12), mat);
  head.position.y = 1.60;
  const torso = new THREE.Mesh(new THREE.CapsuleGeometry(0.18, 0.42, 6, 10), accentMat);
  torso.position.y = 1.12;
  torso.castShadow = true;
  const legL = new THREE.Mesh(new THREE.CylinderGeometry(0.065, 0.055, 0.72, 8), mat);
  legL.position.set(-0.09, 0.36, 0);
  const legR = legL.clone();
  legR.position.x = 0.09;
  g.add(head, torso, legL, legR);
  g.visible = false;
  return g;
}

function makeMotoGroup() {
  const g = new THREE.Group();
  const bodyMat = new THREE.MeshStandardMaterial({ color: 0xcbd5e1, roughness: 0.35, metalness: 0.45 });
  const darkMat = new THREE.MeshStandardMaterial({ color: 0x181b21, roughness: 0.85, metalness: 0.1 });
  const riderMat = new THREE.MeshStandardMaterial({ color: 0x38bdf8, roughness: 0.5 });
  const wGeo = new THREE.CylinderGeometry(0.32, 0.32, 0.14, 14);
  wGeo.rotateZ(Math.PI / 2);
  const wf = new THREE.Mesh(wGeo, darkMat); wf.position.set(0, 0.32, -0.72);
  const wr = new THREE.Mesh(wGeo, darkMat); wr.position.set(0, 0.32, 0.72);
  const frame = new THREE.Mesh(new THREE.BoxGeometry(0.34, 0.46, 1.55), bodyMat);
  frame.position.set(0, 0.62, 0);
  frame.castShadow = true;
  const rider = new THREE.Mesh(new THREE.CapsuleGeometry(0.19, 0.48, 6, 10), riderMat);
  rider.position.set(0, 1.26, 0.08);
  rider.rotation.x = 0.25;
  const helmet = new THREE.Mesh(new THREE.SphereGeometry(0.17, 12, 12), bodyMat);
  helmet.position.set(0, 1.72, -0.05);
  g.add(wf, wr, frame, rider, helmet);
  g.visible = false;
  return g;
}

/** Build a curved ribbon geometry with upward-facing (+Y) winding when advancing along -Z. */
function buildRibbonGeo(numLen, numLat) {
  const verts = (numLen + 1) * (numLat + 1);
  const pos = new Float32Array(verts * 3);
  const uvs = new Float32Array(verts * 2);
  const indices = [];
  for (let i = 0; i <= numLen; i++) {
    const v = i / numLen;
    for (let j = 0; j <= numLat; j++) {
      const u = j / numLat;
      const idx = i * (numLat + 1) + j;
      uvs[idx * 2] = u;
      uvs[idx * 2 + 1] = v;
    }
  }
  for (let i = 0; i < numLen; i++) {
    for (let j = 0; j < numLat; j++) {
      const a = i * (numLat + 1) + j;
      const b = a + 1;
      const c = a + (numLat + 1);
      const d = c + 1;
      indices.push(a, b, c, b, d, c);
    }
  }
  const geo = new THREE.BufferGeometry();
  geo.setAttribute('position', new THREE.BufferAttribute(pos, 3));
  geo.setAttribute('uv', new THREE.BufferAttribute(uvs, 2));
  geo.setIndex(indices);
  return geo;
}

function samplePolylineYZ(pts, fwd) {
  if (!pts || pts.length === 0) return [0, 0];
  if (pts.length === 1) return [Number(pts[0][1] || 0), Number(pts[0][2] || 0)];
  if (fwd <= pts[0][0]) return [Number(pts[0][1] || 0), Number(pts[0][2] || 0)];
  for (let i = 0; i < pts.length - 1; i++) {
    const a = pts[i];
    const b = pts[i + 1];
    if (fwd <= b[0]) {
      const span = Math.max(0.001, b[0] - a[0]);
      const t = (fwd - a[0]) / span;
      return [
        Number(a[1] || 0) + (Number(b[1] || 0) - Number(a[1] || 0)) * t,
        Number(a[2] || 0) + (Number(b[2] || 0) - Number(a[2] || 0)) * t,
      ];
    }
  }
  const last = pts[pts.length - 1];
  const prev = pts[pts.length - 2];
  const span = Number(last[0] || 0) - Number(prev[0] || 0);
  if (span < 0.5) {
    return [Number(last[1] || 0), Number(last[2] || 0)];
  }
  const slopeY = (Number(last[1] || 0) - Number(prev[1] || 0)) / span;
  return [
    Number(last[1] || 0) + clamp(slopeY, -0.25, 0.25) * (fwd - Number(last[0] || 0)),
    Number(last[2] || 0),
  ];
}

function samplePolylineY(pts, fwd) {
  return samplePolylineYZ(pts, fwd)[0];
}

function updateRibbonVertices(geo, numLen, numLat, centerFn, halfWidthFn, yOffset, minFwd, maxFwd, elevFn) {
  const attr = geo.attributes.position;
  const arr = attr.array;
  for (let i = 0; i <= numLen; i++) {
    const t = i / numLen;
    const fwd = minFwd + (maxFwd - minFwd) * (t * 0.55 + t * t * 0.45);
    const cx = centerFn(fwd);
    const hw = halfWidthFn(fwd, t);
    const ey = yOffset + (elevFn ? elevFn(fwd) : 0);
    for (let j = 0; j <= numLat; j++) {
      const u = (j / numLat) * 2.0 - 1.0;
      const idx = (i * (numLat + 1) + j) * 3;
      arr[idx] = cx + u * hw;
      arr[idx + 1] = ey;
      arr[idx + 2] = -fwd;
    }
  }
  attr.needsUpdate = true;
}

function makeTruckSlot(themeName) {
  const th = THEMES[themeName];
  const group = new THREE.Group();
  const bodyMat = new THREE.MeshPhysicalMaterial({
    color: new THREE.Color(th.trafficPaint),
    metalness: 0.22,
    roughness: 0.38,
    clearcoat: 0.4,
    clearcoatRoughness: 0.25,
  });
  const cabMat = new THREE.MeshPhysicalMaterial({
    color: new THREE.Color(th.trafficPaint).multiplyScalar(0.92),
    metalness: 0.28,
    roughness: 0.34,
    clearcoat: 0.5,
  });
  const glassMat = new THREE.MeshPhysicalMaterial({
    color: new THREE.Color(0x0f172a),
    metalness: 0.35,
    roughness: 0.08,
    transparent: true,
    opacity: 0.9,
  });
  const tireMat = new THREE.MeshStandardMaterial({ color: 0x181b21, roughness: 0.85, metalness: 0.08 });
  const tailMat = new THREE.MeshStandardMaterial({
    color: 0x88131a, emissive: 0xff2a2a, emissiveIntensity: 0.55, roughness: 0.3,
  });

  // Cargo box trailer (Tesla ghost-silver semi look)
  const box = new THREE.Mesh(new THREE.BoxGeometry(2.45, 2.75, 8.2), bodyMat);
  box.position.set(0, 1.98, 1.25);
  box.castShadow = true;
  box.receiveShadow = true;
  group.add(box);

  // Tractor cab in front (-Z)
  const cab = new THREE.Mesh(new THREE.BoxGeometry(2.35, 2.05, 2.75), cabMat);
  cab.position.set(0, 1.55, -4.35);
  cab.castShadow = true;
  group.add(cab);

  const wind = new THREE.Mesh(new THREE.BoxGeometry(2.05, 0.72, 0.12), glassMat);
  wind.position.set(0, 1.95, -5.72);
  group.add(wind);

  const wheelGeo = new THREE.CylinderGeometry(0.48, 0.48, 0.34, 16);
  wheelGeo.rotateZ(Math.PI / 2);
  for (const [wx, wz] of [[-1.18, 4.3], [1.18, 4.3], [-1.18, 2.9], [1.18, 2.9], [-1.15, -3.5], [1.15, -3.5], [-1.15, -5.0], [1.15, -5.0]]) {
    const w = new THREE.Mesh(wheelGeo, tireMat);
    w.position.set(wx, 0.48, wz);
    w.castShadow = true;
    group.add(w);
  }

  for (const tx of [-0.95, 0.95]) {
    const tl = new THREE.Mesh(new THREE.BoxGeometry(0.36, 0.14, 0.08), tailMat);
    tl.position.set(tx, 0.92, 5.36);
    group.add(tl);
  }

  const haloMat = new THREE.MeshBasicMaterial({
    color: 0x3b82f6, transparent: true, opacity: 0.0, depthWrite: false, side: THREE.DoubleSide,
  });
  const halo = new THREE.Mesh(new THREE.RingGeometry(1.5, 1.64, 48), haloMat);
  halo.rotation.x = -Math.PI / 2;
  halo.scale.set(1.08, 3.85, 1.0);
  halo.position.y = 0.032;
  group.add(halo);

  return { group, paintMats: [bodyMat, cabMat], brakeMats: [tailMat], haloMat };
}

function makeSpeedSignTexture(mph) {
  const c = document.createElement('canvas');
  c.width = 256;
  c.height = 320;
  const ctx = c.getContext('2d');
  ctx.fillStyle = '#ffffff';
  ctx.fillRect(0, 0, 256, 320);
  ctx.strokeStyle = '#111827';
  ctx.lineWidth = 14;
  ctx.strokeRect(12, 12, 232, 296);
  ctx.fillStyle = '#111827';
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';
  ctx.font = '800 36px -apple-system, BlinkMacSystemFont, system-ui, sans-serif';
  ctx.fillText('SPEED', 128, 66);
  ctx.fillText('LIMIT', 128, 108);
  ctx.font = '900 128px -apple-system, BlinkMacSystemFont, system-ui, sans-serif';
  ctx.fillText(String(mph), 128, 224);
  const tex = new THREE.CanvasTexture(c);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.needsUpdate = true;
  return tex;
}

/**
 * Normalize an arbitrary artist-authored GLB vehicle model:
 * - Aligns longest horizontal axis along Z (front toward -Z after yawOffset)
 * - Scales uniformly to targetLength in meters
 * - Centers horizontally and places bottom tires flush on y = 0
 * - Tags paint materials so we can repaint ego Granite Crystal & traffic Tesla ghost-silver
 */
function normalizeVehicleTemplate(gltfScene, spec) {
  const wrapper = new THREE.Group();
  const inner = gltfScene;
  wrapper.add(inner);

  // First measure raw bounds
  inner.updateMatrixWorld(true);
  let box = new THREE.Box3().setFromObject(inner);
  let size = new THREE.Vector3();
  box.getSize(size);

  // Align longer axis along Z
  if (size.x > size.z) {
    inner.rotation.y = Math.PI / 2;
  }
  inner.rotation.y += spec.yawOffset || 0;
  inner.updateMatrixWorld(true);

  box = new THREE.Box3().setFromObject(inner);
  box.getSize(size);
  const scale = spec.targetLength / Math.max(0.01, size.z);
  inner.scale.multiplyScalar(scale);
  if (spec.scaleBias) {
    inner.scale.x *= spec.scaleBias[0];
    inner.scale.y *= spec.scaleBias[1];
    inner.scale.z *= spec.scaleBias[2];
  }
  inner.updateMatrixWorld(true);

  box = new THREE.Box3().setFromObject(inner);
  const center = new THREE.Vector3();
  box.getCenter(center);
  inner.position.x -= center.x;
  inner.position.z -= center.z;
  inner.position.y -= box.min.y;
  inner.updateMatrixWorld(true);

  const finalSize = new THREE.Vector3();
  new THREE.Box3().setFromObject(inner).getSize(finalSize);
  wrapper.userData.size = finalSize;
  wrapper.userData.paintNames = new Set((spec.paintMats || []).map(n => n.toLowerCase()));
  wrapper.userData.blackoutNames = new Set((spec.blackoutMats || []).map(n => n.toLowerCase()));
  wrapper.userData.hideNames = new Set((spec.hideMats || []).map(n => n.toLowerCase()));
  wrapper.userData.smokedTailNames = new Set((spec.smokedTailMats || []).map(n => n.toLowerCase()));
  return wrapper;
}

function isGlassLike(mat) {
  const name = (mat.name || '').toLowerCase();
  if (/(glass|window|windshield|vidro|vidrio|cristal|mirror)/.test(name) && !/(light|tail)/.test(name)) return true;
  if (mat.transparent && (mat.opacity ?? 1) < 0.88 && !/(light|tail|red_)/.test(name)) return true;
  return false;
}

function isLightLike(mat) {
  const name = (mat.name || '').toLowerCase();
  return /(tail|tailight|brake|stop|lantern|rearlight|red_light|back_light|luz|headlight|farol|blinker|turn|signal|reverse|emissive)/.test(name);
}

function isWheelOrTrim(mat) {
  const name = (mat.name || '').toLowerCase();
  return /(tire|tyre|rubber|wheel|rim|rin|disk|pneu|roda|bajo|plast|mold-tech|black|trim|grill|chrome|cromo|iron|plastic|chassis|under|interior|int|seat|04_-_default|07_-_default)/.test(name);
}

function cloneAndStyleVehicle(template, isEgo, themeName) {
  const th = THEMES[themeName];
  const root = template.clone(true);
  const paintNames = template.userData.paintNames || new Set();
  const blackoutNames = template.userData.blackoutNames || new Set();
  const hideNames = template.userData.hideNames || new Set();
  const smokedTailNames = template.userData.smokedTailNames || new Set();
  const paintMats = [];
  const brakeMats = [];

  root.traverse((obj) => {
    if (!obj.isMesh) return;
    const origMats = Array.isArray(obj.material) ? obj.material : [obj.material];
    if (isEgo && origMats.length > 0 && origMats.every(m => m && hideNames.has((m.name || '').toLowerCase()))) {
      obj.visible = false;
      return;
    }
    obj.castShadow = true;
    obj.receiveShadow = true;

    const newMats = origMats.map((m) => {
      if (!m) return m;
      const mName = (m.name || '').toLowerCase();
      const isPaint = paintNames.has(mName) || /(carpaint|car_paint|body_paint|paint)/.test(mName);

      if (isPaint) {
        const pm = new THREE.MeshPhysicalMaterial({
          name: m.name,
          color: new THREE.Color(isEgo ? th.egoPaint : th.trafficPaint),
          metalness: isEgo ? 0.64 : 0.25,
          roughness: isEgo ? 0.25 : 0.36,
          clearcoat: isEgo ? 0.92 : 0.55,
          clearcoatRoughness: isEgo ? 0.09 : 0.22,
          side: m.side ?? THREE.FrontSide,
        });
        paintMats.push(pm);
        return pm;
      }

      if (isEgo && smokedTailNames.has(mName)) {
        return new THREE.MeshPhysicalMaterial({
          name: m.name,
          color: new THREE.Color(0x1d2128),
          metalness: 0.35,
          roughness: 0.22,
          clearcoat: 0.7,
          clearcoatRoughness: 0.14,
          transparent: false,
          opacity: 1.0,
          side: m.side ?? THREE.FrontSide,
        });
      }

      if (isEgo && blackoutNames.has(mName)) {
        return new THREE.MeshPhysicalMaterial({
          name: m.name,
          color: new THREE.Color(0x1a1d24),
          metalness: 0.45,
          roughness: 0.30,
          clearcoat: 0.6,
          clearcoatRoughness: 0.18,
          side: m.side ?? THREE.FrontSide,
        });
      }

      if (isLightLike(m)) {
        const cm = m.clone();
        const isRear = /(tail|tailight|brake|stop|rear|lantern|red_light|back_light|luz2)/.test(mName);
        if (isRear) {
          cm.color = new THREE.Color(0x88131a);
          cm.emissive = new THREE.Color(0xff2a2a);
          cm.emissiveIntensity = isEgo ? 0.95 : 0.48;
          brakeMats.push(cm);
        }
        return cm;
      }

      if (isGlassLike(m)) {
        return new THREE.MeshPhysicalMaterial({
          name: m.name,
          color: new THREE.Color(themeName === 'light' ? 0x1e293b : 0x0b1220),
          metalness: 0.3,
          roughness: 0.06,
          clearcoat: 1.0,
          clearcoatRoughness: 0.04,
          transparent: true,
          opacity: 0.88,
          side: m.side ?? THREE.FrontSide,
        });
      }

      // Preserve wheels, rims, trim & chrome cleanly — only darken tires/plastic, never wash them white!
      const cloned = m.clone();
      if (/(tire|rubber|pneu|bajo|plast|mold-tech)/.test(mName)) {
        cloned.color = new THREE.Color(0x181b21);
        cloned.roughness = 0.85;
        cloned.metalness = 0.08;
      } else if (/(camry_rin|rim|wheel|disk|iron)/.test(mName)) {
        cloned.color = new THREE.Color(isEgo ? 0x1b1f26 : 0x525b6c);
        cloned.metalness = isEgo ? 0.78 : 0.82;
        cloned.roughness = isEgo ? 0.26 : 0.28;
      } else if (!isEgo && !isWheelOrTrim(m) && !cloned.map) {
        cloned.color = new THREE.Color(th.trafficPaint).multiplyScalar(0.88);
        cloned.roughness = 0.42;
        cloned.metalness = 0.2;
        paintMats.push(cloned);
      }
      return cloned;
    });

    obj.material = Array.isArray(obj.material) ? newMats : newMats[0];
  });

  // Add subtle universal rear brake strip glow bar for reliable brake state feedback across all models
  const size = template.userData.size || new THREE.Vector3(1.9, 1.5, 4.7);
  const stripMat = new THREE.MeshBasicMaterial({
    color: 0xff2828, transparent: true, opacity: isEgo ? 0.72 : 0.35, depthWrite: false,
  });
  const strip = new THREE.Mesh(new THREE.PlaneGeometry(size.x * (isEgo ? 0.76 : 0.58), isEgo ? 0.052 : 0.065), stripMat);
  strip.position.set(0, size.y * (isEgo ? 0.48 : 0.52), size.z / 2 + (isEgo ? 0.01 : 0.03));
  strip.visible = false; // only lit during braking so real GLB taillights shine cleanly!
  root.add(strip);

  // 2023 Chrysler Pacifica S-Appearance full-width horizontal LED racetrack taillight bar on ego
  if (isEgo) {
    const barY = size.y * 0.48;
    const barHousingMat = new THREE.MeshPhysicalMaterial({
      color: new THREE.Color(0x111318),
      metalness: 0.4,
      roughness: 0.16,
      clearcoat: 1.0,
      clearcoatRoughness: 0.06,
    });
    const barHousing = new THREE.Mesh(
      new THREE.BoxGeometry(size.x * 0.80, 0.13, 0.08),
      barHousingMat
    );
    barHousing.position.set(0, barY, size.z / 2 - 0.05);
    root.add(barHousing);

    const ledMat = new THREE.MeshStandardMaterial({
      color: new THREE.Color(0x991b1b),
      emissive: new THREE.Color(0xff1e27),
      emissiveIntensity: 1.15,
      roughness: 0.18,
    });
    const ledMain = new THREE.Mesh(
      new THREE.BoxGeometry(size.x * 0.76, 0.048, 0.03),
      ledMat
    );
    ledMain.position.set(0, barY, size.z / 2 - 0.015);
    root.add(ledMain);

    for (const sx of [-1, 1]) {
      const blade = new THREE.Mesh(
        new THREE.BoxGeometry(0.22, 0.085, 0.032),
        ledMat
      );
      blade.position.set(sx * size.x * 0.34, barY, size.z / 2 - 0.015);
      root.add(blade);
    }
    brakeMats.push(ledMat);
  }

  // Subtle primary lead halo ring on asphalt
  const haloMat = new THREE.MeshBasicMaterial({
    color: 0x3b82f6, transparent: true, opacity: 0.0, depthWrite: false, side: THREE.DoubleSide,
  });
  const halo = new THREE.Mesh(new THREE.RingGeometry(1.42, 1.54, 48), haloMat);
  halo.rotation.x = -Math.PI / 2;
  halo.scale.set(0.92, 1.88, 1.0);
  halo.position.y = 0.032;
  root.add(halo);

  // Soft ruby taillight reflection on wet asphalt when braking
  const brakeGlowMat = new THREE.MeshBasicMaterial({
    map: BRAKE_GLOW_TEX, transparent: true, opacity: 0.0, depthWrite: false, blending: THREE.AdditiveBlending,
  });
  const brakeGlow = new THREE.Mesh(new THREE.PlaneGeometry(size.x * 1.45, 2.8), brakeGlowMat);
  brakeGlow.rotation.x = -Math.PI / 2;
  brakeGlow.position.set(0, 0.024, size.z / 2 + 1.05);
  brakeGlow.renderOrder = 3;
  root.add(brakeGlow);

  return { group: root, paintMats, brakeMats, strip, stripMat, haloMat, brakeGlowMat, size };
}

function makeDemoScene(tSec, demoAlert = '') {
  const curve = Math.sin(tSec * 0.24) * 0.0030;
  const vMph = 52.0 + Math.sin(tSec * 0.55) * 4.2;
  const hvKw = 26.0 + Math.sin(tSec * 0.65) * 18.0;
  const xs = [0, 3, 7, 12, 18, 25, 33, 42, 52, 64, 78, 92, 108, 125];
  const mkElevZ = (x) => -Math.sin(Math.min(Math.PI, (x / 120) * Math.PI)) * 1.45;
  const path = xs.map(x => [x, curve * x * x, +(mkElevZ(x)).toFixed(2)]);
  const mkLane = (off) => xs.map(x => [x, curve * x * x + off, +(1.22 + mkElevZ(x)).toFixed(2)]);
  const leadX = 24.5 + Math.sin(tSec * 0.7) * 3.0;
  const passX = ((tSec * 5.8) % 88) - 6;
  const bsRightActive = Math.sin(tSec * 0.42) > 0.15;
  const isStop = demoAlert === 'stop';
  const isGreen = demoAlert === 'green';
  const vMs = Math.max(1.0, vMph * 0.44704);

  return {
    v_ego_mph: Math.round(vMph * 10) / 10,
    v_cruise_mph: 55,
    engaged: true,
    mads_enabled: true,
    mads_active: true,
    gear: 'D',
    steer_deg: Math.round(curve * 3800 * 10) / 10,
    road_name: 'Shore Dr (Demo)',
    speed_limit_mph: 55,
    speed_limit_source: 'personal',
    hv_kw: Math.round(hvKw * 10) / 10,
    ev_soc_pct: 74,
    engine_rpm: 0,
    brake_pad: false,
    brake_pressed: isStop,
    a_target: isStop ? -1.4 : (isGreen ? 0.85 : Math.round(Math.sin(tSec * 0.5) * 0.65 * 100) / 100),
    should_stop: isStop,
    green_light_alert: isGreen,
    lead_depart_alert: false,
    ev_ramp_active: hvKw > 32 && !isStop,
    assist_reason: isStop ? 'red_light_stop' : '',
    left_blinker: false,
    right_blinker: false,
    left_blindspot: false,
    right_blindspot: bsRightActive,
    gps_ok: false,
    ev_ramp_mode: 'on',
    hybrid_hud_mode: 'on',
    signs_count: 1,
    path,
    lane_lines: [
      { prob: 0.85, pts: mkLane(-5.45) },
      { prob: 0.96, pts: mkLane(-1.85) },
      { prob: 0.96, pts: mkLane(1.85) },
      { prob: 0.85, pts: mkLane(5.45) },
    ],
    road_edges: [
      { std: 0.2, pts: mkLane(-6.3) },
      { std: 0.2, pts: mkLane(6.3) },
    ],
    leads: [
      {
        id: 'lead1', x: leadX, y: curve * leadX * leadX,
        v_mph: Math.round(vMph - 2), v_rel: -0.9,
        t_gap: Math.round((leadX / vMs) * 10) / 10,
        a: isStop ? -2.2 : 0.0, primary: true,
      },
    ],
    tracks: [
      { id: 101, x: passX, y: curve * Math.max(0, passX) ** 2 - 3.7, v_rel: 3.5 },
      { id: 102, x: 46 + Math.sin(tSec * 0.35) * 4, y: curve * 46 * 46 + 3.7, v_rel: -0.4 },
      { id: 103, x: 64 + Math.cos(tSec * 0.3) * 5, y: curve * 64 * 64 - 3.7, v_rel: 1.2 },
    ],
  };
}

export class RealityView {
  constructor(canvas, opts = {}) {
    this.canvas = canvas;
    this.themeName = opts.theme === 'light' ? 'light' : 'dark';
    this.demoMode = !!opts.demoMode;
    this.demoBlinker = opts.demoBlinker || '';
    this.demoAlert = opts.demoAlert || '';
    this.leadTagEl = opts.leadTagEl || null;
    this.onCameraStateChange = opts.onCameraStateChange || null;
    this.running = false;
    this.rafId = 0;
    this.lastFrameTs = 0;
    this.lastSceneTs = 0;
    this.scrollDist = 0;
    this.demoClock = 3.2;
    this.visionDets = [];
    this._signFwd = 58.0;
    this._signMph = 0;
    this.sceneData = makeDemoScene(this.demoClock, this.demoAlert);
    this.smoothVEgo = 0;

    // WebGL2 PBR Renderer with soft real-time shadows
    this.renderer = new THREE.WebGLRenderer({
      canvas,
      antialias: true,
      powerPreference: 'high-performance',
    });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    this.renderer.outputColorSpace = THREE.SRGBColorSpace;
    this.renderer.toneMapping = THREE.ACESFilmicToneMapping;
    this.renderer.toneMappingExposure = 1.08;
    this.renderer.shadowMap.enabled = true;
    this.renderer.shadowMap.type = THREE.PCFSoftShadowMap;

    // Scene + official Three.js RoomEnvironment studio HDRI
    this.scene = new THREE.Scene();
    const pmrem = new THREE.PMREMGenerator(this.renderer);
    this.envTex = pmrem.fromScene(new RoomEnvironment(), 0.04).texture;
    this.scene.environment = this.envTex;
    pmrem.dispose();

    this.camera = new THREE.PerspectiveCamera(42, 16 / 9, 0.5, 320);
    this.camera.position.set(0, 5.05, 14.8);
    this.cameraTarget = new THREE.Vector3(0, 0.9, -24);
    this.camera.lookAt(this.cameraTarget);

    this.orbitYaw = 0;
    this.orbitPitch = 0;
    this.orbitZoom = 1.0;
    this.isDragging = false;
    this.lastInteractTs = 0;
    this.userOrbited = false;
    this._bindCameraControls();

    // Studio Lighting + PCFSoftShadowMap key light
    this.hemi = new THREE.HemisphereLight(0xdbeafe, 0x0f172a, 0.72);
    this.keyLight = new THREE.DirectionalLight(0xffffff, 2.35);
    this.keyLight.position.set(16, 28, 18);
    this.keyLight.castShadow = true;
    this.keyLight.shadow.mapSize.set(2048, 2048);
    this.keyLight.shadow.bias = -0.0004;
    this.keyLight.shadow.normalBias = 0.025;
    this.keyLight.shadow.camera.left = -22;
    this.keyLight.shadow.camera.right = 22;
    this.keyLight.shadow.camera.top = 24;
    this.keyLight.shadow.camera.bottom = -65;
    this.keyLight.shadow.camera.near = 1;
    this.keyLight.shadow.camera.far = 130;
    this.rimLight = new THREE.DirectionalLight(0x93c5fd, 1.0);
    this.rimLight.position.set(-16, 12, -26);
    this.scene.add(this.hemi, this.keyLight, this.rimLight);

    // Infinite studio ground plane (with #include <colorspace_fragment> to match bg seamlessly!)
    this.groundMat = new THREE.ShaderMaterial({
      depthWrite: false,
      uniforms: {
        uColor: { value: new THREE.Color(0x0c0f15) },
        uGridColor: { value: new THREE.Color(0xffffff) },
        uGridAlpha: { value: 0.05 },
        uScroll: { value: 0 },
      },
      vertexShader: `
        varying vec3 vWorld;
        void main() {
          vec4 w = modelMatrix * vec4(position, 1.0);
          vWorld = w.xyz;
          gl_Position = projectionMatrix * viewMatrix * w;
        }
      `,
      fragmentShader: `
        uniform vec3 uColor;
        uniform vec3 uGridColor;
        uniform float uGridAlpha;
        uniform float uScroll;
        varying vec3 vWorld;
        void main() {
          float gx = abs(fract(vWorld.x / 6.0 - 0.5) - 0.5) / max(fwidth(vWorld.x / 6.0), 0.001);
          float gz = abs(fract((vWorld.z + uScroll) / 6.0 - 0.5) - 0.5) / max(fwidth((vWorld.z + uScroll) / 6.0), 0.001);
          float line = 1.0 - min(min(gx, gz), 1.0);
          float distFade = exp(-length(vWorld.xz) * 0.022);
          vec3 col = mix(uColor, uGridColor, line * uGridAlpha * distFade);
          gl_FragColor = vec4(col, 1.0);
          #include <colorspace_fragment>
        }
      `,
    });
    const ground = new THREE.Mesh(new THREE.PlaneGeometry(520, 520), this.groundMat);
    ground.rotation.x = -Math.PI / 2;
    ground.position.set(0, -0.02, -90);
    ground.renderOrder = 0;
    this.scene.add(ground);

    // Real-time PCF soft shadow catcher plane right on top of road
    this.shadowPlaneMat = new THREE.ShadowMaterial({ opacity: 0.56 });
    const shadowPlane = new THREE.Mesh(new THREE.PlaneGeometry(80, 180), this.shadowPlaneMat);
    shadowPlane.rotation.x = -Math.PI / 2;
    shadowPlane.position.set(0, 0.008, -45);
    shadowPlane.receiveShadow = true;
    shadowPlane.renderOrder = 2;
    this.scene.add(shadowPlane);

    // Curved asphalt road ribbon
    this.roadGeo = buildRibbonGeo(48, 2);
    this.roadMat = new THREE.ShaderMaterial({
      transparent: true,
      depthWrite: false,
      side: THREE.DoubleSide,
      uniforms: {
        uBase: { value: new THREE.Color('#1a202c') },
        uEdge: { value: new THREE.Color('#0c0f15') },
      },
      vertexShader: `
        varying vec2 vUv;
        void main() {
          vUv = uv;
          gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0);
        }
      `,
      fragmentShader: `
        uniform vec3 uBase;
        uniform vec3 uEdge;
        varying vec2 vUv;
        void main() {
          float lat = abs(vUv.x * 2.0 - 1.0);
          float shoulder = 1.0 - smoothstep(0.76, 1.0, lat);
          float centerSheen = exp(-lat * lat * 4.5) * 0.032;
          float farFade = 1.0 - smoothstep(0.62, 1.0, vUv.y);
          vec3 col = mix(uEdge, uBase + centerSheen, shoulder);
          gl_FragColor = vec4(col, shoulder * farFade * 0.90);
          #include <colorspace_fragment>
        }
      `,
    });
    const roadMesh = new THREE.Mesh(this.roadGeo, this.roadMat);
    roadMesh.renderOrder = 1;
    this.scene.add(roadMesh);

    // 4 Live Lane Lines (active ego lane glows electric blue like CarrotHUD 3D!)
    this.laneMeshes = [];
    for (let i = 0; i < 4; i++) {
      const isOuter = (i === 0 || i === 3);
      const geo = buildRibbonGeo(48, 1);
      const mat = new THREE.ShaderMaterial({
        transparent: true,
        depthWrite: false,
        side: THREE.DoubleSide,
        uniforms: {
          uColor: { value: new THREE.Color('#cbd5e1') },
          uOpacity: { value: isOuter ? 0.50 : 0.80 },
          uDashed: { value: isOuter ? 0.0 : 1.0 },
          uScroll: { value: 0 },
        },
        vertexShader: `
          varying vec2 vUv;
          varying float vFwd;
          void main() {
            vUv = uv;
            vFwd = -position.z;
            gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0);
          }
        `,
        fragmentShader: `
          uniform vec3 uColor;
          uniform float uOpacity;
          uniform float uDashed;
          uniform float uScroll;
          varying vec2 vUv;
          varying float vFwd;
          void main() {
            float lat = 1.0 - smoothstep(0.45, 1.0, abs(vUv.x * 2.0 - 1.0));
            float dash = mix(1.0, smoothstep(0.38, 0.43, fract((vFwd + uScroll) / 9.5)), uDashed);
            float distFade = (1.0 - smoothstep(82.0, 125.0, vFwd)) * smoothstep(-4.0, 2.0, vFwd);
            gl_FragColor = vec4(uColor, uOpacity * lat * dash * distFade);
          }
        `,
      });
      const m = new THREE.Mesh(geo, mat);
      m.renderOrder = 3;
      this.scene.add(m);
      this.laneMeshes.push({ mesh: m, geo, mat });
    }

    this.edgeMeshes = [];
    for (let i = 0; i < 2; i++) {
      const geo = buildRibbonGeo(40, 1);
      const mat = new THREE.MeshBasicMaterial({
        color: 0x64748b, transparent: true, opacity: 0.34, depthWrite: false, side: THREE.DoubleSide,
      });
      const m = new THREE.Mesh(geo, mat);
      m.renderOrder = 2;
      this.scene.add(m);
      this.edgeMeshes.push({ mesh: m, geo, mat });
    }

    // Luminous Tesla FSD path ribbon with subtle forward-flowing CarrotHUD chevrons!
    this.pathGeo = buildRibbonGeo(56, 1);
    this.pathMat = new THREE.ShaderMaterial({
      transparent: true,
      depthWrite: false,
      side: THREE.DoubleSide,
      uniforms: {
        uCore: { value: new THREE.Color('#60a5fa') },
        uGlow: { value: new THREE.Color('#2563eb') },
        uScroll: { value: 0 },
        uAlpha: { value: 0.92 },
      },
      vertexShader: `
        varying vec2 vUv;
        varying float vFwd;
        void main() {
          vUv = uv;
          vFwd = -position.z;
          gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0);
        }
      `,
      fragmentShader: `
        uniform vec3 uCore;
        uniform vec3 uGlow;
        uniform float uScroll;
        uniform float uAlpha;
        varying vec2 vUv;
        varying float vFwd;
        void main() {
          float d = abs(vUv.x * 2.0 - 1.0);
          float body = exp(-d * d * 2.3);
          float rail = smoothstep(0.68, 0.80, d) * (1.0 - smoothstep(0.86, 0.99, d)) * 0.92;
          // Crisp forward-flowing chevron wave inside the lane ribbon
          float chevPhase = fract((vFwd - uScroll * 0.65) * 0.16 + d * 0.55);
          float chev = smoothstep(0.76, 0.86, chevPhase) * (1.0 - smoothstep(0.92, 0.99, chevPhase)) * (1.0 - smoothstep(0.50, 0.78, d)) * 0.45;
          float nearFade = smoothstep(0.0, 0.08, vUv.y);
          float farFade = 1.0 - smoothstep(0.74, 1.0, vUv.y);
          float alpha = clamp((body * 0.48 + rail + chev) * nearFade * farFade * uAlpha, 0.0, 0.95);
          vec3 col = mix(uGlow, uCore, clamp(body * 0.45 + rail * 0.9 + chev * 1.1, 0.0, 1.0));
          gl_FragColor = vec4(col, alpha);
          #include <colorspace_fragment>
        }
      `,
    });
    const pathMesh = new THREE.Mesh(this.pathGeo, this.pathMat);
    pathMesh.renderOrder = 3;
    this.scene.add(pathMesh);

    // Ego container (GLB model attaches here once loaded)
    this.egoRoot = new THREE.Group();
    this.egoRoot.position.set(0, 0, 2.35);
    this.scene.add(this.egoRoot);
    this.egoVehicle = null;

    // Subtle headlight cones (dark mode)
    this.headlightMat = new THREE.MeshBasicMaterial({
      map: makeHeadlightTexture(), transparent: true, opacity: 0.22, depthWrite: false, blending: THREE.AdditiveBlending,
    });
    for (const side of [-1, 1]) {
      const cone = new THREE.Mesh(new THREE.PlaneGeometry(2.6, 18), this.headlightMat);
      cone.rotation.x = -Math.PI / 2;
      cone.position.set(side * 0.78, 0.03, -9.2);
      cone.renderOrder = 3;
      this.egoRoot.add(cone);
    }

    // Subtle soft radial Hybrid underglow
    this.evGlowMat = new THREE.MeshBasicMaterial({
      map: makeUnderglowTexture(), color: 0x38bdf8, transparent: true, opacity: 0.20, depthWrite: false,
      blending: THREE.AdditiveBlending,
    });
    const evGlow = new THREE.Mesh(new THREE.PlaneGeometry(3.8, 6.8), this.evGlowMat);
    evGlow.rotation.x = -Math.PI / 2;
    evGlow.position.y = 0.018;
    evGlow.renderOrder = 2;
    this.egoRoot.add(evGlow);

    // Subtle blind-spot warning arcs beside ego
    this.bsLeftArc = this._makeBlindspotArc(-1);
    this.bsRightArc = this._makeBlindspotArc(1);
    this.scene.add(this.bsLeftArc, this.bsRightArc);

    // Animated amber turn-signal bars on ego rear corners
    this.egoBlinkLMat = new THREE.MeshBasicMaterial({ color: 0xffa000, transparent: true, opacity: 0.0, depthWrite: false });
    this.egoBlinkRMat = new THREE.MeshBasicMaterial({ color: 0xffa000, transparent: true, opacity: 0.0, depthWrite: false });
    const blMesh = new THREE.Mesh(new THREE.PlaneGeometry(0.42, 0.14), this.egoBlinkLMat);
    blMesh.position.set(-0.74, 0.90, 2.66);
    const brMesh = new THREE.Mesh(new THREE.PlaneGeometry(0.42, 0.14), this.egoBlinkRMat);
    brMesh.position.set(0.74, 0.90, 2.66);
    blMesh.renderOrder = 5;
    brMesh.renderOrder = 5;
    this.egoRoot.add(blMesh, brMesh);

    // Target-lane change carpet with animated forward chevrons (turns red if blind-spot occupied!)
    this.lcGeo = buildRibbonGeo(36, 1);
    this.lcMat = new THREE.ShaderMaterial({
      transparent: true,
      depthWrite: false,
      side: THREE.DoubleSide,
      uniforms: {
        uColor: { value: new THREE.Color('#38bdf8') },
        uScroll: { value: 0 },
        uAlpha: { value: 0.0 },
      },
      vertexShader: `
        varying vec2 vUv;
        varying float vFwd;
        void main() {
          vUv = uv;
          vFwd = -position.z;
          gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0);
        }
      `,
      fragmentShader: `
        uniform vec3 uColor;
        uniform float uScroll;
        uniform float uAlpha;
        varying vec2 vUv;
        varying float vFwd;
        void main() {
          float d = abs(vUv.x * 2.0 - 1.0);
          float fill = (1.0 - smoothstep(0.65, 1.0, d)) * 0.36;
          float edge = smoothstep(0.72, 0.84, d) * (1.0 - smoothstep(0.90, 1.0, d)) * 0.85;
          float chevP = fract((vFwd - uScroll * 0.72) * 0.18 + d * 0.50);
          float chev = smoothstep(0.72, 0.82, chevP) * (1.0 - smoothstep(0.90, 0.98, chevP)) * (1.0 - smoothstep(0.55, 0.80, d)) * 0.65;
          float fade = smoothstep(0.0, 0.10, vUv.y) * (1.0 - smoothstep(0.70, 1.0, vUv.y));
          gl_FragColor = vec4(uColor, clamp((fill + edge + chev) * fade * uAlpha, 0.0, 0.85));
          #include <colorspace_fragment>
        }
      `,
    });
    this.lcMesh = new THREE.Mesh(this.lcGeo, this.lcMat);
    this.lcMesh.renderOrder = 3;
    this.scene.add(this.lcMesh);
    this._lcSide = -1;
    this._lcOpacity = 0.0;

    // 3D glowing red stop-line bar across ego lane (should_stop / red_light_stop / queue_slow)
    this.stopBarMat = new THREE.MeshBasicMaterial({
      color: 0xef4444, transparent: true, opacity: 0.0, depthWrite: false, side: THREE.DoubleSide,
    });
    this.stopBarMesh = new THREE.Mesh(new THREE.PlaneGeometry(3.8, 0.34), this.stopBarMat);
    this.stopBarMesh.rotation.x = -Math.PI / 2;
    this.stopBarMesh.renderOrder = 4;
    this.stopBarMesh.visible = false;
    this.scene.add(this.stopBarMesh);

    // 3D roadside US Speed Limit sign scrolling past on right shoulder
    this.speedSignGroup = new THREE.Group();
    const signPole = new THREE.Mesh(
      new THREE.CylinderGeometry(0.055, 0.065, 3.0, 10),
      new THREE.MeshStandardMaterial({ color: 0x64748b, metalness: 0.65, roughness: 0.4 })
    );
    signPole.position.y = 1.5;
    signPole.castShadow = true;
    this.speedSignGroup.add(signPole);
    this._speedSignFaceMat = new THREE.MeshBasicMaterial({ map: makeSpeedSignTexture(55), side: THREE.DoubleSide });
    const signBoard = new THREE.Mesh(new THREE.PlaneGeometry(1.15, 1.44), this._speedSignFaceMat);
    signBoard.position.set(0, 2.75, 0.06);
    this.speedSignGroup.add(signBoard);
    this.speedSignGroup.visible = false;
    this.scene.add(this.speedSignGroup);

    // Floating 3D traffic-light indicator beacon (driven by optional on-phone VisionAI)
    this.tlBeaconGroup = new THREE.Group();
    const tlHousing = new THREE.Mesh(
      new THREE.BoxGeometry(0.56, 1.38, 0.34),
      new THREE.MeshStandardMaterial({ color: 0x111827, roughness: 0.5, metalness: 0.4 })
    );
    this.tlBeaconGroup.add(tlHousing);
    this._tlOrbs = {
      red: new THREE.Mesh(new THREE.SphereGeometry(0.16, 16, 16), new THREE.MeshBasicMaterial({ color: 0xef4444 })),
      yellow: new THREE.Mesh(new THREE.SphereGeometry(0.16, 16, 16), new THREE.MeshBasicMaterial({ color: 0xfbbf24 })),
      green: new THREE.Mesh(new THREE.SphereGeometry(0.16, 16, 16), new THREE.MeshBasicMaterial({ color: 0x22c55e })),
    };
    this._tlOrbs.red.position.set(0, 0.40, 0.14);
    this._tlOrbs.yellow.position.set(0, 0.0, 0.14);
    this._tlOrbs.green.position.set(0, -0.40, 0.14);
    this.tlBeaconGroup.add(this._tlOrbs.red, this._tlOrbs.yellow, this._tlOrbs.green);
    this.tlBeaconGroup.visible = false;
    this.scene.add(this.tlBeaconGroup);

    // Traffic pools (populated cleanly once .glb models finish loading)
    this.templates = { ego: null, suv: null, sedan: null, truck: null };
    this.leadPool = [this._makeEmptySlot('suv'), this._makeEmptySlot('sedan')];
    this.trackPool = Array.from({ length: 8 }, (_, i) => this._makeEmptySlot(i % 2 === 0 ? 'sedan' : 'suv'));
    this.bsLeftCar = this._makeEmptySlot('sedan');
    this.bsRightCar = this._makeEmptySlot('sedan');

    // AI Pedestrian (3) & Motorcycle/Cyclist (2) pools
    this.pedPool = Array.from({ length: 3 }, () => {
      const m = makePedestrianGroup();
      this.scene.add(m);
      return m;
    });
    this.motoPool = Array.from({ length: 2 }, () => {
      const m = makeMotoGroup();
      this.scene.add(m);
      return m;
    });

    this._loadAllModels();
    this.applyTheme(this.themeName);
    this.resize();
    window.addEventListener('resize', () => this.resize());
    this._wasRunningBeforeLoss = false;
    this.canvas.addEventListener('webglcontextlost', (e) => {
      e.preventDefault();
      this._wasRunningBeforeLoss = this.running;
      this.stop();
    }, false);
    this.canvas.addEventListener('webglcontextrestored', () => {
      this.resize();
      if (this._wasRunningBeforeLoss && !document.hidden) this.start();
    }, false);
  }

  _makeBlindspotArc(side) {
    const mat = new THREE.MeshBasicMaterial({
      color: 0xef4444, transparent: true, opacity: 0.0, depthWrite: false, side: THREE.DoubleSide,
    });
    const arc = new THREE.Mesh(
      new THREE.RingGeometry(1.76, 1.92, 32, 1, side < 0 ? Math.PI * 0.78 : -Math.PI * 0.22, Math.PI * 0.44),
      mat
    );
    arc.rotation.x = -Math.PI / 2;
    arc.scale.set(0.84, 1.72, 1.0);
    arc.position.set(0, 0.036, 2.35);
    arc.renderOrder = 4;
    return arc;
  }

  _makeEmptySlot(kind) {
    const holder = new THREE.Group();
    holder.visible = false;
    const truckVehicle = makeTruckSlot(this.themeName);
    truckVehicle.group.visible = false;
    holder.add(truckVehicle.group);
    this.scene.add(holder);
    return { kind, holder, vehicle: null, truckVehicle, truckGlb: null, curX: 0, curY: 0, curZ: -30, active: false };
  }

  _populateSlot(slot) {
    const tpl = this.templates[slot.kind];
    if (!tpl || slot.vehicle) return;
    slot.vehicle = cloneAndStyleVehicle(tpl, false, this.themeName);
    slot.holder.add(slot.vehicle.group);
  }

  async _loadAllModels() {
    const loader = new GLTFLoader();
    if (MeshoptDecoder && MeshoptDecoder.ready) {
      await MeshoptDecoder.ready;
    }
    loader.setMeshoptDecoder(MeshoptDecoder);

    const loadOne = (key, spec) => new Promise((resolve) => {
      loader.load(
        spec.url,
        (gltf) => {
          this.templates[key] = normalizeVehicleTemplate(gltf.scene, spec);
          if (key === 'ego') {
            this.egoVehicle = cloneAndStyleVehicle(this.templates.ego, true, this.themeName);
            this.egoRoot.add(this.egoVehicle.group);
          } else if (key === 'truck') {
            for (const slot of [...this.leadPool, ...this.trackPool]) {
              if (!slot.truckGlb) {
                slot.truckGlb = cloneAndStyleVehicle(this.templates.truck, false, this.themeName);
                slot.truckGlb.group.visible = false;
                slot.holder.add(slot.truckGlb.group);
              }
            }
          } else {
            for (const slot of [...this.leadPool, ...this.trackPool, this.bsLeftCar, this.bsRightCar]) {
              if (slot.kind === key) this._populateSlot(slot);
            }
          }
          resolve();
        },
        undefined,
        (err) => {
          console.error('GLB load failed:', key, err);
          resolve();
        }
      );
    });

    // Load ego Pacifica first so the user's car renders immediately, then traffic models in parallel
    await loadOne('ego', MODEL_SPECS.ego);
    await Promise.all([
      loadOne('suv', MODEL_SPECS.suv),
      loadOne('sedan', MODEL_SPECS.sedan),
      loadOne('truck', MODEL_SPECS.truck),
    ]);
  }

  _bindCameraControls() {
    let px = 0, py = 0, pinchDist = 0;
    this._pinching = false;
    const setUserOrbited = (val) => {
      if (this.userOrbited !== val) {
        this.userOrbited = val;
        if (this.onCameraStateChange) this.onCameraStateChange(val);
      }
    };
    const onPointerDown = (e) => {
      if (this._pinching) return;
      this.isDragging = true;
      px = e.clientX; py = e.clientY;
      this.lastInteractTs = performance.now();
    };
    const onPointerMove = (e) => {
      if (this._pinching || !this.isDragging) return;
      this.orbitYaw = clamp(this.orbitYaw - (e.clientX - px) * 0.0065, -1.25, 1.25);
      this.orbitPitch = clamp(this.orbitPitch + (e.clientY - py) * 0.0045, -0.22, 0.72);
      px = e.clientX; py = e.clientY;
      this.lastInteractTs = performance.now();
      setUserOrbited(true);
    };
    const onPointerUp = () => {
      this.isDragging = false;
    };
    const onTouchStart = (e) => {
      if (e.touches && e.touches.length === 2) {
        this._pinching = true;
        this.isDragging = false;
        pinchDist = Math.hypot(e.touches[0].clientX - e.touches[1].clientX, e.touches[0].clientY - e.touches[1].clientY);
      }
    };
    const onTouchMove = (e) => {
      if (!e.touches || e.touches.length !== 2) return;
      this._pinching = true;
      this.isDragging = false;
      const d = Math.hypot(e.touches[0].clientX - e.touches[1].clientX, e.touches[0].clientY - e.touches[1].clientY);
      if (pinchDist > 10) {
        this.orbitZoom = clamp(this.orbitZoom * (pinchDist / d), 0.58, 1.85);
        this.lastInteractTs = performance.now();
        setUserOrbited(true);
      }
      pinchDist = d;
    };
    const onTouchEnd = (e) => {
      if (!e.touches || e.touches.length < 2) {
        this._pinching = false;
        pinchDist = 0;
      }
    };
    const onWheel = (e) => {
      e.preventDefault();
      this.orbitZoom = clamp(this.orbitZoom + e.deltaY * 0.001, 0.58, 1.85);
      this.lastInteractTs = performance.now();
      setUserOrbited(true);
    };
    this.canvas.addEventListener('pointerdown', onPointerDown);
    window.addEventListener('pointermove', onPointerMove);
    window.addEventListener('pointerup', onPointerUp);
    window.addEventListener('pointercancel', onPointerUp);
    this.canvas.addEventListener('touchstart', onTouchStart, { passive: true });
    this.canvas.addEventListener('touchmove', onTouchMove, { passive: true });
    this.canvas.addEventListener('touchend', onTouchEnd, { passive: true });
    this.canvas.addEventListener('touchcancel', onTouchEnd, { passive: true });
    this.canvas.addEventListener('wheel', onWheel, { passive: false });
    this._setUserOrbited = setUserOrbited;
  }

  recenter() {
    this.orbitYaw = 0; this.orbitPitch = 0; this.orbitZoom = 1.0; this.lastInteractTs = 0;
    if (this._setUserOrbited) this._setUserOrbited(false);
  }

  setDemoMode(enabled) { this.demoMode = !!enabled; }

  setDemoAlert(alert) { this.demoAlert = alert || ''; }

  setVisionDetections(dets) {
    this.visionDets = Array.isArray(dets) ? dets : [];
  }

  updateScene(data) {
    if (!this.demoMode && data) {
      this.sceneData = data;
      this.lastSceneTs = performance.now();
    }
  }

  applyTheme(name) {
    this.themeName = name === 'light' ? 'light' : 'dark';
    const th = THEMES[this.themeName];
    this.scene.background = new THREE.Color(th.bg);
    this.scene.fog = new THREE.FogExp2(th.fog, th.fogDensity);
    this.groundMat.uniforms.uColor.value.setHex(th.bg);
    this.groundMat.uniforms.uGridColor.value.setHex(this.themeName === 'light' ? 0x64748b : 0xffffff);
    this.groundMat.uniforms.uGridAlpha.value = th.gridAlpha;
    this.roadMat.uniforms.uBase.value.copy(th.asphaltBase);
    this.roadMat.uniforms.uEdge.value.copy(th.asphaltEdge);
    this.pathMat.uniforms.uCore.value.copy(th.pathCore);
    this.pathMat.uniforms.uGlow.value.copy(th.pathGlow);
    for (const em of this.edgeMeshes) em.mat.color.copy(th.edgeColor);
    this.hemi.color.setHex(th.hemiSky);
    this.hemi.groundColor.setHex(th.hemiGround);
    this.hemi.intensity = th.hemiInt;
    this.keyLight.intensity = th.keyInt;
    this.rimLight.color.setHex(this.themeName === 'light' ? 0xffffff : 0x93c5fd);
    this.rimLight.intensity = th.rimInt;
    this.scene.environmentIntensity = th.envInt;
    this.shadowPlaneMat.opacity = th.shadowOpacity;
    this.headlightMat.opacity = th.headlightAlpha;

    if (this.egoVehicle) {
      for (const pm of this.egoVehicle.paintMats) pm.color.setHex(th.egoPaint);
    }
    for (const slot of [...this.leadPool, ...this.trackPool, this.bsLeftCar, this.bsRightCar]) {
      if (slot.vehicle) {
        for (const pm of slot.vehicle.paintMats) pm.color.setHex(th.trafficPaint);
      }
      if (slot.truckVehicle) {
        for (const pm of slot.truckVehicle.paintMats) pm.color.setHex(th.trafficPaint);
      }
      if (slot.truckGlb) {
        for (const pm of slot.truckGlb.paintMats) pm.color.setHex(th.trafficPaint);
      }
    }
  }

  resize() {
    const rect = this.canvas.parentElement
      ? this.canvas.parentElement.getBoundingClientRect()
      : { width: window.innerWidth, height: window.innerHeight };
    const w = Math.max(1, Math.floor(rect.width));
    const h = Math.max(1, Math.floor(rect.height));
    this.renderer.setSize(w, h, false);
    this.camera.aspect = w / h;
    this.camera.fov = w < h ? 56 : 42;
    this.camera.updateProjectionMatrix();
  }

  start() {
    if (this.running) return;
    this.running = true;
    this.lastFrameTs = performance.now();
    const tick = (now) => {
      if (!this.running) return;
      const dt = clamp((now - this.lastFrameTs) / 1000.0, 0.004, 0.08);
      this.lastFrameTs = now;
      this._renderFrame(dt, now);
      this.rafId = requestAnimationFrame(tick);
    };
    this.rafId = requestAnimationFrame(tick);
  }

  stop() {
    this.running = false;
    if (this.rafId) { cancelAnimationFrame(this.rafId); this.rafId = 0; }
    if (this.leadTagEl) this.leadTagEl.style.display = 'none';
  }

  _updateTrafficSlot(slot, targetX, targetZ, yawRad, dt, isPrimaryLead, braking, visible, elevY = 0, asTruck = false) {
    const truckModel = slot.truckGlb || slot.truckVehicle;
    const showTruck = !!(asTruck && truckModel);
    const activeVeh = showTruck ? truckModel : slot.vehicle;
    if (!visible || !activeVeh) {
      slot.holder.visible = false;
      slot.active = false;
      return;
    }
    if (slot.vehicle) slot.vehicle.group.visible = !showTruck;
    if (slot.truckVehicle) slot.truckVehicle.group.visible = showTruck && !slot.truckGlb;
    if (slot.truckGlb) slot.truckGlb.group.visible = showTruck;
    const alpha = clamp(dt * 9.0, 0.08, 1.0);
    if (!slot.active) {
      slot.curX = targetX; slot.curY = elevY; slot.curZ = targetZ; slot.active = true;
    } else {
      slot.curX = lerp(slot.curX, targetX, alpha);
      slot.curY = lerp(slot.curY, elevY, alpha);
      slot.curZ = lerp(slot.curZ, targetZ, alpha);
    }
    slot.holder.visible = true;
    slot.holder.position.set(slot.curX, slot.curY, slot.curZ);
    slot.holder.rotation.y = yawRad;

    const th = THEMES[this.themeName];
    const tint = isPrimaryLead ? th.leadPaint : th.trafficPaint;
    for (const pm of activeVeh.paintMats) pm.color.setHex(tint);
    activeVeh.haloMat.opacity = isPrimaryLead ? (this.themeName === 'light' ? 0.45 : 0.65) : 0.0;
    activeVeh.haloMat.color.setHex(braking ? 0xef4444 : 0x3b82f6);
    if (activeVeh.strip) activeVeh.strip.visible = braking;
    if (activeVeh.brakeGlowMat) activeVeh.brakeGlowMat.opacity = braking ? (this.themeName === 'light' ? 0.16 : 0.65) : 0.0;
    for (const bm of activeVeh.brakeMats) bm.emissiveIntensity = braking ? 2.6 : 0.32;
  }

  _updateLeadTag(primaryLead, slot, vEgoMph = 0) {
    if (!this.leadTagEl) return;
    if (!primaryLead || !slot || !slot.holder.visible) {
      this.leadTagEl.style.display = 'none';
      return;
    }
    const pos = new THREE.Vector3(slot.curX, slot.curY + 2.15, slot.curZ);
    pos.project(this.camera);
    if (pos.z < -1 || pos.z > 1) {
      this.leadTagEl.style.display = 'none';
      return;
    }
    const rect = this.canvas.getBoundingClientRect();
    const sx = rect.left + (pos.x * 0.5 + 0.5) * rect.width;
    const sy = rect.top + (-pos.y * 0.5 + 0.5) * rect.height;
    const distM = Math.round(Number(primaryLead.x || 0));
    const vMph = Math.round(Number(primaryLead.v_mph || 0));
    let tGap = primaryLead.t_gap != null ? Number(primaryLead.t_gap) : null;
    if (tGap == null && vEgoMph > 4.0) {
      tGap = distM / (vEgoMph * 0.44704);
    }
    this.leadTagEl.textContent = (tGap != null && tGap > 0 && tGap < 15)
      ? `${distM} m · ${tGap.toFixed(1)} s · ${vMph} mph`
      : `${distM} m · ${vMph} mph`;
    this.leadTagEl.classList.toggle('warn', Number(primaryLead.a || 0) < -1.2);
    this.leadTagEl.style.left = `${sx.toFixed(1)}px`;
    this.leadTagEl.style.top = `${sy.toFixed(1)}px`;
    this.leadTagEl.style.display = 'block';
  }

  _matchTruckIndices(d, leads, tracks) {
    const truckLeadIdxs = new Set();
    const truckTrackIdxs = new Set();
    if (!this.visionDets.length) return { truckLeadIdxs, truckTrackIdxs };
    const heavyDets = this.visionDets.filter(v => v.label === 'truck' || v.label === 'bus');
    if (!heavyDets.length) return { truckLeadIdxs, truckTrackIdxs };

    const uvMat = d.calib && d.calib.road_uv;
    const projU = (x, y) => {
      if (uvMat) {
        const px = uvMat[0][0] * x + uvMat[0][1] * y;
        const pz = uvMat[2][0] * x + uvMat[2][1] * y;
        if (pz > 1.0) return px / pz;
      }
      return 0.5 + (y / Math.max(4.0, x)) * 1.35;
    };

    for (const det of heavyDets) {
      const du = (Number(det.box.xmin || 0) + Number(det.box.xmax || 0)) * 0.5;
      let bestKind = null, bestIdx = -1, bestDist = 0.14;
      leads.forEach((ld, i) => {
        const dist = Math.abs(projU(Number(ld.x || 0), Number(ld.y || 0)) - du);
        if (dist < bestDist) { bestDist = dist; bestKind = 'lead'; bestIdx = i; }
      });
      tracks.forEach((tr, i) => {
        const dist = Math.abs(projU(Number(tr.x || 0), Number(tr.y || 0)) - du);
        if (dist < bestDist) { bestDist = dist; bestKind = 'track'; bestIdx = i; }
      });
      if (bestKind === 'lead') truckLeadIdxs.add(bestIdx);
      else if (bestKind === 'track') truckTrackIdxs.add(bestIdx);
    }
    return { truckLeadIdxs, truckTrackIdxs };
  }

  _renderFrame(dt, nowMs) {
    if (this.demoMode) {
      this.demoClock += dt;
      this.sceneData = makeDemoScene(this.demoClock, this.demoAlert);
      if (this.demoBlinker === 'left') this.sceneData.left_blinker = true;
      else if (this.demoBlinker === 'right') this.sceneData.right_blinker = true;
    }
    const d = this.sceneData || {};
    const th = THEMES[this.themeName];

    const rawV = Number(d.v_ego_mph);
    const vMph = Number.isFinite(rawV) ? Math.max(0, rawV) : 0;
    if (!Number.isFinite(this.smoothVEgo)) this.smoothVEgo = vMph;
    this.smoothVEgo = lerp(this.smoothVEgo, vMph, clamp(dt * 6.0, 0, 1));
    const vMs = this.smoothVEgo * 0.44704;
    if (!Number.isFinite(this.scrollDist)) this.scrollDist = 0;
    this.scrollDist += vMs * dt;
    const ageS = this.demoMode ? 0 : (this.lastSceneTs > 0 ? clamp((nowMs - this.lastSceneTs) / 1000.0, 0, 0.25) : 0);

    this.groundMat.uniforms.uScroll.value = -this.scrollDist;
    this.pathMat.uniforms.uScroll.value = this.scrollDist;

    const steerDeg = Number(d.steer_deg || 0);
    this.egoRoot.rotation.y = lerp(this.egoRoot.rotation.y, clamp(-steerDeg * 0.0018, -0.14, 0.14), clamp(dt * 8, 0, 1));

    const kw = d.hv_kw;
    const rpm = Number(d.engine_rpm || 0);
    const pad = !!d.brake_pad;
    const braking = !!d.brake_pressed || (kw != null && kw <= -6) || pad;

    // Subtle ego suspension physics: nose-dip on braking/decel, squat on accel, gentle body roll in curves
    const aLong = d.a_target != null ? Number(d.a_target) : (braking ? -1.4 : 0.0);
    const tgtPitch = clamp(-aLong * 0.016, -0.045, 0.035);
    const tgtRoll = clamp((steerDeg * vMs) * 0.000045, -0.032, 0.032);
    this.egoRoot.rotation.x = lerp(this.egoRoot.rotation.x, tgtPitch, clamp(dt * 6.5, 0, 1));
    this.egoRoot.rotation.z = lerp(this.egoRoot.rotation.z, tgtRoll, clamp(dt * 6.0, 0, 1));

    if (this.egoVehicle) {
      this.egoVehicle.strip.visible = braking;
      if (this.egoVehicle.brakeGlowMat) this.egoVehicle.brakeGlowMat.opacity = braking ? (this.themeName === 'light' ? 0.16 : 0.72) : 0.0;
      for (const bm of this.egoVehicle.brakeMats) bm.emissiveIntensity = braking ? 2.6 : 0.72;
    }

    if (rpm >= 400) {
      this.evGlowMat.color.setHex(0xef4444); this.evGlowMat.opacity = 0.36;
    } else if (pad && kw != null && kw <= 0) {
      this.evGlowMat.color.setHex(0xf97316); this.evGlowMat.opacity = 0.30;
    } else if (kw != null && kw <= -2) {
      this.evGlowMat.color.setHex(0x22c55e); this.evGlowMat.opacity = 0.28;
    } else if (kw != null && kw >= 50) {
      this.evGlowMat.color.setHex(0xfbbf24); this.evGlowMat.opacity = 0.26;
    } else {
      this.evGlowMat.color.setHex(0x38bdf8); this.evGlowMat.opacity = this.themeName === 'light' ? 0.0 : 0.20;
    }

    const rawPath = d.path;
    const hasValidPath = Array.isArray(rawPath) && rawPath.length >= 2 && Number(rawPath[rawPath.length - 1][0] || 0) >= 5.0;
    const pathPts = hasValidPath ? rawPath : [[0, 0, 0], [30, 0, 0], [70, 0, 0], [120, 0, 0]];
    const innerL = (d.lane_lines && d.lane_lines[1] && d.lane_lines[1].pts && d.lane_lines[1].pts.length >= 2) ? d.lane_lines[1].pts : null;
    const innerR = (d.lane_lines && d.lane_lines[2] && d.lane_lines[2].pts && d.lane_lines[2].pts.length >= 2) ? d.lane_lines[2].pts : null;
    const pathCenter = (fwd) => {
      if (hasValidPath) return samplePolylineYZ(rawPath, fwd)[0];
      if (innerL && innerR) return (samplePolylineYZ(innerL, fwd)[0] + samplePolylineYZ(innerR, fwd)[0]) * 0.5;
      return 0;
    };
    const z0 = hasValidPath ? samplePolylineYZ(rawPath, 0)[1] : 0;
    const elevBlend = clamp((this.smoothVEgo - 6.0) / 10.0, 0.0, 1.0);
    const elevFn = (hasValidPath && elevBlend > 0.01)
      ? (fwd) => clamp(-(samplePolylineYZ(rawPath, fwd)[1] - z0) * 0.55 * elevBlend, -2.5, 4.0)
      : () => 0;

    updateRibbonVertices(this.roadGeo, 48, 2, pathCenter, () => 8.6, 0.0, -24, 130, elevFn);

    // Active ego lane lines glow electric blue when engaged (CarrotHUD 3D touch!)
    const engaged = !!d.engaged;
    const defaultOffsets = [-5.45, -1.85, 1.85, 5.45];
    for (let i = 0; i < 4; i++) {
      const ld = (d.lane_lines && d.lane_lines[i]) ? d.lane_lines[i] : null;
      const prob = ld ? Number(ld.prob ?? 0.5) : 0.65;
      const fn = (ld && ld.pts && ld.pts.length >= 2)
        ? (fwd) => samplePolylineYZ(ld.pts, fwd)[0]
        : (fwd) => pathCenter(fwd) + defaultOffsets[i];
      const isEgoLane = (i === 1 || i === 2);
      const hw = isEgoLane && engaged ? 0.095 : ((i === 0 || i === 3) ? 0.085 : 0.072);
      updateRibbonVertices(this.laneMeshes[i].geo, 48, 1, fn, () => hw, 0.014, -24, 125, elevFn);
      this.laneMeshes[i].mat.uniforms.uScroll.value = this.scrollDist;
      const targetCol = (isEgoLane && engaged) ? th.laneActiveColor : th.laneColor;
      this.laneMeshes[i].mat.uniforms.uColor.value.lerp(targetCol, clamp(dt * 6, 0, 1));
      const baseOp = (isEgoLane && engaged) ? 0.90 : ((i === 0 || i === 3) ? 0.50 : 0.72);
      this.laneMeshes[i].mat.uniforms.uOpacity.value = clamp(prob, 0.15, 1.0) * baseOp;
    }

    const edgeOffsets = [-6.35, 6.35];
    for (let i = 0; i < 2; i++) {
      const ed = (d.road_edges && d.road_edges[i]) ? d.road_edges[i] : null;
      const fn = (ed && ed.pts && ed.pts.length >= 2)
        ? (fwd) => samplePolylineYZ(ed.pts, fwd)[0]
        : (fwd) => pathCenter(fwd) + edgeOffsets[i];
      updateRibbonVertices(this.edgeMeshes[i].geo, 40, 1, fn, () => 0.11, 0.02, -24, 115, elevFn);
    }

    const leads = Array.isArray(d.leads) ? d.leads : [];
    const tracks = Array.isArray(d.tracks) ? d.tracks : [];
    const primaryIdx = leads.length ? Math.max(0, leads.findIndex(l => l.primary)) : -1;
    const primaryLead = primaryIdx >= 0 ? leads[primaryIdx] : null;
    const maxPathFwd = primaryLead ? clamp(Number(primaryLead.x) - 3.6, 8.0, 96.0) : 78.0;
    updateRibbonVertices(
      this.pathGeo, 56, 1, pathCenter,
      (_fwd, t) => lerp(1.06, 0.68, t),
      0.032, 0.0, maxPathFwd, elevFn
    );

    // Dynamic acceleration-colored path ribbon (emerald EV accel, red/amber stop/brake, blue cruising)
    const aTarget = d.a_target != null ? Number(d.a_target) : 0;
    const assistReason = String(d.assist_reason || '');
    const isParked = String(d.gear || 'P').toUpperCase() === 'P';
    const isStopping = !isParked && Boolean(
      d.should_stop
      || assistReason === 'red_light_stop'
      || assistReason === 'red_light_coast'
      || assistReason === 'lead_vanished_stop'
      || assistReason === 'queue_slow'
    );
    const isBraking = isStopping || aTarget < -0.6 || (primaryLead && Number(primaryLead.a || 0) < -1.8);
    const isEvAccel = !isBraking && aTarget > 0.35 && rpm < 400;
    const tgtCore = isBraking ? (isStopping ? th.pathStop : th.pathWarn) : (isEvAccel ? th.pathAccel : th.pathCore);
    const tgtGlow = isBraking ? (isStopping ? th.pathStopGlow : th.pathWarn) : (isEvAccel ? th.pathAccelGlow : th.pathGlow);
    this.pathMat.uniforms.uCore.value.lerp(tgtCore, clamp(dt * 5, 0, 1));
    this.pathMat.uniforms.uGlow.value.lerp(tgtGlow, clamp(dt * 5, 0, 1));
    this.pathMat.uniforms.uAlpha.value = isParked ? 0.0 : (engaged ? 0.94 : (d.mads_active ? 0.68 : 0.42));

    // Glowing red 3D stop-line bar
    if (isStopping) {
      const stopFwd = clamp(primaryLead ? Number(primaryLead.x) - 4.0 : 22.0, 10.0, 38.0);
      this.stopBarMesh.visible = true;
      this.stopBarMesh.position.set(pathCenter(stopFwd), elevFn(stopFwd) + 0.045, -stopFwd);
      this.stopBarMat.opacity = 0.62 + Math.sin(nowMs * 0.008) * 0.24;
    } else {
      this.stopBarMesh.visible = false;
    }

    // 3D roadside US Speed-Limit sign — only shown in Demo or when AI actually detects a real sign
    const aiSign = this.visionDets.find(v => v.label === 'speed sign' && v.mph);
    const slimMph = aiSign ? Number(aiSign.mph) : (this.demoMode ? Number(d.speed_limit_mph || 0) : 0);
    if (slimMph > 0) {
      if (slimMph !== this._signMph) {
        this._signMph = slimMph;
        if (this._speedSignFaceMat.map) this._speedSignFaceMat.map.dispose();
        this._speedSignFaceMat.map = makeSpeedSignTexture(slimMph);
        this._speedSignFaceMat.needsUpdate = true;
      }
      this._signFwd -= Math.max(vMs, this.demoMode ? 12 : 0) * dt;
      if (this._signFwd < -4.0) this._signFwd = 92.0;
      const sx = pathCenter(clamp(this._signFwd, 0, 115)) + 6.4;
      this.speedSignGroup.visible = true;
      this.speedSignGroup.position.set(sx, elevFn(clamp(this._signFwd, 0, 115)), -this._signFwd);
    } else {
      this.speedSignGroup.visible = false;
    }

    // AI fusion: match truck/bus detections + traffic light orb
    const { truckLeadIdxs, truckTrackIdxs } = this._matchTruckIndices(d, leads, tracks);
    const tlDet = this.visionDets.find(v => v.label === 'traffic light' && v.color && v.color !== 'unknown');
    if (tlDet) {
      this.tlBeaconGroup.visible = true;
      this.tlBeaconGroup.position.set(pathCenter(42), elevFn(42) + 7.2, -42);
      this._tlOrbs.red.material.color.setHex(tlDet.color === 'red' ? 0xff2222 : 0x2f1111);
      this._tlOrbs.yellow.material.color.setHex(tlDet.color === 'yellow' ? 0xfacc15 : 0x2e2609);
      this._tlOrbs.green.material.color.setHex(tlDet.color === 'green' ? 0x22c55e : 0x0b2916);
    } else {
      this.tlBeaconGroup.visible = false;
    }

    // AI Pedestrian & Motorcycle/Cyclist pools positioned along road shoulders
    const pedDets = this.visionDets.filter(v => v.label === 'person');
    for (let i = 0; i < this.pedPool.length; i++) {
      const det = pedDets[i];
      const mesh = this.pedPool[i];
      if (det && det.box) {
        const u = (Number(det.box.xmin || 0) + Number(det.box.xmax || 0)) * 0.5;
        const sideY = (u < 0.5 ? -1 : 1) * (4.8 + Math.abs(u - 0.5) * 6.0);
        const fwdP = clamp(18.0 + (1.0 - Number(det.box.ymax || 0.7)) * 34.0, 10.0, 50.0);
        mesh.visible = true;
        mesh.position.set(pathCenter(fwdP) + sideY, elevFn(fwdP), -fwdP);
      } else {
        mesh.visible = false;
      }
    }
    const motoDets = this.visionDets.filter(v => v.label === 'motorcycle' || v.label === 'bicycle');
    for (let i = 0; i < this.motoPool.length; i++) {
      const det = motoDets[i];
      const mesh = this.motoPool[i];
      if (det && det.box) {
        const u = (Number(det.box.xmin || 0) + Number(det.box.xmax || 0)) * 0.5;
        const sideY = (u - 0.5) * 14.0;
        const fwdM = clamp(14.0 + (1.0 - Number(det.box.ymax || 0.7)) * 40.0, 10.0, 52.0);
        mesh.visible = true;
        mesh.position.set(pathCenter(fwdM) + sideY, elevFn(fwdM), -fwdM);
      } else {
        mesh.visible = false;
      }
    }

    for (let i = 0; i < 2; i++) {
      const ld = leads[i];
      if (!isParked && ld) {
        const lx = Math.max(2.5, Number(ld.x) + Number(ld.v_rel || 0) * ageS);
        const ly = Number(ld.y);
        const yaw = -Math.atan2(pathCenter(lx + 4) - pathCenter(Math.max(0, lx - 4)), 8.0);
        this._updateTrafficSlot(
          this.leadPool[i], ly, -lx, yaw, dt, i === 0, Number(ld.a || 0) < -0.5, true,
          elevFn(lx), truckLeadIdxs.has(i)
        );
      } else {
        this._updateTrafficSlot(this.leadPool[i], 0, -40, 0, dt, false, false, false);
      }
    }

    for (let i = 0; i < this.trackPool.length; i++) {
      const tr = tracks[i];
      if (!isParked && tr) {
        const tx = Math.max(-4.0, Number(tr.x) + Number(tr.v_rel || 0) * ageS);
        const ty = Number(tr.y);
        const yaw = -Math.atan2(pathCenter(Math.max(0, tx) + 4) - pathCenter(Math.max(0, tx - 4)), 8.0);
        this._updateTrafficSlot(
          this.trackPool[i], ty, -tx, yaw, dt, false, false, true,
          elevFn(Math.max(0, tx)), truckTrackIdxs.has(i)
        );
      } else {
        this._updateTrafficSlot(this.trackPool[i], 0, -40, 0, dt, false, false, false);
      }
    }

    const bsL = !!d.left_blindspot, bsR = !!d.right_blindspot;
    this.bsLeftArc.material.opacity = lerp(this.bsLeftArc.material.opacity, bsL ? 0.72 : 0.0, clamp(dt * 8, 0, 1));
    this.bsRightArc.material.opacity = lerp(this.bsRightArc.material.opacity, bsR ? 0.72 : 0.0, clamp(dt * 8, 0, 1));
    this._updateTrafficSlot(this.bsLeftCar, -3.65, 2.2, 0, dt, false, false, bsL);
    this._updateTrafficSlot(this.bsRightCar, 3.65, 2.2, 0, dt, false, false, bsR);

    // Animated amber rear turn signals + target-lane change carpet
    const blinkL = !!d.left_blinker;
    const blinkR = !!d.right_blinker;
    const blinkPulse = Math.floor(nowMs / 340) % 2 === 0 ? 0.95 : 0.12;
    this.egoBlinkLMat.opacity = blinkL ? blinkPulse : 0.0;
    this.egoBlinkRMat.opacity = blinkR ? blinkPulse : 0.0;
    const wantLc = blinkL || blinkR;
    if (blinkL) this._lcSide = -1;
    else if (blinkR) this._lcSide = 1;
    this._lcOpacity = lerp(this._lcOpacity, wantLc ? 0.88 : 0.0, clamp(dt * 7, 0, 1));
    this.lcMat.uniforms.uAlpha.value = this._lcOpacity;
    this.lcMat.uniforms.uScroll.value = this.scrollDist;
    if (this._lcOpacity > 0.01) {
      const side = this._lcSide;
      const blocked = (side < 0 && bsL) || (side > 0 && bsR);
      this.lcMat.uniforms.uColor.value.lerp(new THREE.Color(blocked ? '#ef4444' : '#38bdf8'), clamp(dt * 8, 0, 1));
      updateRibbonVertices(this.lcGeo, 36, 1, (fwd) => pathCenter(fwd) + side * 3.65, () => 1.52, 0.026, 2.0, 48.0, elevFn);
    }

    if (!this.isDragging && this.userOrbited && (nowMs - this.lastInteractTs) > 3500) {
      this.orbitYaw = lerp(this.orbitYaw, 0, clamp(dt * 2.5, 0, 1));
      this.orbitPitch = lerp(this.orbitPitch, 0, clamp(dt * 2.5, 0, 1));
      this.orbitZoom = lerp(this.orbitZoom, 1.0, clamp(dt * 2.5, 0, 1));
      if (Math.abs(this.orbitYaw) < 0.01 && Math.abs(this.orbitPitch) < 0.01 && Math.abs(this.orbitZoom - 1.0) < 0.01) {
        this.recenter();
      }
    }

    const lookAhead = pathCenter(26) * 0.48;
    const baseDist = (this.camera.aspect < 1.0 ? 15.8 : 12.8) * this.orbitZoom;
    const baseHeight = (this.camera.aspect < 1.0 ? 6.1 : 4.95) * this.orbitZoom;
    const camDist = baseDist + clamp(this.smoothVEgo / 70.0, 0, 1) * 1.1;
    const camPitch = clamp(this.orbitPitch, -0.18, 0.75);

    const tgtCamX = Math.sin(this.orbitYaw) * camDist - lookAhead * 0.25;
    const tgtCamY = Math.max(1.6, baseHeight + Math.sin(camPitch) * camDist * 0.78);
    const tgtCamZ = 2.6 + Math.cos(this.orbitYaw) * camDist * Math.cos(camPitch * 0.45);

    this.camera.position.lerp(new THREE.Vector3(tgtCamX, tgtCamY, tgtCamZ), clamp(dt * 5.0, 0, 1));
    this.cameraTarget.lerp(new THREE.Vector3(lookAhead * 0.72, 0.85, -24.0), clamp(dt * 4.5, 0, 1));
    this.camera.lookAt(this.cameraTarget);

    this.renderer.render(this.scene, this.camera);
    const primaryMesh = (primaryIdx >= 0 && this.leadPool[primaryIdx]) ? this.leadPool[primaryIdx] : this.leadPool[0];
    this._updateLeadTag(primaryLead, primaryMesh, this.smoothVEgo);
  }
}
