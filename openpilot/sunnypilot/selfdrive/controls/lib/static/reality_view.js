/**
 * Pacifica Hybrid — Tesla FSD v12/v13-inspired 3D Reality View (Three.js r170, 100% offline).
 *
 * Normalized scene input (from /api/scene or built-in garage demo):
 *   x = forward meters (+ ahead of front bumper)
 *   y = lateral meters (+ to the RIGHT of ego lane center)
 * Mapped cleanly into Three.js right-handed world:
 *   world.x = y (right), world.y = up, world.z = -x (forward)
 */

import * as THREE from '/static/three.module.min.js';

const THEMES = {
  dark: {
    bg: 0x0c0f15,
    fog: 0x0c0f15,
    fogDensity: 0.0105,
    ground: 0x0c0f15,
    asphaltBase: new THREE.Color('#191f2a'),
    asphaltEdge: new THREE.Color('#0c0f15'),
    laneColor: new THREE.Color('#e2e8f0'),
    edgeColor: new THREE.Color('#64748b'),
    pathCore: new THREE.Color('#93c5fd'),
    pathGlow: new THREE.Color('#2563eb'),
    pathWarn: new THREE.Color('#f59e0b'),
    egoBody: 0x454d5b,      // Granite Crystal Metallic
    egoTrim: 0x1a1e26,      // S Appearance blacked-out trim
    trafficBody: 0x9aa4b2,  // Tesla matte ghost-silver
    leadBody: 0xc2daf8,     // Locked primary lead tint
    glass: 0x0b1220,
    wheelRim: 0x334155,
    hemiSky: 0xdbeafe,
    hemiGround: 0x0f172a,
    hemiInt: 0.90,
    keyInt: 1.95,
    rimInt: 1.25,
    envInt: 1.10,
    shadowAlpha: 0.68,
    gridAlpha: 0.055,
    headlightAlpha: 0.20,
  },
  light: {
    bg: 0xeef1f6,
    fog: 0xeef1f6,
    fogDensity: 0.0095,
    ground: 0xeef1f6,
    asphaltBase: new THREE.Color('#d2d8e2'),
    asphaltEdge: new THREE.Color('#eef1f6'),
    laneColor: new THREE.Color('#ffffff'),
    edgeColor: new THREE.Color('#94a3b8'),
    pathCore: new THREE.Color('#60a5fa'),
    pathGlow: new THREE.Color('#2563eb'),
    pathWarn: new THREE.Color('#d97706'),
    egoBody: 0x4b5563,      // Granite Crystal Metallic
    egoTrim: 0x1f2937,
    trafficBody: 0xf8fafc,  // Tesla crisp white-silver traffic
    leadBody: 0xdbeafe,
    glass: 0x1e293b,
    wheelRim: 0x334155,
    hemiSky: 0xffffff,
    hemiGround: 0xcbd5e1,
    hemiInt: 1.20,
    keyInt: 1.60,
    rimInt: 0.80,
    envInt: 0.95,
    shadowAlpha: 0.25,
    gridAlpha: 0.06,
    headlightAlpha: 0.0,
  },
};

function clamp(v, lo, hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

function lerp(a, b, t) {
  return a + (b - a) * t;
}

/** Build a soft ultra-subtle radial power glow texture under the ego vehicle. */
function makeUnderglowTexture() {
  const c = document.createElement('canvas');
  c.width = 256;
  c.height = 512;
  const ctx = c.getContext('2d');
  ctx.clearRect(0, 0, 256, 512);
  ctx.save();
  ctx.translate(128, 256);
  ctx.scale(0.55, 1.0);
  const g = ctx.createRadialGradient(0, 0, 20, 0, 0, 220);
  g.addColorStop(0.0, 'rgba(255,255,255,0.45)');
  g.addColorStop(0.45, 'rgba(255,255,255,0.18)');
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

/** Build a smooth vertical sky gradient texture so the horizon melts into the studio atmosphere like Tesla FSD. */
function makeSkyGradientTexture(topHex, midHex, botHex) {
  const c = document.createElement('canvas');
  c.width = 4;
  c.height = 256;
  const ctx = c.getContext('2d');
  const g = ctx.createLinearGradient(0, 0, 0, 256);
  g.addColorStop(0.0, topHex);
  g.addColorStop(0.48, midHex);
  g.addColorStop(0.55, botHex);
  g.addColorStop(1.0, botHex);
  ctx.fillStyle = g;
  ctx.fillRect(0, 0, 4, 256);
  const tex = new THREE.CanvasTexture(c);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.needsUpdate = true;
  return tex;
}

/** Build a soft radial ambient-occlusion contact shadow texture. */
function makeContactShadowTexture() {
  const c = document.createElement('canvas');
  c.width = 256;
  c.height = 128;
  const ctx = c.getContext('2d');
  ctx.clearRect(0, 0, 256, 128);
  const g = ctx.createRadialGradient(128, 64, 12, 128, 64, 118);
  g.addColorStop(0.0, 'rgba(0,0,0,0.88)');
  g.addColorStop(0.45, 'rgba(0,0,0,0.52)');
  g.addColorStop(0.75, 'rgba(0,0,0,0.16)');
  g.addColorStop(1.0, 'rgba(0,0,0,0.0)');
  ctx.save();
  ctx.scale(1.0, 0.5);
  ctx.translate(0, 64);
  ctx.fillStyle = g;
  ctx.beginPath();
  ctx.arc(128, 64, 118, 0, Math.PI * 2);
  ctx.fill();
  ctx.restore();
  const tex = new THREE.CanvasTexture(c);
  tex.needsUpdate = true;
  return tex;
}

/** Build a soft directional headlight beam cone texture for dark mode. */
function makeHeadlightTexture() {
  const c = document.createElement('canvas');
  c.width = 128;
  c.height = 256;
  const ctx = c.getContext('2d');
  const g = ctx.createLinearGradient(0, 256, 0, 0);
  g.addColorStop(0.0, 'rgba(219, 234, 254, 0.55)');
  g.addColorStop(0.35, 'rgba(191, 219, 254, 0.22)');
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

/** Build procedural studio softbox reflections (PMREM) so paint & glass pop like Tesla's renderer. */
function createStudioEnv(renderer) {
  const pmrem = new THREE.PMREMGenerator(renderer);
  pmrem.compileEquirectangularShader();
  const s = new THREE.Scene();
  s.background = new THREE.Color(0x1f2633);

  const addPanel = (w, h, color, pos, rot) => {
    const m = new THREE.Mesh(
      new THREE.PlaneGeometry(w, h),
      new THREE.MeshBasicMaterial({ color, side: THREE.DoubleSide })
    );
    m.position.set(pos[0], pos[1], pos[2]);
    if (rot) m.rotation.set(rot[0], rot[1], rot[2]);
    s.add(m);
  };
  // Overhead key softbox strips
  addPanel(16, 4.5, 0xffffff, [0, 8, 2], [Math.PI / 2, 0, 0]);
  addPanel(12, 2.2, 0xdbeafe, [0, 7.5, -8], [Math.PI / 2, 0, 0]);
  // Horizon studio wraps
  addPanel(28, 3.0, 0x93c5fd, [12, 2.4, 0], [0, -Math.PI / 2, 0]);
  addPanel(28, 3.0, 0xe2e8f0, [-12, 2.4, 0], [0, Math.PI / 2, 0]);
  addPanel(24, 2.5, 0x475569, [0, 1.8, 12], [0, Math.PI, 0]);
  addPanel(24, 2.5, 0xcbd5e1, [0, 2.0, -14], [0, 0, 0]);

  const tex = pmrem.fromScene(s, 0.04).texture;
  pmrem.dispose();
  return tex;
}

/**
 * Create a sleek Tesla FSD-style sculpted 3D vehicle using smooth rounded ExtrudeGeometry
 * with bevelled tumblehome shoulders, flush tinted greenhouse, soft AO shadow, and slim LEDs.
 * Centered at x=0, z=0 (front pointing toward -Z), resting on y=0.
 */
function createVehicleMesh(type, shadowTex, isEgo = false) {
  const group = new THREE.Group();
  const isVan = type === 'pacifica';
  const isSuv = type === 'suv';

  // Dimensions in meters
  const length = isVan ? 5.18 : (isSuv ? 4.70 : 4.56);
  const width = isVan ? 2.02 : (isSuv ? 1.94 : 1.86);
  const bevel = isVan ? 0.14 : 0.12;
  const bodyW = width - bevel * 2;
  const wheelR = isVan ? 0.37 : (isSuv ? 0.36 : 0.33);
  const wheelW = 0.23;
  const clearY = isVan ? 0.26 : (isSuv ? 0.28 : 0.22);
  const beltY = isVan ? 1.04 : (isSuv ? 1.00 : 0.87);
  const roofY = isVan ? 1.72 : (isSuv ? 1.60 : 1.38);
  const halfL = length / 2;

  // Full sculpted outer silhouette (lower body flows smoothly into roofline — NO boxy roof cap!)
  const bodyShape = new THREE.Shape();
  bodyShape.moveTo(-halfL + 0.18, clearY + 0.08);
  // Front bumper & rounded nose
  bodyShape.quadraticCurveTo(-halfL + 0.02, clearY + 0.34, -halfL + 0.12, beltY - 0.18);
  // Smooth hood
  bodyShape.quadraticCurveTo(-halfL + 0.42, beltY - 0.03, -halfL + 1.06, beltY + 0.01);
  // Raked windshield
  if (isVan) {
    bodyShape.quadraticCurveTo(-halfL + 1.50, roofY - 0.05, -halfL + 2.00, roofY);
    bodyShape.lineTo(halfL - 0.88, roofY - 0.02);
    bodyShape.quadraticCurveTo(halfL - 0.36, roofY - 0.07, halfL - 0.18, beltY + 0.02);
  } else if (isSuv) {
    bodyShape.quadraticCurveTo(-halfL + 1.48, roofY - 0.05, -halfL + 1.96, roofY);
    bodyShape.lineTo(halfL - 0.96, roofY - 0.04);
    bodyShape.quadraticCurveTo(halfL - 0.42, roofY - 0.16, halfL - 0.16, beltY + 0.01);
  } else {
    bodyShape.quadraticCurveTo(-halfL + 1.54, roofY - 0.04, -halfL + 2.12, roofY);
    bodyShape.quadraticCurveTo(halfL - 1.28, roofY, halfL - 0.82, beltY + 0.14);
    bodyShape.quadraticCurveTo(halfL - 0.30, beltY + 0.02, halfL - 0.10, beltY - 0.08);
  }
  // Smooth rounded rear hatch & bumper
  bodyShape.quadraticCurveTo(halfL + 0.02, beltY - 0.24, halfL - 0.06, clearY + 0.16);
  bodyShape.quadraticCurveTo(halfL - 0.16, clearY, halfL - 0.44, clearY);
  bodyShape.lineTo(-halfL + 0.40, clearY);
  bodyShape.quadraticCurveTo(-halfL + 0.22, clearY, -halfL + 0.18, clearY + 0.08);

  const bodyGeo = new THREE.ExtrudeGeometry(bodyShape, {
    depth: bodyW,
    bevelEnabled: true,
    bevelThickness: bevel,
    bevelSize: 0.075,
    bevelSegments: 6,
    curveSegments: 20,
  });
  bodyGeo.translate(0, 0, -bodyW / 2);
  // Rotate so shape -X (front) points along Three.js -Z!
  bodyGeo.rotateY(Math.PI / 2);

  // Subtle automotive tumblehome: gently taper upper cabin width inward above beltY!
  const bPos = bodyGeo.attributes.position;
  for (let i = 0; i < bPos.count; i++) {
    const vy = bPos.getY(i);
    if (vy > beltY) {
      const t = clamp((vy - beltY) / Math.max(0.1, roofY - beltY), 0, 1);
      bPos.setX(i, bPos.getX(i) * (1.0 - t * 0.14));
    }
  }
  bodyGeo.computeVertexNormals();

  const bodyMat = new THREE.MeshPhysicalMaterial({
    color: isEgo ? 0x4b5563 : 0x9aa4b2,
    metalness: isEgo ? 0.65 : 0.28,
    roughness: isEgo ? 0.26 : 0.40,
    clearcoat: isEgo ? 1.0 : 0.55,
    clearcoatRoughness: isEgo ? 0.11 : 0.24,
  });
  group.add(new THREE.Mesh(bodyGeo, bodyMat));

  // Flush sculpted dark-tinted greenhouse glass wrap (recessed cleanly inside painted roof pillars!)
  const glassShape = new THREE.Shape();
  if (isVan) {
    glassShape.moveTo(-halfL + 1.15, beltY + 0.03);
    glassShape.quadraticCurveTo(-halfL + 1.56, roofY - 0.10, -halfL + 1.98, roofY - 0.06);
    glassShape.lineTo(halfL - 0.80, roofY - 0.07);
    glassShape.quadraticCurveTo(halfL - 0.36, roofY - 0.12, halfL - 0.22, beltY + 0.05);
  } else if (isSuv) {
    glassShape.moveTo(-halfL + 1.12, beltY + 0.02);
    glassShape.quadraticCurveTo(-halfL + 1.54, roofY - 0.10, -halfL + 1.94, roofY - 0.07);
    glassShape.lineTo(halfL - 0.86, roofY - 0.09);
    glassShape.quadraticCurveTo(halfL - 0.42, roofY - 0.18, halfL - 0.20, beltY + 0.04);
  } else {
    glassShape.moveTo(-halfL + 1.18, beltY + 0.01);
    glassShape.quadraticCurveTo(-halfL + 1.62, roofY - 0.08, -halfL + 2.08, roofY - 0.06);
    glassShape.quadraticCurveTo(halfL - 1.24, roofY - 0.06, halfL - 0.84, beltY + 0.12);
    glassShape.quadraticCurveTo(halfL - 0.38, beltY + 0.04, halfL - 0.20, beltY + 0.01);
  }
  glassShape.closePath();

  const glassGeo = new THREE.ExtrudeGeometry(glassShape, {
    depth: width * 0.72,
    bevelEnabled: true,
    bevelThickness: 0.06,
    bevelSize: 0.02,
    bevelSegments: 4,
    curveSegments: 16,
  });
  glassGeo.translate(0, 0, -(width * 0.72) / 2);
  glassGeo.rotateY(Math.PI / 2);
  const gPos = glassGeo.attributes.position;
  for (let i = 0; i < gPos.count; i++) {
    const vy = gPos.getY(i);
    if (vy > beltY) {
      const t = clamp((vy - beltY) / Math.max(0.1, roofY - beltY), 0, 1);
      gPos.setX(i, gPos.getX(i) * (1.0 - t * 0.11));
      gPos.setZ(i, gPos.getZ(i) * 1.018);
    }
  }
  glassGeo.computeVertexNormals();

  const glassMat = new THREE.MeshPhysicalMaterial({
    color: 0x0b1220,
    metalness: 0.35,
    roughness: 0.08,
    clearcoat: 1.0,
    clearcoatRoughness: 0.04,
  });
  group.add(new THREE.Mesh(glassGeo, glassMat));

  // Tapered rear window glass (cleanly visible from chase camera!)
  const rearGlassGeo = new THREE.PlaneGeometry(width * 0.64, (roofY - beltY) * 0.72);
  const rearGlass = new THREE.Mesh(rearGlassGeo, glassMat);
  rearGlass.position.set(0, beltY + (roofY - beltY) * 0.44, halfL + (isVan ? -0.14 : (isSuv ? -0.22 : -0.58)));
  rearGlass.rotation.x = isVan ? -0.24 : (isSuv ? -0.36 : -0.82);
  group.add(rearGlass);

  // Subtle side mirrors (ego Pacifica)
  if (isEgo) {
    const mirrorZ = -halfL + 1.48;
    for (const side of [-1, 1]) {
      const m = new THREE.Mesh(new THREE.BoxGeometry(0.19, 0.10, 0.22), bodyMat);
      m.position.set(side * (width / 2 + 0.04), beltY + 0.08, mirrorZ);
      group.add(m);
    }
  }

  // Wheels (4 sculpted tires with dark S-Appearance alloy hubs)
  const wheelGeo = new THREE.CylinderGeometry(wheelR, wheelR, wheelW, 24);
  wheelGeo.rotateZ(Math.PI / 2);
  const tireMat = new THREE.MeshStandardMaterial({ color: 0x111318, roughness: 0.88, metalness: 0.05 });
  const rimGeo = new THREE.CylinderGeometry(wheelR * 0.65, wheelR * 0.65, wheelW + 0.015, 16);
  rimGeo.rotateZ(Math.PI / 2);
  const rimMat = new THREE.MeshStandardMaterial({ color: 0x475569, metalness: 0.85, roughness: 0.22 });

  const wbFront = isVan ? -halfL + 1.06 : -halfL + 0.92;
  const wbRear = isVan ? halfL - 1.02 : halfL - 0.94;
  const trackX = width / 2 - 0.11;
  const wheels = [];
  for (const [wx, wz] of [[-trackX, wbFront], [trackX, wbFront], [-trackX, wbRear], [trackX, wbRear]]) {
    const wg = new THREE.Group();
    wg.position.set(wx, wheelR, wz);
    wg.add(new THREE.Mesh(wheelGeo, tireMat));
    wg.add(new THREE.Mesh(rimGeo, rimMat));
    const sp = new THREE.Mesh(new THREE.BoxGeometry(wheelW + 0.025, 0.04, wheelR * 1.1), rimMat);
    wg.add(sp);
    group.add(wg);
    wheels.push(wg);
  }

  // Slim Pacifica-style wraparound LED taillight bar (flush & crisp!)
  const tailMat = new THREE.MeshStandardMaterial({
    color: 0x6b1218,
    emissive: new THREE.Color(0xff2828),
    emissiveIntensity: isEgo ? 0.72 : 0.25,
    roughness: 0.2,
  });
  const tailBarW = isVan ? width * 0.76 : width * 0.70;
  const tailBar = new THREE.Mesh(new THREE.BoxGeometry(tailBarW, 0.055, 0.055), tailMat);
  tailBar.position.set(0, beltY - 0.16, halfL + 0.048);
  group.add(tailBar);

  // Subtle amber turn signals (ego)
  const blinkLMat = new THREE.MeshStandardMaterial({
    color: 0x3b2606, emissive: new THREE.Color(0xffa000), emissiveIntensity: 0, roughness: 0.25,
  });
  const blinkRMat = blinkLMat.clone();
  if (isEgo) {
    const bl = new THREE.Mesh(new THREE.BoxGeometry(0.28, 0.046, 0.062), blinkLMat);
    bl.position.set(-tailBarW / 2 + 0.16, beltY - 0.095, halfL + 0.05);
    const br = new THREE.Mesh(new THREE.BoxGeometry(0.28, 0.046, 0.062), blinkRMat);
    br.position.set(tailBarW / 2 - 0.16, beltY - 0.095, halfL + 0.05);
    group.add(bl, br);
  }

  // Crisp LED headlights
  const hlMat = new THREE.MeshStandardMaterial({
    color: 0xe2e8f0, emissive: new THREE.Color(0xdbeafe), emissiveIntensity: isEgo ? 1.4 : 0.65,
  });
  for (const side of [-1, 1]) {
    const hl = new THREE.Mesh(new THREE.BoxGeometry(0.36, 0.055, 0.055), hlMat);
    hl.position.set(side * (width / 2 - 0.34), beltY - 0.28, -halfL - 0.02);
    group.add(hl);
  }

  // Soft AO ground contact shadow
  const shadowMat = new THREE.MeshBasicMaterial({
    map: shadowTex,
    transparent: true,
    opacity: 0.65,
    depthWrite: false,
  });
  const shadow = new THREE.Mesh(new THREE.PlaneGeometry(width + 0.95, length + 1.05), shadowMat);
  shadow.rotation.x = -Math.PI / 2;
  shadow.position.y = 0.02;
  group.add(shadow);

  // Subtle primary lead halo ring on asphalt
  const haloMat = new THREE.MeshBasicMaterial({
    color: 0x3b82f6, transparent: true, opacity: 0.0, depthWrite: false, side: THREE.DoubleSide,
  });
  const halo = new THREE.Mesh(new THREE.RingGeometry(1.42, 1.54, 48), haloMat);
  halo.rotation.x = -Math.PI / 2;
  halo.scale.set(0.95, 1.88, 1.0);
  halo.position.y = 0.032;
  group.add(halo);

  return {
    group,
    bodyMat,
    glassMat,
    tailMat,
    blinkLMat,
    blinkRMat,
    shadowMat,
    halo,
    haloMat,
    wheels,
    length,
    width,
  };
}

/** Build a smooth Catmull-Rom road/ribbon geometry with longitudinal UV [0..1] and lateral UV [0..1]. */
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
      // Front-facing upward (+Y) when advancing along -Z!
      indices.push(a, b, c, b, d, c);
    }
  }
  const geo = new THREE.BufferGeometry();
  geo.setAttribute('position', new THREE.BufferAttribute(pos, 3));
  geo.setAttribute('uv', new THREE.BufferAttribute(uvs, 2));
  geo.setIndex(indices);
  return geo;
}

/** Evaluate smooth polyline lateral right-coordinate y(fwd) from normalized [[x, y], ...]. */
function samplePolylineY(pts, fwd) {
  if (!pts || pts.length === 0) return 0;
  if (pts.length === 1) return pts[0][1];
  if (fwd <= pts[0][0]) return pts[0][1];
  for (let i = 0; i < pts.length - 1; i++) {
    const a = pts[i];
    const b = pts[i + 1];
    if (fwd <= b[0]) {
      const span = Math.max(0.001, b[0] - a[0]);
      const t = (fwd - a[0]) / span;
      return a[1] + (b[1] - a[1]) * t;
    }
  }
  const last = pts[pts.length - 1];
  const prev = pts[pts.length - 2];
  const slope = (last[1] - prev[1]) / Math.max(0.001, last[0] - prev[0]);
  return last[1] + clamp(slope, -0.35, 0.35) * (fwd - last[0]);
}

function updateRibbonVertices(geo, numLen, numLat, centerFn, halfWidthFn, yOffset, minFwd, maxFwd) {
  const attr = geo.attributes.position;
  const arr = attr.array;
  for (let i = 0; i <= numLen; i++) {
    const t = i / numLen;
    // Denser near ego for butter-smooth curves close up
    const fwd = minFwd + (maxFwd - minFwd) * (t * 0.55 + t * t * 0.45);
    const cx = centerFn(fwd);
    const hw = halfWidthFn(fwd, t);
    for (let j = 0; j <= numLat; j++) {
      const u = (j / numLat) * 2.0 - 1.0;
      const idx = (i * (numLat + 1) + j) * 3;
      arr[idx] = cx + u * hw;
      arr[idx + 1] = yOffset;
      arr[idx + 2] = -fwd;
    }
  }
  attr.needsUpdate = true;
}

/** Smooth realistic demo scene when parked or opened with ?demo=1. */
function makeDemoScene(tSec) {
  const curve = Math.sin(tSec * 0.24) * 0.0032; // gentle Virginia Beach boulevard S-curve
  const vMph = 52.0 + Math.sin(tSec * 0.55) * 4.5;
  const hvKw = 26.0 + Math.sin(tSec * 0.65) * 19.0 + (Math.sin(tSec * 0.22) < -0.78 ? -36.0 : 0.0);
  const path = [];
  const xs = [0, 3, 7, 12, 18, 25, 33, 42, 52, 64, 78, 92, 108, 125];
  for (const x of xs) path.push([x, curve * x * x]);
  const mkLane = (off) => xs.map(x => [x, curve * x * x + off]);
  const leadX = 24.5 + Math.sin(tSec * 0.7) * 3.2;
  const leadA = Math.cos(tSec * 0.7) < -0.45 ? -1.4 : 0.1;
  const passX = ((tSec * 6.5) % 88) - 8;
  const bsRightActive = Math.sin(tSec * 0.42) > 0.15;

  return {
    v_ego_mph: Math.round(vMph * 10) / 10,
    v_cruise_mph: 55,
    engaged: true,
    gear: 'D',
    steer_deg: Math.round(curve * 3800 * 10) / 10,
    road_name: 'Shore Dr (Demo)',
    speed_limit_mph: 55,
    speed_limit_source: 'personal',
    hv_kw: Math.round(hvKw * 10) / 10,
    ev_soc_pct: 74,
    engine_rpm: 0,
    brake_pad: hvKw < -20,
    brake_pressed: false,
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
      { prob: 0.96, pts: mkLane(-1.82) },
      { prob: 0.96, pts: mkLane(1.82) },
      { prob: 0.85, pts: mkLane(5.45) },
    ],
    road_edges: [
      { std: 0.2, pts: mkLane(-6.2) },
      { std: 0.2, pts: mkLane(6.2) },
    ],
    leads: [
      { id: 'lead1', x: leadX, y: curve * leadX * leadX, v_mph: Math.round(vMph - 2), a: leadA, primary: true },
    ],
    tracks: [
      { id: 101, x: passX, y: curve * Math.max(0, passX) ** 2 - 3.65, v_rel: 3.5 },
      { id: 102, x: 46 + Math.sin(tSec * 0.35) * 4, y: curve * 46 * 46 + 3.65, v_rel: -0.4 },
      { id: 103, x: 64 + Math.cos(tSec * 0.3) * 5, y: curve * 64 * 64 - 3.65, v_rel: 1.2 },
    ],
  };
}

export class RealityView {
  constructor(canvas, opts = {}) {
    this.canvas = canvas;
    this.themeName = opts.theme === 'light' ? 'light' : 'dark';
    this.demoMode = !!opts.demoMode;
    this.running = false;
    this.rafId = 0;
    this.lastFrameTs = 0;
    this.scrollDist = 0;
    this.demoClock = 3.2;
    this.onCameraStateChange = opts.onCameraStateChange || null;

    this.sceneData = makeDemoScene(this.demoClock);
    this.smoothVEgo = 0;
    this.smoothCurve = 0;

    // Renderer
    this.renderer = new THREE.WebGLRenderer({
      canvas,
      antialias: true,
      powerPreference: 'high-performance',
      alpha: false,
    });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    this.renderer.outputColorSpace = THREE.SRGBColorSpace;
    this.renderer.toneMapping = THREE.ACESFilmicToneMapping;
    this.renderer.toneMappingExposure = 1.08;

    // Scene & Camera
    this.scene = new THREE.Scene();
    this.envTex = createStudioEnv(this.renderer);
    this.scene.environment = this.envTex;

    this.camera = new THREE.PerspectiveCamera(42, 16 / 9, 0.5, 320);
    this.camera.position.set(0, 5.15, 15.2);
    this.cameraTarget = new THREE.Vector3(0, 0.85, -24);
    this.camera.lookAt(this.cameraTarget);

    // Soft sky gradient backdrop matching fog color seamlessly
    this.skyDarkTex = makeSkyGradientTexture('#0c0f15', '#0c0f15', '#0c0f15');
    this.skyLightTex = makeSkyGradientTexture('#eef1f6', '#eef1f6', '#eef1f6');

    // Interactive orbit camera state
    this.orbitYaw = 0;
    this.orbitPitch = 0;
    this.orbitZoom = 1.0;
    this.isDragging = false;
    this.lastInteractTs = 0;
    this.userOrbited = false;
    this._bindCameraControls();

    // Lighting
    this.hemi = new THREE.HemisphereLight(0xdbeafe, 0x0f172a, 0.85);
    this.keyLight = new THREE.DirectionalLight(0xffffff, 1.9);
    this.keyLight.position.set(14, 24, 16);
    this.rimLight = new THREE.DirectionalLight(0x93c5fd, 1.15);
    this.rimLight.position.set(-16, 10, -28);
    this.scene.add(this.hemi, this.keyLight, this.rimLight);

    // Shared textures
    this.shadowTex = makeContactShadowTexture();
    this.headlightTex = makeHeadlightTexture();
    this.underglowTex = makeUnderglowTexture();

    // Infinite studio ground plane with subtle distance grid
    this.groundMat = new THREE.ShaderMaterial({
      uniforms: {
        uColor: { value: new THREE.Color(0x13171e) },
        uGridColor: { value: new THREE.Color(0xffffff) },
        uGridAlpha: { value: 0.06 },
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
    this.scene.add(ground);

    // Curved asphalt road ribbon (soft shoulder blend into studio floor)
    this.roadGeo = buildRibbonGeo(48, 2);
    this.roadMat = new THREE.ShaderMaterial({
      transparent: true,
      depthWrite: false,
      side: THREE.DoubleSide,
      uniforms: {
        uBase: { value: new THREE.Color('#1c212b') },
        uEdge: { value: new THREE.Color('#13171e') },
        uScroll: { value: 0 },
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
        uniform float uScroll;
        varying vec2 vUv;
        void main() {
          float lat = abs(vUv.x * 2.0 - 1.0);
          float shoulder = 1.0 - smoothstep(0.76, 1.0, lat);
          float centerSheen = exp(-lat * lat * 4.5) * 0.035;
          float farFade = 1.0 - smoothstep(0.62, 1.0, vUv.y);
          vec3 col = mix(uEdge, uBase + centerSheen, shoulder);
          gl_FragColor = vec4(col, shoulder * farFade * 0.92);
          #include <colorspace_fragment>
        }
      `,
    });
    const roadMesh = new THREE.Mesh(this.roadGeo, this.roadMat);
    roadMesh.renderOrder = 1;
    this.scene.add(roadMesh);

    // 4 Live Lane Lines + 2 Road Edges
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
          uOpacity: { value: isOuter ? 0.52 : 0.72 },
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
            float dash = mix(1.0, smoothstep(0.40, 0.44, fract((vFwd + uScroll) / 9.5)), uDashed);
            float distFade = (1.0 - smoothstep(82.0, 125.0, vFwd)) * smoothstep(-4.0, 2.0, vFwd);
            gl_FragColor = vec4(uColor, uOpacity * lat * dash * distFade);
          }
        `,
      });
      const m = new THREE.Mesh(geo, mat);
      m.renderOrder = 2;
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

    // Iconic Tesla FSD luminous driving path ribbon
    this.pathGeo = buildRibbonGeo(56, 1);
    this.pathMat = new THREE.ShaderMaterial({
      transparent: true,
      depthWrite: false,
      side: THREE.DoubleSide,
      blending: THREE.NormalBlending,
      uniforms: {
        uCore: { value: new THREE.Color('#60a5fa') },
        uGlow: { value: new THREE.Color('#2563eb') },
        uTime: { value: 0 },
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
        uniform float uTime;
        uniform float uAlpha;
        varying vec2 vUv;
        varying float vFwd;
        void main() {
          float d = abs(vUv.x * 2.0 - 1.0);
          float body = exp(-d * d * 2.4);
          float rail = smoothstep(0.66, 0.78, d) * (1.0 - smoothstep(0.84, 0.98, d)) * 0.95;
          float pulse = 0.86 + 0.14 * sin(vFwd * 0.38 - uTime * 5.2);
          float nearFade = smoothstep(0.0, 0.06, vUv.y);
          float farFade = 1.0 - smoothstep(0.72, 1.0, vUv.y);
          float alpha = clamp((body * 0.58 + rail) * pulse * nearFade * farFade * uAlpha, 0.0, 0.95);
          vec3 col = mix(uGlow, uCore, clamp(body * 0.55 + rail * 0.95, 0.0, 1.0));
          gl_FragColor = vec4(col, alpha);
          #include <colorspace_fragment>
        }
      `,
    });
    const pathMesh = new THREE.Mesh(this.pathGeo, this.pathMat);
    pathMesh.renderOrder = 3;
    this.scene.add(pathMesh);

    // Ego Vehicle (Granite Crystal 2023 Pacifica Hybrid S Appearance)
    this.ego = createVehicleMesh('pacifica', this.shadowTex, true);
    this.ego.group.position.set(0, 0, 2.35); // front bumper aligns cleanly near z = 0
    this.scene.add(this.ego.group);

    // Headlight ground cones (dark mode)
    this.headlightMat = new THREE.MeshBasicMaterial({
      map: this.headlightTex, transparent: true, opacity: 0.22, depthWrite: false, blending: THREE.AdditiveBlending,
    });
    for (const side of [-1, 1]) {
      const cone = new THREE.Mesh(new THREE.PlaneGeometry(2.6, 18), this.headlightMat);
      cone.rotation.x = -Math.PI / 2;
      cone.position.set(side * 0.78, 0.03, -9.2);
      cone.renderOrder = 2;
      this.ego.group.add(cone);
    }

    // Ultra-subtle soft radial Hybrid Power underglow beneath Pacifica (never a hard flat ring)
    this.evGlowMat = new THREE.MeshBasicMaterial({
      map: this.underglowTex, color: 0x38bdf8, transparent: true, opacity: 0.32, depthWrite: false,
      blending: THREE.AdditiveBlending,
    });
    const evGlow = new THREE.Mesh(new THREE.PlaneGeometry(3.8, 6.8), this.evGlowMat);
    evGlow.rotation.x = -Math.PI / 2;
    evGlow.position.y = 0.018;
    evGlow.renderOrder = 2;
    this.ego.group.add(evGlow);

    // Curved red blind-spot warning arcs beside ego
    this.bsLeftArc = this._makeBlindspotArc(-1);
    this.bsRightArc = this._makeBlindspotArc(1);
    this.scene.add(this.bsLeftArc, this.bsRightArc);

    // Pool of traffic vehicles (2 leads + 8 radarTracks + 2 blindspot ghost cars)
    this.leadPool = [
      this._makeTrafficSlot('suv'),
      this._makeTrafficSlot('sedan'),
    ];
    this.trackPool = [];
    for (let i = 0; i < 8; i++) {
      this.trackPool.push(this._makeTrafficSlot(i % 2 === 0 ? 'sedan' : 'suv'));
    }
    this.bsLeftCar = this._makeTrafficSlot('sedan');
    this.bsRightCar = this._makeTrafficSlot('sedan');

    this.applyTheme(this.themeName);
    this.resize();
    window.addEventListener('resize', () => this.resize());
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

  _makeTrafficSlot(type) {
    const v = createVehicleMesh(type, this.shadowTex, false);
    v.group.visible = false;
    this.scene.add(v.group);
    return {
      v,
      curX: 0,
      curZ: -30,
      smoothAlpha: 0,
      assignedId: null,
      active: false,
    };
  }

  _bindCameraControls() {
    let px = 0, py = 0;
    let pinchDist = 0;

    const setUserOrbited = (val) => {
      if (this.userOrbited !== val) {
        this.userOrbited = val;
        if (this.onCameraStateChange) this.onCameraStateChange(val);
      }
    };

    const onDown = (e) => {
      if (e.touches && e.touches.length === 2) {
        pinchDist = Math.hypot(
          e.touches[0].clientX - e.touches[1].clientX,
          e.touches[0].clientY - e.touches[1].clientY
        );
        return;
      }
      const pt = e.touches ? e.touches[0] : e;
      this.isDragging = true;
      px = pt.clientX;
      py = pt.clientY;
      this.lastInteractTs = performance.now();
    };
    const onMove = (e) => {
      if (e.touches && e.touches.length === 2) {
        const d = Math.hypot(
          e.touches[0].clientX - e.touches[1].clientX,
          e.touches[0].clientY - e.touches[1].clientY
        );
        if (pinchDist > 10) {
          this.orbitZoom = clamp(this.orbitZoom * (pinchDist / d), 0.58, 1.85);
          this.lastInteractTs = performance.now();
          setUserOrbited(true);
        }
        pinchDist = d;
        return;
      }
      if (!this.isDragging) return;
      const pt = e.touches ? e.touches[0] : e;
      const dx = pt.clientX - px;
      const dy = pt.clientY - py;
      px = pt.clientX;
      py = pt.clientY;
      this.orbitYaw = clamp(this.orbitYaw - dx * 0.0065, -1.25, 1.25);
      this.orbitPitch = clamp(this.orbitPitch + dy * 0.0045, -0.22, 0.72);
      this.lastInteractTs = performance.now();
      setUserOrbited(true);
    };
    const onUp = () => {
      this.isDragging = false;
      pinchDist = 0;
    };
    const onWheel = (e) => {
      e.preventDefault();
      this.orbitZoom = clamp(this.orbitZoom + e.deltaY * 0.001, 0.58, 1.85);
      this.lastInteractTs = performance.now();
      setUserOrbited(true);
    };

    this.canvas.addEventListener('pointerdown', onDown);
    window.addEventListener('pointermove', onMove);
    window.addEventListener('pointerup', onUp);
    this.canvas.addEventListener('touchstart', onDown, { passive: true });
    this.canvas.addEventListener('touchmove', onMove, { passive: true });
    this.canvas.addEventListener('touchend', onUp, { passive: true });
    this.canvas.addEventListener('wheel', onWheel, { passive: false });
    this._setUserOrbited = setUserOrbited;
  }

  recenter() {
    this.orbitYaw = 0;
    this.orbitPitch = 0;
    this.orbitZoom = 1.0;
    this.lastInteractTs = 0;
    if (this._setUserOrbited) this._setUserOrbited(false);
  }

  setDemoMode(enabled) {
    this.demoMode = !!enabled;
  }

  updateScene(data) {
    if (!this.demoMode && data) {
      this.sceneData = data;
    }
  }

  applyTheme(name) {
    // Also match ground grid shader to exact horizon fog color with distance fade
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
    for (const lm of this.laneMeshes) lm.mat.uniforms.uColor.value.copy(th.laneColor);
    for (const em of this.edgeMeshes) em.mat.color.copy(th.edgeColor);

    this.hemi.color.setHex(th.hemiSky);
    this.hemi.groundColor.setHex(th.hemiGround);
    this.hemi.intensity = th.hemiInt;
    this.keyLight.intensity = th.keyInt;
    this.rimLight.intensity = th.rimInt;
    this.scene.environmentIntensity = th.envInt;

    this.ego.bodyMat.color.setHex(th.egoBody);
    this.ego.glassMat.color.setHex(th.glass);
    this.ego.shadowMat.opacity = th.shadowAlpha;
    this.headlightMat.opacity = th.headlightAlpha;

    for (const slot of [...this.leadPool, ...this.trackPool, this.bsLeftCar, this.bsRightCar]) {
      slot.v.bodyMat.color.setHex(th.trafficBody);
      slot.v.glassMat.color.setHex(th.glass);
      slot.v.shadowMat.opacity = th.shadowAlpha;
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
    // Slightly widen FOV on narrow portrait iPhones so adjacent lanes stay framed nicely
    this.camera.fov = w < h ? 58 : 42;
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
    if (this.rafId) {
      cancelAnimationFrame(this.rafId);
      this.rafId = 0;
    }
  }

  _updateVehicleSlot(slot, targetX, targetZ, yawRad, dt, isPrimaryLead, braking, visible) {
    if (!visible) {
      slot.v.group.visible = false;
      slot.active = false;
      return;
    }
    const alpha = clamp(dt * 9.0, 0.08, 1.0);
    if (!slot.active) {
      slot.curX = targetX;
      slot.curZ = targetZ;
      slot.active = true;
    } else {
      slot.curX = lerp(slot.curX, targetX, alpha);
      slot.curZ = lerp(slot.curZ, targetZ, alpha);
    }
    slot.v.group.visible = true;
    slot.v.group.position.set(slot.curX, 0, slot.curZ);
    slot.v.group.rotation.y = yawRad;

    const th = THEMES[this.themeName];
    slot.v.bodyMat.color.setHex(isPrimaryLead ? th.leadBody : th.trafficBody);
    slot.v.haloMat.opacity = isPrimaryLead ? (this.themeName === 'light' ? 0.42 : 0.62) : 0.0;
    slot.v.haloMat.color.setHex(braking ? 0xef4444 : 0x3b82f6);
    slot.v.tailMat.emissiveIntensity = braking ? 2.4 : (this.themeName === 'dark' ? 0.30 : 0.14);

    // Spin wheels proportionally to speed
    const wheelSpin = dt * (this.smoothVEgo * 0.44704) / 0.35;
    for (const w of slot.v.wheels) w.rotation.x -= wheelSpin;
  }

  _renderFrame(dt, nowMs) {
    if (this.demoMode) {
      this.demoClock += dt;
      this.sceneData = makeDemoScene(this.demoClock);
    }
    const d = this.sceneData || {};
    const th = THEMES[this.themeName];

    // Smooth ego speed & road scroll
    const vMph = Number(d.v_ego_mph || 0);
    this.smoothVEgo = lerp(this.smoothVEgo, vMph, clamp(dt * 6.0, 0, 1));
    const vMs = this.smoothVEgo * 0.44704;
    this.scrollDist += vMs * dt;

    this.groundMat.uniforms.uScroll.value = -this.scrollDist;
    this.roadMat.uniforms.uScroll.value = this.scrollDist;
    this.pathMat.uniforms.uTime.value = nowMs * 0.001;

    // Spin Pacifica wheels + steer subtly
    const wheelSpin = (vMs * dt) / 0.37;
    for (const w of this.ego.wheels) w.rotation.x -= wheelSpin;
    const steerDeg = Number(d.steer_deg || 0);
    this.ego.group.rotation.y = lerp(this.ego.group.rotation.y, clamp(-steerDeg * 0.0018, -0.14, 0.14), clamp(dt * 8, 0, 1));

    // Pacifica brake bar, blinkers, and Hybrid EV/REGEN/V6 underglow
    const kw = d.hv_kw;
    const rpm = Number(d.engine_rpm || 0);
    const pad = !!d.brake_pad;
    const braking = !!d.brake_pressed || (kw != null && kw <= -6) || pad;
    this.ego.tailMat.emissiveIntensity = braking ? 2.5 : (this.themeName === 'dark' ? 0.65 : 0.25);

    const blinkPulse = Math.floor(nowMs / 360) % 2 === 0 ? 2.6 : 0.0;
    this.ego.blinkLMat.emissiveIntensity = d.left_blinker ? blinkPulse : 0;
    this.ego.blinkRMat.emissiveIntensity = d.right_blinker ? blinkPulse : 0;

    if (rpm >= 400) {
      this.evGlowMat.color.setHex(0xef4444);
      this.evGlowMat.opacity = 0.42;
    } else if (pad && kw != null && kw <= 0) {
      this.evGlowMat.color.setHex(0xf97316);
      this.evGlowMat.opacity = 0.36;
    } else if (kw != null && kw <= -2) {
      this.evGlowMat.color.setHex(0x22c55e);
      this.evGlowMat.opacity = 0.32;
    } else if (kw != null && kw >= 50) {
      this.evGlowMat.color.setHex(0xfbbf24);
      this.evGlowMat.opacity = 0.30;
    } else {
      this.evGlowMat.color.setHex(0x38bdf8);
      this.evGlowMat.opacity = this.themeName === 'light' ? 0.0 : 0.24;
    }

    // Build fallback straight lane geometry if parked without live modelV2 yet
    const pathPts = (d.path && d.path.length >= 2) ? d.path : [[0, 0], [30, 0], [70, 0], [120, 0]];
    const pathCenter = (fwd) => samplePolylineY(pathPts, fwd);

    // Update road surface
    updateRibbonVertices(this.roadGeo, 48, 2, pathCenter, () => 8.4, 0.0, -10, 130);

    // Update 4 lane lines
    const defaultOffsets = [-5.45, -1.82, 1.82, 5.45];
    for (let i = 0; i < 4; i++) {
      const ld = (d.lane_lines && d.lane_lines[i]) ? d.lane_lines[i] : null;
      const prob = ld ? Number(ld.prob ?? 0.5) : 0.65;
      const fn = (ld && ld.pts && ld.pts.length >= 2)
        ? (fwd) => samplePolylineY(ld.pts, fwd)
        : (fwd) => pathCenter(fwd) + defaultOffsets[i];
      updateRibbonVertices(this.laneMeshes[i].geo, 48, 1, fn, () => (i === 0 || i === 3) ? 0.085 : 0.072, 0.012, -8, 125);
      this.laneMeshes[i].mat.uniforms.uScroll.value = this.scrollDist;
      const baseOp = (i === 0 || i === 3) ? 0.55 : 0.80;
      this.laneMeshes[i].mat.uniforms.uOpacity.value = clamp(prob, 0.15, 1.0) * baseOp;
    }

    // Update 2 road edges
    const edgeOffsets = [-6.3, 6.3];
    for (let i = 0; i < 2; i++) {
      const ed = (d.road_edges && d.road_edges[i]) ? d.road_edges[i] : null;
      const fn = (ed && ed.pts && ed.pts.length >= 2)
        ? (fwd) => samplePolylineY(ed.pts, fwd)
        : (fwd) => pathCenter(fwd) + edgeOffsets[i];
      updateRibbonVertices(this.edgeMeshes[i].geo, 40, 1, fn, () => 0.11, 0.02, -6, 115);
    }

    // Update luminous Tesla FSD path ribbon (stops neatly behind locked primary lead!)
    const leads = Array.isArray(d.leads) ? d.leads : [];
    const primaryLead = leads.find(l => l.primary) || leads[0] || null;
    const maxPathFwd = primaryLead ? clamp(Number(primaryLead.x) - 3.6, 8.0, 96.0) : 78.0;
    updateRibbonVertices(
      this.pathGeo, 56, 1, pathCenter,
      (_fwd, t) => lerp(1.06, 0.68, t),
      0.032, 0.0, maxPathFwd
    );
    const pathWarn = primaryLead && Number(primaryLead.a || 0) < -2.2;
    this.pathMat.uniforms.uCore.value.lerp(pathWarn ? th.pathWarn : th.pathCore, clamp(dt * 5, 0, 1));
    this.pathMat.uniforms.uAlpha.value = d.engaged ? 0.94 : 0.42;

    // Update lead vehicles
    for (let i = 0; i < 2; i++) {
      const ld = leads[i];
      if (ld) {
        const lx = Number(ld.x);
        const ly = Number(ld.y);
        const yaw = -Math.atan2(pathCenter(lx + 4) - pathCenter(Math.max(0, lx - 4)), 8.0);
        this._updateVehicleSlot(this.leadPool[i], ly, -lx, yaw, dt, i === 0, Number(ld.a || 0) < -0.5, true);
      } else {
        this._updateVehicleSlot(this.leadPool[i], 0, -40, 0, dt, false, false, false);
      }
    }

    // Update surrounding radarTracks
    const tracks = Array.isArray(d.tracks) ? d.tracks : [];
    for (let i = 0; i < this.trackPool.length; i++) {
      const tr = tracks[i];
      if (tr) {
        const tx = Number(tr.x);
        const ty = Number(tr.y);
        const yaw = -Math.atan2(pathCenter(Math.max(0, tx) + 4) - pathCenter(Math.max(0, tx - 4)), 8.0);
        this._updateVehicleSlot(this.trackPool[i], ty, -tx, yaw, dt, false, false, true);
      } else {
        this._updateVehicleSlot(this.trackPool[i], 0, -40, 0, dt, false, false, false);
      }
    }

    // Update blind-spot warning arcs & ghost vehicles
    const bsL = !!d.left_blindspot;
    const bsR = !!d.right_blindspot;
    this.bsLeftArc.material.opacity = lerp(this.bsLeftArc.material.opacity, bsL ? 0.72 : 0.0, clamp(dt * 8, 0, 1));
    this.bsRightArc.material.opacity = lerp(this.bsRightArc.material.opacity, bsR ? 0.72 : 0.0, clamp(dt * 8, 0, 1));
    this._updateVehicleSlot(this.bsLeftCar, -3.55, 2.2, 0, dt, false, false, bsL);
    this._updateVehicleSlot(this.bsRightCar, 3.55, 2.2, 0, dt, false, false, bsR);

    // Smooth Tesla chase camera with gentle curve look-ahead & auto-recenter after 3.5s
    if (!this.isDragging && this.userOrbited && (nowMs - this.lastInteractTs) > 3500) {
      this.orbitYaw = lerp(this.orbitYaw, 0, clamp(dt * 2.5, 0, 1));
      this.orbitPitch = lerp(this.orbitPitch, 0, clamp(dt * 2.5, 0, 1));
      this.orbitZoom = lerp(this.orbitZoom, 1.0, clamp(dt * 2.5, 0, 1));
      if (Math.abs(this.orbitYaw) < 0.01 && Math.abs(this.orbitPitch) < 0.01 && Math.abs(this.orbitZoom - 1.0) < 0.01) {
        this.recenter();
      }
    }

    const lookAhead = pathCenter(26) * 0.48;
    const baseDist = (this.camera.aspect < 1.0 ? 15.8 : 13.0) * this.orbitZoom;
    const baseHeight = (this.camera.aspect < 1.0 ? 6.2 : 5.05) * this.orbitZoom;
    const camDist = baseDist + clamp(this.smoothVEgo / 70.0, 0, 1) * 1.1;
    const camPitch = clamp(this.orbitPitch, -0.18, 0.75);

    const tgtCamX = Math.sin(this.orbitYaw) * camDist - lookAhead * 0.25;
    const tgtCamY = Math.max(1.6, baseHeight + Math.sin(camPitch) * camDist * 0.78);
    const tgtCamZ = 2.6 + Math.cos(this.orbitYaw) * camDist * Math.cos(camPitch * 0.45);

    this.camera.position.lerp(new THREE.Vector3(tgtCamX, tgtCamY, tgtCamZ), clamp(dt * 5.0, 0, 1));
    this.cameraTarget.lerp(new THREE.Vector3(lookAhead * 0.72, 0.85, -24.0), clamp(dt * 4.5, 0, 1));
    this.camera.lookAt(this.cameraTarget);

    this.renderer.render(this.scene, this.camera);
  }
}
