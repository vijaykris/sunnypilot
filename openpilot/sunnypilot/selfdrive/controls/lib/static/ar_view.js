/**
 * Pacifica Hybrid — AR Reality Mode Overlay Renderer (HTML5 Canvas 2D, 60 FPS).
 *
 * Uses openpilot's exact extrinsicsCalibration + DEVICE_CAMERAS 3x3 homography
 * (same projection architecture as augmented_road_view.py and eFiniLan/opview)
 * to draw Tesla FSD v15-inspired AR overlays directly over live webrtcd camera video:
 *   - Glowing luminous electric-blue path carpet stopping cleanly behind lead car
 *   - Floating neon-blue trajectory chevrons curving ahead down the lane
 *   - Active blue ego lane lines + crisp outer lane lines
 *   - Target-lane change carpet (cyan, or red when blind-spot radar is occupied)
 *   - Radar lead-car lock brackets + distance/speed pill
 *   - Soft bottom-corner blind-spot radar sweep arcs
 *
 * In Demo mode (when no live WebRTC video stream is active), draws a sleek dusk
 * highway backdrop so you can preview AR alignment directly in the garage.
 */

const DEFAULT_ROAD_UV = [
  [0.5, 2648.0 / 1928.0, 0.0],
  [0.5, 0.0, 2648.0 / 1208.0],
  [1.0, 0.0, 0.0],
];

const DEFAULT_WIDE_UV = [
  [0.5, 567.0 / 1928.0, 0.0],
  [0.5, 0.0, 567.0 / 1208.0],
  [1.0, 0.0, 0.0],
];

function clamp(v, lo, hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

function lerp(a, b, t) {
  return a + (b - a) * t;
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
        lerp(Number(a[1] || 0), Number(b[1] || 0), t),
        lerp(Number(a[2] || 0), Number(b[2] || 0), t),
      ];
    }
  }
  const last = pts[pts.length - 1];
  return [Number(last[1] || 0), Number(last[2] || 0)];
}

function roundRectPath(ctx, x, y, w, h, r) {
  if (typeof ctx.roundRect === 'function') {
    ctx.beginPath();
    ctx.roundRect(x, y, w, h, r);
    return;
  }
  const rr = Math.min(r, w * 0.5, h * 0.5);
  ctx.beginPath();
  ctx.moveTo(x + rr, y);
  ctx.arcTo(x + w, y, x + w, y + h, rr);
  ctx.arcTo(x + w, y + h, x, y + h, rr);
  ctx.arcTo(x, y + h, x, y, rr);
  ctx.arcTo(x, y, x + w, y, rr);
  ctx.closePath();
}

function makeDemoArScene(tSec, demoBlinker, demoAlert = '') {
  const curve = Math.sin(tSec * 0.24) * 0.0022;
  const xs = [0, 4, 8, 12, 18, 25, 33, 42, 52, 64, 78, 95, 115];
  const path = xs.map(x => [x, +(curve * x * x).toFixed(2), 0.0]);
  const mkLane = (off) => xs.map(x => [x, +(curve * x * x + off).toFixed(2), 1.22]);
  const leadX = 28.0 + Math.sin(tSec * 0.65) * 3.0;
  const isStop = demoAlert === 'stop';
  const isGreen = demoAlert === 'green';
  return {
    v_ego_mph: 52.0,
    v_cruise_mph: 55,
    engaged: true,
    mads_enabled: true,
    mads_active: true,
    gear: 'D',
    steer_deg: Math.round(curve * 3800 * 10) / 10,
    road_name: 'I-264 W (Demo)',
    speed_limit_mph: 55,
    speed_limit_source: 'personal',
    hv_kw: 34.0,
    ev_soc_pct: 74,
    engine_rpm: 0,
    brake_pad: false,
    a_target: isStop ? -1.4 : (isGreen ? 0.85 : 0.1),
    should_stop: isStop,
    green_light_alert: isGreen,
    lead_depart_alert: false,
    ev_ramp_active: !isStop,
    assist_reason: isStop ? 'red_light_stop' : '',
    left_blinker: demoBlinker === 'left',
    right_blinker: demoBlinker === 'right',
    left_blindspot: false,
    right_blindspot: true,
    calib: {
      height_m: 1.22,
      road_uv: DEFAULT_ROAD_UV,
      wide_uv: DEFAULT_WIDE_UV,
    },
    path,
    lane_lines: [
      { prob: 0.88, pts: mkLane(-5.45) },
      { prob: 0.96, pts: mkLane(-1.85) },
      { prob: 0.96, pts: mkLane(1.85) },
      { prob: 0.88, pts: mkLane(5.45) },
    ],
    road_edges: [
      { std: 0.2, pts: mkLane(-6.35) },
      { std: 0.2, pts: mkLane(6.35) },
    ],
    leads: [
      {
        id: 'lead1', x: leadX, y: +(curve * leadX * leadX).toFixed(2),
        v_mph: 50, v_rel: -0.9,
        t_gap: Math.round((leadX / (52.0 * 0.44704)) * 10) / 10,
        a: isStop ? -2.2 : 0.0, primary: true,
      },
    ],
    tracks: [
      { id: 101, x: 20.0, y: +(curve * 400 - 3.7).toFixed(2), v_rel: 2.0 },
      { id: 102, x: 46.0, y: +(curve * 2116 + 3.7).toFixed(2), v_rel: -0.5 },
      { id: 103, x: 58.0, y: +(curve * 3364 - 3.7).toFixed(2), v_rel: 0.8 },
    ],
  };
}

export class ARView {
  constructor(canvas, videoEl, opts = {}) {
    this.canvas = canvas;
    this.ctx = canvas.getContext('2d');
    this.videoEl = videoEl;
    this.cam = opts.camera || 'road';
    this.themeName = opts.theme === 'light' ? 'light' : 'dark';
    this.demoMode = !!opts.demoMode;
    this.demoBlinker = opts.demoBlinker || '';
    this.demoAlert = opts.demoAlert || '';
    this.demoClock = 2.8;
    this.calYaw = Number(opts.calYaw || 0);
    this.calPitch = Number(opts.calPitch || 0);
    this.visionDets = [];
    this.running = false;
    this.rafId = 0;
    this.lastTs = 0;
    this.scrollDist = 0;
    this.sceneData = makeDemoArScene(this.demoClock, this.demoBlinker, this.demoAlert);

    this.resize();
    window.addEventListener('resize', () => this.resize());
  }

  applyTheme(name) {
    this.themeName = name === 'light' ? 'light' : 'dark';
  }

  setCamera(cam) {
    this.cam = cam === 'wideRoad' ? 'wideRoad' : 'road';
  }

  setDemoMode(enabled) {
    this.demoMode = !!enabled;
  }

  setDemoAlert(alert) {
    this.demoAlert = alert || '';
  }

  setVisionDetections(dets) {
    this.visionDets = Array.isArray(dets) ? dets : [];
  }

  setCalOffset(yaw, pitch) {
    this.calYaw = clamp(Number(yaw || 0), -0.15, 0.15);
    this.calPitch = clamp(Number(pitch || 0), -0.15, 0.15);
  }

  updateScene(data) {
    if (!this.demoMode && data) {
      this.sceneData = data;
    }
  }

  resize() {
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const rect = this.canvas.parentElement
      ? this.canvas.parentElement.getBoundingClientRect()
      : { width: window.innerWidth, height: window.innerHeight };
    this.w = Math.max(1, rect.width);
    this.h = Math.max(1, rect.height);
    this.canvas.width = Math.floor(this.w * dpr);
    this.canvas.height = Math.floor(this.h * dpr);
    this.ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  }

  start() {
    if (this.running) return;
    this.running = true;
    this.lastTs = performance.now();
    const tick = (now) => {
      if (!this.running) return;
      const dt = clamp((now - this.lastTs) / 1000.0, 0.004, 0.08);
      this.lastTs = now;
      this._render(dt, now);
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

  /** Project car-frame point (x fwd, y right, z down) through normalized 3x3 matrix + object-fit:cover. */
  _makeProjector(calib) {
    const mat = (this.cam === 'wideRoad'
      ? (calib && calib.wide_uv) || DEFAULT_WIDE_UV
      : (calib && calib.road_uv) || DEFAULT_ROAD_UV);

    const vw = (this.videoEl && this.videoEl.videoWidth > 0) ? this.videoEl.videoWidth : 1928;
    const vh = (this.videoEl && this.videoEl.videoHeight > 0) ? this.videoEl.videoHeight : 1208;
    const vAsp = vw / vh;
    const cAsp = this.w / this.h;
    let drawW, drawH, offX, offY;
    if (cAsp > vAsp) {
      drawW = this.w;
      drawH = this.w / vAsp;
      offX = 0;
      offY = (this.h - drawH) * 0.5;
    } else {
      drawH = this.h;
      drawW = this.h * vAsp;
      offX = (this.w - drawW) * 0.5;
      offY = 0;
    }

    return {
      project: (x, y, z) => {
        const px = mat[0][0] * x + mat[0][1] * y + mat[0][2] * z;
        const py = mat[1][0] * x + mat[1][1] * y + mat[1][2] * z;
        const pz = mat[2][0] * x + mat[2][1] * y + mat[2][2] * z;
        if (pz < 0.8) return null;
        const u = px / pz + this.calYaw;
        const v = py / pz + this.calPitch;
        return [offX + u * drawW, offY + v * drawH];
      },
      offX,
      offY,
      drawW,
      drawH,
    };
  }

  /** Draw photorealistic dusk or bright morning highway silhouette ONLY when Demo mode has no live video playing. */
  _drawDemoBackdrop(ctx, proj, d, hM) {
    const vp = proj(1000, 0, 0) || [this.w * 0.5, this.h * 0.5];
    const hy = clamp(vp[1], this.h * 0.28, this.h * 0.62);
    const isLight = this.themeName === 'light';

    if (isLight) {
      // Bright clear morning sky gradient
      const sky = ctx.createLinearGradient(0, 0, 0, hy);
      sky.addColorStop(0.0, '#5b9cf6');
      sky.addColorStop(0.45, '#93c5fd');
      sky.addColorStop(0.82, '#dbeafe');
      sky.addColorStop(1.0, '#f0f7ff');
      ctx.fillStyle = sky;
      ctx.fillRect(0, 0, this.w, hy + 2);

      // Soft warm morning sun-glow on upper-right horizon
      const sunX = this.w * 0.78;
      const sunY = hy * 0.42;
      const sunGlow = ctx.createRadialGradient(sunX, sunY, 8, sunX, sunY, Math.max(this.w, this.h) * 0.36);
      sunGlow.addColorStop(0.0, 'rgba(255, 250, 230, 0.55)');
      sunGlow.addColorStop(0.35, 'rgba(255, 248, 220, 0.22)');
      sunGlow.addColorStop(1.0, 'rgba(255, 248, 220, 0)');
      ctx.fillStyle = sunGlow;
      ctx.fillRect(0, 0, this.w, hy + 2);

      // Soft sunlit distant treeline & hills (far ridge + closer ridge)
      ctx.fillStyle = '#7a9088';
      ctx.beginPath();
      ctx.moveTo(0, hy + 2);
      for (let x = 0; x <= this.w; x += 24) {
        const ridge = Math.sin(x * 0.007 + 0.5) * 22 + Math.sin(x * 0.022 + 2.0) * 9 + Math.cos(x * 0.05) * 4;
        ctx.lineTo(x, hy - 14 - Math.max(0, ridge));
      }
      ctx.lineTo(this.w, hy + 2);
      ctx.closePath();
      ctx.fill();

      ctx.fillStyle = '#556b65';
      ctx.beginPath();
      ctx.moveTo(0, hy + 2);
      for (let x = 0; x <= this.w; x += 20) {
        const ridge = Math.sin(x * 0.011 + 1.8) * 14 + Math.cos(x * 0.031) * 6;
        ctx.lineTo(x, hy - 6 - Math.max(0, ridge));
      }
      ctx.lineTo(this.w, hy + 2);
      ctx.closePath();
      ctx.fill();

      // Sunlit grassy-slate roadside shoulders
      const gnd = ctx.createLinearGradient(0, hy, 0, this.h);
      gnd.addColorStop(0.0, '#8c9aa8');
      gnd.addColorStop(0.4, '#7d8b99');
      gnd.addColorStop(1.0, '#6e7c8a');
      ctx.fillStyle = gnd;
      ctx.fillRect(0, hy, this.w, this.h - hy);

      // Bright daytime gray asphalt roadbed polygon
      const pathPts = d.path || [];
      const leftPts = [], rightPts = [];
      for (let x = 3; x <= 115; x += 4) {
        const [cy, cz] = samplePolylineYZ(pathPts, x);
        const pL = proj(x, cy - 7.5, cz + hM);
        const pR = proj(x, cy + 7.5, cz + hM);
        if (pL && pR) {
          leftPts.push(pL);
          rightPts.push(pR);
        }
      }
      if (leftPts.length >= 2) {
        ctx.beginPath();
        ctx.moveTo(leftPts[0][0], leftPts[0][1]);
        for (let i = 1; i < leftPts.length; i++) ctx.lineTo(leftPts[i][0], leftPts[i][1]);
        for (let i = rightPts.length - 1; i >= 0; i--) ctx.lineTo(rightPts[i][0], rightPts[i][1]);
        ctx.closePath();
        const rd = ctx.createLinearGradient(0, hy, 0, this.h);
        rd.addColorStop(0.0, '#6a7280');
        rd.addColorStop(1.0, '#525a67');
        ctx.fillStyle = rd;
        ctx.fill();

        // Crisp subtle white edge shoulders
        ctx.save();
        ctx.strokeStyle = 'rgba(255, 255, 255, 0.45)';
        ctx.lineWidth = 2.0;
        for (const side of [leftPts, rightPts]) {
          ctx.beginPath();
          ctx.moveTo(side[0][0], side[0][1]);
          for (let i = 1; i < side.length; i++) ctx.lineTo(side[i][0], side[i][1]);
          ctx.stroke();
        }
        ctx.restore();
      }

      // Realistic daytime traffic silhouettes sorted back-to-front (silver/light-gray body, dark glass, contact shadow, crisp taillights)
      const tracks = [...(d.leads || []), ...(d.tracks || [])].sort((a, b) => Number(b.x || 0) - Number(a.x || 0));
      for (let ti = 0; ti < tracks.length; ti++) {
        const car = tracks[ti];
        const cx = Number(car.x || 0);
        if (cx < 6) continue;
        const [cy, cz] = samplePolylineYZ(pathPts, cx);
        const offY = Number(car.y || 0);
        const pL = proj(cx, offY - 0.72, cz + hM - 0.85);
        const pR = proj(cx, offY + 0.72, cz + hM - 0.85);
        const pBot = proj(cx, offY, cz + hM);
        if (!pL || !pR || !pBot) continue;
        const bw = Math.max(12, Math.abs(pR[0] - pL[0]) * 1.15);
        const bh = bw * 0.62;
        const x0 = pBot[0] - bw / 2;
        const y0 = pBot[1] - bh;

        // Soft contact shadow on daytime asphalt
        ctx.fillStyle = 'rgba(15, 23, 42, 0.28)';
        ctx.beginPath();
        ctx.ellipse(pBot[0], pBot[1] + 2, bw * 0.56, Math.max(3, bh * 0.14), 0, 0, Math.PI * 2);
        ctx.fill();

        // Dark tires peeking below bumper
        ctx.fillStyle = '#334155';
        const tw = Math.max(3, bw * 0.18);
        const thTire = Math.max(2, bh * 0.14);
        roundRectPath(ctx, x0 + bw * 0.06, pBot[1] - thTire * 0.7, tw, thTire, 2);
        ctx.fill();
        roundRectPath(ctx, x0 + bw * 0.76, pBot[1] - thTire * 0.7, tw, thTire, 2);
        ctx.fill();

        // Lower dark bumper trim
        ctx.fillStyle = '#334155';
        roundRectPath(ctx, x0, y0 + bh * 0.72, bw, bh * 0.22, Math.max(2, bw * 0.06));
        ctx.fill();

        // Sleek silver/light-gray body
        ctx.fillStyle = (ti % 2 === 0) ? '#cbd5e1' : '#94a3b8';
        roundRectPath(ctx, x0, y0, bw, bh * 0.86, Math.max(3, bw * 0.14));
        ctx.fill();

        // Subtle roof highlight
        ctx.fillStyle = 'rgba(255, 255, 255, 0.35)';
        roundRectPath(ctx, x0 + bw * 0.14, y0 + bh * 0.04, bw * 0.72, bh * 0.08, Math.max(2, bw * 0.05));
        ctx.fill();

        // Dark tinted rear windshield
        ctx.fillStyle = '#1e293b';
        roundRectPath(ctx, x0 + bw * 0.14, y0 + bh * 0.14, bw * 0.72, bh * 0.28, Math.max(2, bw * 0.06));
        ctx.fill();

        // Crisp ruby red taillights (no heavy night neon puddle)
        ctx.fillStyle = '#dc2626';
        const ly = y0 + bh * 0.50;
        ctx.fillRect(x0 + bw * 0.08, ly, bw * 0.24, Math.max(2, bh * 0.11));
        ctx.fillRect(x0 + bw * 0.68, ly, bw * 0.24, Math.max(2, bh * 0.11));
      }
      return;
    }

    // Dusk twilight sky gradient (inspired by FSD v15 dusk highway look)
    const sky = ctx.createLinearGradient(0, 0, 0, hy);
    sky.addColorStop(0.0, '#070b18');
    sky.addColorStop(0.55, '#132040');
    sky.addColorStop(0.88, '#28406e');
    sky.addColorStop(1.0, '#44597c');
    ctx.fillStyle = sky;
    ctx.fillRect(0, 0, this.w, hy + 2);

    // Silhouetted distant hills & tree line
    ctx.fillStyle = '#070a12';
    ctx.beginPath();
    ctx.moveTo(0, hy + 2);
    for (let x = 0; x <= this.w; x += 24) {
      const ridge = Math.sin(x * 0.008) * 18 + Math.sin(x * 0.025 + 1.2) * 8 + Math.cos(x * 0.06) * 4;
      ctx.lineTo(x, hy - 10 - Math.max(0, ridge));
    }
    ctx.lineTo(this.w, hy + 2);
    ctx.closePath();
    ctx.fill();

    // Dark reflective asphalt ground
    const gnd = ctx.createLinearGradient(0, hy, 0, this.h);
    gnd.addColorStop(0.0, '#10151f');
    gnd.addColorStop(0.35, '#181e28');
    gnd.addColorStop(1.0, '#0d1118');
    ctx.fillStyle = gnd;
    ctx.fillRect(0, hy, this.w, this.h - hy);

    // Roadbed polygon along curved path
    const pathPts = d.path || [];
    const leftPts = [], rightPts = [];
    for (let x = 3; x <= 115; x += 4) {
      const [cy, cz] = samplePolylineYZ(pathPts, x);
      const pL = proj(x, cy - 7.5, cz + hM);
      const pR = proj(x, cy + 7.5, cz + hM);
      if (pL && pR) {
        leftPts.push(pL);
        rightPts.push(pR);
      }
    }
    if (leftPts.length >= 2) {
      ctx.beginPath();
      ctx.moveTo(leftPts[0][0], leftPts[0][1]);
      for (let i = 1; i < leftPts.length; i++) ctx.lineTo(leftPts[i][0], leftPts[i][1]);
      for (let i = rightPts.length - 1; i >= 0; i--) ctx.lineTo(rightPts[i][0], rightPts[i][1]);
      ctx.closePath();
      const rd = ctx.createLinearGradient(0, hy, 0, this.h);
      rd.addColorStop(0.0, '#1c2230');
      rd.addColorStop(1.0, '#131822');
      ctx.fillStyle = rd;
      ctx.fill();
    }

    // Subtle distant glowing traffic taillights sorted back-to-front along curved highway for depth
    const tracks = [...(d.leads || []), ...(d.tracks || [])].sort((a, b) => Number(b.x || 0) - Number(a.x || 0));
    for (const car of tracks) {
      const cx = Number(car.x || 0);
      if (cx < 6) continue;
      const [cy, cz] = samplePolylineYZ(pathPts, cx);
      const offY = Number(car.y || 0);
      const pL = proj(cx, offY - 0.72, cz + hM - 0.85);
      const pR = proj(cx, offY + 0.72, cz + hM - 0.85);
      const pBot = proj(cx, offY, cz + hM);
      if (!pL || !pR || !pBot) continue;
      const bw = Math.max(12, Math.abs(pR[0] - pL[0]) * 1.15);
      const bh = bw * 0.62;
      // Soft dark car silhouette
      ctx.fillStyle = 'rgba(22, 28, 40, 0.92)';
      roundRectPath(ctx, pBot[0] - bw / 2, pBot[1] - bh, bw, bh, Math.max(3, bw * 0.14));
      ctx.fill();
      // Twin glowing ruby taillights + asphalt reflection
      ctx.save();
      ctx.shadowColor = '#ff2222';
      ctx.shadowBlur = Math.max(8, bw * 0.35);
      ctx.fillStyle = '#ff4444';
      const ly = pBot[1] - bh * 0.44;
      ctx.fillRect(pBot[0] - bw * 0.40, ly, bw * 0.24, Math.max(2, bh * 0.12));
      ctx.fillRect(pBot[0] + bw * 0.16, ly, bw * 0.24, Math.max(2, bh * 0.12));
      ctx.restore();
      // Red reflection on wet dusk asphalt
      const ref = ctx.createRadialGradient(pBot[0], pBot[1] + 4, 2, pBot[0], pBot[1] + 6, bw * 0.85);
      ref.addColorStop(0, 'rgba(239, 68, 68, 0.32)');
      ref.addColorStop(1, 'rgba(239, 68, 68, 0)');
      ctx.fillStyle = ref;
      ctx.beginPath();
      ctx.ellipse(pBot[0], pBot[1] + 6, bw * 0.85, bh * 0.35, 0, 0, Math.PI * 2);
      ctx.fill();
    }
  }

  _drawRibbon(ctx, proj, pts, halfW, zGround, maxX, fillStyle, edgeColor, glowColor) {
    const left = [], right = [];
    const step = 2.0;
    for (let x = 3.5; x <= maxX; x += step) {
      const [cy, cz] = samplePolylineYZ(pts, x);
      const wScale = lerp(1.0, 0.86, clamp(x / Math.max(10, maxX), 0, 1));
      const pL = proj(x, cy - halfW * wScale, cz + zGround);
      const pR = proj(x, cy + halfW * wScale, cz + zGround);
      if (pL && pR) {
        if (left.length > 0 && pL[1] > left[left.length - 1][1] + 6) break;
        left.push(pL);
        right.push(pR);
      }
    }
    if (left.length < 2) return;

    ctx.save();
    ctx.beginPath();
    ctx.moveTo(left[0][0], left[0][1]);
    for (let i = 1; i < left.length; i++) ctx.lineTo(left[i][0], left[i][1]);
    for (let i = right.length - 1; i >= 0; i--) ctx.lineTo(right[i][0], right[i][1]);
    ctx.closePath();
    ctx.fillStyle = fillStyle;
    ctx.fill();

    // Crisp luminous outer rails
    if (edgeColor) {
      ctx.shadowColor = glowColor || edgeColor;
      ctx.shadowBlur = 12;
      ctx.strokeStyle = edgeColor;
      ctx.lineWidth = 2.4;
      for (const side of [left, right]) {
        ctx.beginPath();
        ctx.moveTo(side[0][0], side[0][1]);
        for (let i = 1; i < side.length; i++) ctx.lineTo(side[i][0], side[i][1]);
        ctx.stroke();
      }
    }
    ctx.restore();
  }

  _drawVisionOverlays(ctx, cover) {
    if (!this.visionDets || !this.visionDets.length) return;
    for (const det of this.visionDets) {
      const label = String(det.label || '');
      if (label === 'car') continue; // Radar already locks the primary car cleanly
      const b = det.box;
      if (!b) continue;
      const x0 = cover.offX + Number(b.xmin || 0) * cover.drawW;
      const y0 = cover.offY + Number(b.ymin || 0) * cover.drawH;
      const x1 = cover.offX + Number(b.xmax || 0) * cover.drawW;
      const y1 = cover.offY + Number(b.ymax || 0) * cover.drawH;
      const bw = Math.max(12, x1 - x0);
      const bh = Math.max(12, y1 - y0);

      let color = '#60a5fa';
      let tag = label.toUpperCase();
      if (label === 'traffic light') {
        const lc = det.color || 'unknown';
        if (lc === 'red') { color = '#ef4444'; tag = 'RED LIGHT'; }
        else if (lc === 'yellow') { color = '#fbbf24'; tag = 'YELLOW LIGHT'; }
        else if (lc === 'green') { color = '#22c55e'; tag = 'GREEN LIGHT'; }
        else { color = '#94a3b8'; tag = 'SIGNAL'; }
      } else if (label === 'person' || label === 'bicycle' || label === 'motorcycle') {
        color = '#fb923c';
        tag = label === 'person' ? 'PEDESTRIAN' : (label === 'bicycle' ? 'CYCLIST' : 'MOTORCYCLE');
      } else if (label === 'stop sign') {
        color = '#ef4444';
        tag = 'STOP SIGN';
      } else if (label === 'truck' || label === 'bus') {
        color = '#38bdf8';
        tag = label.toUpperCase();
      } else if (label === 'speed sign' && det.mph) {
        color = '#f8fafc';
        tag = `SIGN ${det.mph}`;
      }

      const arm = Math.max(5, Math.min(14, bw * 0.22));
      ctx.save();
      ctx.strokeStyle = color;
      ctx.shadowColor = color;
      ctx.shadowBlur = 8;
      ctx.lineWidth = 2.0;
      const corners = [
        [[x0, y0 + arm], [x0, y0], [x0 + arm, y0]],
        [[x0 + bw - arm, y0], [x0 + bw, y0], [x0 + bw, y0 + arm]],
        [[x0, y0 + bh - arm], [x0, y0 + bh], [x0 + arm, y0 + bh]],
        [[x0 + bw - arm, y0 + bh], [x0 + bw, y0 + bh], [x0 + bw, y0 + bh - arm]],
      ];
      for (const c of corners) {
        ctx.beginPath();
        ctx.moveTo(c[0][0], c[0][1]);
        ctx.lineTo(c[1][0], c[1][1]);
        ctx.lineTo(c[2][0], c[2][1]);
        ctx.stroke();
      }
      ctx.shadowBlur = 0;
      ctx.font = '800 10px -apple-system, BlinkMacSystemFont, system-ui, sans-serif';
      const tw = ctx.measureText(tag).width + 12;
      const th = 18;
      const px = x0 + (bw - tw) * 0.5;
      const py = Math.max(56, y0 - th - 4);
      ctx.fillStyle = 'rgba(15, 23, 42, 0.82)';
      ctx.strokeStyle = color;
      ctx.lineWidth = 1.1;
      roundRectPath(ctx, px, py, tw, th, 999);
      ctx.fill();
      ctx.stroke();
      ctx.fillStyle = '#f8fafc';
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText(tag, px + tw * 0.5, py + th * 0.5 + 0.5);
      ctx.restore();
    }
  }

  _render(dt, nowMs) {
    if (this.demoMode) {
      this.demoClock += dt;
      this.sceneData = makeDemoArScene(this.demoClock, this.demoBlinker, this.demoAlert);
    }
    const d = this.sceneData || {};
    const ctx = this.ctx;
    const hM = Number((d.calib && d.calib.height_m) || 1.22);
    const cover = this._makeProjector(d.calib);
    const proj = cover.project;

    const rawV = Number(d.v_ego_mph);
    const vMs = (Number.isFinite(rawV) ? Math.max(0, rawV) : 0) * 0.44704;
    if (!Number.isFinite(this.scrollDist)) this.scrollDist = 0;
    this.scrollDist += vMs * dt;

    const hasLiveVideo = this.videoEl && this.videoEl.readyState >= 2 && this.videoEl.videoWidth > 0;
    const isLightDemo = this.themeName === 'light' && !hasLiveVideo && this.demoMode;
    ctx.clearRect(0, 0, this.w, this.h);
    if (!hasLiveVideo && this.demoMode) {
      this._drawDemoBackdrop(ctx, proj, d, hM);
    }

    const isParked = String(d.gear || 'P').toUpperCase() === 'P';
    const pathPts = (d.path && d.path.length >= 2) ? d.path : [[0, 0, 0], [30, 0, 0], [80, 0, 0]];
    const engaged = !!d.engaged;
    const goPulse = Boolean(d.green_light_alert || d.lead_depart_alert);
    const leads = Array.isArray(d.leads) ? d.leads : [];
    const primaryLead = leads.find(l => l.primary) || leads[0] || null;
    const pathEndX = pathPts.length ? Number(pathPts[pathPts.length - 1][0] || 78) : 78;
    const rawMaxPathX = primaryLead ? clamp(Number(primaryLead.x) - 2.6, 8.0, 92.0) : 78.0;
    const maxPathX = Math.min(rawMaxPathX, clamp(pathEndX, 10.0, 92.0));

    // 1. Live lane lines (ego lanes glow electric cyan-blue when engaged, emerald pulse on go alert!)
    const lanes = Array.isArray(d.lane_lines) ? d.lane_lines : [];
    for (let i = 0; i < lanes.length; i++) {
      const ln = lanes[i];
      const pts = ln && ln.pts;
      if (!pts || pts.length < 2) continue;
      const prob = Number(ln.prob ?? 0.5);
      const isEgo = (i === 1 || i === 2);
      ctx.save();
      if (isEgo && goPulse) {
        const gp = 0.72 + Math.sin(nowMs * 0.012) * 0.25;
        ctx.strokeStyle = `rgba(34, 197, 94, ${gp})`;
        ctx.shadowColor = '#22c55e';
        ctx.shadowBlur = 14;
        ctx.lineWidth = 3.6;
      } else if (isEgo && engaged) {
        ctx.strokeStyle = isLightDemo
          ? `rgba(37, 99, 235, ${clamp(prob, 0.35, 1.0) * 0.95})`
          : `rgba(56, 189, 248, ${clamp(prob, 0.25, 1.0) * 0.92})`;
        ctx.shadowColor = isLightDemo ? '#2563eb' : '#38bdf8';
        ctx.shadowBlur = isLightDemo ? 8 : 10;
        ctx.lineWidth = isLightDemo ? 3.2 : 3.0;
      } else {
        ctx.strokeStyle = isLightDemo
          ? `rgba(255, 255, 255, ${clamp(prob, 0.30, 1.0) * 0.78})`
          : `rgba(226, 232, 240, ${clamp(prob, 0.18, 1.0) * 0.52})`;
        ctx.lineWidth = isLightDemo ? 2.1 : 1.8;
      }
      ctx.beginPath();
      let started = false;
      for (let x = 4; x <= 95; x += 3) {
        const [ly, lz] = samplePolylineYZ(pts, x);
        const p = proj(x, ly, lz);
        if (!p) continue;
        if (!started) { ctx.moveTo(p[0], p[1]); started = true; }
        else ctx.lineTo(p[0], p[1]);
      }
      ctx.stroke();
      ctx.restore();
    }

    // 2. Target-lane change carpet (cyan when clear, red if blind-spot occupied!)
    const blinkL = !!d.left_blinker;
    const blinkR = !!d.right_blinker;
    if (blinkL || blinkR) {
      const side = blinkL ? -1 : 1;
      const blocked = (blinkL && d.left_blindspot) || (blinkR && d.right_blindspot);
      const lcPts = pathPts.map(pt => [pt[0], Number(pt[1] || 0) + side * 3.65, Number(pt[2] || 0)]);
      const col = blocked ? 'rgba(239,68,68,0.34)' : 'rgba(56,189,248,0.30)';
      const edge = blocked ? 'rgba(248,113,113,0.92)' : 'rgba(125,211,252,0.92)';
      this._drawRibbon(ctx, proj, lcPts, 1.45, hM, 56, col, edge, edge);
    }

    // 3. Dynamic acceleration-colored FSD path ribbon (hidden while Parked)
    const aTarget = d.a_target != null ? Number(d.a_target) : 0;
    const rpm = Number(d.engine_rpm || 0);
    const assistReason = String(d.assist_reason || '');
    const isStopping = !isParked && Boolean(
      d.should_stop
      || assistReason === 'red_light_stop'
      || assistReason === 'red_light_coast'
      || assistReason === 'lead_vanished_stop'
      || assistReason === 'queue_slow'
    );
    const warn = !isParked && (isStopping || aTarget < -0.6 || (primaryLead && Number(primaryLead.a || 0) < -1.8));
    const evAccel = !isParked && !warn && aTarget > 0.35 && rpm < 400;
    const pBot = proj(4, 0, hM);
    const pTop = proj(maxPathX, samplePolylineYZ(pathPts, maxPathX)[0], hM);
    const grad = ctx.createLinearGradient(0, pBot ? pBot[1] : this.h, 0, pTop ? pTop[1] : this.h * 0.45);
    if (isStopping) {
      grad.addColorStop(0.0, 'rgba(239, 68, 68, 0.78)');
      grad.addColorStop(0.6, 'rgba(248, 113, 113, 0.48)');
      grad.addColorStop(1.0, 'rgba(239, 68, 68, 0.10)');
    } else if (warn) {
      grad.addColorStop(0.0, 'rgba(245, 158, 11, 0.72)');
      grad.addColorStop(0.6, 'rgba(251, 191, 36, 0.46)');
      grad.addColorStop(1.0, 'rgba(245, 158, 11, 0.08)');
    } else if (evAccel) {
      grad.addColorStop(0.0, 'rgba(16, 185, 129, 0.76)');
      grad.addColorStop(0.55, 'rgba(52, 211, 153, 0.52)');
      grad.addColorStop(1.0, 'rgba(16, 185, 129, 0.10)');
    } else if (engaged) {
      if (isLightDemo) {
        grad.addColorStop(0.0, 'rgba(29, 78, 216, 0.72)');
        grad.addColorStop(0.55, 'rgba(59, 130, 246, 0.48)');
        grad.addColorStop(1.0, 'rgba(96, 165, 250, 0.14)');
      } else {
        grad.addColorStop(0.0, 'rgba(37, 99, 235, 0.78)');
        grad.addColorStop(0.55, 'rgba(56, 189, 248, 0.56)');
        grad.addColorStop(1.0, 'rgba(96, 165, 250, 0.12)');
      }
    } else {
      grad.addColorStop(0.0, 'rgba(148, 163, 184, 0.42)');
      grad.addColorStop(1.0, 'rgba(148, 163, 184, 0.05)');
    }
    const edgeCol = isStopping ? 'rgba(252, 165, 165, 0.95)' : (warn ? 'rgba(251, 191, 36, 0.95)' : (evAccel ? 'rgba(110, 231, 183, 0.95)' : (engaged ? (isLightDemo ? 'rgba(191, 219, 254, 0.98)' : 'rgba(125, 211, 252, 0.95)') : 'rgba(203, 213, 225, 0.55)')));
    const glowCol = isStopping ? '#ef4444' : (warn ? '#f59e0b' : (evAccel ? '#10b981' : (isLightDemo ? '#2563eb' : '#38bdf8')));
    if (!isParked) {
      this._drawRibbon(ctx, proj, pathPts, 0.96, hM, maxPathX, grad, edgeCol, glowCol);
    }

    // 3b. Perspective glowing red stop bar across ego lane
    if (isStopping) {
      const stopX = clamp(primaryLead ? Number(primaryLead.x) - 3.6 : 22.0, 10.0, 38.0);
      const [sy, sz] = samplePolylineYZ(pathPts, stopX);
      const sL = proj(stopX, sy - 1.75, sz + hM);
      const sR = proj(stopX, sy + 1.75, sz + hM);
      if (sL && sR) {
        const pulse = 0.65 + Math.sin(nowMs * 0.009) * 0.25;
        ctx.save();
        ctx.strokeStyle = `rgba(248, 113, 113, ${pulse})`;
        ctx.shadowColor = '#ef4444';
        ctx.shadowBlur = 16;
        ctx.lineWidth = 6.0;
        ctx.lineCap = 'round';
        ctx.beginPath();
        ctx.moveTo(sL[0], sL[1]);
        ctx.lineTo(sR[0], sR[1]);
        ctx.stroke();
        ctx.restore();
      }
    }

    // 4. Crisp luminous perspective chevrons scrolling along the blue path ribbon (hidden while Parked)
    const numChev = 5;
    const spacing = 5.6;
    const phase = (this.scrollDist * 0.6) % spacing;
    for (let i = 0; !isParked && i < numChev; i++) {
      const fx = 5.5 + i * spacing + phase;
      if (fx > maxPathX - 1.5) continue;
      const [cy, cz] = samplePolylineYZ(pathPts, fx);
      const [cyTip, czTip] = samplePolylineYZ(pathPts, fx + 1.55);
      const pTip = proj(fx + 1.55, cyTip, czTip + hM);
      const pWingL = proj(fx, cy - 0.68, cz + hM);
      const pWingR = proj(fx, cy + 0.68, cz + hM);
      if (!pTip || !pWingL || !pWingR) continue;
      const alpha = (1.0 - clamp((fx - 5.5) / Math.max(10, maxPathX - 4), 0, 0.72)) * (engaged ? 0.92 : 0.42);
      ctx.save();
      ctx.strokeStyle = isStopping ? `rgba(254, 202, 202, ${alpha})` : (warn ? `rgba(253, 224, 71, ${alpha})` : (evAccel ? `rgba(167, 243, 208, ${alpha})` : `rgba(186, 230, 253, ${alpha})`));
      ctx.shadowColor = glowCol;
      ctx.shadowBlur = 12;
      ctx.lineWidth = Math.max(1.8, 3.6 - i * 0.35);
      ctx.lineJoin = 'round';
      ctx.lineCap = 'round';
      ctx.beginPath();
      ctx.moveTo(pWingL[0], pWingL[1]);
      ctx.lineTo(pTip[0], pTip[1]);
      ctx.lineTo(pWingR[0], pWingR[1]);
      ctx.stroke();
      ctx.restore();
    }

    // 5. Primary radar lead lock bracket + floating distance / time-gap / speed pill (hidden while Parked)
    if (!isParked && primaryLead) {
      const lx = Number(primaryLead.x || 0);
      const ly = Number(primaryLead.y || 0);
      const [_, lz] = samplePolylineYZ(pathPts, lx);
      const pL = proj(lx, ly - 0.98, lz + hM);
      const pR = proj(lx, ly + 0.98, lz + hM);
      const pMid = proj(lx, ly, lz + hM);
      if (pL && pR && pMid) {
        const bw = Math.max(28, Math.abs(pR[0] - pL[0]) * 1.15);
        const bh = bw * 0.78;
        const x0 = pMid[0] - bw / 2;
        const y0 = pMid[1] - bh;
        const arm = Math.max(6, bw * 0.22);
        ctx.save();
        ctx.strokeStyle = warn ? '#fbbf24' : '#60a5fa';
        ctx.shadowColor = warn ? '#f59e0b' : '#3b82f6';
        ctx.shadowBlur = 10;
        ctx.lineWidth = 2.2;
        const corners = [
          [[x0, y0 + arm], [x0, y0], [x0 + arm, y0]],
          [[x0 + bw - arm, y0], [x0 + bw, y0], [x0 + bw, y0 + arm]],
          [[x0, y0 + bh - arm], [x0, y0 + bh], [x0 + arm, y0 + bh]],
          [[x0 + bw - arm, y0 + bh], [x0 + bw, y0 + bh], [x0 + bw, y0 + bh - arm]],
        ];
        for (const c of corners) {
          ctx.beginPath();
          ctx.moveTo(c[0][0], c[0][1]);
          ctx.lineTo(c[1][0], c[1][1]);
          ctx.lineTo(c[2][0], c[2][1]);
          ctx.stroke();
        }
        ctx.restore();

        // Crisp pill above lead car with time gap
        const vEgoMph = Number(d.v_ego_mph || 0);
        let tGap = primaryLead.t_gap != null ? Number(primaryLead.t_gap) : null;
        if (tGap == null && vEgoMph > 4.0) tGap = lx / (vEgoMph * 0.44704);
        const label = (tGap != null && tGap > 0 && tGap < 15)
          ? `${Math.round(lx)} m · ${tGap.toFixed(1)} s · ${Math.round(Number(primaryLead.v_mph || 0))} mph`
          : `${Math.round(lx)} m · ${Math.round(Number(primaryLead.v_mph || 0))} mph`;
        ctx.save();
        ctx.font = '700 11.5px -apple-system, BlinkMacSystemFont, system-ui, sans-serif';
        const tw = ctx.measureText(label).width;
        const pw = tw + 16;
        const ph = 22;
        const px = pMid[0] - pw / 2;
        const py = y0 - ph - 7;
        ctx.fillStyle = 'rgba(15, 23, 42, 0.78)';
        ctx.strokeStyle = warn ? 'rgba(245, 158, 11, 0.92)' : 'rgba(96, 165, 250, 0.78)';
        ctx.lineWidth = 1.2;
        roundRectPath(ctx, px, py, pw, ph, 999);
        ctx.fill();
        ctx.stroke();
        ctx.fillStyle = warn ? '#fef3c7' : '#f8fafc';
        ctx.textAlign = 'center';
        ctx.textBaseline = 'middle';
        ctx.fillText(label, pMid[0], py + ph / 2 + 0.5);
        ctx.restore();
      }
    }

    // 5b. On-phone VisionAI object overlays (trucks, buses, pedestrians, signals, stop signs)
    this._drawVisionOverlays(ctx, cover);

    // 6. Subtle bottom-corner blind-spot radar sweep glow
    if (d.left_blindspot) {
      const g = ctx.createRadialGradient(this.w * 0.02, this.h * 0.96, 12, this.w * 0.02, this.h * 0.96, this.w * 0.34);
      g.addColorStop(0, 'rgba(239, 68, 68, 0.42)');
      g.addColorStop(0.55, 'rgba(239, 68, 68, 0.14)');
      g.addColorStop(1, 'rgba(239, 68, 68, 0)');
      ctx.fillStyle = g;
      ctx.fillRect(0, this.h * 0.45, this.w * 0.45, this.h * 0.55);
    }
    if (d.right_blindspot) {
      const g = ctx.createRadialGradient(this.w * 0.98, this.h * 0.96, 12, this.w * 0.98, this.h * 0.96, this.w * 0.34);
      g.addColorStop(0, 'rgba(239, 68, 68, 0.42)');
      g.addColorStop(0.55, 'rgba(239, 68, 68, 0.14)');
      g.addColorStop(1, 'rgba(239, 68, 68, 0)');
      ctx.fillStyle = g;
      ctx.fillRect(this.w * 0.55, this.h * 0.45, this.w * 0.45, this.h * 0.55);
    }
  }
}
