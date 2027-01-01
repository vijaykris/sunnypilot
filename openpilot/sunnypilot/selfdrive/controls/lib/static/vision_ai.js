/**
 * Pacifica Companion — Opt-In On-Phone GPU AI Object Detection (Zero comma four load).
 *
 * Uses Transformers.js v3 (WebGPU with automatic WASM fallback) running Xenova/yolos-tiny (q8)
 * directly on the iPhone over incoming WebRTC camera frames at ~3 Hz (non-overlapping).
 * OFF by default so zero network or GPU resources are used until the user taps "AI".
 *
 * In Demo mode without a live WebRTC video stream, emits realistic synthetic detections
 * (semi truck in left lane, lead car ahead, traffic light colored red/green from telemetry)
 * so the full AI HUD can be previewed cleanly in the garage.
 */

const ROAD_CLASSES = new Set([
  'car', 'truck', 'bus', 'motorcycle', 'bicycle', 'person', 'traffic light', 'stop sign',
]);

const VALID_SPEED_LIMITS = [25, 30, 35, 40, 45, 50, 55, 60, 65, 70];

// Compact 5x7 normalized bitmap templates for US highway gothic digits 0-9
const DIGIT_TPL_5X7 = {
  0: ['01110', '10001', '10001', '10001', '10001', '10001', '01110'],
  1: ['00100', '01100', '00100', '00100', '00100', '00100', '01110'],
  2: ['01110', '10001', '00001', '00110', '01000', '10000', '11111'],
  3: ['11110', '00001', '00001', '01110', '00001', '00001', '11110'],
  4: ['00010', '00110', '01010', '10010', '11111', '00010', '00010'],
  5: ['11111', '10000', '10000', '11110', '00001', '00001', '11110'],
  6: ['01110', '10000', '10000', '11110', '10001', '10001', '01110'],
  7: ['11111', '00001', '00010', '00100', '01000', '01000', '01000'],
  8: ['01110', '10001', '10001', '01110', '10001', '10001', '01110'],
  9: ['01110', '10001', '10001', '01111', '00001', '00001', '01110'],
};

function _sampleDigitGrid(gray, sw, sh, x0, y0, w, h) {
  const out = new Uint8Array(35);
  for (let gy = 0; gy < 7; gy++) {
    const sy0 = y0 + Math.floor((gy * h) / 7);
    const sy1 = Math.max(sy0 + 1, y0 + Math.floor(((gy + 1) * h) / 7));
    for (let gx = 0; gx < 5; gx++) {
      const sx0 = x0 + Math.floor((gx * w) / 5);
      const sx1 = Math.max(sx0 + 1, x0 + Math.floor(((gx + 1) * w) / 5));
      let dark = 0, tot = 0;
      for (let y = sy0; y < sy1 && y < sh; y++) {
        for (let x = sx0; x < sx1 && x < sw; x++) {
          if (gray[y * sw + x] < 115) dark++;
          tot++;
        }
      }
      out[gy * 5 + gx] = dark * 2 >= tot ? 1 : 0;
    }
  }
  return out;
}

function matchDigitTemplates(grid) {
  let bestD = -1, bestScore = 0;
  for (let d = 0; d <= 9; d++) {
    const tpl = DIGIT_TPL_5X7[d];
    let hit = 0;
    for (let gy = 0; gy < 7; gy++) {
      for (let gx = 0; gx < 5; gx++) {
        const tv = tpl[gy][gx] === '1' ? 1 : 0;
        if (grid[gy * 5 + gx] === tv) hit++;
      }
    }
    const sc = hit / 35;
    if (sc > bestScore) { bestScore = sc; bestD = d; }
  }
  return { digit: bestD, score: bestScore };
}

/**
 * Pure-JS offscreen canvas scanner for US white/black rectangular speed-limit signs
 * on the right shoulder (x: 55%..98%, y: 12%..68%). Zero model download, zero comma load.
 */
export function detectSpeedLimitSign(ctx, cw, ch) {
  let data;
  try {
    data = ctx.getImageData(0, 0, cw, ch).data;
  } catch (e) {
    return null;
  }
  const gray = new Uint8Array(cw * ch);
  for (let i = 0; i < cw * ch; i++) {
    gray[i] = Math.round(data[i * 4] * 0.299 + data[i * 4 + 1] * 0.587 + data[i * 4 + 2] * 0.114);
  }
  const xMin = Math.floor(cw * 0.55), xMax = Math.floor(cw * 0.98);
  const yMin = Math.floor(ch * 0.12), yMax = Math.floor(ch * 0.68);
  const winW = 24, winH = 30;
  let bestCand = null;

  for (let y = yMin; y <= yMax - winH; y += 6) {
    for (let x = xMin; x <= xMax - winW; x += 6) {
      let bright = 0, dark = 0;
      const tot = winW * winH;
      for (let dy = 0; dy < winH; dy++) {
        const row = (y + dy) * cw;
        for (let dx = 0; dx < winW; dx++) {
          const idx = row + x + dx;
          const r = data[idx * 4], g = data[idx * 4 + 1], b = data[idx * 4 + 2];
          const maxC = Math.max(r, g, b), minC = Math.min(r, g, b);
          if (gray[idx] > 180 && (maxC - minC) < 42) bright++;
          else if (gray[idx] < 95 && dy >= 12 && dy <= 26) dark++;
        }
      }
      if (bright / tot < 0.42 || dark < 18) continue;

      const d1 = matchDigitTemplates(_sampleDigitGrid(gray, cw, ch, x + 3, y + 13, 8, 13));
      const d2 = matchDigitTemplates(_sampleDigitGrid(gray, cw, ch, x + 13, y + 13, 8, 13));
      const mph = d1.digit * 10 + d2.digit;
      const score = (d1.score + d2.score) * 0.5;
      if (VALID_SPEED_LIMITS.includes(mph) && score >= 0.72) {
        if (!bestCand || score > bestCand.score) {
          bestCand = {
            label: 'speed sign',
            mph,
            score: Math.round(score * 100) / 100,
            box: {
              xmin: x / cw,
              ymin: y / ch,
              xmax: (x + winW) / cw,
              ymax: (y + winH) / ch,
            },
          };
        }
      }
    }
  }
  return bestCand;
}

const CAP_W = 320;
const CAP_H = 180;
const MIN_SCORE = 0.42;
const INTERVAL_MS = 350;

function clamp(v, lo, hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

/**
 * Pure-JS HSV pixel classifier for cropped traffic-light bounding boxes.
 * Returns 'red' | 'yellow' | 'green' | 'unknown'.
 */
export function classifyTrafficLightColor(ctx, box, cw, ch) {
  const x0 = Math.max(0, Math.floor(box.xmin * cw));
  const y0 = Math.max(0, Math.floor(box.ymin * ch));
  const x1 = Math.min(cw, Math.ceil(box.xmax * cw));
  const y1 = Math.min(ch, Math.ceil(box.ymax * ch));
  const w = x1 - x0;
  const h = y1 - y0;
  if (w < 4 || h < 6) return 'unknown';

  let img;
  try {
    img = ctx.getImageData(x0, y0, w, h).data;
  } catch (e) {
    return 'unknown';
  }

  let redScore = 0;
  let yellowScore = 0;
  let greenScore = 0;

  for (let i = 0; i < img.length; i += 4) {
    const r = img[i] / 255;
    const g = img[i + 1] / 255;
    const b = img[i + 2] / 255;
    const maxC = Math.max(r, g, b);
    const minC = Math.min(r, g, b);
    const delta = maxC - minC;
    if (maxC < 0.42 || delta < 0.22) continue;
    const sat = delta / maxC;
    if (sat < 0.35) continue;

    let hue = 0;
    if (maxC === r) hue = ((g - b) / delta) % 6;
    else if (maxC === g) hue = (b - r) / delta + 2;
    else hue = (r - g) / delta + 4;
    hue *= 60;
    if (hue < 0) hue += 360;

    const weight = maxC * sat;
    if (hue < 25 || hue >= 335) redScore += weight;
    else if (hue >= 25 && hue < 72) yellowScore += weight;
    else if (hue >= 85 && hue < 175) greenScore += weight;
  }

  const best = Math.max(redScore, yellowScore, greenScore);
  if (best < 1.2) return 'unknown';
  if (best === redScore) return 'red';
  if (best === greenScore) return 'green';
  return 'yellow';
}

function makeDemoDetections(sceneData, demoSignMph = 0) {
  const d = sceneData || {};
  const isStop = Boolean(
    d.should_stop
    || d.assist_reason === 'red_light_stop'
    || d.assist_reason === 'red_light_coast'
    || d.assist_reason === 'lead_vanished_stop'
    || d.assist_reason === 'queue_slow'
  );
  const lightColor = isStop ? 'red' : 'green';
  const out = [
    {
      label: 'truck',
      score: 0.91,
      box: { xmin: 0.14, ymin: 0.42, xmax: 0.31, ymax: 0.68 },
    },
    {
      label: 'car',
      score: 0.88,
      box: { xmin: 0.49, ymin: 0.49, xmax: 0.62, ymax: 0.63 },
    },
    {
      label: 'traffic light',
      score: 0.84,
      color: lightColor,
      box: { xmin: 0.48, ymin: 0.26, xmax: 0.515, ymax: 0.36 },
    },
  ];
  if (demoSignMph > 0) {
    out.push({
      label: 'speed sign',
      mph: demoSignMph,
      score: 0.91,
      box: { xmin: 0.74, ymin: 0.34, xmax: 0.81, ymax: 0.48 },
    });
  }
  return out;
}

export class VisionAI {
  constructor(opts = {}) {
    this.videoEl = opts.videoEl || null;
    this.getVideoEl = typeof opts.getVideoEl === 'function' ? opts.getVideoEl : () => this.videoEl;
    this.onDetections = opts.onDetections || (() => {});
    this.onStatus = opts.onStatus || (() => {});
    this.demoSignMph = Number(opts.demoSignMph || 0);
    this.enabled = false;
    this.demoMode = false;
    this.sceneData = null;
    this.status = 'idle';
    this._detector = null;
    this._nextRetryAt = 0;
    this._failCount = 0;
    this._loading = false;
    this._busy = false;
    this._timer = null;
    this._lastSignMph = 0;
    this._signStreak = 0;
    this._canvas = document.createElement('canvas');
    this._canvas.width = CAP_W;
    this._canvas.height = CAP_H;
    this._ctx = this._canvas.getContext('2d', { willReadFrequently: true });
    this._latest = [];
    if (typeof window !== 'undefined' && window.addEventListener) {
      window.addEventListener('online', () => {
        this._nextRetryAt = 0;
        this._failCount = 0;
      });
    }
  }

  _setStatus(s) {
    this.status = s;
    this.onStatus(s);
  }

  setDemoMode(val) {
    this.demoMode = !!val;
    if (this.enabled) this._tick();
  }

  setSceneData(d) {
    this.sceneData = d || null;
  }

  getDetections() {
    return this._latest;
  }

  async setEnabled(val) {
    const want = !!val;
    if (want === this.enabled) return;
    this.enabled = want;
    if (!want) {
      this.pause();
      this._latest = [];
      this.onDetections([]);
      this._setStatus('idle');
      return;
    }
    if (this._detector && this._readyStatus) {
      this._setStatus(this._readyStatus);
    } else {
      this._nextRetryAt = 0;
      this._failCount = 0;
    }
    this._startLoop();
  }

  pause() {
    if (this._timer) {
      clearInterval(this._timer);
      this._timer = null;
    }
  }

  resume() {
    if (this.enabled && !this._timer) {
      this._startLoop();
    }
  }

  _startLoop() {
    this.pause();
    this._tick();
    this._timer = setInterval(() => this._tick(), INTERVAL_MS);
  }

  async _ensureDetector() {
    if (this._detector || this._loading) return;
    this._loading = true;
    this._setStatus('loading');
    try {
      const mod = await import('https://cdn.jsdelivr.net/npm/@huggingface/transformers@3.4.0');
      if (!this.enabled) return;
      const pipelineFn = mod.pipeline;
      if (mod.env) {
        mod.env.allowLocalModels = false;
      }
      try {
        this._detector = await pipelineFn('object-detection', 'Xenova/yolos-tiny', {
          device: 'webgpu',
          dtype: 'q8',
        });
        this._readyStatus = 'ready (WebGPU)';
        if (!this.enabled) return;
        this._setStatus(this._readyStatus);
      } catch (gpuErr) {
        if (!this.enabled) return;
        this._detector = await pipelineFn('object-detection', 'Xenova/yolos-tiny', {
          device: 'wasm',
          dtype: 'q8',
        });
        this._readyStatus = 'ready (WASM)';
        if (!this.enabled) return;
        this._setStatus(this._readyStatus);
      }
    } catch (err) {
      console.warn('VisionAI load error (keeping local sign OCR active):', err);
      this._failCount = Math.min(6, (this._failCount || 0) + 1);
      const backoffMs = Math.min(300000, 15000 * (2 ** (this._failCount - 1)));
      this._nextRetryAt = Date.now() + backoffMs;
      if (this.enabled) this._setStatus('signs-only');
    } finally {
      this._loading = false;
    }
  }

  async _tick() {
    if (!this.enabled || this._busy) return;
    const vid = this.getVideoEl();
    const hasVideo = vid && vid.readyState >= 2 && vid.videoWidth > 0;

    if (!hasVideo && this.demoMode) {
      if (this.status !== 'demo') this._setStatus('demo');
      this._latest = makeDemoDetections(this.sceneData, this.demoSignMph);
      this.onDetections(this._latest);
      return;
    }

    if (!hasVideo) {
      if (this._latest.length) {
        this._latest = [];
        this.onDetections([]);
      }
      return;
    }

    if (!this._detector && !this._loading && Date.now() >= this._nextRetryAt) {
      this._ensureDetector();
    }

    this._busy = true;
    try {
      this._ctx.drawImage(vid, 0, 0, CAP_W, CAP_H);
      const dets = [];
      if (this._detector) {
        const raw = await this._detector(this._canvas, {
          threshold: MIN_SCORE,
          percentage: true,
        });
        if (!this.enabled) return;
        for (const item of raw || []) {
          const label = String(item.label || '').toLowerCase();
          if (!ROAD_CLASSES.has(label)) continue;
          const score = Number(item.score || 0);
          if (score < MIN_SCORE) continue;
          const b = item.box || {};
          const box = {
            xmin: clamp(Number(b.xmin || 0), 0, 1),
            ymin: clamp(Number(b.ymin || 0), 0, 1),
            xmax: clamp(Number(b.xmax || 0), 0, 1),
            ymax: clamp(Number(b.ymax || 0), 0, 1),
          };
          const out = { label, score, box };
          if (label === 'traffic light') {
            out.color = classifyTrafficLightColor(this._ctx, box, CAP_W, CAP_H);
          }
          dets.push(out);
        }
      }
      // Always run pure-JS US speed-limit sign OCR on right shoulder (2-frame confirm), even offline
      const cand = detectSpeedLimitSign(this._ctx, CAP_W, CAP_H);
      if (cand) {
        if (cand.mph === this._lastSignMph) this._signStreak++;
        else { this._lastSignMph = cand.mph; this._signStreak = 1; }
        if (this._signStreak >= 2) dets.push(cand);
      } else {
        this._signStreak = 0;
        this._lastSignMph = 0;
      }
      if (!this.enabled) return;
      this._latest = dets;
      this.onDetections(dets);
    } catch (e) {
      console.warn('VisionAI inference error:', e);
    } finally {
      this._busy = false;
    }
  }
}
