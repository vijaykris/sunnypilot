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

function makeDemoDetections(sceneData) {
  const d = sceneData || {};
  const isStop = Boolean(
    d.should_stop || d.assist_reason === 'red_light_stop' || d.assist_reason === 'queue_slow'
  );
  const lightColor = isStop ? 'red' : 'green';
  return [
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
}

export class VisionAI {
  constructor(opts = {}) {
    this.videoEl = opts.videoEl || null;
    this.onDetections = opts.onDetections || (() => {});
    this.onStatus = opts.onStatus || (() => {});
    this.enabled = false;
    this.demoMode = false;
    this.sceneData = null;
    this.status = 'idle';
    this._detector = null;
    this._loading = false;
    this._busy = false;
    this._timer = null;
    this._canvas = document.createElement('canvas');
    this._canvas.width = CAP_W;
    this._canvas.height = CAP_H;
    this._ctx = this._canvas.getContext('2d', { willReadFrequently: true });
    this._latest = [];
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
      const pipelineFn = mod.pipeline;
      if (mod.env) {
        mod.env.allowLocalModels = false;
      }
      try {
        this._detector = await pipelineFn('object-detection', 'Xenova/yolos-tiny', {
          device: 'webgpu',
          dtype: 'q8',
        });
        this._setStatus('ready (WebGPU)');
      } catch (gpuErr) {
        this._detector = await pipelineFn('object-detection', 'Xenova/yolos-tiny', {
          device: 'wasm',
          dtype: 'q8',
        });
        this._setStatus('ready (WASM)');
      }
    } catch (err) {
      console.warn('VisionAI load error:', err);
      this._setStatus('error');
      this.enabled = false;
      this.pause();
    } finally {
      this._loading = false;
    }
  }

  async _tick() {
    if (!this.enabled || this._busy) return;
    const hasVideo = this.videoEl && this.videoEl.readyState >= 2 && this.videoEl.videoWidth > 0;

    if (!hasVideo && this.demoMode) {
      if (this.status !== 'demo') this._setStatus('demo');
      this._latest = makeDemoDetections(this.sceneData);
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

    if (!this._detector) {
      await this._ensureDetector();
      return;
    }

    this._busy = true;
    try {
      this._ctx.drawImage(this.videoEl, 0, 0, CAP_W, CAP_H);
      const raw = await this._detector(this._canvas, {
        threshold: MIN_SCORE,
        percentage: true,
      });
      const dets = [];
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
      this._latest = dets;
      this.onDetections(dets);
    } catch (e) {
      console.warn('VisionAI inference error:', e);
    } finally {
      this._busy = false;
    }
  }
}
