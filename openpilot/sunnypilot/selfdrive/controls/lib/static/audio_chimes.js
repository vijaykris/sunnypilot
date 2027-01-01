/**
 * Pacifica Companion — Lightweight Web Audio API Chime Synthesizer (zero dependencies).
 *
 * Plays subtle, crisp automotive tones for key driving events when enabled:
 *   - blindspot: double-tone alert (880 -> 660 Hz, 3s cooldown)
 *   - go: rising chime on Green Light / Lead Depart (587 -> 880 Hz, 5s cooldown)
 *   - v6: soft low double-pulse when V6 engine starts (330 -> 262 Hz, 15s cooldown)
 *   - stop: gentle attention chime for stopping / queue slow (523 -> 440 Hz, 8s cooldown)
 */

const COOLDOWNS_MS = {
  blindspot: 3000,
  go: 5000,
  v6: 15000,
  stop: 8000,
};

export class AudioChimes {
  constructor(enabled = false) {
    this.enabled = !!enabled;
    this.ctx = null;
    this._lastPlayed = { blindspot: 0, go: 0, v6: 0, stop: 0 };
    this._prev = {
      bsBlink: false,
      go: false,
      v6: false,
      stop: false,
    };
  }

  unlock() {
    const AudioCtx = window.AudioContext || window.webkitAudioContext;
    if (!AudioCtx) return false;
    if (!this.ctx) {
      this.ctx = new AudioCtx();
    }
    if (this.ctx.state === 'suspended') {
      this.ctx.resume().catch(() => {});
    }
    return true;
  }

  setEnabled(val) {
    this.enabled = !!val;
    if (this.enabled) {
      this.unlock();
    }
  }

  _canPlay(key, nowMs) {
    if (!this.enabled || !this.ctx || this.ctx.state !== 'running') return false;
    return (nowMs - (this._lastPlayed[key] || 0)) >= (COOLDOWNS_MS[key] || 3000);
  }

  _tone(freq, startOffset, dur, gainPeak = 0.08, type = 'sine') {
    if (!this.ctx) return;
    const t0 = this.ctx.currentTime + startOffset;
    const osc = this.ctx.createOscillator();
    const gain = this.ctx.createGain();
    osc.type = type;
    osc.frequency.setValueAtTime(freq, t0);
    gain.gain.setValueAtTime(0.0001, t0);
    gain.gain.exponentialRampToValueAtTime(gainPeak, t0 + 0.015);
    gain.gain.exponentialRampToValueAtTime(0.0001, t0 + dur);
    osc.connect(gain);
    gain.connect(this.ctx.destination);
    osc.start(t0);
    osc.stop(t0 + dur + 0.02);
  }

  play(kind) {
    const nowMs = performance.now();
    if (!this._canPlay(kind, nowMs)) return false;
    this._lastPlayed[kind] = nowMs;

    if (kind === 'blindspot') {
      this._tone(880, 0.0, 0.11, 0.09, 'triangle');
      this._tone(660, 0.14, 0.14, 0.09, 'triangle');
    } else if (kind === 'go') {
      this._tone(587.33, 0.0, 0.12, 0.07, 'sine');
      this._tone(880.0, 0.11, 0.22, 0.08, 'sine');
    } else if (kind === 'v6') {
      this._tone(330, 0.0, 0.10, 0.06, 'sine');
      this._tone(261.63, 0.15, 0.14, 0.06, 'sine');
    } else if (kind === 'stop') {
      this._tone(523.25, 0.0, 0.12, 0.06, 'sine');
      this._tone(440.0, 0.14, 0.16, 0.06, 'sine');
    }
    return true;
  }

  processTelemetry(d) {
    if (!d) return;
    const isParked = String(d.gear || 'P').toUpperCase() === 'P' || (!d.engaged && Number(d.v_ego_mph || 0) < 1.0);
    const bsBlink = Boolean((d.left_blinker && d.left_blindspot) || (d.right_blinker && d.right_blindspot));
    const go = Boolean(d.green_light_alert || d.lead_depart_alert);
    const v6 = Number(d.engine_rpm || 0) >= 400;
    const reason = String(d.assist_reason || '');
    const isStopReason = (
      reason === 'red_light_stop'
      || reason === 'red_light_coast'
      || reason === 'lead_vanished_stop'
      || reason === 'queue_slow'
    );
    const stop = !isParked && Boolean(d.should_stop || isStopReason);

    if (bsBlink && !this._prev.bsBlink) this.play('blindspot');
    if (go && !this._prev.go) this.play('go');
    if (v6 && !this._prev.v6) this.play('v6');
    if (stop && !this._prev.stop) this.play('stop');

    this._prev.bsBlink = bsBlink;
    this._prev.go = go;
    this._prev.v6 = v6;
    this._prev.stop = stop;
  }
}
