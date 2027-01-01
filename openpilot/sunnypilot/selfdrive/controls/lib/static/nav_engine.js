/**
 * Pacifica Companion — Phone-Side Turn-by-Turn Navigation Engine (zero dependencies).
 *
 * Uses open Nominatim geocoding + OSRM driving directions directly from the iPhone
 * (zero comma four internet or CPU load) to display Tesla-style next-turn arrows,
 * remaining distance/ETA, and estimated arrival EV % based on the Pacifica Hybrid's
 * ~32 mi full EV range.
 */

const EV_FULL_RANGE_MI = 32.0;

function haversineM(lat1, lon1, lat2, lon2) {
  const R = 6371000.0;
  const toRad = Math.PI / 180.0;
  const p1 = lat1 * toRad, p2 = lat2 * toRad;
  const dp = (lat2 - lat1) * toRad;
  const dl = (lon2 - lon1) * toRad;
  const a = Math.sin(dp * 0.5) ** 2 + Math.cos(p1) * Math.cos(p2) * Math.sin(dl * 0.5) ** 2;
  return 2.0 * R * Math.asin(Math.min(1.0, Math.sqrt(a)));
}

function maneuverArrow(type, modifier) {
  const t = String(type || '').toLowerCase();
  const m = String(modifier || '').toLowerCase();
  if (t === 'arrive') return '⚑';
  if (t === 'roundabout' || t === 'rotary') return '↻';
  if (m.includes('uturn')) return '↷';
  if (m.includes('slight right')) return '↗';
  if (m.includes('slight left')) return '↖';
  if (m.includes('right')) return '↱';
  if (m.includes('left')) return '↰';
  return '↑';
}

function fmtDist(meters) {
  const mi = meters / 1609.344;
  if (mi >= 0.2) return `${mi.toFixed(1)} mi`;
  const ft = Math.max(50, Math.round((meters * 3.28084) / 50) * 50);
  return `${ft} ft`;
}

function fmtEta(remSec) {
  const dt = new Date(Date.now() + Math.max(0, remSec) * 1000);
  let hr = dt.getHours();
  const min = String(dt.getMinutes()).padStart(2, '0');
  const ampm = hr >= 12 ? 'pm' : 'am';
  hr = hr % 12 || 12;
  return `${hr}:${min} ${ampm}`;
}

export class NavEngine {
  constructor() {
    this.route = null;
    this.dest = null;
    this.stepIdx = 0;
    this._minDistToStepM = Infinity;
  }

  clear() {
    this.route = null;
    this.dest = null;
    this.stepIdx = 0;
    this._minDistToStepM = Infinity;
  }

  _timeoutSignal(ms) {
    return (typeof AbortSignal !== 'undefined' && typeof AbortSignal.timeout === 'function')
      ? AbortSignal.timeout(ms)
      : undefined;
  }

  async geocode(query) {
    const q = String(query || '').trim();
    if (!q) throw new Error('Enter a destination');
    const url = `https://nominatim.openstreetmap.org/search?format=json&limit=1&q=${encodeURIComponent(q)}`;
    const r = await fetch(url, { headers: { Accept: 'application/json' }, signal: this._timeoutSignal(8000) });
    if (!r.ok) throw new Error('Geocode lookup failed');
    const rows = await r.json();
    if (!Array.isArray(rows) || !rows.length) throw new Error('Place not found');
    const top = rows[0];
    return {
      lat: Number(top.lat),
      lon: Number(top.lon),
      name: String(top.display_name || q).split(',')[0].trim(),
    };
  }

  async fetchRoute(fromLat, fromLon, toLat, toLon, destName = '') {
    const url = `https://router.project-osrm.org/route/v1/driving/${fromLon},${fromLat};${toLon},${toLat}?overview=false&steps=true`;
    const r = await fetch(url, { signal: this._timeoutSignal(10000) });
    if (!r.ok) throw new Error('Routing unavailable');
    const data = await r.json();
    const rt = data && Array.isArray(data.routes) ? data.routes[0] : null;
    if (!rt || !Array.isArray(rt.legs) || !rt.legs.length) {
      throw new Error('No driving route found');
    }
    const steps = [];
    for (const leg of rt.legs) {
      for (const s of leg.steps || []) {
        const loc = s.maneuver && Array.isArray(s.maneuver.location) ? s.maneuver.location : null;
        if (!loc) continue;
        steps.push({
          lat: Number(loc[1]),
          lon: Number(loc[0]),
          distance_m: Number(s.distance || 0),
          duration_s: Number(s.duration || 0),
          street: String(s.name || s.ref || '').trim(),
          type: s.maneuver.type || 'continue',
          modifier: s.maneuver.modifier || '',
        });
      }
    }
    this.route = {
      steps,
      total_m: Number(rt.distance || 0),
      total_s: Number(rt.duration || 0),
    };
    this.dest = { lat: toLat, lon: toLon, name: destName || 'Destination' };
    this.stepIdx = steps.length > 1 ? 1 : 0;
    this._minDistToStepM = Infinity;
    return this.route;
  }

  updatePosition(lat, lon, evSocPct) {
    if (!this.route || !this.route.steps.length) return null;
    const steps = this.route.steps;
    // Advance past completed maneuvers (within 35 m of target step point)
    while (this.stepIdx < steps.length - 1) {
      const st = steps[this.stepIdx];
      const dist = haversineM(lat, lon, st.lat, st.lon);
      if (dist <= 35.0) {
        this.stepIdx++;
        this._minDistToStepM = Infinity;
      } else {
        break;
      }
    }

    // Lookahead recovery if a maneuver node was passed > 35 m off-center (wide interchange / GPS jitter)
    if (this.stepIdx < steps.length - 1) {
      const maxScan = Math.min(steps.length - 1, this.stepIdx + 6);
      let jumped = false;
      for (let j = this.stepIdx + 1; j <= maxScan; j++) {
        if (haversineM(lat, lon, steps[j].lat, steps[j].lon) <= 35.0) {
          this.stepIdx = Math.min(steps.length - 1, j + 1);
          this._minDistToStepM = Infinity;
          jumped = true;
          break;
        }
      }
      if (!jumped && this.stepIdx + 1 < steps.length) {
        const curSt = steps[this.stepIdx];
        const nextSt = steps[this.stepIdx + 1];
        const dCur = haversineM(lat, lon, curSt.lat, curSt.lon);
        const dNext = haversineM(lat, lon, nextSt.lat, nextSt.lon);
        const segLen = Math.max(40.0, haversineM(curSt.lat, curSt.lon, nextSt.lat, nextSt.lon));
        if (dCur < this._minDistToStepM) this._minDistToStepM = dCur;
        if (this._minDistToStepM <= 120.0 && dCur >= this._minDistToStepM + 40.0 && dNext < segLen * 0.90) {
          this.stepIdx++;
          this._minDistToStepM = Infinity;
        }
      }
    }

    const cur = steps[this.stepIdx];
    const nextDistM = haversineM(lat, lon, cur.lat, cur.lon);
    let remM = nextDistM;
    let remS = cur.duration_s * Math.min(1.0, nextDistM / Math.max(10.0, cur.distance_m));
    for (let i = this.stepIdx + 1; i < steps.length; i++) {
      remM += steps[i].distance_m;
      remS += steps[i].duration_s;
    }

    const remMiles = remM / 1609.344;
    const estArrivalSoc = (evSocPct != null && Number.isFinite(Number(evSocPct)))
      ? Math.max(0, Math.round(Number(evSocPct) - (remMiles / EV_FULL_RANGE_MI) * 100.0))
      : null;

    return {
      active: true,
      dest_name: this.dest ? this.dest.name : 'Destination',
      maneuver_arrow: maneuverArrow(cur.type, cur.modifier),
      next_dist_txt: fmtDist(nextDistM),
      next_street: cur.street || (cur.type === 'arrive' ? (this.dest?.name || 'Destination') : 'Continue'),
      next_instruction: `${cur.type} ${cur.modifier}`.trim(),
      rem_miles: Math.round(remMiles * 10) / 10,
      rem_min: Math.max(1, Math.round(remS / 60)),
      eta_str: fmtEta(remS),
      est_arrival_soc: estArrivalSoc,
    };
  }

  getDemoNav(evSocPct = 74) {
    const remMiles = 2.6;
    const estArrivalSoc = Math.max(0, Math.round(Number(evSocPct || 74) - (remMiles / EV_FULL_RANGE_MI) * 100.0));
    return {
      active: true,
      dest_name: 'Home (Demo)',
      maneuver_arrow: '↱',
      next_dist_txt: '0.3 mi',
      next_street: 'Shore Dr',
      next_instruction: 'turn right',
      rem_miles: remMiles,
      rem_min: 4,
      eta_str: fmtEta(4 * 60),
      est_arrival_soc: estArrivalSoc,
    };
  }
}
