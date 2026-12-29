#!/usr/bin/env python3
"""Pacifica iPhone Safari Companion Web App (pure Python stdlib + built-in webrtcd).

Serves a lightweight OLED dark-mode PWA on port 8088 over your iPhone hotspot or Home Wi-Fi:
  - Live Pacifica Hybrid telemetry (HV kW power bar, EV SOC %, REGEN / PAD / V6 status)
  - Live speed, ACC target, active road name, and speed limit
  - On-demand live camera stream proxying stock comma webrtcd (:5001) with idle auto-stop watchdog
  - 1-tap US speed-limit sign tagging directly into /data/pacifica_sign_map.json (Tier-0 live!)
  - Quick toggles for EV Ramp and Hybrid HUD pill
"""

from __future__ import annotations

import json
import math
import threading
import time
import uuid
from datetime import datetime, timezone
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Callable
from urllib.parse import urlparse

from openpilot.sunnypilot.selfdrive.controls.lib.pacifica_acc_assist import (
  EV_RAMP_MODE_PATH,
  EV_RAMP_MODES,
  HYBRID_HUD_MODE_PATH,
  HYBRID_HUD_MODES,
  HYBRID_HUD_SHM_PATH,
  read_ev_ramp_mode,
  read_hybrid_hud_mode,
  write_ev_ramp_mode,
  write_hybrid_hud_mode,
)
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.vdot_overrides import lookup_personal_sign_mph

COMPANION_PORT = 8088
DEFAULT_SIGN_MAP_PATH = Path("/data/pacifica_sign_map.json")
WEBRTC_IDLE_TIMEOUT_S = 45.0
SIGN_DEDUP_DIST_M = 65.0
SIGN_DEDUP_HDG_DEG = 45.0


def _haversine_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
  r = 6371000.0
  p1, p2 = math.radians(lat1), math.radians(lat2)
  dp = math.radians(lat2 - lat1)
  dl = math.radians(lon2 - lon1)
  a = math.sin(dp / 2.0) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2.0) ** 2
  return 2.0 * r * math.asin(min(1.0, math.sqrt(a)))


def _angular_diff_deg(a: float, b: float) -> float:
  return abs((a - b + 180.0) % 360.0 - 180.0)


def load_sign_map(path: Path = DEFAULT_SIGN_MAP_PATH) -> list[dict[str, Any]]:
  try:
    data = json.loads(path.read_text(encoding="utf-8"))
    return [r for r in data if isinstance(r, dict)] if isinstance(data, list) else []
  except Exception:
    return []


def _save_sign_map(rows: list[dict[str, Any]], path: Path = DEFAULT_SIGN_MAP_PATH) -> None:
  path.parent.mkdir(parents=True, exist_ok=True)
  tmp = path.with_suffix(".tmp")
  tmp.write_text(json.dumps(rows, indent=2) + "\n", encoding="utf-8")
  tmp.replace(path)


def upsert_sign(
  *,
  speed_mph: int,
  lat: float,
  lon: float,
  heading_deg: float | None = None,
  road_name: str = "",
  source: str = "iphone",
  path: Path = DEFAULT_SIGN_MAP_PATH,
) -> dict[str, Any]:
  mph = int(speed_mph)
  if not (15 <= mph <= 75 and mph % 5 == 0):
    raise ValueError("speed_mph must be a multiple of 5 between 15 and 75")
  lat_f, lon_f = float(lat), float(lon)
  if abs(lat_f) < 1.0 and abs(lon_f) < 1.0:
    raise ValueError("valid GPS coordinates required")
  hdg_f = round(float(heading_deg) % 360.0, 1) if heading_deg is not None else None
  now_iso = datetime.now(timezone.utc).astimezone().isoformat(timespec="seconds")

  rows = load_sign_map(path)
  for r in rows:
    try:
      dist = _haversine_m(lat_f, lon_f, float(r["lat"]), float(r["lon"]))
    except Exception:
      continue
    r_hdg = r.get("heading_deg")
    hdg_ok = (hdg_f is None or r_hdg is None or _angular_diff_deg(hdg_f, float(r_hdg)) <= SIGN_DEDUP_HDG_DEG)
    if dist <= SIGN_DEDUP_DIST_M and hdg_ok:
      r["speed_mph"] = mph
      r["lat"] = round(lat_f, 6)
      r["lon"] = round(lon_f, 6)
      if hdg_f is not None:
        r["heading_deg"] = hdg_f
      if road_name:
        r["road_name"] = road_name
      r["source"] = source
      r["updated_at"] = now_iso
      r["seen_count"] = int(r.get("seen_count", 1)) + 1
      _save_sign_map(rows, path)
      return r

  entry: dict[str, Any] = {
    "id": uuid.uuid4().hex[:10],
    "speed_mph": mph,
    "lat": round(lat_f, 6),
    "lon": round(lon_f, 6),
    "heading_deg": hdg_f,
    "road_name": road_name,
    "source": source,
    "seen_count": 1,
    "updated_at": now_iso,
  }
  rows.append(entry)
  _save_sign_map(rows, path)
  return entry


def delete_sign(sign_id: str, path: Path = DEFAULT_SIGN_MAP_PATH) -> bool:
  rows = load_sign_map(path)
  new_rows = [r for r in rows if str(r.get("id", "")) != sign_id]
  if len(new_rows) == len(rows):
    return False
  _save_sign_map(new_rows, path)
  return True


INDEX_HTML = r"""<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no,viewport-fit=cover">
<meta name="apple-mobile-web-app-capable" content="yes">
<meta name="apple-mobile-web-app-status-bar-style" content="black-translucent">
<meta name="apple-mobile-web-app-title" content="Pacifica">
<meta name="theme-color" content="#000000">
<title>Pacifica Companion</title>
<style>
:root { --bg:#000; --card:#141416; --line:#27272a; --txt:#f4f4f5; --mut:#9ca3af; --cyan:#38bdf8; --amber:#fbbf24; --green:#22c55e; --red:#ef4444; --orange:#f97316; }
* { box-sizing:border-box; -webkit-tap-highlight-color:transparent; }
body { margin:0; padding:calc(env(safe-area-inset-top) + 12px) 12px calc(env(safe-area-inset-bottom) + 20px); background:var(--bg); color:var(--txt); font-family:-apple-system,system-ui,sans-serif; }
.row { display:flex; align-items:center; justify-content:space-between; gap:10px; }
.card { background:var(--card); border:1px solid var(--line); border-radius:16px; padding:14px; margin-bottom:12px; }
.title { font-size:12px; letter-spacing:.08em; text-transform:uppercase; color:var(--mut); font-weight:700; margin-bottom:8px; }
.big { font-size:48px; font-weight:800; line-height:1; letter-spacing:-.02em; }
.unit { font-size:16px; color:var(--mut); font-weight:600; margin-left:4px; }
.pill { padding:4px 10px; border-radius:999px; font-size:12px; font-weight:700; background:#222; color:var(--txt); }
.sign-badge { min-width:58px; text-align:center; background:#fff; color:#000; border:3px solid #000; outline:1px solid #555; border-radius:8px; padding:4px 8px; font-weight:900; font-size:24px; line-height:1; }
.sign-badge small { display:block; font-size:8px; letter-spacing:.06em; margin-bottom:2px; }
.bar-wrap { position:relative; height:16px; background:#222; border-radius:999px; overflow:hidden; margin:10px 0 6px; }
.bar-fill { height:100%; width:0%; border-radius:999px; transition:width .18s linear, background-color .18s linear; background:var(--cyan); }
.bar-v6 { position:absolute; top:0; bottom:0; width:2px; background:#fff; opacity:.75; left:93%; }
.grid-speeds { display:grid; grid-template-columns:repeat(5, 1fr); gap:8px; }
.spd-btn { background:#fff; color:#000; border:2px solid #000; border-radius:10px; padding:11px 0; font-size:19px; font-weight:800; cursor:pointer; }
.spd-btn:active { transform:scale(.95); background:#e5e7eb; }
.btn { background:#27272a; color:#fff; border:1px solid #3f3f46; border-radius:12px; padding:10px 14px; font-size:14px; font-weight:700; cursor:pointer; }
.btn.on { background:#0284c7; border-color:#38bdf8; }
.btn.stop { background:#991b1b; border-color:#ef4444; }
video { width:100%; border-radius:12px; background:#09090b; margin-top:10px; display:none; aspect-ratio:16/9; object-fit:cover; }
.sign-item { display:flex; align-items:center; justify-content:space-between; padding:8px 0; border-top:1px solid var(--line); font-size:13px; }
.sign-item:first-child { border-top:none; padding-top:2px; }
.toast { position:fixed; left:50%; bottom:calc(env(safe-area-inset-bottom) + 20px); transform:translateX(-50%); background:#18181b; border:1px solid #38bdf8; color:#fff; padding:9px 16px; border-radius:999px; font-size:13px; font-weight:700; display:none; z-index:99; }
</style>
</head>
<body>
<div class="row" style="margin-bottom:10px">
  <div>
    <div style="font-size:18px;font-weight:800">Pacifica Hybrid</div>
    <div id="road" style="font-size:13px;color:var(--mut)">Connecting...</div>
  </div>
  <div id="conn" class="pill">OFFLINE</div>
</div>

<div class="card">
  <div class="row">
    <div>
      <span id="spd" class="big">--</span><span class="unit">mph</span>
      <div style="font-size:13px;color:var(--mut);margin-top:4px">Set: <strong id="vset">--</strong> mph &middot; <span id="engState">Standby</span></div>
    </div>
    <div class="sign-badge"><small id="slimSrc">LIMIT</small><span id="slim">--</span></div>
  </div>
</div>

<div class="card">
  <div class="row">
    <div class="title" style="margin:0">Hybrid Power (0x2BD)</div>
    <div id="hvBadge" class="pill">EV -- kW</div>
  </div>
  <div class="bar-wrap"><div id="hvBar" class="bar-fill"></div><div class="bar-v6" title="V6 ~70 kW"></div></div>
  <div class="row" style="font-size:13px;color:var(--mut)">
    <span id="hvText">-- kW</span>
    <span>EV SOC: <strong id="soc" style="color:var(--txt)">--%</strong></span>
  </div>
</div>

<div class="card">
  <div class="row" style="margin-bottom:8px">
    <div class="title" style="margin:0">Live Speed Limit Tag</div>
    <span id="gpsStat" style="font-size:12px;color:var(--mut)">GPS --</span>
  </div>
  <div class="grid-speeds" id="spdGrid"></div>
</div>

<div class="card">
  <div class="row">
    <div class="title" style="margin:0">Live Camera (webrtcd)</div>
    <div class="row" style="gap:6px">
      <button id="camRoad" class="btn on" onclick="setCam('road')">Road</button>
      <button id="camWide" class="btn" onclick="setCam('wideRoad')">Wide</button>
      <button id="camToggle" class="btn" onclick="toggleStream()">Start</button>
    </div>
  </div>
  <video id="video" autoplay playsinline muted></video>
  <div id="camMsg" style="font-size:12px;color:var(--mut);margin-top:6px">Off (zero hotspot load until you tap Start).</div>
</div>

<div class="card">
  <div class="title">Quick Toggles</div>
  <div class="row">
    <button id="togEv" class="btn" style="flex:1" onclick="toggleOpt('ev_ramp')">EV Ramp: --</button>
    <button id="togHud" class="btn" style="flex:1" onclick="toggleOpt('hybrid_hud')">Hybrid HUD: --</button>
  </div>
</div>

<div class="card">
  <div class="row" style="margin-bottom:6px">
    <div class="title" style="margin:0">Confirmed Signs (<span id="signCnt">0</span>)</div>
    <button class="btn" style="padding:4px 10px;font-size:12px" onclick="refreshSigns()">Refresh</button>
  </div>
  <div id="signList" style="color:var(--mut);font-size:13px">No custom signs yet.</div>
</div>

<div id="toast" class="toast"></div>

<script>
const SPEEDS = [25,30,35,40,45,50,55,60,65,70];
let live = {};
let cam = 'road';
let pc = null;
let pingTimer = null;

const grid = document.getElementById('spdGrid');
SPEEDS.forEach(s => {
  const b = document.createElement('button');
  b.className = 'spd-btn';
  b.textContent = s;
  b.onclick = () => tagSpeed(s);
  grid.appendChild(b);
});

function toast(msg) {
  const el = document.getElementById('toast');
  el.textContent = msg;
  el.style.display = 'block';
  clearTimeout(toast._t);
  toast._t = setTimeout(() => el.style.display = 'none', 2200);
}

async function pollLive() {
  try {
    const r = await fetch('/api/live', {cache:'no-store'});
    const d = await r.json();
    live = d;
    document.getElementById('conn').textContent = 'LIVE';
    document.getElementById('conn').style.background = '#14532d';
    document.getElementById('road').textContent = d.road_name || (d.gps_ok ? `${d.lat.toFixed(4)}, ${d.lon.toFixed(4)}` : 'Waiting for GPS');
    document.getElementById('spd').textContent = d.v_ego_mph != null ? Math.round(d.v_ego_mph) : '--';
    document.getElementById('vset').textContent = d.v_cruise_mph > 0 ? d.v_cruise_mph : '--';
    document.getElementById('engState').textContent = d.engaged ? 'ACC Engaged' : 'Standby';
    document.getElementById('slim').textContent = d.speed_limit_mph > 0 ? d.speed_limit_mph : '--';
    document.getElementById('slimSrc').textContent = d.speed_limit_source === 'personal' ? 'MY SIGN' : 'LIMIT';
    document.getElementById('gpsStat').textContent = d.gps_ok ? `hdg ${Math.round(d.heading_deg || 0)} deg` : 'No GPS';

    const kw = d.hv_kw;
    const soc = d.ev_soc_pct;
    const rpm = d.engine_rpm || 0;
    const pad = !!d.brake_pad;
    document.getElementById('soc').textContent = soc != null ? `${soc}%` : '--%';
    const badge = document.getElementById('hvBadge');
    const bar = document.getElementById('hvBar');
    if (kw == null) {
      badge.textContent = 'NO CAN';
      document.getElementById('hvText').textContent = '-- kW';
      bar.style.width = '0%';
    } else {
      const kwi = Math.round(kw);
      let col = '#38bdf8', txt = `EV ${kwi} kW`, pct = Math.max(0, kw) / 75 * 100;
      if (rpm >= 400) { col = '#ef4444'; txt = `V6 ${rpm} rpm`; pct = 100; }
      else if (pad && kw <= 0) { col = '#f97316'; txt = `${kwi} kW PAD`; pct = Math.abs(kw) / 45 * 100; }
      else if (kw <= -2) { col = '#22c55e'; txt = `${kwi} kW REGEN`; pct = Math.abs(kw) / 45 * 100; }
      else if (kw >= 50) { col = '#fbbf24'; txt = `${kwi} kW HIGH`; }
      badge.textContent = txt;
      badge.style.background = col;
      badge.style.color = '#000';
      bar.style.background = col;
      bar.style.width = `${Math.min(100, Math.max(0, pct))}%`;
      document.getElementById('hvText').textContent = `${kwi} kW (V6 ~70 kW)`;
    }

    const evB = document.getElementById('togEv');
    evB.textContent = `EV Ramp: ${d.ev_ramp_mode}`;
    evB.className = 'btn ' + (d.ev_ramp_mode === 'on' ? 'on' : '');
    const hudB = document.getElementById('togHud');
    hudB.textContent = `Hybrid HUD: ${d.hybrid_hud_mode}`;
    hudB.className = 'btn ' + (d.hybrid_hud_mode === 'on' ? 'on' : '');
    document.getElementById('signCnt').textContent = d.signs_count;
  } catch (e) {
    document.getElementById('conn').textContent = 'RETRYING';
    document.getElementById('conn').style.background = '#7f1d1d';
  }
}

async function tagSpeed(mph) {
  if (!live.gps_ok) { toast('No live GPS lock yet'); return; }
  const r = await fetch('/api/signs', {
    method:'POST',
    headers:{'Content-Type':'application/json'},
    body: JSON.stringify({speed_mph:mph, lat:live.lat, lon:live.lon, heading_deg:live.heading_deg, road_name:live.road_name || ''})
  });
  const d = await r.json();
  if (r.ok) { toast(`Saved ${mph} mph here`); refreshSigns(); }
  else toast(d.error || 'Save failed');
}

async function toggleOpt(key) {
  const cur = key === 'ev_ramp' ? live.ev_ramp_mode : live.hybrid_hud_mode;
  const next = cur === 'on' ? 'off' : 'on';
  await fetch('/api/toggles', {method:'POST', headers:{'Content-Type':'application/json'}, body:JSON.stringify({[key]: next})});
  pollLive();
  toast(`${key === 'ev_ramp' ? 'EV Ramp' : 'Hybrid HUD'} -> ${next}`);
}

async function refreshSigns() {
  const r = await fetch('/api/signs', {cache:'no-store'});
  const rows = await r.json();
  const box = document.getElementById('signList');
  if (!rows.length) { box.textContent = 'No custom signs yet.'; return; }
  box.innerHTML = '';
  rows.slice(-20).reverse().forEach(s => {
    const div = document.createElement('div');
    div.className = 'sign-item';
    div.innerHTML = `<span><strong>${s.speed_mph} mph</strong> &middot; ${s.road_name || (s.lat.toFixed(4)+', '+s.lon.toFixed(4))}</span>`;
    const del = document.createElement('button');
    del.className = 'btn';
    del.style.padding = '3px 9px';
    del.style.fontSize = '12px';
    del.textContent = 'Del';
    del.onclick = async () => { await fetch('/api/signs/' + encodeURIComponent(s.id), {method:'DELETE'}); refreshSigns(); };
    div.appendChild(del);
    box.appendChild(div);
  });
}

function setCam(name) {
  cam = name;
  document.getElementById('camRoad').className = 'btn ' + (cam === 'road' ? 'on' : '');
  document.getElementById('camWide').className = 'btn ' + (cam === 'wideRoad' ? 'on' : '');
  if (pc) { stopStream().then(startStream); }
}

async function toggleStream() { if (pc) await stopStream(); else await startStream(); }

function waitForIceComplete(conn, timeoutMs = 2500) {
  if (conn.iceGatheringState === 'complete') return Promise.resolve();
  return new Promise(resolve => {
    let done = false;
    const finish = () => {
      if (done) return;
      done = true;
      conn.removeEventListener('icegatheringstatechange', onState);
      clearTimeout(timer);
      resolve();
    };
    const onState = () => { if (conn.iceGatheringState === 'complete') finish(); };
    const timer = setTimeout(finish, timeoutMs);
    conn.addEventListener('icegatheringstatechange', onState);
  });
}

async function startStream() {
  const msg = document.getElementById('camMsg');
  const btn = document.getElementById('camToggle');
  const vid = document.getElementById('video');
  msg.textContent = 'Starting webrtcd stream...';
  btn.textContent = 'Starting...';
  try {
    pc = new RTCPeerConnection({iceServers:[]});
    pc.addTransceiver('video', {direction:'recvonly'});
    pc.ontrack = ev => { vid.srcObject = ev.streams[0]; vid.style.display = 'block'; msg.textContent = `Streaming ${cam}`; };
    const offer = await pc.createOffer();
    await pc.setLocalDescription(offer);
    await waitForIceComplete(pc, 2500);
    const resp = await fetch('/api/webrtc/start', {
      method:'POST',
      headers:{'Content-Type':'application/json'},
      body: JSON.stringify({sdp: pc.localDescription.sdp, camera: cam})
    });
    const ans = await resp.json();
    if (!resp.ok) throw new Error(ans.error || 'webrtcd failed');
    await pc.setRemoteDescription({type: ans.type, sdp: ans.sdp});
    btn.textContent = 'Stop';
    btn.className = 'btn stop';
    pingTimer = setInterval(() => fetch('/api/webrtc/ping', {method:'POST'}).catch(()=>{}), 10000);
  } catch (e) {
    msg.textContent = 'Stream error: ' + e.message;
    await stopStream();
  }
}

async function stopStream() {
  clearInterval(pingTimer); pingTimer = null;
  if (pc) { pc.close(); pc = null; }
  document.getElementById('video').style.display = 'none';
  document.getElementById('video').srcObject = null;
  const btn = document.getElementById('camToggle');
  btn.textContent = 'Start';
  btn.className = 'btn';
  await fetch('/api/webrtc/stop', {method:'POST'}).catch(()=>{});
}

function stopStreamBeacon() {
  if (!pc) return;
  clearInterval(pingTimer); pingTimer = null;
  pc.close(); pc = null;
  document.getElementById('video').style.display = 'none';
  document.getElementById('video').srcObject = null;
  const btn = document.getElementById('camToggle');
  btn.textContent = 'Start';
  btn.className = 'btn';
  try { navigator.sendBeacon('/api/webrtc/stop', '{}'); } catch (e) {}
}

window.addEventListener('pagehide', stopStreamBeacon);
document.addEventListener('visibilitychange', () => {
  if (document.visibilityState === 'hidden') stopStreamBeacon();
});

setInterval(pollLive, 500);
pollLive();
refreshSigns();
</script>
</body>
</html>
"""


class CompanionState:
  def __init__(
    self,
    *,
    sign_map_path: Path = DEFAULT_SIGN_MAP_PATH,
    ev_ramp_path: Path = EV_RAMP_MODE_PATH,
    hybrid_hud_path: Path = HYBRID_HUD_MODE_PATH,
    hybrid_shm_path: Path = HYBRID_HUD_SHM_PATH,
    telemetry_fn: Callable[[], dict[str, Any]] | None = None,
    webrtc_start_fn: Callable[[str, str], dict[str, Any]] | None = None,
    webrtc_stop_fn: Callable[[], None] | None = None,
  ) -> None:
    self.sign_map_path = sign_map_path
    self.ev_ramp_path = ev_ramp_path
    self.hybrid_hud_path = hybrid_hud_path
    self.hybrid_shm_path = hybrid_shm_path
    self._telemetry_fn = telemetry_fn
    self._webrtc_start_fn = webrtc_start_fn
    self._webrtc_stop_fn = webrtc_stop_fn
    self._lock = threading.Lock()
    self._snapshot: dict[str, Any] = {
      "v_ego_mph": None,
      "v_cruise_mph": 0,
      "engaged": False,
      "road_name": "",
      "osm_speed_limit_mph": 0,
      "speed_limit_mph": 0,
      "speed_limit_source": "",
      "gps_ok": False,
      "lat": 0.0,
      "lon": 0.0,
      "heading_deg": 0.0,
      "hv_kw": None,
      "ev_soc_pct": None,
      "engine_rpm": 0,
      "brake_pad": False,
    }
    self._webrtc_active = False
    self._webrtc_last_ping = 0.0

  def get_live(self) -> dict[str, Any]:
    with self._lock:
      snap = dict(self._snapshot)
      if self._webrtc_active:
        self._webrtc_last_ping = time.monotonic()
    if self._telemetry_fn is not None:
      try:
        snap.update(self._telemetry_fn())
      except Exception:
        pass
    personal: int | None = None
    if snap.get("gps_ok"):
      try:
        personal = lookup_personal_sign_mph(
          float(snap["lat"]),
          float(snap["lon"]),
          heading_deg=snap.get("heading_deg"),
          path=self.sign_map_path,
        )
      except Exception:
        personal = None
    if personal is not None:
      snap["speed_limit_mph"] = personal
      snap["speed_limit_source"] = "personal"
    elif int(snap.get("osm_speed_limit_mph") or 0) > 0:
      snap["speed_limit_mph"] = int(snap["osm_speed_limit_mph"])
      snap["speed_limit_source"] = "osm"
    elif int(snap.get("speed_limit_mph") or 0) > 0 and self._telemetry_fn is not None:
      snap["speed_limit_source"] = snap.get("speed_limit_source") or "osm"
    else:
      snap["speed_limit_mph"] = 0
      snap["speed_limit_source"] = ""
    snap["ev_ramp_mode"] = read_ev_ramp_mode(self.ev_ramp_path)
    snap["hybrid_hud_mode"] = read_hybrid_hud_mode(self.hybrid_hud_path)
    snap["signs_count"] = len(load_sign_map(self.sign_map_path))
    return snap

  def update_snapshot(self, patch: dict[str, Any]) -> None:
    with self._lock:
      self._snapshot.update(patch)

  def start_webrtc(self, sdp: str, camera: str) -> dict[str, Any]:
    cam = camera if camera in ("road", "wideRoad", "driver") else "road"
    with self._lock:
      self._webrtc_active = True
      self._webrtc_last_ping = time.monotonic()
    try:
      if self._webrtc_start_fn is not None:
        return self._webrtc_start_fn(sdp, cam)
      from openpilot.common.params import Params
      from openpilot.system.webrtc.helpers import StreamRequestBody, post_stream_request, wait_for_webrtcd
      Params().put_bool("IsLiveStreaming", True, block=True)
      wait_for_webrtcd(max_retries=24)
      res = post_stream_request(StreamRequestBody(sdp=sdp, cameras=[cam], enabled=True))
      if "sdp" not in res:
        raise RuntimeError(str(res.get("error") or res.get("message") or "webrtcd error"))
      return {"type": res.get("type", "answer"), "sdp": res["sdp"]}
    except Exception:
      self.stop_webrtc()
      raise

  def ping_webrtc(self) -> None:
    with self._lock:
      if self._webrtc_active:
        self._webrtc_last_ping = time.monotonic()

  def stop_webrtc(self) -> None:
    with self._lock:
      was_active = self._webrtc_active
      self._webrtc_active = False
    if self._webrtc_stop_fn is not None:
      self._webrtc_stop_fn()
      return
    if was_active:
      try:
        from openpilot.common.params import Params
        Params().put_bool("IsLiveStreaming", False, block=True)
      except Exception:
        pass

  def check_webrtc_watchdog(self) -> None:
    with self._lock:
      expired = self._webrtc_active and (time.monotonic() - self._webrtc_last_ping) > WEBRTC_IDLE_TIMEOUT_S
    if expired:
      self.stop_webrtc()


def make_handler(state: CompanionState):
  class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def _send_bytes(self, code: int, body: bytes, content_type: str) -> None:
      self.send_response(code)
      self.send_header("Content-Type", content_type)
      self.send_header("Content-Length", str(len(body)))
      self.send_header("Cache-Control", "no-store")
      self.end_headers()
      if self.command != "HEAD":
        self.wfile.write(body)

    def _send_json(self, obj: Any, code: int = 200) -> None:
      self._send_bytes(code, json.dumps(obj).encode("utf-8"), "application/json")

    def _read_json(self) -> dict[str, Any]:
      length = int(self.headers.get("Content-Length", 0))
      if length <= 0:
        return {}
      return json.loads(self.rfile.read(length).decode("utf-8"))

    def do_GET(self) -> None:
      path = urlparse(self.path).path
      if path in ("/", "/index.html"):
        self._send_bytes(200, INDEX_HTML.encode("utf-8"), "text/html; charset=utf-8")
      elif path == "/api/live":
        self._send_json(state.get_live())
      elif path == "/api/signs":
        self._send_json(load_sign_map(state.sign_map_path))
      else:
        self._send_json({"error": "not found"}, 404)

    def do_POST(self) -> None:
      path = urlparse(self.path).path
      try:
        body = self._read_json()
      except Exception:
        self._send_json({"error": "invalid json"}, 400)
        return

      if path == "/api/signs":
        try:
          entry = upsert_sign(
            speed_mph=body["speed_mph"],
            lat=body["lat"],
            lon=body["lon"],
            heading_deg=body.get("heading_deg"),
            road_name=str(body.get("road_name") or ""),
            path=state.sign_map_path,
          )
          self._send_json(entry, 201)
        except Exception as e:
          self._send_json({"error": str(e)}, 400)
      elif path == "/api/toggles":
        if "ev_ramp" in body and body["ev_ramp"] in EV_RAMP_MODES:
          write_ev_ramp_mode(body["ev_ramp"], path=state.ev_ramp_path)
        if "hybrid_hud" in body and body["hybrid_hud"] in HYBRID_HUD_MODES:
          write_hybrid_hud_mode(body["hybrid_hud"], path=state.hybrid_hud_path)
        self._send_json({
          "ev_ramp": read_ev_ramp_mode(state.ev_ramp_path),
          "hybrid_hud": read_hybrid_hud_mode(state.hybrid_hud_path),
        })
      elif path == "/api/webrtc/start":
        try:
          res = state.start_webrtc(str(body.get("sdp", "")), str(body.get("camera", "road")))
          self._send_json(res)
        except Exception as e:
          self._send_json({"error": str(e)}, 500)
      elif path == "/api/webrtc/ping":
        state.ping_webrtc()
        self._send_json({"ok": True})
      elif path == "/api/webrtc/stop":
        state.stop_webrtc()
        self._send_json({"ok": True})
      else:
        self._send_json({"error": "not found"}, 404)

    def do_DELETE(self) -> None:
      path = urlparse(self.path).path
      if path.startswith("/api/signs/"):
        sign_id = path.removeprefix("/api/signs/")
        if delete_sign(sign_id, path=state.sign_map_path):
          self._send_json({"ok": True})
        else:
          self._send_json({"error": "not found"}, 404)
      else:
        self._send_json({"error": "not found"}, 404)

    def log_message(self, format: str, *args: object) -> None:  # noqa: A002
      pass

  return Handler


def _telemetry_poller(state: CompanionState, stop_event: threading.Event) -> None:
  import openpilot.cereal.messaging as messaging
  from openpilot.common.constants import CV

  sm = messaging.SubMaster(
    ["carState", "selfdriveState", "gpsLocationExternal", "gpsLocation", "liveMapDataSP", "longitudinalPlanSP"],
    ignore_alive=["gpsLocationExternal", "gpsLocation", "liveMapDataSP", "longitudinalPlanSP"],
    ignore_avg_freq=["gpsLocationExternal", "gpsLocation", "liveMapDataSP", "longitudinalPlanSP"],
    ignore_valid=["gpsLocationExternal", "gpsLocation", "liveMapDataSP", "longitudinalPlanSP"],
  )
  while not stop_event.is_set():
    try:
      sm.update(0)
    except Exception:
      pass
    patch: dict[str, Any] = {}
    try:
      if sm.updated["carState"] or sm.recv_frame["carState"] > 0:
        cs = sm["carState"]
        patch["v_ego_mph"] = round(float(cs.vEgo) * CV.MS_TO_MPH, 1)
        patch["v_cruise_mph"] = round(float(cs.vCruise) * CV.KPH_TO_MPH) if 0 < cs.vCruise < 250 else 0
    except Exception:
      pass

    try:
      if sm.recv_frame["selfdriveState"] > 0:
        patch["engaged"] = bool(sm["selfdriveState"].enabled)
    except Exception:
      pass

    try:
      gps = None
      for svc in ("gpsLocationExternal", "gpsLocation"):
        if sm.recv_frame[svc] > 0 and sm[svc].hasFix:
          gps = sm[svc]
          break
      if gps is not None and not (abs(gps.latitude) < 1.0 and abs(gps.longitude) < 1.0):
        patch["gps_ok"] = True
        patch["lat"] = float(gps.latitude)
        patch["lon"] = float(gps.longitude)
        patch["heading_deg"] = float(gps.bearingDeg)
    except Exception:
      pass

    try:
      if sm.recv_frame["liveMapDataSP"] > 0:
        lmd = sm["liveMapDataSP"]
        patch["road_name"] = str(getattr(lmd, "roadName", "") or "")
        if lmd.speedLimitValid:
          patch["osm_speed_limit_mph"] = round(float(lmd.speedLimit) * CV.MS_TO_MPH)
        else:
          patch["osm_speed_limit_mph"] = 0
    except Exception:
      pass

    try:
      hud = json.loads(state.hybrid_shm_path.read_text(encoding="utf-8"))
      if (time.monotonic() - float(hud.get("t", -999.0))) <= 1.5:
        patch["hv_kw"] = float(hud.get("kw", 0.0))
        patch["ev_soc_pct"] = hud.get("soc")
        patch["engine_rpm"] = int(hud.get("rpm", 0))
        patch["brake_pad"] = bool(hud.get("pad", False))
      else:
        patch["hv_kw"] = None
    except Exception:
      patch["hv_kw"] = None

    if patch:
      state.update_snapshot(patch)
    try:
      state.check_webrtc_watchdog()
    except Exception:
      pass
    stop_event.wait(0.2)


class CompanionHTTPServer(ThreadingHTTPServer):
  daemon_threads = True
  allow_reuse_address = True


def main() -> None:
  state = CompanionState()
  stop_event = threading.Event()
  t = threading.Thread(target=_telemetry_poller, args=(state, stop_event), name="pacifica-companion-sm", daemon=True)
  t.start()
  server = CompanionHTTPServer(("0.0.0.0", COMPANION_PORT), make_handler(state))
  try:
    server.serve_forever()
  except KeyboardInterrupt:
    pass
  finally:
    stop_event.set()
    state.stop_webrtc()
    server.server_close()


if __name__ == "__main__":
  main()
