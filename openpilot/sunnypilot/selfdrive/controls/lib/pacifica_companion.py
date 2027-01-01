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

import argparse
import gzip
import json
import math
import os
import re
import signal
import subprocess
import sys
import threading
import time
import uuid
from datetime import datetime, timezone
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Callable
import urllib.request
from urllib.parse import parse_qs, unquote_plus, urlparse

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
from openpilot.sunnypilot.selfdrive.controls.lib.pacifica_auto_distance import (
  AUTO_DISTANCE_MODE_PATH,
  AUTO_DISTANCE_MODES,
  read_auto_distance_mode,
  write_auto_distance_mode,
)

SLA_MODE_MAP = {0: "off", 1: "info", 2: "warn", 3: "assist"}
SLA_MODE_REV = {"off": 0, "info": 1, "warn": 2, "assist": 3}
SLA_OFFSET_CHOICES = (0, 5, 10)


def _decode_int_param(raw: Any, default: int) -> int:
  if raw is None:
    return default
  if isinstance(raw, (int, float)):
    return int(raw)
  if isinstance(raw, (bytes, bytearray)):
    raw = raw.decode("utf-8", errors="ignore")
  try:
    return int(str(raw).strip())
  except Exception:
    return default


def read_sla_settings_full(params: Any = None) -> tuple[str, int, str]:
  """Read (sla_mode, offset_value, unit) from sunnypilot Params; unit is 'pct' or 'mph'."""
  try:
    if params is None:
      from openpilot.common.params import Params
      params = Params()
    mode_i = _decode_int_param(params.get("SpeedLimitMode", return_default=True), 3)
    off_type = _decode_int_param(params.get("SpeedLimitOffsetType", return_default=True), 0)
    off_val = _decode_int_param(params.get("SpeedLimitValueOffset", return_default=True), 0)
    mode = SLA_MODE_MAP.get(mode_i, "assist")
    offset = 0 if off_type == 0 else max(0, off_val)
    unit = "pct" if off_type == 2 else "mph"
    return (mode, offset, unit)
  except Exception:
    return ("assist", 5, "mph")


def read_sla_settings(params: Any = None) -> tuple[str, int]:
  """Read (sla_mode, offset_value) from sunnypilot Params; safe fallback when off-device."""
  mode, offset, _unit = read_sla_settings_full(params=params)
  return (mode, offset)


def write_sla_settings(
  *,
  mode: str | None = None,
  offset_mph: int | None = None,
  offset_unit: str | None = None,
  params: Any = None,
) -> tuple[str, int]:
  """Persist SpeedLimitMode / offset (fixed mph or %) to sunnypilot Params and return updated (mode, offset)."""
  try:
    if params is None:
      from openpilot.common.params import Params
      params = Params()
    if mode is not None:
      m_key = str(mode).strip().lower()
      if m_key in SLA_MODE_REV:
        params.put("SpeedLimitMode", int(SLA_MODE_REV[m_key]))
    if offset_mph is not None:
      off_i = int(offset_mph)
      unit_k = str(offset_unit or "mph").strip().lower()
      if unit_k == "pct" and 0 <= off_i <= 30:
        params.put("SpeedLimitOffsetType", 0 if off_i == 0 else 2)
        params.put("SpeedLimitValueOffset", off_i)
      elif off_i in SLA_OFFSET_CHOICES:
        params.put("SpeedLimitOffsetType", 0 if off_i == 0 else 1)
        params.put("SpeedLimitValueOffset", off_i)
  except Exception:
    pass
  return read_sla_settings(params=params)
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.vdot_overrides import (
  lookup_personal_sign_entry,
  lookup_personal_sign_mph,
)

COMPANION_PORT = 8088
DEFAULT_SIGN_MAP_PATH = Path("/data/pacifica_sign_map.json")
DEFAULT_CLIPS_PATH = Path("/data/pacifica_clips.json")
STATIC_DIR = Path(__file__).resolve().parent / "static"
THREE_JS_GZ_PATH = STATIC_DIR / "three.module.min.js.gz"
REALITY_JS_PATH = STATIC_DIR / "reality_view.js"
WEBRTC_IDLE_TIMEOUT_S = 45.0
SIGN_DEDUP_DIST_M = 65.0
SIGN_DEDUP_HDG_DEG = 45.0
MODEL_SAMPLE_IDXS = (0, 2, 4, 6, 8, 10, 12, 15, 18, 21, 24, 27, 30, 32)
DEFAULT_CAM_WIDTH = 1928
DEFAULT_CAM_HEIGHT = 1208
DEFAULT_ROAD_FOCAL = 2648.0
DEFAULT_WIDE_FOCAL = 567.0
DEFAULT_CAM_HEIGHT_M = 1.22
MAX_JSON_BODY_BYTES = 65536
MAX_SSE_CLIENTS = 4
_FILE_IO_LOCK = threading.RLock()


def _mat3_mul(a: list[list[float]], b: list[list[float]]) -> list[list[float]]:
  return [
    [sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)]
    for i in range(3)
  ]


def _rot_from_euler(roll: float, pitch: float, yaw: float) -> list[list[float]]:
  """Exact ZYX Euler rotation matching openpilot/common/transformations/orientation.py."""
  cr, sr = math.cos(roll), math.sin(roll)
  cp, sp = math.cos(pitch), math.sin(pitch)
  cy, sy = math.cos(yaw), math.sin(yaw)
  return [
    [cp * cy, sr * sp * cy - cr * sy, cr * sp * cy + sr * sy],
    [cp * sy, sr * sp * sy + cr * cy, cr * sp * sy - sr * cy],
    [-sp, sr * cp, cr * cp],
  ]


def _compute_camera_uv_matrix(
  rpy: list[float] | tuple[float, float, float],
  focal_px: float,
  width: int,
  height: int,
  extra_rpy: list[float] | tuple[float, float, float] | None = None,
) -> list[list[float]]:
  """Compute 3x3 matrix mapping car-frame (x_fwd, y_right, z_down) -> normalized (u*z, v*z, z)."""
  view_from_device = [
    [0.0, 1.0, 0.0],
    [0.0, 0.0, 1.0],
    [1.0, 0.0, 0.0],
  ]
  r_dev = _rot_from_euler(float(rpy[0]), float(rpy[1]), float(rpy[2]))
  if extra_rpy is not None:
    r_extra = _rot_from_euler(float(extra_rpy[0]), float(extra_rpy[1]), float(extra_rpy[2]))
    r_dev = _mat3_mul(r_extra, r_dev)
  v_mat = _mat3_mul(view_from_device, r_dev)
  k_uv = [
    [float(focal_px) / float(width), 0.0, 0.5],
    [0.0, float(focal_px) / float(height), 0.5],
    [0.0, 0.0, 1.0],
  ]
  m = _mat3_mul(k_uv, v_mat)
  return [[round(val, 6) for val in row] for row in m]


def _default_calib_dict() -> dict[str, Any]:
  return {
    "height_m": DEFAULT_CAM_HEIGHT_M,
    "road_uv": _compute_camera_uv_matrix([0.0, 0.0, 0.0], DEFAULT_ROAD_FOCAL, DEFAULT_CAM_WIDTH, DEFAULT_CAM_HEIGHT),
    "wide_uv": _compute_camera_uv_matrix([0.0, 0.0, 0.0], DEFAULT_WIDE_FOCAL, DEFAULT_CAM_WIDTH, DEFAULT_CAM_HEIGHT),
  }


def _normalize_radar_point(d_rel: float, y_rel_left_pos: float) -> tuple[float, float]:
  """Convert openpilot radar (dRel fwd, yRel left+) to scene coords (x fwd, y right+)."""
  return (round(float(d_rel), 2), round(-float(y_rel_left_pos), 2))


def _gear_label(gear_shifter: Any) -> str:
  s = str(gear_shifter or "").lower()
  if "park" in s:
    return "P"
  if "reverse" in s:
    return "R"
  if "neutral" in s:
    return "N"
  if any(k in s for k in ("drive", "sport", "low", "manumatic", "brake")):
    return "D"
  return "P"


def _parse_lat_lon_pair(raw: str) -> tuple[float, float] | None:
  m = re.match(r"^\s*(-?\d+(?:\.\d+)?)\s*,\s*(-?\d+(?:\.\d+)?)\s*$", str(raw or ""))
  if not m:
    return None
  lat, lon = float(m.group(1)), float(m.group(2))
  if -90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0:
    return (lat, lon)
  return None


def parse_carplay_ocr(text: str) -> dict[str, Any] | None:
  """Extract destination/street label, ETA, and optional speed limit from CarPlay Maps OCR."""
  lines = [ln.strip() for ln in str(text or "").splitlines() if ln.strip()]
  if not lines:
    return None
  eta_parts: list[str] = []
  speed_limit_mph = 0
  candidates: list[str] = []
  noise_re = re.compile(r"^(end|end route|share eta|arrivals|overview|audio|search|cancel|go|reroute|mute|\d{1,2}:\d{2}(\s*[ap]m)?|5g|lte|wi-fi|carplay)$", re.IGNORECASE)
  eta_re = re.compile(r"\b(\d+\s*(?:min|hr|hrs|hour|hours)|\d+(?:\.\d+)?\s*(?:mi|ft))\b", re.IGNORECASE)
  sl_re = re.compile(r"^(?:speed\s*limit\s*)?(20|25|30|35|40|45|50|55|60|65|70|75|80)$", re.IGNORECASE)
  for ln in lines:
    m_sl = sl_re.match(ln)
    if m_sl:
      speed_limit_mph = int(m_sl.group(1))
      continue
    if noise_re.match(ln):
      continue
    if eta_re.search(ln) and len(ln) <= 28:
      eta_parts.append(ln)
      continue
    if len(ln) >= 3 and any(ch.isalpha() for ch in ln):
      candidates.append(ln)
  if not candidates:
    return None
  # Prefer street/place lines with letters+numbers or multi-word names
  candidates.sort(key=lambda s: (1 if (" " in s or any(c.isdigit() for c in s)) else 0, min(len(s), 42)), reverse=True)
  best_label = candidates[0][:80]
  return {
    "active": True,
    "lat": None,
    "lon": None,
    "name": best_label,
    "query": best_label,
    "eta_txt": " · ".join(eta_parts[:2])[:48],
    "ocr_speed_limit_mph": speed_limit_mph,
    "source": "carplay_ocr",
  }


def _normalize_waypoints(raw: Any, max_stops: int = 8) -> list[dict[str, Any]]:
  if not isinstance(raw, list):
    return []
  out: list[dict[str, Any]] = []
  for item in raw:
    if not isinstance(item, dict):
      continue
    try:
      lat = float(item.get("lat") if "lat" in item else item["latitude"])
      lon = float(item.get("lon") if "lon" in item else item["longitude"])
    except Exception:
      continue
    if not (math.isfinite(lat) and math.isfinite(lon)):
      continue
    if not (-90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0):
      continue
    name = str(item.get("name") or item.get("place_name") or "").strip()[:80]
    out.append({"name": name, "lat": round(lat, 6), "lon": round(lon, 6)})
    if len(out) >= max_stops:
      break
  return out


def parse_maps_destination(payload: dict[str, Any]) -> dict[str, Any]:
  """Parse Apple Maps / Google Maps share links, CarPlay OCR text, direct lat/lon, or plain queries."""
  if "lat" in payload and "lon" in payload and payload["lat"] not in (None, "") and payload["lon"] not in (None, ""):
    lat, lon = float(payload["lat"]), float(payload["lon"])
    if not (-90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0):
      raise ValueError("invalid lat/lon")
    name = str(payload.get("name") or payload.get("q") or f"{lat:.4f}, {lon:.4f}").strip()
    out: dict[str, Any] = {"active": True, "lat": round(lat, 6), "lon": round(lon, 6), "name": name[:80], "query": ""}
    wps = _normalize_waypoints(payload.get("waypoints"))
    if wps:
      out["waypoints"] = wps
    return out

  if payload.get("ocr_text"):
    parsed_ocr = parse_carplay_ocr(str(payload["ocr_text"]))
    if parsed_ocr is not None:
      return parsed_ocr

  raw = str(payload.get("url") or payload.get("query") or payload.get("address") or payload.get("name") or "").strip()
  if not raw:
    raise ValueError("destination url, query, or lat/lon required")

  # Try URL parsing for Apple Maps & Google Maps share links
  if raw.startswith(("http://", "https://", "maps://")):
    parsed = urlparse(raw)
    qs = parse_qs(parsed.query)
    label = ""
    for k in ("q", "address", "name", "destination"):
      if k in qs and qs[k]:
        cand = unquote_plus(qs[k][0]).strip()
        if cand and _parse_lat_lon_pair(cand) is None:
          label = cand
          break

    # 1. Google Maps embedded pin coordinates (!3d<lat>!4d<lon>)
    m34 = re.search(r"!3d(-?\d+(?:\.\d+)?)!4d(-?\d+(?:\.\d+)?)", raw)
    if m34:
      lat, lon = float(m34.group(1)), float(m34.group(2))
      return {"active": True, "lat": round(lat, 6), "lon": round(lon, 6), "name": (label or f"{lat:.4f}, {lon:.4f}")[:80], "query": ""}

    # 2. Apple Maps / Google Maps query params (ll, daddr, destination, q)
    for k in ("ll", "daddr", "destination", "q", "sll"):
      if k in qs and qs[k]:
        pair = _parse_lat_lon_pair(unquote_plus(qs[k][0]))
        if pair is not None:
          lat, lon = pair
          return {"active": True, "lat": round(lat, 6), "lon": round(lon, 6), "name": (label or f"{lat:.4f}, {lon:.4f}")[:80], "query": ""}

    # 3. Google Maps viewport coordinates (/@lat,lon)
    mat = re.search(r"/@(-?\d+(?:\.\d+)?),(-?\d+(?:\.\d+)?)", raw)
    if mat:
      lat, lon = float(mat.group(1)), float(mat.group(2))
      return {"active": True, "lat": round(lat, 6), "lon": round(lon, 6), "name": (label or f"{lat:.4f}, {lon:.4f}")[:80], "query": ""}

    if label:
      return {"active": True, "lat": None, "lon": None, "name": label[:80], "query": label[:160]}

  # Check if raw string itself is a lat,lon pair
  pair = _parse_lat_lon_pair(raw)
  if pair is not None:
    lat, lon = pair
    return {"active": True, "lat": round(lat, 6), "lon": round(lon, 6), "name": f"{lat:.4f}, {lon:.4f}", "query": ""}

  return {"active": True, "lat": None, "lon": None, "name": raw[:80], "query": raw[:160]}


LIVE_MANEUVER_TTL_S = 90.0
ALLOWED_NAV_APP_IDS = frozenset({"com.apple.Maps", "com.google.Maps"})


def parse_nav_notification(
  *,
  title: str = "",
  subtitle: str = "",
  message: str = "",
  app_id: str = "",
  source: str = "ancs",
) -> dict[str, Any] | None:
  """Parse Apple Maps / Google Maps ANCS notifications (or CAN text) into a live maneuver."""
  app = str(app_id or "").strip()
  src = str(source or "ancs").strip().lower()
  if src != "can" and app and app not in ALLOWED_NAV_APP_IDS:
    return None

  combined = " · ".join(p.strip() for p in (title, subtitle, message) if str(p or "").strip())
  if not combined:
    return None

  low = combined.lower()
  if "arrive" in low or "destination" in low:
    arrow = "⚑"
  elif "roundabout" in low or "rotary" in low:
    arrow = "↻"
  elif "u-turn" in low or "uturn" in low:
    arrow = "↷"
  elif "slight right" in low or "keep right" in low:
    arrow = "↗"
  elif "slight left" in low or "keep left" in low:
    arrow = "↖"
  elif "right" in low:
    arrow = "↱"
  elif "left" in low:
    arrow = "↰"
  else:
    arrow = "↑"

  dist_txt = ""
  m_dist = re.search(r"(\d+(?:\.\d+)?\s*(?:mi|ft|km|m)\b)", combined, re.IGNORECASE)
  if m_dist:
    dist_txt = m_dist.group(1).strip()

  street = ""
  for pat in (
    r"\b(?:onto|on|toward|towards|at)\s+([A-Za-z0-9 .'\-/]+)",
    r"\b(?:right|left)\s+-\s+([A-Za-z0-9 .'\-/]+)",
  ):
    m_st = re.search(pat, combined, re.IGNORECASE)
    if m_st:
      street = m_st.group(1).strip(" .,-·")
      break
  if not street:
    street = re.sub(r"^\s*(in\s+)?\d+(?:\.\d+)?\s*(?:mi|ft|km|m)\b[\s,·:-]*", "", combined, flags=re.IGNORECASE).strip()

  return {
    "active": True,
    "dest_name": street[:64] if street else "Navigation",
    "maneuver_arrow": arrow,
    "next_dist_txt": dist_txt or "NOW",
    "next_street": street[:64] if street else combined[:64],
    "next_instruction": combined[:120],
    "app": app or src,
    "source": src,
    "updated_at": datetime.now(timezone.utc).astimezone().isoformat(timespec="seconds"),
  }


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
  with _FILE_IO_LOCK:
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

  with _FILE_IO_LOCK:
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
  with _FILE_IO_LOCK:
    rows = load_sign_map(path)
    new_rows = [r for r in rows if str(r.get("id", "")) != sign_id]
    if len(new_rows) == len(rows):
      return False
    _save_sign_map(new_rows, path)
    return True


MANIFEST_JSON = json.dumps({
  "name": "Pacifica Companion",
  "short_name": "Pacifica",
  "start_url": "/",
  "display": "fullscreen",
  "background_color": "#f2f2f7",
  "theme_color": "#f2f2f7",
  "icons": [
    {"src": "/icon.svg", "sizes": "any", "type": "image/svg+xml", "purpose": "any maskable"},
  ],
}, indent=2)

ICON_SVG = (
  '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 192 192">'
  '<rect width="192" height="192" rx="42" fill="#0c0f15"/>'
  '<circle cx="96" cy="96" r="62" fill="none" stroke="#38bdf8" stroke-width="10"/>'
  '<path d="M56 122 L84 62 L108 62 L136 122" fill="none" stroke="#60a5fa" stroke-width="10" stroke-linecap="round" stroke-linejoin="round"/>'
  '<path d="M72 132 L96 84 L120 132" fill="none" stroke="#22c55e" stroke-width="7" stroke-linecap="round" stroke-linejoin="round"/>'
  '</svg>'
)

INDEX_HTML = r"""<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no,viewport-fit=cover">
<meta name="apple-mobile-web-app-capable" content="yes">
<meta name="mobile-web-app-capable" content="yes">
<meta name="apple-mobile-web-app-status-bar-style" content="black-translucent">
<meta name="apple-mobile-web-app-title" content="Pacifica">
<meta name="theme-color" content="#000000">
<link rel="manifest" href="/manifest.json">
<link rel="apple-touch-icon" href="/icon.svg">
<title>Pacifica Companion</title>
<script type="importmap">
{"imports":{"three":"/static/three.module.min.js","three/addons/":"/static/addons/"}}
</script>
<style>
:root {
  --bg:#0b0d12; --card:#151821; --card-subtle:#1d212d; --line:rgba(255,255,255,0.08);
  --txt:#f8fafc; --mut:#94a3b8; --shadow:0 4px 20px rgba(0,0,0,0.35);
  --accent:#0a84ff; --accent-soft:rgba(10,132,255,0.18);
  --seg-bg:rgba(255,255,255,0.08); --seg-act:#ffffff; --seg-act-txt:#0f172a;
  --input-bg:#0f121a; --cyan:#38bdf8; --blue:#3b82f6; --amber:#fbbf24;
  --green:#22c55e; --red:#ef4444; --orange:#f97316;
  --ok-bg:rgba(34,197,94,0.18); --ok-txt:#4ade80;
  --err-bg:rgba(239,68,68,0.18); --err-txt:#f87171;
}
html.rv-light, body.rv-light {
  --bg:#f2f2f7; --card:#ffffff; --card-subtle:#f1f5f9; --line:rgba(15,23,42,0.07);
  --txt:#0f172a; --mut:#64748b; --shadow:0 2px 14px rgba(15,23,42,0.06);
  --accent:#007aff; --accent-soft:rgba(0,122,255,0.12);
  --seg-bg:rgba(15,23,42,0.07); --seg-act:#ffffff; --seg-act-txt:#0f172a;
  --input-bg:#f1f5f9;
  --ok-bg:rgba(22,163,74,0.12); --ok-txt:#15803d;
  --err-bg:rgba(220,38,38,0.10); --err-txt:#b91c1c;
}
* { box-sizing:border-box; -webkit-tap-highlight-color:transparent; }
html, body { margin:0; padding:0; min-height:100dvh; background:var(--bg); color:var(--txt); font-family:-apple-system,BlinkMacSystemFont,"SF Pro Display","SF Pro Text",system-ui,sans-serif; -webkit-font-smoothing:antialiased; }
body.view-reality { overflow:hidden; height:100dvh; width:100vw; background:#101318; }
body.view-reality.rv-light { background:#eef1f6; }
body.view-ar { overflow:hidden; height:100dvh; width:100vw; background:#070b18; }
body.view-split { overflow:hidden; height:100dvh; width:100vw; background:#070b18; }

/* View switcher pill (Apple segmented control) */
.seg { display:inline-flex; background:var(--seg-bg); border:1px solid var(--line); border-radius:999px; padding:3px; backdrop-filter:blur(16px); -webkit-backdrop-filter:blur(16px); }
.seg button { border:none; background:transparent; color:var(--mut); font-size:12px; font-weight:600; padding:5px 11px; border-radius:999px; cursor:pointer; letter-spacing:-.01em; transition:background .15s, color .15s, box-shadow .15s; }
.seg button.active { background:var(--seg-act); color:var(--seg-act-txt); box-shadow:0 1px 4px rgba(0,0,0,0.12); font-weight:700; }
#realityView .rv-hud .seg, #arView .seg { background:rgba(24,24,27,0.82); border-color:rgba(255,255,255,0.14); }
#realityView .rv-hud .seg button, #arView .seg button { color:#a1a1aa; }
#realityView .rv-hud .seg button.active, #arView .seg button.active { background:#fff; color:#09090b; }
body.rv-light #realityView .rv-hud .seg { background:rgba(255,255,255,0.82); border-color:rgba(15,23,42,0.12); }
body.rv-light #realityView .rv-hud .seg button { color:#64748b; }
body.rv-light #realityView .rv-hud .seg button.active { background:#0f172a; color:#fff; }

/* Dashboard View — Tesla / Apple Bento Grid */
#dashView { max-width:1120px; margin:0 auto; padding:calc(env(safe-area-inset-top) + 14px) 16px calc(env(safe-area-inset-bottom) + 72px); }
body.view-reality #dashView, body.view-ar #dashView, body.view-split #dashView { display:none; }
.row { display:flex; align-items:center; justify-content:space-between; gap:10px; }
.dash-header { display:flex; align-items:center; justify-content:space-between; flex-wrap:wrap; gap:10px; margin-bottom:16px; }
.dash-brand { display:flex; align-items:center; gap:10px; min-width:0; }
.dash-title { font-size:21px; font-weight:700; letter-spacing:-0.025em; line-height:1.15; color:var(--txt); }
.dash-sub { font-size:12.5px; color:var(--mut); white-space:nowrap; overflow:hidden; text-overflow:ellipsis; margin-top:2px; }
.dash-hdr-right { display:flex; align-items:center; gap:8px; flex-wrap:wrap; }
.conn-pill { display:inline-flex; align-items:center; gap:5px; padding:4px 10px; border-radius:999px; font-size:11px; font-weight:700; letter-spacing:.03em; background:var(--card-subtle); color:var(--mut); border:1px solid var(--line); }
.conn-pill::before { content:''; width:6px; height:6px; border-radius:50%; background:currentColor; }
.conn-pill.online { background:var(--ok-bg); color:var(--ok-txt); border-color:transparent; }
.conn-pill.offline { background:var(--err-bg); color:var(--err-txt); border-color:transparent; }
.dash-theme-btn { border:1px solid var(--line); background:var(--card); color:var(--txt); border-radius:999px; padding:5px 11px; font-size:12px; font-weight:600; cursor:pointer; box-shadow:0 1px 4px rgba(0,0,0,0.06); }
.dash-theme-btn:active { transform:scale(.96); }

.dash-grid { display:grid; grid-template-columns:minmax(0, 1fr); gap:14px; }
.dash-col { display:flex; flex-direction:column; gap:14px; min-width:0; }
@media (min-width: 840px) {
  .dash-grid { grid-template-columns:minmax(0, 1.05fr) minmax(0, 1fr); gap:16px; align-items:start; }
}

.card { background:var(--card); border:1px solid var(--line); border-radius:20px; padding:18px; box-shadow:var(--shadow); margin:0; min-width:0; max-width:100%; overflow:hidden; }
.title { font-size:11.5px; letter-spacing:.05em; text-transform:uppercase; color:var(--mut); font-weight:600; margin-bottom:10px; }
.dash-divider { height:1px; background:var(--line); margin:16px 0 14px; }

.hero-top { display:flex; align-items:center; justify-content:space-between; gap:12px; }
.big { font-size:66px; font-weight:300; line-height:.95; letter-spacing:-.04em; font-variant-numeric:tabular-nums; color:var(--txt); }
.unit { font-size:15px; color:var(--mut); font-weight:600; margin-left:6px; letter-spacing:.04em; text-transform:uppercase; }
.dash-gears { display:inline-flex; gap:7px; margin-left:10px; font-size:12px; font-weight:700; color:var(--mut); opacity:.55; }
.dash-gears span.on { color:var(--txt); opacity:1; }
@media (max-width: 480px) {
  #dashView { padding:calc(env(safe-area-inset-top) + 12px) 12px calc(env(safe-area-inset-bottom) + 72px); }
  .card { padding:15px; border-radius:18px; }
  .big { font-size:52px; }
  .dash-gears { gap:5px; margin-left:7px; font-size:11px; }
  .dash-stats { gap:8px; }
  .stat-tile { padding:10px 8px; }
  .stat-tile strong { font-size:20px; }
  .ctrl-tile { padding:11px 8px; font-size:12.5px; }
}
.pill { padding:4px 10px; border-radius:999px; font-size:11.5px; font-weight:700; background:var(--card-subtle); color:var(--txt); white-space:nowrap; }
.sign-badge { min-width:56px; flex-shrink:0; text-align:center; background:#fff; color:#0f172a; border:2.5px solid #1e293b; border-radius:10px; padding:5px 8px; font-weight:800; font-size:24px; line-height:1; box-shadow:0 3px 12px rgba(0,0,0,0.12); font-variant-numeric:tabular-nums; cursor:pointer; pointer-events:auto; transition:transform .12s, border-color .15s; }
.sign-badge:active { transform:scale(.95); }
.sign-badge small { display:block; font-size:7.5px; letter-spacing:.08em; margin-bottom:2px; font-weight:800; color:#334155; }
.sign-badge.personal { border-color:#2563eb; }
.sign-badge.personal small { color:#2563eb; }

/* Minimal Speed + Drive Timeline default view */
body.view-dashboard #dashView { max-width:560px; padding:calc(env(safe-area-inset-top) + 12px) 14px calc(env(safe-area-inset-bottom) + 28px); }
.speed-hero { padding:18px 18px 14px; margin-bottom:12px; }
.speed-hero-grid { display:flex; align-items:center; justify-content:space-between; gap:12px; }
.speed-hero-left { min-width:0; }
.speed-hero-left .big { font-size:64px; font-weight:300; line-height:.92; letter-spacing:-.045em; }
.speed-hero-mid { display:flex; flex-direction:column; align-items:center; gap:3px; flex-shrink:0; }
.max-pill { min-width:66px; text-align:center; padding:8px 12px; border-radius:14px; background:var(--card-subtle); border:1px solid var(--line); }
.max-pill small { display:block; font-size:9px; font-weight:800; letter-spacing:.08em; color:var(--accent); text-transform:uppercase; }
.max-pill strong { display:block; font-size:26px; font-weight:700; line-height:1.05; letter-spacing:-.02em; font-variant-numeric:tabular-nums; color:var(--txt); }
.max-state { font-size:10.5px; font-weight:600; color:var(--mut); }
.max-state.on { color:var(--accent); }
.speed-hero .sign-badge { min-width:68px; border-width:3px; border-radius:12px; padding:6px 10px 7px; font-size:30px; box-shadow:0 4px 16px rgba(15,23,42,0.12); }
.speed-hero .sign-badge small { font-size:8.5px; letter-spacing:.09em; margin-bottom:2px; }
.hero-foot { display:flex; align-items:center; justify-content:space-between; gap:10px; margin-top:14px; padding-top:11px; border-top:1px solid var(--line); }
.hero-road { font-size:13.5px; font-weight:600; color:var(--txt); white-space:nowrap; overflow:hidden; text-overflow:ellipsis; min-width:0; }
.more-btn { border:1px solid var(--line); background:var(--card-subtle); color:var(--mut); border-radius:999px; padding:5px 12px; font-size:12px; font-weight:600; cursor:pointer; flex-shrink:0; white-space:nowrap; transition:background .15s, color .15s; }
.more-btn.open { background:var(--accent-soft); color:var(--accent); border-color:transparent; }

.tl-card { padding:14px 0 6px; margin-bottom:12px; }
.tl-hdr { display:flex; align-items:center; justify-content:space-between; gap:8px; padding:0 18px 10px; }
.tl-hdr .title { margin:0; }
.tl-hint { font-size:11.5px; color:var(--mut); }
.tl-list { display:flex; flex-direction:column; max-height:calc(100dvh - 270px); min-height:140px; overflow-y:auto; -webkit-overflow-scrolling:touch; overscroll-behavior:contain; }
.tl-empty { padding:24px 18px; text-align:center; font-size:13px; color:var(--mut); line-height:1.45; }
.tl-row { display:flex; align-items:center; justify-content:space-between; gap:12px; padding:12px 18px; min-height:64px; border:none; border-top:1px solid var(--line); background:transparent; color:var(--txt); text-align:left; width:100%; cursor:pointer; transition:background .12s; contain:layout style; }
.tl-row:active { background:var(--card-subtle); }
.tl-row-main { min-width:0; flex:1; }
.tl-row-top { display:flex; align-items:center; gap:7px; min-width:0; }
.tl-road { font-size:15px; font-weight:600; letter-spacing:-.01em; color:var(--txt); white-space:nowrap; overflow:hidden; text-overflow:ellipsis; }
.tl-now { font-size:10px; font-weight:800; letter-spacing:.05em; text-transform:uppercase; color:#16a34a; background:var(--ok-bg); padding:2px 7px; border-radius:999px; flex-shrink:0; }
.tl-meta { font-size:12px; color:var(--mut); margin-top:3px; font-variant-numeric:tabular-nums; white-space:nowrap; overflow:hidden; text-overflow:ellipsis; }
.tl-row-right { display:flex; align-items:center; gap:8px; flex-shrink:0; }
.tl-sign { min-width:46px; text-align:center; background:#fff; color:#0f172a; border:2px solid #1e293b; border-radius:8px; padding:3px 6px 4px; font-weight:800; font-size:19px; line-height:1; font-variant-numeric:tabular-nums; box-shadow:0 2px 6px rgba(0,0,0,0.08); }
.tl-sign small { display:block; font-size:6.5px; letter-spacing:.08em; font-weight:800; color:#475569; margin-bottom:1px; }
.tl-sign.personal { border-color:#2563eb; }
.tl-sign.personal small { color:#2563eb; }
.tl-chev { color:var(--mut); opacity:.55; font-size:19px; font-weight:400; line-height:1; }

.dash-more-panel { display:none; flex-direction:column; gap:12px; margin-top:4px; }
.dash-more-panel.open { display:flex; }
.spd-btn.current { background:#2563eb; color:#fff; border-color:#2563eb; }
@media (max-width: 480px) {
  .speed-hero .big { font-size:54px; }
  .speed-hero .sign-badge { min-width:60px; font-size:26px; }
  .max-pill { min-width:58px; padding:7px 9px; }
  .max-pill strong { font-size:23px; }
}

.bar-wrap { position:relative; height:10px; background:var(--card-subtle); border-radius:999px; overflow:hidden; margin:10px 0 8px; }
.bar-fill { height:100%; width:0%; border-radius:999px; transition:width .18s linear, background-color .18s linear; background:var(--accent); }
.bar-v6 { position:absolute; top:0; bottom:0; width:2px; background:var(--txt); opacity:.35; left:93%; }

.dash-stats { display:grid; grid-template-columns:repeat(3, minmax(0, 1fr)); gap:10px; }
.stat-tile { background:var(--card-subtle); border:1px solid var(--line); border-radius:14px; padding:12px 10px; text-align:left; min-width:0; }
.stat-tile small { display:block; font-size:10.5px; font-weight:600; color:var(--mut); text-transform:uppercase; letter-spacing:.04em; margin-bottom:4px; white-space:nowrap; overflow:hidden; text-overflow:ellipsis; }
.stat-tile strong { display:block; font-size:22px; font-weight:700; letter-spacing:-.02em; font-variant-numeric:tabular-nums; color:var(--txt); line-height:1.1; }
.stat-tile > span { display:block; font-size:11px; color:var(--mut); margin-top:2px; font-variant-numeric:tabular-nums; white-space:nowrap; }

.ctrl-grid { display:grid; grid-template-columns:repeat(2, 1fr); gap:10px; }
.ctrl-tile { background:var(--card-subtle); color:var(--txt); border:1px solid var(--line); border-radius:14px; padding:13px 14px; font-size:13.5px; font-weight:600; cursor:pointer; text-align:center; transition:transform .12s, background .15s, color .15s; }
.ctrl-tile:active { transform:scale(.97); }
.ctrl-tile.on { background:var(--accent); color:#fff; border-color:transparent; box-shadow:0 3px 12px rgba(0,122,255,0.28); }

.grid-speeds { display:grid; grid-template-columns:repeat(5, 1fr); gap:8px; }
.spd-btn { background:#fff; color:#0f172a; border:1.5px solid rgba(15,23,42,0.18); border-radius:12px; height:46px; padding:0; font-size:17px; font-weight:700; cursor:pointer; box-shadow:0 2px 6px rgba(15,23,42,0.06); font-variant-numeric:tabular-nums; transition:transform .12s, background .12s; }
.spd-btn:active { transform:scale(.94); background:#e2e8f0; }

.btn { background:var(--card-subtle); color:var(--txt); border:1px solid var(--line); border-radius:12px; padding:8px 13px; font-size:13px; font-weight:600; cursor:pointer; transition:transform .12s, background .15s; }
.btn:active { transform:scale(.96); }
.btn.on { background:var(--accent); border-color:transparent; color:#fff; }
.btn.stop { background:#dc2626; border-color:transparent; color:#fff; }
.btn-ghost { background:transparent; border:1px solid var(--line); color:var(--mut); border-radius:999px; padding:4px 11px; font-size:11.5px; font-weight:600; cursor:pointer; }
.btn-ghost:active { transform:scale(.96); }

video { width:100%; border-radius:14px; background:#09090b; margin-top:10px; display:none; aspect-ratio:16/9; object-fit:cover; }
.sign-item { display:flex; align-items:center; justify-content:space-between; padding:10px 0; border-top:1px solid var(--line); font-size:13px; color:var(--txt); }
.sign-item:first-child { border-top:none; padding-top:2px; }
body:not(.view-reality):not(.view-ar):not(.view-split) .sign-prompt { bottom:calc(env(safe-area-inset-bottom) + 18px); }

/* Reality View (Tesla FSD full-viewport) & Split Stage */
#splitStage { display:none; position:fixed; inset:0; width:100vw; max-width:100vw; min-width:0; height:100dvh; overflow:hidden; }
body.view-reality #splitStage, body.view-ar #splitStage { display:block; }
body.view-split #splitStage { display:flex; flex-direction:column; }
@media (min-aspect-ratio: 1/1) {
  body.view-split #splitStage { flex-direction:row; }
}
#realityView { display:none; position:fixed; inset:0; width:100vw; max-width:100vw; min-width:0; height:100dvh; overflow:hidden; touch-action:none; }
body.view-reality #realityView { display:block; }
body.view-split #realityView { display:block; position:relative; inset:auto; width:100%; max-width:100vw; min-width:0; height:52%; border-bottom:1px solid rgba(148,163,184,0.28); }
@media (min-aspect-ratio: 1/1) {
  body.view-split #realityView { width:46%; height:100%; border-bottom:none; border-right:1px solid rgba(148,163,184,0.28); }
}
body.view-split #realityView .rv-hud, body.view-split #arView .rv-hud { position:absolute; }
body.view-split #arView .rv-spd-block, body.view-split #arView .rv-right { visibility:hidden; pointer-events:none; }
body.view-split #rvBanner { display:none !important; }
body.view-split #arBanner { position:absolute; top:12px; left:50%; }
body.view-split #realityView #rvNavBtn, body.view-split #realityView #rvTripBtn, body.view-split #realityView #rvSoundBtn, body.view-split #realityView #rvAiBtn, body.view-split #realityView #rvTagBtn, body.view-split #realityView #rvClipBtn, body.view-split #realityView #rvDemoBtn { display:none; }
#rvCanvas { width:100%; height:100%; display:block; touch-action:none; }
.rv-hud { position:fixed; inset:0; max-width:100%; min-width:0; box-sizing:border-box; overflow:hidden; pointer-events:none; display:flex; flex-direction:column; justify-content:space-between; padding:calc(env(safe-area-inset-top) + 12px) calc(env(safe-area-inset-right) + 16px) calc(env(safe-area-inset-bottom) + 12px) calc(env(safe-area-inset-left) + 16px); }
.rv-top { display:flex; align-items:flex-start; justify-content:space-between; gap:10px; max-width:100%; min-width:0; }
.rv-hud button, .rv-hud .seg, .rv-hud .rv-chip { pointer-events:auto; }
.rv-spd-block { color:#f8fafc; text-shadow:0 2px 14px rgba(0,0,0,0.42); }
body.rv-light #realityView .rv-spd-block { color:#0f172a; text-shadow:none; }
.rv-spd-num { font-size:56px; font-weight:600; line-height:.92; letter-spacing:-.04em; font-variant-numeric:tabular-nums; }
.rv-spd-meta { display:flex; align-items:center; gap:10px; margin-top:4px; font-size:12px; font-weight:600; color:rgba(241,245,249,0.7); }
body.rv-light #realityView .rv-spd-meta { color:rgba(15,23,42,0.58); }
.rv-gears { display:inline-flex; gap:6px; letter-spacing:.04em; }
.rv-gears span { opacity:.42; }
.rv-gears span.on { opacity:1; color:#fff; font-weight:800; }
body.rv-light #realityView .rv-gears span.on { color:#0f172a; }
/* Tesla-style bidirectional Regen / Power bar */
.rv-pwr-wrap { position:relative; width:min(160px, 38vw); height:4px; background:rgba(255,255,255,0.16); border-radius:999px; margin-top:8px; overflow:visible; }
body.rv-light #realityView .rv-pwr-wrap { background:rgba(15,23,42,0.14); }
.rv-pwr-center { position:absolute; left:30%; top:-2px; bottom:-2px; width:1.5px; background:rgba(255,255,255,0.55); }
body.rv-light #realityView .rv-pwr-center { background:rgba(15,23,42,0.45); }
.rv-pwr-v6 { position:absolute; left:94%; top:-2px; bottom:-2px; width:1.5px; background:rgba(255,255,255,0.65); }
body.rv-light #realityView .rv-pwr-v6 { background:rgba(15,23,42,0.55); }
.rv-pwr-fill { position:absolute; top:0; bottom:0; left:30%; width:0%; border-radius:999px; background:#38bdf8; transition:all .14s linear; }
.rv-pwr-txt { font-size:11px; font-weight:700; margin-top:5px; color:rgba(226,232,240,0.82); letter-spacing:.02em; font-variant-numeric:tabular-nums; }
body.rv-light #realityView .rv-pwr-txt { color:rgba(15,23,42,0.72); }

.rv-right { display:flex; flex-direction:column; align-items:flex-end; gap:8px; }
.rv-ap-row { display:flex; align-items:center; gap:8px; }
.rv-wheel { width:34px; height:34px; border-radius:50%; background:rgba(15,23,42,0.58); border:1px solid rgba(255,255,255,0.16); display:flex; align-items:center; justify-content:center; backdrop-filter:blur(12px); -webkit-backdrop-filter:blur(12px); }
.rv-wheel svg { transition:transform .12s linear; }
.rv-wheel.mads { background:rgba(13,148,136,0.90); border-color:#2dd4bf; box-shadow:0 0 16px rgba(45,212,191,0.50); }
.rv-wheel.engaged { background:rgba(37,99,235,0.92); border-color:#60a5fa; box-shadow:0 0 18px rgba(59,130,246,0.55); }
body.rv-light #realityView .rv-wheel { background:rgba(255,255,255,0.82); border-color:rgba(15,23,42,0.12); }
body.rv-light #realityView .rv-wheel.mads { background:#0d9488; border-color:#0d9488; }
body.rv-light #realityView .rv-wheel.engaged { background:#2563eb; border-color:#2563eb; }
.rv-evramp { display:none; padding:3px 8px; border-radius:999px; font-size:9.5px; font-weight:800; letter-spacing:.06em; background:rgba(16,185,129,0.20); border:1px solid rgba(52,211,153,0.75); color:#6ee7b7; backdrop-filter:blur(10px); -webkit-backdrop-filter:blur(10px); }
.rv-evramp.on { display:inline-block; }
body.rv-light #realityView .rv-evramp { background:rgba(16,185,129,0.16); color:#047857; border-color:rgba(5,150,105,0.55); }
.rv-banner { display:none; position:fixed; top:calc(env(safe-area-inset-top) + 12px); left:50%; transform:translateX(-50%); padding:6px 14px; border-radius:999px; font-size:12px; font-weight:800; letter-spacing:.06em; text-transform:uppercase; z-index:20; pointer-events:none; backdrop-filter:blur(14px); -webkit-backdrop-filter:blur(14px); box-shadow:0 6px 20px rgba(0,0,0,0.34); }
.rv-banner.open { display:block; }
.rv-banner.stop { background:rgba(185,28,28,0.88); border:1px solid #f87171; color:#fff; }
.rv-banner.go { background:rgba(21,128,61,0.88); border:1px solid #4ade80; color:#fff; }
.rv-banner.amber { background:rgba(180,83,9,0.88); border:1px solid #fbbf24; color:#fef3c7; }
.rv-max { display:flex; flex-direction:column; align-items:center; justify-content:center; min-width:44px; padding:3px 7px; border-radius:10px; background:rgba(15,23,42,0.62); border:1px solid rgba(255,255,255,0.16); color:#fff; backdrop-filter:blur(12px); -webkit-backdrop-filter:blur(12px); line-height:1.02; }
.rv-max small { font-size:7.5px; letter-spacing:.06em; color:#60a5fa; font-weight:800; }
.rv-max span { font-size:17px; font-weight:700; font-variant-numeric:tabular-nums; }
body.rv-light #realityView .rv-max { background:rgba(255,255,255,0.84); border-color:rgba(15,23,42,0.12); color:#0f172a; }

.rv-bottom { display:flex; align-items:center; justify-content:space-between; gap:8px; flex-wrap:nowrap; overflow:hidden; max-width:100%; min-width:0; }
@media (max-width: 680px) {
  .rv-bottom { flex-direction:column; align-items:stretch; gap:6px; }
}
.rv-road { font-size:12px; font-weight:600; color:rgba(241,245,249,0.78); background:rgba(15,23,42,0.54); border:1px solid rgba(255,255,255,0.12); border-radius:999px; padding:6px 12px; backdrop-filter:blur(12px); -webkit-backdrop-filter:blur(12px); max-width:46vw; white-space:nowrap; overflow:hidden; text-overflow:ellipsis; flex-shrink:0; }
body.rv-light #realityView .rv-road { background:rgba(255,255,255,0.78); border-color:rgba(15,23,42,0.10); color:#0f172a; }
.rv-actions { display:flex; align-items:center; gap:6px; overflow-x:auto; flex-wrap:nowrap; max-width:100%; -webkit-overflow-scrolling:touch; scrollbar-width:none; padding-bottom:2px; }
.rv-actions::-webkit-scrollbar { display:none; }
.rv-chip { border:1px solid rgba(255,255,255,0.16); background:rgba(15,23,42,0.62); color:#f8fafc; border-radius:999px; padding:6px 11px; font-size:11.5px; font-weight:700; cursor:pointer; backdrop-filter:blur(12px); -webkit-backdrop-filter:blur(12px); flex-shrink:0; white-space:nowrap; }
.rv-chip.on { background:#2563eb; border-color:#60a5fa; color:#fff; }
body.rv-light #realityView .rv-chip { background:rgba(255,255,255,0.82); border-color:rgba(15,23,42,0.12); color:#0f172a; }
body.rv-light #realityView .rv-chip.on { background:#2563eb; color:#fff; border-color:#2563eb; }

/* Quick floating speed-tag sheet inside Reality View */
.rv-tag-sheet { display:none; position:fixed; left:50%; bottom:calc(env(safe-area-inset-bottom) + 60px); transform:translateX(-50%); background:rgba(15,23,42,0.9); border:1px solid rgba(255,255,255,0.16); border-radius:16px; padding:10px; backdrop-filter:blur(18px); -webkit-backdrop-filter:blur(18px); z-index:40; pointer-events:auto; width:min(92vw, 390px); }
.rv-tag-sheet.open { display:block; }
.rv-tag-sheet .grid-speeds { gap:6px; }
.rv-tag-sheet .spd-btn { padding:9px 0; font-size:16px; }

/* Floating WebRTC Camera PiP inside Reality View */
.rv-pip { display:none; position:fixed; left:calc(env(safe-area-inset-left) + 14px); bottom:calc(env(safe-area-inset-bottom) + 56px); width:min(210px, 44vw); aspect-ratio:16/9; border-radius:12px; overflow:hidden; background:#09090b; border:1px solid rgba(255,255,255,0.22); box-shadow:0 8px 26px rgba(0,0,0,0.48); z-index:25; pointer-events:auto; }
.rv-pip.open { display:block; }
.rv-pip video { width:100%; height:100%; object-fit:cover; margin:0; display:block; border-radius:0; }
.rv-pip-bar { position:absolute; top:5px; right:5px; display:flex; gap:4px; }
.rv-pip-bar button { border:none; border-radius:999px; background:rgba(15,23,42,0.72); color:#fff; font-size:10px; font-weight:700; padding:2px 7px; cursor:pointer; }

/* Floating 3D-projected primary lead distance/speed pill (inspired by carrot-hud-3d) */
.rv-lead-tag { position:fixed; left:0; top:0; transform:translate(-50%, -100%); pointer-events:none; z-index:12; font-size:11px; font-weight:700; letter-spacing:.01em; padding:3px 9px; border-radius:999px; white-space:nowrap; font-variant-numeric:tabular-nums; color:#f8fafc; background:rgba(15,23,42,0.72); border:1px solid rgba(96,165,250,0.65); backdrop-filter:blur(10px); -webkit-backdrop-filter:blur(10px); box-shadow:0 4px 14px rgba(0,0,0,0.32); }
.rv-lead-tag.warn { border-color:rgba(245,158,11,0.92); color:#fef3c7; }
body.rv-light #realityView .rv-lead-tag { color:#0f172a; background:rgba(255,255,255,0.86); border-color:rgba(37,99,235,0.45); box-shadow:0 4px 12px rgba(15,23,42,0.12); }
body.rv-light #realityView .rv-lead-tag.warn { border-color:rgba(217,119,6,0.9); color:#92400e; }

/* AR Reality Mode (live webrtcd video + exact openpilot projection overlay) */
#arView { display:none; position:fixed; inset:0; width:100vw; max-width:100vw; min-width:0; height:100dvh; overflow:hidden; background:#070b18; }
body.view-ar #arView { display:block; }
body.view-split #arView { display:block; position:relative; inset:auto; width:100%; max-width:100vw; min-width:0; height:48%; }
@media (min-aspect-ratio: 1/1) {
  body.view-split #arView { width:54%; height:100%; }
}
#arVideo { position:absolute; inset:0; width:100%; height:100%; object-fit:cover; margin:0; display:block; background:#070b18; }
#arCanvas { position:absolute; inset:0; width:100%; height:100%; display:block; pointer-events:none; }
.ar-start-overlay { display:none; position:absolute; left:50%; top:40%; transform:translate(-50%, -50%); z-index:18; pointer-events:auto; border:1px solid rgba(96,165,250,0.65); background:rgba(15,23,42,0.82); color:#f8fafc; border-radius:999px; padding:10px 18px; font-size:13px; font-weight:700; cursor:pointer; backdrop-filter:blur(14px); -webkit-backdrop-filter:blur(14px); box-shadow:0 6px 22px rgba(0,0,0,0.45); white-space:nowrap; max-width:calc(100% - 28px); overflow:hidden; text-overflow:ellipsis; }
.ar-start-overlay.show { display:inline-flex; align-items:center; gap:6px; }

/* Live PHEV Trip Coach Drawer */
.trip-drawer { display:none; position:fixed; right:calc(env(safe-area-inset-right) + 14px); bottom:calc(env(safe-area-inset-bottom) + 56px); width:min(92vw, 310px); background:rgba(15,23,42,0.92); border:1px solid rgba(148,163,184,0.28); border-radius:16px; padding:12px 14px; backdrop-filter:blur(18px); -webkit-backdrop-filter:blur(18px); z-index:42; color:#f8fafc; box-shadow:0 12px 32px rgba(0,0,0,0.5); }
.trip-drawer.open { display:block; }
.trip-grid { display:grid; grid-template-columns:repeat(2, 1fr); gap:8px; margin:8px 0; }
.trip-stat { background:rgba(30,41,59,0.72); border:1px solid rgba(148,163,184,0.16); border-radius:10px; padding:7px 9px; }
.trip-stat small { display:block; font-size:9.5px; text-transform:uppercase; letter-spacing:.06em; color:#94a3b8; font-weight:700; }
.trip-stat strong { font-size:17px; font-weight:800; font-variant-numeric:tabular-nums; }
.trip-v6-list { max-height:105px; overflow-y:auto; border-top:1px solid rgba(148,163,184,0.18); padding-top:6px; font-size:11px; color:#cbd5e1; }
.trip-v6-item { display:flex; justify-content:space-between; gap:8px; padding:3px 0; border-bottom:1px solid rgba(148,163,184,0.08); }

/* 1-Tap Live Sign Confirm Prompt */
.sign-prompt { display:none; position:fixed; left:50%; bottom:calc(env(safe-area-inset-bottom) + 96px); transform:translateX(-50%); max-width:calc(100vw - 20px); background:rgba(15,23,42,0.92); border:1.5px solid #38bdf8; color:#fff; border-radius:999px; padding:6px 10px 6px 14px; font-size:12.5px; font-weight:700; z-index:50; align-items:center; gap:8px; backdrop-filter:blur(16px); -webkit-backdrop-filter:blur(16px); box-shadow:0 8px 24px rgba(0,0,0,0.45); white-space:nowrap; }
.sign-prompt.open { display:flex; }
.sign-prompt .sp-meta { font-size:11.5px; font-weight:600; color:#94a3b8; font-variant-numeric:tabular-nums; }
.sign-prompt button { border:none; border-radius:999px; padding:4px 10px; font-size:11.5px; font-weight:800; cursor:pointer; }
.sign-prompt .sp-ok { background:#0284c7; color:#fff; }
.sign-prompt .sp-x { background:rgba(148,163,184,0.22); color:#e2e8f0; }
@media (max-width: 440px) {
  .sign-prompt { padding:5px 8px 5px 11px; font-size:11.5px; gap:6px; }
  .sign-prompt .sp-meta { font-size:10.5px; }
  .sign-prompt button { padding:4px 8px; font-size:10.5px; }
}

/* Upcoming Curve Preview Pill */
.rv-curve { display:none; align-items:center; gap:5px; padding:4px 10px; border-radius:999px; background:rgba(180,83,9,0.88); border:1px solid #fbbf24; color:#fef3c7; font-size:11px; font-weight:800; letter-spacing:.05em; backdrop-filter:blur(10px); -webkit-backdrop-filter:blur(10px); }
.rv-curve.open { display:inline-flex; }

/* Tesla-Style Next-Turn Nav Card & Bottom ETA Pill */
.rv-nav-card { display:none; align-items:center; gap:9px; margin-top:8px; padding:7px 11px; border-radius:12px; background:rgba(15,23,42,0.72); border:1px solid rgba(148,163,184,0.22); backdrop-filter:blur(12px); -webkit-backdrop-filter:blur(12px); color:#f8fafc; max-width:min(220px, 44vw); }
.rv-nav-card.open { display:flex; }
.rv-nav-arrow { font-size:24px; line-height:1; color:#60a5fa; font-weight:800; }
.rv-nav-txt strong { display:block; font-size:14px; font-weight:800; line-height:1.1; }
.rv-nav-txt span { display:block; font-size:11px; color:#cbd5e1; white-space:nowrap; overflow:hidden; text-overflow:ellipsis; max-width:160px; }
body.rv-light #realityView .rv-nav-card { background:rgba(255,255,255,0.84); border-color:rgba(15,23,42,0.12); color:#0f172a; }
body.rv-light #realityView .rv-nav-txt span { color:#475569; }
.rv-eta { display:none; align-items:center; gap:6px; font-size:11.5px; font-weight:700; padding:5px 11px; border-radius:999px; background:rgba(15,23,42,0.76); border:1px solid rgba(56,189,248,0.45); color:#e2e8f0; backdrop-filter:blur(12px); -webkit-backdrop-filter:blur(12px); margin-left:6px; }
.rv-eta.open { display:inline-flex; }
body.view-split #rvEtaPill { display:none !important; }
body.view-split #arEtaPill.open { display:inline-flex; }

/* AR Calibration Fine-Tuner & Nav Destination Drawer */
.rv-cal-sheet, .nav-drawer { display:none; position:fixed; right:calc(env(safe-area-inset-right) + 14px); bottom:calc(env(safe-area-inset-bottom) + 56px); width:min(92vw, 310px); background:rgba(15,23,42,0.92); border:1px solid rgba(148,163,184,0.28); border-radius:16px; padding:12px 14px; backdrop-filter:blur(18px); -webkit-backdrop-filter:blur(18px); z-index:44; color:#f8fafc; box-shadow:0 12px 32px rgba(0,0,0,0.5); }
.rv-cal-sheet.open, .nav-drawer.open { display:block; }
.cal-row { display:flex; align-items:center; gap:8px; margin:8px 0; font-size:11.5px; font-weight:700; color:#cbd5e1; }
.cal-row input[type=range] { flex:1; accent-color:#38bdf8; }
.nav-input { width:100%; min-width:0; flex:1; background:var(--input-bg); border:1px solid var(--line); color:var(--txt); border-radius:12px; padding:10px 12px; font-size:13.5px; margin:0; outline:none; }
.nav-input:focus { border-color:var(--accent); }
.nav-row { display:flex; gap:8px; align-items:center; margin-bottom:8px; }
.nav-drawer .nav-input { background:#0f172a; border-color:#334155; color:#f8fafc; margin:6px 0 8px; }

.toast { position:fixed; left:50%; bottom:calc(env(safe-area-inset-bottom) + 22px); transform:translateX(-50%); background:#18181b; border:1px solid #38bdf8; color:#fff; padding:9px 16px; border-radius:999px; font-size:13px; font-weight:700; display:none; z-index:99; }
</style>
</head>
<body>

<!-- ==================== DEFAULT DASHBOARD VIEW ==================== -->
<div id="dashView">
  <div class="dash-header">
      <div class="dash-brand">
        <div style="min-width:0">
          <div class="dash-title">Pacifica</div>
        </div>
      </div>
      <div class="dash-hdr-right">
        <div class="seg" role="tablist" aria-label="View mode">
          <button id="segDash1" class="active" aria-label="Dashboard Speed view" onclick="setView('dashboard')">Speed</button>
          <button id="segReal1" onclick="setView('reality')">Reality</button>
          <button id="segAr1" onclick="setView('ar')">AR</button>
          <button id="segSplit1" onclick="setView('split')">Split</button>
        </div>
        <button id="dashThemeBtn" class="dash-theme-btn" onclick="cycleTheme()">Auto</button>
        <div id="conn" class="conn-pill offline">OFFLINE</div>
      </div>
    </div>

    <!-- Pinned Minimal Hero: Current Speed · Set Speed · Speed Limit Sign -->
    <div class="card speed-hero">
      <div class="speed-hero-grid">
        <div class="speed-hero-left">
          <div style="display:flex;align-items:baseline">
            <span id="spd" class="big">--</span>
            <span class="unit">mph</span>
          </div>
          <div class="dash-gears" style="margin:6px 0 0 2px">
            <span id="dgP" class="on">P</span><span id="dgR">R</span><span id="dgN">N</span><span id="dgD">D</span>
          </div>
        </div>

        <div class="speed-hero-mid">
          <div class="max-pill">
            <small>MAX</small>
            <strong id="vset">--</strong>
          </div>
          <div id="engState" class="max-state">Standby</div>
        </div>

        <div id="slimBadge" class="sign-badge" onclick="openTagForCurrent()" title="Tap to override speed limit">
          <small id="slimSrc">LIMIT</small>
          <span id="slim">--</span>
        </div>
      </div>

      <div class="hero-foot">
        <div id="road" class="hero-road">Connecting...</div>
        <button id="dashMoreBtn" class="more-btn" onclick="toggleDashMore()">More &#9662;</button>
      </div>
    </div>

    <!-- Smooth Scrollable Speed-Limit Timeline -->
    <div class="card tl-card">
      <div class="tl-hdr">
        <div class="title">Timeline</div>
        <div class="tl-hint">Tap any row to correct</div>
      </div>
      <div id="tlList" class="tl-list">
        <div class="tl-empty">Drive to build your speed timeline — or tap the sign above to tag here.</div>
      </div>
    </div>

    <!-- Collapsible Advanced Tools (tucked out of the way by default) -->
    <div id="dashMorePanel" class="dash-more-panel">
      <div class="card">
        <div class="row">
          <div class="title" style="margin:0">Electric Drive</div>
          <div id="hvBadge" class="pill">EV -- kW</div>
        </div>
        <div class="bar-wrap"><div id="hvBar" class="bar-fill"></div><div class="bar-v6" title="Gas engine ~70 kW"></div></div>
        <div class="row" style="font-size:12.5px;color:var(--mut)">
          <span id="hvText">-- kW</span>
          <span>Battery <strong id="soc" style="color:var(--txt)">--%</strong> <span id="dashRange"></span></span>
        </div>
      </div>

      <div class="card">
        <div class="row" style="margin-bottom:10px">
          <div class="title" style="margin:0">This Trip</div>
          <button class="btn-ghost" onclick="resetTrip()">Reset</button>
        </div>
        <div class="dash-stats">
          <div class="stat-tile">
            <small>EV Share</small>
            <strong id="dTripEv" style="color:#16a34a">--%</strong>
            <span><span id="dTripMi">0.0</span> mi</span>
          </div>
          <div class="stat-tile">
            <small>Regen</small>
            <strong id="dTripRegen" style="color:var(--accent)">--%</strong>
            <span>Captured</span>
          </div>
          <div class="stat-tile">
            <small>V6 Starts</small>
            <strong id="dTripV6">0</strong>
            <span>This drive</span>
          </div>
        </div>
      </div>

      <div class="card">
        <div class="title">Vehicle Controls</div>
        <div class="ctrl-grid">
          <button id="togEv" class="ctrl-tile" onclick="toggleOpt('ev_ramp')">EV Ramp: --</button>
          <button id="togHud" class="ctrl-tile" onclick="toggleOpt('hybrid_hud')">PAD HUD: --</button>
          <button id="togAutoDist" class="ctrl-tile" onclick="toggleOpt('auto_distance')">Auto Gap: --</button>
          <button id="togSlaMode" class="ctrl-tile" onclick="cycleSlaMode()">SLA: --</button>
          <button id="togSlaOff" class="ctrl-tile" onclick="cycleSlaOffset()">Offset: --</button>
          <button id="togGarage" class="ctrl-tile" onclick="tapGarage()">Garage: --</button>
          <button id="togSound" class="ctrl-tile" onclick="toggleSound()">Sound: Off</button>
          <button class="ctrl-tile" onclick="saveClip()">Save Clip</button>
        </div>
      </div>

      <div class="card">
        <div class="row" style="margin-bottom:10px">
          <div class="title" style="margin:0">Tag Speed Limit</div>
          <span id="gpsStat" style="font-size:11.5px;color:var(--mut);font-variant-numeric:tabular-nums">GPS --</span>
        </div>
        <div class="grid-speeds" id="spdGrid"></div>
      </div>

      <div class="card">
        <div class="row" style="margin-bottom:10px">
          <div class="title" style="margin:0">Navigation</div>
          <button class="btn-ghost" onclick="endNav()">End</button>
        </div>
        <div class="nav-row">
          <input id="dashNavInput" class="nav-input" placeholder="Address or Apple / Google Maps link">
          <button class="btn on" style="padding:10px 18px;flex-shrink:0" onclick="submitNav('dashNavInput')">Go</button>
        </div>
        <div id="dashNavStatus" style="font-size:12px;color:var(--mut)">No active route.</div>
      </div>

      <div class="card">
        <div class="row">
          <div class="title" style="margin:0">Live Camera</div>
          <div class="row" style="gap:6px">
            <button id="camRoad" class="btn on" onclick="setCam('road')">Road</button>
            <button id="camWide" class="btn" onclick="setCam('wideRoad')">Wide</button>
            <button id="camToggle" class="btn" onclick="toggleStream()">Start</button>
          </div>
        </div>
        <video id="video" autoplay playsinline muted></video>
        <div id="camMsg" style="font-size:12px;color:var(--mut);margin-top:8px">Tap Start to stream live road video.</div>
      </div>

      <div class="card">
        <div class="row" style="margin-bottom:8px">
          <div class="title" style="margin:0">Saved Signs (<span id="signCnt">0</span>)</div>
          <button class="btn-ghost" onclick="refreshSigns()">Refresh</button>
        </div>
        <div id="signList" style="color:var(--mut);font-size:13px">No custom signs yet.</div>
      </div>

      <div class="card">
        <div class="row">
          <div class="title" style="margin:0">Software</div>
          <button id="swUpdBtn" class="btn" onclick="triggerSwUpdate()">Update Now</button>
        </div>
        <div id="swUpdStat" style="font-size:12px;color:var(--mut);margin-top:6px">Auto-updates safely in Park every 2 min.</div>
      </div>

      <div class="card">
        <div class="row" style="margin-bottom:8px">
          <div class="title" style="margin:0">Muse Road Trip</div>
          <button id="rtSpotBtn" class="btn-ghost" onclick="triggerRoadtripNow()">Spot Ahead</button>
        </div>
        <div style="display:flex;gap:6px;margin-bottom:8px">
          <button id="rtOff" class="btn-ghost" style="flex:1" onclick="setRoadtripMode('off')">Off</button>
          <button id="rtRoadtrip" class="btn-ghost" style="flex:1" onclick="setRoadtripMode('roadtrip')">Road Trip</button>
          <button id="rtAlways" class="btn-ghost" style="flex:1" onclick="setRoadtripMode('always')">Always</button>
        </div>
        <div id="rtStat" style="font-size:12px;color:var(--mut)">Not paired to Home Hub yet.</div>
      </div>
    </div>
</div>

<!-- ==================== TESLA FSD 3D REALITY + AR SPLIT STAGE ==================== -->
<div id="splitStage">
<div id="realityView">
  <canvas id="rvCanvas"></canvas>
  <div id="rvLeadTag" class="rv-lead-tag" style="display:none"></div>
  <div id="rvBanner" class="rv-banner"></div>
  <div class="rv-hud">
    <div class="rv-top">
      <div class="rv-spd-block">
        <div id="rvSpd" class="rv-spd-num">--</div>
        <div class="rv-spd-meta">
          <span>MPH</span>
          <span class="rv-gears">
            <span id="gP" class="on">P</span><span id="gR">R</span><span id="gN">N</span><span id="gD">D</span>
          </span>
        </div>
        <div class="rv-pwr-wrap">
          <div class="rv-pwr-center"></div>
          <div class="rv-pwr-v6"></div>
          <div id="rvPwrFill" class="rv-pwr-fill"></div>
        </div>
        <div id="rvPwrTxt" class="rv-pwr-txt">EV -- kW &middot; --%</div>
        <div id="rvNavCard" class="rv-nav-card">
          <span id="rvNavArrow" class="rv-nav-arrow">&#8625;</span>
          <div class="rv-nav-txt"><strong id="rvNavDist">--</strong><span id="rvNavStreet">--</span></div>
        </div>
      </div>

      <div class="rv-right">
        <div class="seg" role="tablist" aria-label="View mode">
          <button id="segDash2" onclick="setView('dashboard')">Dash</button>
          <button id="segReal2" class="active" onclick="setView('reality')">Reality</button>
          <button id="segAr2" onclick="setView('ar')">AR</button>
          <button id="segSplit2" onclick="setView('split')">Split</button>
        </div>
        <div class="rv-ap-row">
          <span id="rvCurvePill" class="rv-curve">CURVE --</span>
          <span id="rvEvRamp" class="rv-evramp">EV RAMP</span>
          <div id="rvWheel" class="rv-wheel" title="Steering Assist">
            <svg width="20" height="20" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.2" stroke-linecap="round">
              <circle cx="12" cy="12" r="9"/><circle cx="12" cy="12" r="2.2"/><path d="M3.5 11.5h6.3M14.2 11.5h6.3M12 14.2V21"/>
            </svg>
          </div>
          <div class="rv-max"><small>MAX</small><span id="rvMax">--</span></div>
          <div class="sign-badge" onclick="toggleTagSheet(true)" title="Tap to override speed limit"><small id="rvSlimSrc">LIMIT</small><span id="rvSlim">--</span></div>
        </div>
      </div>
    </div>

    <div class="rv-bottom">
      <div style="display:flex;align-items:center;gap:4px;min-width:0">
        <div id="rvRoad" class="rv-road">Pacifica Hybrid</div>
        <div id="rvEtaPill" class="rv-eta">-- min</div>
      </div>
      <div class="rv-actions">
        <button id="rvRecenter" class="rv-chip" style="display:none" onclick="recenterCam()">Recenter</button>
        <button id="rvNavBtn" class="rv-chip" onclick="toggleNavDrawer()">Nav</button>
        <button id="rvTripBtn" class="rv-chip" onclick="toggleTripDrawer()">Trip</button>
        <button id="rvSoundBtn" class="rv-chip" onclick="toggleSound()">Sound</button>
        <button id="rvAiBtn" class="rv-chip" onclick="toggleAI()">AI</button>
        <button id="rvTagBtn" class="rv-chip" onclick="toggleTagSheet()">Tag</button>
        <button id="rvClipBtn" class="rv-chip" onclick="saveClip()">Clip</button>
        <button id="rvCamBtn" class="rv-chip" onclick="togglePip()">Cam</button>
        <button id="rvThemeBtn" class="rv-chip" onclick="cycleTheme()">Auto</button>
        <button id="rvDemoBtn" class="rv-chip" onclick="toggleDemo()">Demo</button>
      </div>
    </div>
  </div>

  <div id="rvPip" class="rv-pip">
    <video id="rvPipVideo" autoplay playsinline muted></video>
    <div class="rv-pip-bar">
      <button id="rvPipSwap" onclick="setCam(cam === 'road' ? 'wideRoad' : 'road')">Wide</button>
      <button onclick="togglePip(false)">&times;</button>
    </div>
  </div>
</div>

<!-- ==================== AR REALITY MODE (VIDEO + OVERLAY) ==================== -->
<div id="arView">
  <video id="arVideo" autoplay playsinline muted></video>
  <canvas id="arCanvas"></canvas>
  <button id="arStartOverlay" class="ar-start-overlay" onclick="startStream()">&#9654; Tap for Live AR Camera</button>
  <div id="arBanner" class="rv-banner"></div>
  <div class="rv-hud">
    <div class="rv-top">
      <div class="rv-spd-block">
        <div id="arSpd" class="rv-spd-num">--</div>
        <div class="rv-spd-meta">
          <span>MPH</span>
          <span class="rv-gears">
            <span id="agP" class="on">P</span><span id="agR">R</span><span id="agN">N</span><span id="agD">D</span>
          </span>
        </div>
        <div class="rv-pwr-wrap">
          <div class="rv-pwr-center"></div>
          <div class="rv-pwr-v6"></div>
          <div id="arPwrFill" class="rv-pwr-fill"></div>
        </div>
        <div id="arPwrTxt" class="rv-pwr-txt">EV -- kW &middot; --%</div>
      </div>

      <div class="rv-right">
        <div class="seg" role="tablist" aria-label="View mode">
          <button id="segDash3" onclick="setView('dashboard')">Dash</button>
          <button id="segReal3" onclick="setView('reality')">Reality</button>
          <button id="segAr3" class="active" onclick="setView('ar')">AR</button>
          <button id="segSplit3" onclick="setView('split')">Split</button>
        </div>
        <div class="rv-ap-row">
          <span id="arCurvePill" class="rv-curve">CURVE --</span>
          <span id="arEvRamp" class="rv-evramp">EV RAMP</span>
          <div id="arWheel" class="rv-wheel" title="Steering Assist">
            <svg width="20" height="20" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.2" stroke-linecap="round">
              <circle cx="12" cy="12" r="9"/><circle cx="12" cy="12" r="2.2"/><path d="M3.5 11.5h6.3M14.2 11.5h6.3M12 14.2V21"/>
            </svg>
          </div>
          <div class="rv-max"><small>MAX</small><span id="arMax">--</span></div>
          <div class="sign-badge" onclick="toggleTagSheet(true)" title="Tap to override speed limit"><small id="arSlimSrc">LIMIT</small><span id="arSlim">--</span></div>
        </div>
      </div>
    </div>

    <div class="rv-bottom">
      <div style="display:flex;align-items:center;gap:4px;min-width:0">
        <div id="arRoad" class="rv-road">Pacifica Hybrid</div>
        <div id="arEtaPill" class="rv-eta">-- min</div>
      </div>
      <div class="rv-actions">
        <button id="arCamSwap" class="rv-chip" onclick="cycleArCam()">Auto (Road)</button>
        <button id="arLiveBtn" class="rv-chip" onclick="toggleStream()">Live Cam</button>
        <button id="arCalBtn" class="rv-chip" onclick="toggleCalSheet()">Cal</button>
        <button id="arNavBtn" class="rv-chip" onclick="toggleNavDrawer()">Nav</button>
        <button id="arTripBtn" class="rv-chip" onclick="toggleTripDrawer()">Trip</button>
        <button id="arSoundBtn" class="rv-chip" onclick="toggleSound()">Sound</button>
        <button id="arAiBtn" class="rv-chip" onclick="toggleAI()">AI</button>
        <button class="rv-chip" onclick="toggleTagSheet()">Tag</button>
        <button class="rv-chip" onclick="saveClip()">Clip</button>
        <button id="arDemoBtn" class="rv-chip" onclick="toggleDemo()">Demo</button>
      </div>
    </div>
  </div>
</div>
</div> <!-- /splitStage -->

<div id="arCalSheet" class="rv-cal-sheet">
  <div class="row" style="margin-bottom:4px">
    <span style="font-size:11px;font-weight:800;letter-spacing:.08em;color:#94a3b8;text-transform:uppercase">AR Alignment</span>
    <div style="display:flex;gap:5px">
      <button class="rv-chip" style="padding:3px 8px;font-size:10.5px" onclick="resetArCal()">Reset</button>
      <button class="rv-chip" style="padding:3px 8px;font-size:10.5px" onclick="toggleCalSheet(false)">&times;</button>
    </div>
  </div>
  <div class="cal-row">
    <span style="width:42px">Pitch</span>
    <button class="rv-chip" style="padding:2px 8px" onclick="nudgeArCal(0, -0.01)">-</button>
    <input id="calPitchSlider" type="range" min="-0.12" max="0.12" step="0.005" value="0" oninput="setArCalFromSliders()">
    <button class="rv-chip" style="padding:2px 8px" onclick="nudgeArCal(0, 0.01)">+</button>
  </div>
  <div class="cal-row">
    <span style="width:42px">Yaw</span>
    <button class="rv-chip" style="padding:2px 8px" onclick="nudgeArCal(-0.01, 0)">-</button>
    <input id="calYawSlider" type="range" min="-0.12" max="0.12" step="0.005" value="0" oninput="setArCalFromSliders()">
    <button class="rv-chip" style="padding:2px 8px" onclick="nudgeArCal(0.01, 0)">+</button>
  </div>
  <div id="calReadout" style="font-size:10.5px;color:#94a3b8;text-align:right">yaw 0.000 &middot; pitch 0.000</div>
</div>

<div id="navDrawer" class="nav-drawer">
  <div class="row" style="margin-bottom:4px">
    <span style="font-size:11px;font-weight:800;letter-spacing:.08em;color:#94a3b8;text-transform:uppercase">Navigate (Maps Link / Place)</span>
    <button class="rv-chip" style="padding:3px 8px;font-size:10.5px" onclick="toggleNavDrawer(false)">&times;</button>
  </div>
  <input id="navInput" class="nav-input" placeholder="Paste Apple/Google Maps link or address">
  <div class="row" style="gap:6px">
    <button class="btn on" style="flex:1;padding:7px 10px;font-size:12.5px" onclick="submitNav('navInput')">Go</button>
    <button class="btn stop" style="padding:7px 10px;font-size:12.5px" onclick="endNav()">End Trip</button>
  </div>
  <div id="navStatus" style="font-size:11px;color:#cbd5e1;margin-top:6px">Ready. Share links from Apple or Google Maps also work via /api/nav/destination.</div>
</div>

<div id="tripDrawer" class="trip-drawer">
  <div class="row" style="margin-bottom:4px">
    <span style="font-size:11px;font-weight:800;letter-spacing:.08em;color:#94a3b8;text-transform:uppercase">PHEV Trip Coach</span>
    <div style="display:flex;gap:5px">
      <button class="rv-chip" style="padding:3px 8px;font-size:10.5px" onclick="resetTrip()">Reset</button>
      <button class="rv-chip" style="padding:3px 8px;font-size:10.5px" onclick="toggleTripDrawer(false)">&times;</button>
    </div>
  </div>
  <div class="trip-grid">
    <div class="trip-stat"><small>EV Share</small><strong id="tEvPct" style="color:#4ade80">--%</strong></div>
    <div class="trip-stat"><small>Regen Brake</small><strong id="tRegenPct" style="color:#38bdf8">--%</strong></div>
    <div class="trip-stat"><small>Distance</small><strong id="tMiles">0.0 mi</strong></div>
    <div class="trip-stat"><small>Peak HV kW</small><strong id="tPeakKw" style="color:#fbbf24">-- kW</strong></div>
  </div>
  <div style="font-size:11px;color:#94a3b8;margin-bottom:5px">EV: <span id="tEvMi">0.0</span> mi &middot; V6: <span id="tV6Mi">0.0</span> mi &middot; Regen: <span id="tRegenWh">0</span> Wh</div>
  <div id="tV6List" class="trip-v6-list">No V6 starts this trip.</div>
</div>

<div id="signPrompt" class="sign-prompt">
  <span id="signPromptTxt">Saw -- mph</span>
  <span id="signPromptMeta" class="sp-meta"></span>
  <button class="sp-ok" onclick="confirmDetectedSign()">Confirm</button>
  <button class="sp-x" onclick="dismissSignPrompt()">&times;</button>
</div>

<div id="rvTagSheet" class="rv-tag-sheet">
  <div class="row" style="margin-bottom:8px">
    <span id="rvTagTitle" style="font-size:11px;font-weight:800;letter-spacing:.06em;color:#e2e8f0;text-transform:uppercase;white-space:nowrap;overflow:hidden;text-overflow:ellipsis">Tag Speed Limit</span>
    <button class="rv-chip" style="padding:3px 9px;flex-shrink:0" onclick="toggleTagSheet(false)">Close</button>
  </div>
  <div class="grid-speeds" id="rvSpdGrid"></div>
  <button id="rvResetOverrideBtn" class="rv-chip" style="display:none;width:100%;margin-top:8px;padding:8px 12px;background:#dc2626;border-color:#f87171;color:#fff" onclick="resetCurrentSignOverride()">Reset to TomTom / Map</button>
</div>

<div id="toast" class="toast"></div>

<script>
function lsGet(k, fb = '') {
  try { const v = localStorage.getItem(k); return v == null ? fb : v; } catch (e) { return fb; }
}
function lsSet(k, v) {
  try { localStorage.setItem(k, v); } catch (e) {}
}

const SPEEDS = [25,30,35,40,45,50,55,60,65,70];
const qs = new URLSearchParams(location.search);
let currentView = qs.get('view') || lsGet('pacifica_view', 'dashboard');
let rvThemePref = qs.get('theme') || lsGet('pacifica_rv_theme_pref', 'auto');
let rvTheme = 'dark';
let rvDemo = qs.get('demo') === '1';
let rvDemoBlinker = qs.get('blinker') || '';
let rvDemoAlert = qs.get('alert') || '';
let rvDemoSignMph = Number(qs.get('sign_prompt') || 0);
let rvDemoNav = qs.get('nav_demo') === '1';
let rvDemoCurveMph = Number(qs.get('curve') || 0);
let live = {};
let tagTarget = null;
let tlTimer = null;
let tlRowEls = new Map();
let arCal = { yaw: 0, pitch: 0 };
try {
  const savedCal = JSON.parse(lsGet('pacifica_ar_cal', '{}'));
  if (Number.isFinite(Number(savedCal.yaw))) arCal.yaw = Number(savedCal.yaw);
  if (Number.isFinite(Number(savedCal.pitch))) arCal.pitch = Number(savedCal.pitch);
} catch (e) {}
let navEngine = null;
let lastNavDestKey = '';
let navFetchingKey = '';
let navFailKey = '';
let navFailAt = 0;
let navState = null;
let arCamMode = lsGet('pacifica_ar_cam_mode_v2', 'road');
let cam = (arCamMode === 'wideRoad') ? 'wideRoad' : 'road';
let pc = null;
let streamStarting = false;
let streamRetryTimer = null;
let streamRetryAttempt = 0;
let streamUserStopped = false;
let pingTimer = null;
let rvInstance = null;
let rvLoading = false;
let arInstance = null;
let arLoading = false;
let pollTimer = null;
let sseSource = null;
let sseRetryTimer = null;
let soundEnabled = lsGet('pacifica_sound', '0') === '1';
let audioChimes = null;
let aiEnabled = qs.get('ai') === '1';
let visionAI = null;
let latestVisionDets = [];
let wakeLock = null;
let parkedSinceTs = 0;
const SIGN_PROMPT_TTL_MS = 300000; // 5 minutes auto-dismiss on live drives
let pendingSign = null;
let signPromptTimer = null;
let dismissedSignTimes = {};

function getVisibleVideoEl() {
  if (currentView === 'ar' || currentView === 'split') return document.getElementById('arVideo');
  const pip = document.getElementById('rvPip');
  if (currentView === 'reality' && pip && pip.classList.contains('open')) return document.getElementById('rvPipVideo');
  return document.getElementById('video');
}

function toggleCalSheet(force) {
  const el = document.getElementById('arCalSheet');
  if (!el) return;
  const open = typeof force === 'boolean' ? force : !el.classList.contains('open');
  el.classList.toggle('open', open);
  const b = document.getElementById('arCalBtn');
  if (b) b.classList.toggle('on', open);
  if (open) syncCalUI();
}

function syncCalUI() {
  const ys = document.getElementById('calYawSlider');
  const ps = document.getElementById('calPitchSlider');
  if (ys) ys.value = String(arCal.yaw);
  if (ps) ps.value = String(arCal.pitch);
  const ro = document.getElementById('calReadout');
  if (ro) ro.textContent = `yaw ${arCal.yaw.toFixed(3)} · pitch ${arCal.pitch.toFixed(3)}`;
}

function applyArCal(yaw, pitch) {
  arCal.yaw = Math.max(-0.12, Math.min(0.12, Number(yaw || 0)));
  arCal.pitch = Math.max(-0.12, Math.min(0.12, Number(pitch || 0)));
  lsSet('pacifica_ar_cal', JSON.stringify(arCal));
  syncCalUI();
  if (arInstance) arInstance.setCalOffset(arCal.yaw, arCal.pitch);
}

function setArCalFromSliders() {
  applyArCal(document.getElementById('calYawSlider').value, document.getElementById('calPitchSlider').value);
}

function nudgeArCal(dy, dp) {
  applyArCal(arCal.yaw + dy, arCal.pitch + dp);
}

function resetArCal() {
  applyArCal(0, 0);
  toast('AR alignment reset');
}

function toggleNavDrawer(force) {
  const el = document.getElementById('navDrawer');
  if (!el) return;
  const open = typeof force === 'boolean' ? force : !el.classList.contains('open');
  el.classList.toggle('open', open);
  ['rvNavBtn', 'arNavBtn'].forEach(id => {
    const b = document.getElementById(id);
    if (b) b.classList.toggle('on', open);
  });
}

async function ensureNavEngine() {
  if (navEngine) return navEngine;
  try {
    const mod = await import('/static/nav_engine.js');
    navEngine = new mod.NavEngine();
  } catch (e) {}
  return navEngine;
}

function renderNavUI(ns) {
  const card = document.getElementById('rvNavCard');
  const etaRv = document.getElementById('rvEtaPill');
  const etaAr = document.getElementById('arEtaPill');
  const dStat = document.getElementById('dashNavStatus');
  const nStat = document.getElementById('navStatus');
  if (!ns || !ns.active) {
    if (card) card.classList.remove('open');
    if (etaRv) etaRv.classList.remove('open');
    if (etaAr) etaAr.classList.remove('open');
    if (dStat) dStat.textContent = 'No active route.';
    return;
  }
  if (card) {
    document.getElementById('rvNavArrow').textContent = ns.maneuver_arrow || '↑';
    document.getElementById('rvNavDist').textContent = ns.next_dist_txt || '--';
    document.getElementById('rvNavStreet').textContent = ns.next_street || ns.dest_name || '--';
    card.classList.add('open');
  }
  const evPart = ns.est_arrival_soc != null ? ` · ~${ns.est_arrival_soc}% EV` : '';
  const hasEta = ns.rem_min != null && ns.rem_miles != null;
  const etaLine = hasEta ? `${ns.rem_min} min · ${ns.rem_miles} mi${evPart}` : '';
  if (etaRv) {
    if (hasEta) { etaRv.textContent = etaLine; etaRv.classList.add('open'); }
    else etaRv.classList.remove('open');
  }
  if (etaAr) {
    if (hasEta) { etaAr.textContent = etaLine; etaAr.classList.add('open'); }
    else etaAr.classList.remove('open');
  }
  if (dStat) dStat.textContent = hasEta ? `${ns.dest_name}: ${etaLine}` : `${ns.maneuver_arrow || ''} ${ns.next_dist_txt || ''} ${ns.next_street || ''}`.trim();
  if (nStat) nStat.textContent = hasEta ? `${ns.dest_name} · ${etaLine}` : `${ns.next_street || ns.dest_name}`;
}

async function submitNav(inputId) {
  const inp = document.getElementById(inputId);
  const val = inp ? inp.value.trim() : '';
  if (!val) { toast('Enter address or Maps link'); return; }
  const isUrl = val.startsWith('http://') || val.startsWith('https://') || val.startsWith('maps://');
  const body = isUrl ? { url: val } : { query: val };
  try {
    const r = await fetch('/api/nav/destination', { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body) });
    const dest = await r.json();
    if (!r.ok) { toast(dest.error || 'Nav failed'); return; }
    lastNavDestKey = '';
    navFailKey = '';
    navFailAt = 0;
    await syncNavDestination(dest);
    toggleNavDrawer(false);
    toast(`Routing: ${dest.name}`);
  } catch (e) {
    toast('Nav error');
  }
}

async function endNav() {
  await fetch('/api/nav', { method: 'DELETE' }).catch(() => {});
  if (navEngine) navEngine.clear();
  navState = null;
  lastNavDestKey = '';
  navFetchingKey = '';
  navFailKey = '';
  navFailAt = 0;
  rvDemoNav = false;
  renderNavUI(null);
  toast('Navigation ended');
}

async function syncNavDestination(dest) {
  if (!dest || !dest.active) {
    if (!rvDemoNav && navState) {
      if (navEngine) navEngine.clear();
      navState = null;
      lastNavDestKey = '';
      navFetchingKey = '';
      navFailKey = '';
      navFailAt = 0;
      renderNavUI(null);
    }
    return;
  }
  const key = `${dest.lat || ''},${dest.lon || ''},${dest.query || ''},${dest.name || ''}`;
  if (key === lastNavDestKey || key === navFetchingKey) return;
  if (key === navFailKey && (Date.now() - navFailAt) < 15000) return;
  const ne = await ensureNavEngine();
  if (!ne) return;
  if (!live.gps_ok) {
    renderNavUI({ active: true, dest_name: dest.name || 'Destination', maneuver_arrow: '↑', next_dist_txt: 'GPS?', next_street: dest.name || 'Destination', rem_min: '--', rem_miles: '--', est_arrival_soc: null });
    return;
  }
  navFetchingKey = key;
  try {
    let toLat = dest.lat, toLon = dest.lon, name = dest.name || 'Destination';
    if (toLat == null || toLon == null) {
      const geo = await ne.geocode(dest.query || name);
      toLat = geo.lat; toLon = geo.lon; name = geo.name || name;
    }
    await ne.fetchRoute(live.lat, live.lon, toLat, toLon, name);
    lastNavDestKey = key;
    navFailKey = '';
    navFailAt = 0;
    navState = ne.updatePosition(live.lat, live.lon, live.ev_soc_pct);
    renderNavUI(navState);
  } catch (e) {
    navFailKey = key;
    navFailAt = Date.now();
    const ns = document.getElementById('navStatus');
    if (ns) ns.textContent = 'Route error: ' + e.message;
  } finally {
    if (navFetchingKey === key) navFetchingKey = '';
  }
}

function updateCurvePills(d) {
  const spd = rvDemoCurveMph > 0 ? rvDemoCurveMph : Number(d.curve_speed_mph || 0);
  const active = Boolean((rvDemoCurveMph > 0 || d.curve_active) && spd > 0);
  const txt = active ? `CURVE ${Math.round(spd)} mph` : '';
  ['rvCurvePill', 'arCurvePill'].forEach(id => {
    const el = document.getElementById(id);
    if (!el) return;
    el.textContent = txt;
    el.classList.toggle('open', active);
  });
}

function toggleTripDrawer(force) {
  const el = document.getElementById('tripDrawer');
  if (!el) return;
  const open = typeof force === 'boolean' ? force : !el.classList.contains('open');
  el.classList.toggle('open', open);
  ['rvTripBtn', 'arTripBtn'].forEach(id => {
    const b = document.getElementById(id);
    if (b) b.classList.toggle('on', open);
  });
}

async function resetTrip() {
  try {
    const r = await fetch('/api/trip/reset', { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: '{}' });
    if (r.ok) {
      const tr = await r.json();
      updateTripUI(tr);
      toast('Trip counters reset');
    }
  } catch (e) {}
}

function updateTripUI(tr) {
  if (!tr) return;
  const evPct = tr.ev_pct != null ? `${tr.ev_pct}%` : '--%';
  const regPct = tr.regen_brake_pct != null ? `${tr.regen_brake_pct}%` : '--%';
  const miles = Number(tr.trip_miles || 0).toFixed(1);
  const evMi = Number(tr.ev_miles || 0).toFixed(1);
  const v6Mi = Number(tr.v6_miles || 0).toFixed(1);
  const pKw = tr.peak_hv_kw != null ? `${Math.round(tr.peak_hv_kw)} kW` : '-- kW';
  const rWh = Math.round(tr.regen_wh || 0);
  document.getElementById('dTripEv').textContent = evPct;
  document.getElementById('dTripMi').textContent = miles;
  document.getElementById('dTripRegen').textContent = regPct;
  document.getElementById('dTripV6').textContent = String(tr.v6_count || 0);
  document.getElementById('tEvPct').textContent = evPct;
  document.getElementById('tRegenPct').textContent = regPct;
  document.getElementById('tMiles').textContent = `${miles} mi`;
  document.getElementById('tPeakKw').textContent = pKw;
  document.getElementById('tEvMi').textContent = evMi;
  document.getElementById('tV6Mi').textContent = v6Mi;
  document.getElementById('tRegenWh').textContent = String(rWh);
  const box = document.getElementById('tV6List');
  const events = Array.isArray(tr.v6_events) ? tr.v6_events : [];
  if (!events.length) {
    box.textContent = 'No V6 starts this trip.';
  } else {
    box.innerHTML = '';
    events.slice(-5).reverse().forEach(ev => {
      const row = document.createElement('div');
      row.className = 'trip-v6-item';
      const left = document.createElement('span');
      const strong = document.createElement('strong');
      strong.textContent = String(ev.cause || 'V6 Start');
      left.appendChild(strong);
      const right = document.createElement('span');
      const mphTxt = ev.v_ego_mph != null ? Math.round(ev.v_ego_mph) : '--';
      const kwTxt = ev.hv_kw != null ? Math.round(ev.hv_kw) : '--';
      right.textContent = `${mphTxt} mph \u00b7 ${kwTxt} kW`;
      row.appendChild(left);
      row.appendChild(right);
      box.appendChild(row);
    });
  }
}

function haversineMiles(lat1, lon1, lat2, lon2) {
  const R = 3958.7613;
  const toRad = (deg) => deg * Math.PI / 180;
  const dLat = toRad(Number(lat2) - Number(lat1));
  const dLon = toRad(Number(lon2) - Number(lon1));
  const a = Math.sin(dLat / 2) ** 2 +
    Math.cos(toRad(Number(lat1))) * Math.cos(toRad(Number(lat2))) * Math.sin(dLon / 2) ** 2;
  return 2 * R * Math.asin(Math.min(1, Math.sqrt(a)));
}

function formatSignAgo(distMi, sec) {
  const timeTxt = sec < 5 ? 'just now' : (sec < 60 ? `${sec}s ago` : `${Math.round(sec / 60)}m ago`);
  const distTxt = distMi < 0.01
    ? ''
    : (distMi < 0.10 ? `${Math.max(50, Math.round((distMi * 5280) / 50) * 50)} ft` : `${distMi.toFixed(1)} mi`);
  return distTxt ? `${distTxt} · ${timeTxt}` : timeTxt;
}

function computePendingSignDistMi(snap, now) {
  const dtSec = Math.max(0, (now - (snap.lastTickTs || now)) / 1000);
  snap.lastTickTs = now;
  snap.estDistMi += dtSec * (rvDemo ? 52.0 : Number(live.v_ego_mph || 0)) / 3600.0;
  if (rvDemo) return snap.estDistMi;
  if (live.trip && live.trip.trip_miles != null && Number(live.trip.trip_miles) > snap.tripMiles + 0.001) {
    return Number(live.trip.trip_miles) - snap.tripMiles;
  }
  if (snap.gps_ok && live.gps_ok && snap.lat != null && live.lat != null) {
    return haversineMiles(snap.lat, snap.lon, live.lat, live.lon);
  }
  return snap.estDistMi;
}

function clearSignPrompt(recordCooldown = true) {
  if (recordCooldown && pendingSign) dismissedSignTimes[pendingSign.mph] = Date.now();
  pendingSign = null;
  document.getElementById('signPrompt').classList.remove('open');
  if (signPromptTimer) {
    clearInterval(signPromptTimer);
    signPromptTimer = null;
  }
}

function renderSignPrompt() {
  if (!pendingSign) {
    document.getElementById('signPrompt').classList.remove('open');
    if (signPromptTimer) { clearInterval(signPromptTimer); signPromptTimer = null; }
    return;
  }
  const now = Date.now();
  const elapsedMs = now - pendingSign.seenAt;
  if (!rvDemoSignMph && elapsedMs >= SIGN_PROMPT_TTL_MS) {
    clearSignPrompt(false);
    return;
  }
  const distMi = computePendingSignDistMi(pendingSign, now);
  pendingSign.lastDistMi = distMi;
  document.getElementById('signPromptTxt').textContent = `Saw ${pendingSign.mph} mph`;
  document.getElementById('signPromptMeta').textContent = formatSignAgo(distMi, Math.floor(elapsedMs / 1000));
}

function maybePromptDetectedSign(dets) {
  const sDet = (dets || []).find(v => v.label === 'speed sign' && v.mph);
  if (!sDet) return;
  const mph = Number(sDet.mph);
  if (Number(live.speed_limit_mph || 0) === mph && mph > 0 && !rvDemoSignMph) return;
  const last = dismissedSignTimes[mph] || 0;
  if (Date.now() - last < 30000) return;
  if (pendingSign && pendingSign.mph === mph && (rvDemoSignMph > 0 || (Date.now() - pendingSign.seenAt) < 15000)) {
    renderSignPrompt();
    return;
  }
  const now = Date.now();
  pendingSign = {
    mph,
    seenAt: now,
    lastTickTs: now,
    lat: live.lat,
    lon: live.lon,
    heading_deg: live.heading_deg,
    road_name: live.road_name || '',
    gps_ok: !!live.gps_ok,
    tripMiles: Number((live.trip && live.trip.trip_miles) || 0),
    estDistMi: 0,
    lastDistMi: 0,
  };
  document.getElementById('signPrompt').classList.add('open');
  renderSignPrompt();
  if (!signPromptTimer) signPromptTimer = setInterval(renderSignPrompt, 1000);
}

function dismissSignPrompt() {
  clearSignPrompt(true);
}

async function confirmDetectedSign() {
  const snap = pendingSign;
  clearSignPrompt(true);
  if (snap && snap.mph > 0) await tagSpeed(snap.mph, snap);
}

function updateSoundButtons() {
  ['rvSoundBtn', 'arSoundBtn'].forEach(id => {
    const el = document.getElementById(id);
    if (el) el.classList.toggle('on', soundEnabled);
  });
  const ts = document.getElementById('togSound');
  if (ts) {
    ts.textContent = `Sound: ${soundEnabled ? 'On' : 'Off'}`;
    ts.className = 'ctrl-tile' + (soundEnabled ? ' on' : '');
  }
}

async function ensureAudioChimes() {
  if (audioChimes) return audioChimes;
  try {
    const mod = await import('/static/audio_chimes.js');
    audioChimes = new mod.AudioChimes(soundEnabled);
  } catch (e) {}
  return audioChimes;
}

async function toggleSound() {
  soundEnabled = !soundEnabled;
  lsSet('pacifica_sound', soundEnabled ? '1' : '0');
  updateSoundButtons();
  const ac = await ensureAudioChimes();
  if (ac) {
    ac.setEnabled(soundEnabled);
    if (soundEnabled) ac.play('go');
  }
  toast(soundEnabled ? 'Audio chimes ON' : 'Audio chimes OFF');
}

function updateAiButtons(statusText) {
  ['rvAiBtn', 'arAiBtn'].forEach(id => {
    const el = document.getElementById(id);
    if (!el) return;
    el.classList.toggle('on', aiEnabled);
    if (aiEnabled && statusText === 'loading') el.textContent = 'AI ...';
    else if (aiEnabled && statusText === 'signs-only') el.textContent = 'AI (Signs)';
    else el.textContent = 'AI';
  });
}

async function ensureVisionAI() {
  if (visionAI) return visionAI;
  try {
    const mod = await import('/static/vision_ai.js');
    visionAI = new mod.VisionAI({
      getVideoEl: getVisibleVideoEl,
      demoSignMph: rvDemoSignMph,
      onDetections: (dets) => {
        latestVisionDets = dets || [];
        if (rvInstance) rvInstance.setVisionDetections(latestVisionDets);
        if (arInstance) arInstance.setVisionDetections(latestVisionDets);
        maybePromptDetectedSign(latestVisionDets);
      },
      onStatus: (s) => {
        updateAiButtons(s);
        if (s === 'signs-only') {
          aiEnabled = true;
          updateAiButtons('signs-only');
          toast('AI offline — local sign OCR active');
        } else if (s === 'error') {
          aiEnabled = false;
          updateAiButtons('error');
          toast('AI model unavailable');
        }
      },
    });
    visionAI.setDemoMode(rvDemo);
  } catch (e) {
    toast('AI load error');
  }
  return visionAI;
}

async function toggleAI(force) {
  aiEnabled = typeof force === 'boolean' ? force : !aiEnabled;
  updateAiButtons(aiEnabled ? 'loading' : 'idle');
  const vai = await ensureVisionAI();
  if (vai) {
    vai.setDemoMode(rvDemo);
    await vai.setEnabled(aiEnabled);
  }
  toast(aiEnabled ? 'On-phone AI ON' : 'On-phone AI OFF');
}

async function requestWakeLock() {
  if (wakeLock || !navigator.wakeLock || document.hidden) return;
  try {
    wakeLock = await navigator.wakeLock.request('screen');
    wakeLock.addEventListener('release', () => { wakeLock = null; });
  } catch (e) {}
}

function releaseWakeLock() {
  if (wakeLock) {
    try { wakeLock.release(); } catch (e) {}
    wakeLock = null;
  }
}

function syncWakeLock(d) {
  if (document.hidden) { releaseWakeLock(); return; }
  const moving = rvDemo || d.gear === 'D' || Number(d.v_ego_mph || 0) > 1;
  if (moving) {
    parkedSinceTs = 0;
    requestWakeLock();
  } else {
    if (!parkedSinceTs) parkedSinceTs = Date.now();
    if (Date.now() - parkedSinceTs > 15000) releaseWakeLock();
  }
}

function updateArCamButtonLabel() {
  const el = document.getElementById('arCamSwap');
  if (!el) return;
  if (arCamMode === 'auto') el.textContent = cam === 'wideRoad' ? 'Auto (Wide)' : 'Auto (Road)';
  else el.textContent = cam === 'wideRoad' ? 'Wide' : 'Road';
}

function cycleArCam() {
  const order = ['road', 'wideRoad', 'auto'];
  arCamMode = order[(order.indexOf(arCamMode) + 1) % order.length];
  lsSet('pacifica_ar_cam_mode_v2', arCamMode);
  if (arCamMode === 'road') setCam('road');
  else if (arCamMode === 'wideRoad') setCam('wideRoad');
  updateArCamButtonLabel();
  toast(`AR cam: ${arCamMode}`);
}

function maybeAutoSwitchArCam(d) {
  if ((currentView !== 'ar' && currentView !== 'split') || arCamMode !== 'auto' || !pc) return;
  const v = Number(d.v_ego_mph || 0);
  if (v < 11 && cam !== 'wideRoad') setCam('wideRoad');
  else if (v > 22 && cam !== 'road') setCam('road');
}

function updateAlertBanner(bannerId, d) {
  const el = document.getElementById(bannerId);
  if (!el) return;
  const reason = String(d.assist_reason || '');
  const isParked = String(d.gear || 'P').toUpperCase() === 'P' || (!d.engaged && Number(d.v_ego_mph || 0) < 1.0);
  const aiTl = latestVisionDets.find(v => v.label === 'traffic light' && v.color && v.color !== 'unknown');
  let txt = '', cls = '';
  const isStopReason = (
    reason === 'red_light_stop'
    || reason === 'red_light_coast'
    || reason === 'lead_vanished_stop'
  );
  if (!isParked && (d.should_stop || isStopReason)) { txt = 'STOPPING AHEAD'; cls = 'stop'; }
  else if (!isParked && reason === 'queue_slow') { txt = 'QUEUE SLOWING'; cls = 'amber'; }
  else if (d.green_light_alert) { txt = 'GREEN LIGHT'; cls = 'go'; }
  else if (d.lead_depart_alert) { txt = 'LEAD MOVING'; cls = 'go'; }
  else if (aiTl && aiTl.color === 'red') { txt = 'RED LIGHT'; cls = 'stop'; }
  else if (aiTl && aiTl.color === 'green') { txt = 'GREEN LIGHT'; cls = 'go'; }
  el.textContent = txt;
  el.className = 'rv-banner' + (txt ? ` open ${cls}` : '');
}

function applyWheelState(wheelId, d) {
  const wh = document.getElementById(wheelId);
  if (!wh) return;
  const eng = !!d.engaged;
  const mads = !eng && !!d.mads_active;
  wh.classList.toggle('engaged', eng);
  wh.classList.toggle('mads', mads);
  wh.style.color = (eng || mads) ? '#fff' : (wheelId === 'rvWheel' && rvTheme === 'light' ? '#475569' : '#94a3b8');
  const svg = wh.querySelector('svg');
  if (svg) {
    const deg = Math.max(-180, Math.min(180, -Number(d.steer_deg || 0)));
    svg.style.transform = `rotate(${deg.toFixed(1)}deg)`;
  }
}

function resolveTheme(pref) {
  if (pref === 'light' || pref === 'dark') return pref;
  const now = new Date();
  const hr = now.getHours() + now.getMinutes() / 60;
  return (hr >= 6.5 && hr < 18.5) ? 'light' : 'dark';
}

function buildSpeedButtons(containerId, closeSheet) {
  const el = document.getElementById(containerId);
  SPEEDS.forEach(s => {
    const b = document.createElement('button');
    b.className = 'spd-btn';
    b.dataset.mph = String(s);
    b.textContent = s;
    b.onclick = () => {
      if (closeSheet && tagTarget) tagSpeed(s, tagTarget);
      else tagSpeed(s);
      if (closeSheet) toggleTagSheet(false);
    };
    el.appendChild(b);
  });
}
buildSpeedButtons('spdGrid', false);
buildSpeedButtons('rvSpdGrid', true);

function toast(msg) {
  const el = document.getElementById('toast');
  el.textContent = msg;
  el.style.display = 'block';
  clearTimeout(toast._t);
  toast._t = setTimeout(() => el.style.display = 'none', 2200);
}

function applyThemeUI() {
  rvTheme = resolveTheme(rvThemePref);
  document.documentElement.classList.toggle('rv-light', rvTheme === 'light');
  document.body.classList.toggle('rv-light', rvTheme === 'light');
  const label = rvThemePref === 'auto' ? 'Auto' : (rvThemePref === 'light' ? 'Light' : 'Dark');
  document.getElementById('rvThemeBtn').textContent = label;
  const dtb = document.getElementById('dashThemeBtn');
  if (dtb) dtb.textContent = label;
  const tcMeta = document.querySelector('meta[name="theme-color"]');
  if (tcMeta) tcMeta.setAttribute('content', rvTheme === 'light' ? '#f2f2f7' : '#0b0d12');
  if (rvInstance) rvInstance.applyTheme(rvTheme);
  if (arInstance) arInstance.applyTheme(rvTheme);
}

function cycleTheme() {
  const order = ['auto', 'dark', 'light'];
  const idx = order.indexOf(rvThemePref);
  rvThemePref = order[(idx + 1) % order.length];
  lsSet('pacifica_rv_theme_pref', rvThemePref);
  applyThemeUI();
  toast(`Theme: ${rvThemePref} (${rvTheme})`);
}

setInterval(() => {
  if (rvThemePref === 'auto' && resolveTheme('auto') !== rvTheme) applyThemeUI();
}, 60000);

function syncArStartOverlay() {
  const el = document.getElementById('arStartOverlay');
  if (!el) return;
  const show = (currentView === 'ar' || currentView === 'split') && !pc && !rvDemo && !streamStarting;
  el.classList.toggle('show', show);
}

function toggleDemo() {
  rvDemo = !rvDemo;
  document.getElementById('rvDemoBtn').classList.toggle('on', rvDemo);
  document.getElementById('arDemoBtn').classList.toggle('on', rvDemo);
  if (rvInstance) rvInstance.setDemoMode(rvDemo);
  if (arInstance) arInstance.setDemoMode(rvDemo);
  if (!rvDemo) {
    rvDemoSignMph = 0;
    clearSignPrompt(false);
    latestVisionDets = [];
    if (rvInstance) rvInstance.setVisionDetections([]);
    if (arInstance) arInstance.setVisionDetections([]);
    if (visionAI) visionAI.demoSignMph = 0;
    streamUserStopped = false;
  }
  if (visionAI) visionAI.setDemoMode(rvDemo);
  syncArStartOverlay();
  if (!rvDemo && (currentView === 'ar' || currentView === 'split') && !pc && !streamStarting) {
    startStream();
  }
  toast(rvDemo ? 'Demo traffic ON' : 'Demo OFF (live data)');
}

function formatTlAge(sec) {
  if (sec <= 15) return 'Now';
  if (sec < 60) return `${sec}s ago`;
  const m = Math.round(sec / 60);
  if (m < 60) return `${m}m ago`;
  return `${Math.round(m / 60)}h ago`;
}

function toggleDashMore() {
  const panel = document.getElementById('dashMorePanel');
  const btn = document.getElementById('dashMoreBtn');
  if (!panel || !btn) return;
  const open = panel.classList.toggle('open');
  btn.classList.toggle('open', open);
  btn.innerHTML = open ? 'Less &#9652;' : 'More &#9662;';
  if (open) { refreshSwUpdate(); refreshRoadtripStatus(); refreshGarage(); }
}

function renderRoadtrip(rt) {
  const stat = document.getElementById('rtStat');
  const spotBtn = document.getElementById('rtSpotBtn');
  if (!stat || !rt) return;
  const map = { off: 'rtOff', roadtrip: 'rtRoadtrip', always: 'rtAlways' };
  for (const [m, id] of Object.entries(map)) {
    const el = document.getElementById(id);
    if (!el) continue;
    const active = rt.mode === m;
    el.style.borderColor = active ? 'var(--acc,#38bdf8)' : '';
    el.style.color = active ? 'var(--fg,#fff)' : '';
    el.style.fontWeight = active ? '600' : '';
  }
  if (spotBtn) spotBtn.disabled = !rt.configured;
  if (!rt.configured) {
    stat.textContent = 'Not paired to Home Hub yet.';
  } else if (rt.last_error) {
    stat.textContent = `Hub unreachable: ${rt.last_error}`;
  } else if (rt.last_landmark && rt.last_landmark.title) {
    const lm = rt.last_landmark;
    stat.textContent = `Last: ${lm.title} (${lm.dist_mi} mi ${lm.side || 'ahead'})`;
  } else {
    stat.textContent = `Ready (${rt.mode}) · Watching ahead for landmarks.`;
  }
}

async function refreshRoadtripStatus() {
  try {
    const r = await fetch('/api/roadtrip', { cache: 'no-store' });
    if (r.ok) renderRoadtrip(await r.json());
  } catch (e) {}
}

async function setRoadtripMode(mode) {
  try {
    const r = await fetch('/api/roadtrip', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ mode }),
    });
    if (r.ok) renderRoadtrip(await r.json());
  } catch (e) {}
}

async function triggerRoadtripNow() {
  const btn = document.getElementById('rtSpotBtn');
  const stat = document.getElementById('rtStat');
  if (btn) { btn.disabled = true; btn.textContent = 'Scanning...'; }
  try {
    const r = await fetch('/api/roadtrip', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ action: 'discover_now' }),
    });
    const j = await r.json().catch(() => ({}));
    if (r.ok) renderRoadtrip(j);
    else if (stat) stat.textContent = j.error || 'Could not scan ahead';
  } catch (e) {
    if (stat) stat.textContent = 'Connection error';
  } finally {
    if (btn) btn.textContent = 'Spot Ahead';
    refreshRoadtripStatus();
  }
}

let swUpdTimer = null;
function renderSwUpdate(u) {
  const stat = document.getElementById('swUpdStat');
  const btn = document.getElementById('swUpdBtn');
  if (!stat || !btn || !u) return;
  const busy = u.state === 'checking' || u.state === 'updating' || u.state === 'rebooting';
  btn.disabled = busy || u.parked === false;
  btn.textContent = u.state === 'rebooting' ? 'Rebooting...' : (busy ? 'Updating...' : 'Update Now');
  const sha = u.commit ? ` (${u.commit})` : '';
  if (u.message) stat.textContent = u.message;
  else if (u.parked === false) stat.textContent = `Shift to Park to update${sha}.`;
  else stat.textContent = `Ready${sha} · Auto-updates in Park every 2 min.`;
  if (busy && !swUpdTimer) {
    swUpdTimer = setInterval(refreshSwUpdate, 1500);
  } else if (!busy && swUpdTimer) {
    clearInterval(swUpdTimer);
    swUpdTimer = null;
  }
}

async function refreshSwUpdate() {
  try {
    const r = await fetch('/api/update', { cache: 'no-store' });
    if (r.ok) renderSwUpdate(await r.json());
  } catch (e) {}
}

async function triggerSwUpdate() {
  const stat = document.getElementById('swUpdStat');
  const btn = document.getElementById('swUpdBtn');
  if (btn) { btn.disabled = true; btn.textContent = 'Checking...'; }
  try {
    const r = await fetch('/api/update', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: '{}',
    });
    const j = await r.json().catch(() => ({}));
    if (!r.ok && stat) stat.textContent = j.error || 'Could not start update';
    else renderSwUpdate(j);
  } catch (e) {
    if (stat) stat.textContent = 'Connection error';
  }
  refreshSwUpdate();
}

function _activeTagInfo() {
  if (tagTarget) return tagTarget;
  return {
    lat: live.lat,
    lon: live.lon,
    heading_deg: live.heading_deg,
    road_name: live.road_name || '',
    gps_ok: !!live.gps_ok,
    speed_limit_mph: Number(live.speed_limit_mph || 0),
    speed_limit_source: live.speed_limit_source || '',
    personal_sign_id: live.personal_sign_id || '',
    age_s: 0,
  };
}

function syncResetOverrideBtn() {
  const rb = document.getElementById('rvResetOverrideBtn');
  if (!rb) return;
  const info = _activeTagInfo();
  const canReset = info.speed_limit_source === 'personal' && !!info.personal_sign_id;
  rb.style.display = canReset ? 'block' : 'none';
  const grid = document.getElementById('rvSpdGrid');
  if (grid) {
    grid.querySelectorAll('.spd-btn').forEach(btn => {
      btn.classList.toggle('current', Number(btn.dataset.mph) === Number(info.speed_limit_mph || 0));
    });
  }
}

function openTagForCurrent() {
  tagTarget = null;
  const ttl = document.getElementById('rvTagTitle');
  if (ttl) ttl.textContent = live.road_name ? `Tag: ${live.road_name}` : 'Tag Speed Limit';
  toggleTagSheet(true);
}

function openTagForRow(row) {
  tagTarget = {
    lat: row.lat,
    lon: row.lon,
    heading_deg: row.heading_deg,
    road_name: row.road_name || '',
    gps_ok: true,
    speed_limit_mph: Number(row.speed_limit_mph || 0),
    speed_limit_source: row.speed_limit_source || '',
    personal_sign_id: row.personal_sign_id || '',
    age_s: Number(row.age_s || 0),
    dist_back_mi: Number(row.dist_back_mi || 0),
    fromTimeline: true,
  };
  const ttl = document.getElementById('rvTagTitle');
  if (ttl) {
    const roadLbl = row.road_name || `${Number(row.lat).toFixed(4)}, ${Number(row.lon).toFixed(4)}`;
    ttl.textContent = `Correct: ${roadLbl} · ${formatTlAge(Number(row.age_s || 0))}`;
  }
  toggleTagSheet(true);
}

function toggleTagSheet(force) {
  const el = document.getElementById('rvTagSheet');
  const open = typeof force === 'boolean' ? force : !el.classList.contains('open');
  el.classList.toggle('open', open);
  if (open) syncResetOverrideBtn();
  else tagTarget = null;
}

async function resetCurrentSignOverride() {
  const info = _activeTagInfo();
  if (!info.personal_sign_id) return;
  const r = await fetch('/api/signs/' + encodeURIComponent(info.personal_sign_id), { method: 'DELETE' });
  if (r.ok) {
    toggleTagSheet(false);
    refreshSigns();
    fetchTimeline();
    pollOnce();
    toast('Override removed — back to TomTom');
  } else {
    toast('Reset failed');
  }
}

function renderTimeline(rows) {
  const list = document.getElementById('tlList');
  if (!list) return;
  if (!Array.isArray(rows) || !rows.length) {
    tlRowEls.clear();
    if (!list.querySelector('.tl-empty')) {
      list.innerHTML = '<div class="tl-empty">Drive to build your speed timeline — or tap the sign above to tag here.</div>';
    }
    return;
  }
  const emptyEl = list.querySelector('.tl-empty');
  if (emptyEl) emptyEl.remove();

  const seenIds = new Set();
  rows.forEach((row, idx) => {
    const id = String(row.id);
    seenIds.add(id);
    let el = tlRowEls.get(id);
    if (!el) {
      el = document.createElement('button');
      el.type = 'button';
      el.className = 'tl-row';
      el.innerHTML =
        '<div class="tl-row-main">' +
          '<div class="tl-row-top"><span class="tl-road"></span><span class="tl-now" style="display:none">Now</span></div>' +
          '<div class="tl-meta"></div>' +
        '</div>' +
        '<div class="tl-row-right">' +
          '<div class="tl-sign"><small></small><span></span></div>' +
          '<span class="tl-chev">&#8250;</span>' +
        '</div>';
      el._roadEl = el.querySelector('.tl-road');
      el._nowEl = el.querySelector('.tl-now');
      el._metaEl = el.querySelector('.tl-meta');
      el._signEl = el.querySelector('.tl-sign');
      el._signLbl = el._signEl.querySelector('small');
      el._signVal = el._signEl.querySelector('span');
      el.onclick = () => { if (el._rowData) openTagForRow(el._rowData); };
      tlRowEls.set(id, el);
    }
    el._rowData = row;
    const roadTxt = row.road_name || `${Number(row.lat).toFixed(4)}, ${Number(row.lon).toFixed(4)}`;
    if (el._roadEl.textContent !== roadTxt) el._roadEl.textContent = roadTxt;

    const isNow = idx === 0 && Number(row.age_s || 0) <= 15;
    el._nowEl.style.display = isNow ? 'inline-block' : 'none';

    const parts = [];
    if (!isNow) parts.push(formatTlAge(Number(row.age_s || 0)));
    const distMi = Number(row.dist_back_mi || 0);
    if (distMi >= 0.08) parts.push(`${distMi.toFixed(1)} mi back`);
    if (row.v_ego_mph != null && Number(row.v_ego_mph) >= 1) parts.push(`${Math.round(row.v_ego_mph)} mph`);
    if (Number(row.v_cruise_mph || 0) > 0) parts.push(`Set ${Math.round(row.v_cruise_mph)}`);
    const metaTxt = parts.length ? parts.join(' · ') : 'Parked';
    if (el._metaEl.textContent !== metaTxt) el._metaEl.textContent = metaTxt;

    const isPers = row.speed_limit_source === 'personal';
    el._signEl.classList.toggle('personal', isPers);
    const lblTxt = isPers ? 'MY' : 'LIMIT';
    const valTxt = Number(row.speed_limit_mph || 0) > 0 ? String(row.speed_limit_mph) : '--';
    if (el._signLbl.textContent !== lblTxt) el._signLbl.textContent = lblTxt;
    if (el._signVal.textContent !== valTxt) el._signVal.textContent = valTxt;

    const curChild = list.children[idx];
    if (curChild !== el) list.insertBefore(el, curChild || null);
  });

  Array.from(tlRowEls.keys()).forEach(id => {
    if (!seenIds.has(id)) {
      const old = tlRowEls.get(id);
      if (old && old.parentNode) old.remove();
      tlRowEls.delete(id);
    }
  });
}

async function fetchTimeline() {
  if (currentView !== 'dashboard') return;
  try {
    const r = await fetch('/api/timeline', { cache: 'no-store' });
    if (!r.ok) return;
    const rows = await r.json();
    renderTimeline(rows);
  } catch (e) {}
}

function recenterCam() {
  if (rvInstance) rvInstance.recenter();
}

async function ensureRealityView() {
  if (rvInstance || rvLoading) return;
  rvLoading = true;
  try {
    const mod = await import('/static/reality_view.js');
    const canvas = document.getElementById('rvCanvas');
    rvInstance = new mod.RealityView(canvas, {
      theme: rvTheme,
      demoMode: rvDemo,
      demoBlinker: rvDemoBlinker,
      demoAlert: rvDemoAlert,
      leadTagEl: document.getElementById('rvLeadTag'),
      onCameraStateChange: (orbited) => {
        document.getElementById('rvRecenter').style.display = orbited ? 'inline-block' : 'none';
      },
    });
    if (latestVisionDets.length) rvInstance.setVisionDetections(latestVisionDets);
    if (currentView === 'reality' || currentView === 'split') rvInstance.start();
  } catch (e) {
    toast('3D load error: ' + e.message);
  } finally {
    rvLoading = false;
  }
}

async function ensureARView() {
  if (arInstance || arLoading) return;
  arLoading = true;
  try {
    const mod = await import('/static/ar_view.js');
    arInstance = new mod.ARView(
      document.getElementById('arCanvas'),
      document.getElementById('arVideo'),
      { camera: cam, theme: rvTheme, demoMode: rvDemo, demoBlinker: rvDemoBlinker, demoAlert: rvDemoAlert, calYaw: arCal.yaw, calPitch: arCal.pitch }
    );
    if (latestVisionDets.length) arInstance.setVisionDetections(latestVisionDets);
    if (currentView === 'ar' || currentView === 'split') arInstance.start();
  } catch (e) {
    toast('AR load error: ' + e.message);
  } finally {
    arLoading = false;
  }
}

function setView(v) {
  currentView = (v === 'reality' || v === 'ar' || v === 'split') ? v : 'dashboard';
  lsSet('pacifica_view', currentView);
  const isReal = currentView === 'reality';
  const isAr = currentView === 'ar';
  const isSplit = currentView === 'split';
  document.body.classList.toggle('view-dashboard', currentView === 'dashboard');
  document.body.classList.toggle('view-reality', isReal);
  document.body.classList.toggle('view-ar', isAr);
  document.body.classList.toggle('view-split', isSplit);
  ['1','2','3'].forEach(n => {
    document.getElementById('segDash' + n).classList.toggle('active', currentView === 'dashboard');
    document.getElementById('segReal' + n).classList.toggle('active', isReal);
    document.getElementById('segAr' + n).classList.toggle('active', isAr);
    const sb = document.getElementById('segSplit' + n);
    if (sb) sb.classList.toggle('active', isSplit);
  });
  document.getElementById('rvDemoBtn').classList.toggle('on', rvDemo);
  document.getElementById('arDemoBtn').classList.toggle('on', rvDemo);
  applyThemeUI();
  if (isReal) {
    if (arInstance) arInstance.stop();
    if (pc && !document.getElementById('rvPip').classList.contains('open')) {
      stopStream();
    }
    ensureRealityView().then(() => {
      if (rvInstance) { rvInstance.resize(); rvInstance.start(); }
    });
  } else if (isAr) {
    if (rvInstance) rvInstance.stop();
    ensureARView().then(() => {
      if (arInstance) { arInstance.setCamera(cam); arInstance.resize(); arInstance.start(); }
    });
    if (!rvDemo && !pc && !streamStarting) startStream();
  } else if (isSplit) {
    ensureRealityView().then(() => {
      if (rvInstance) { rvInstance.resize(); rvInstance.start(); }
    });
    ensureARView().then(() => {
      if (arInstance) { arInstance.setCamera(cam); arInstance.resize(); arInstance.start(); }
    });
    if (!rvDemo && !pc && !streamStarting) startStream();
  } else {
    if (rvInstance) rvInstance.stop();
    if (arInstance) arInstance.stop();
    toggleTagSheet(false);
    toggleTripDrawer(false);
  }
  syncArStartOverlay();
  restartPoller();
}

function updateRealityHUD(d) {
  const spd = d.v_ego_mph != null ? Math.round(d.v_ego_mph) : '--';
  document.getElementById('rvSpd').textContent = spd;
  document.getElementById('rvMax').textContent = d.v_cruise_mph > 0 ? d.v_cruise_mph : '--';
  document.getElementById('rvSlim').textContent = d.speed_limit_mph > 0 ? d.speed_limit_mph : '--';
  document.getElementById('rvSlimSrc').textContent = d.speed_limit_source === 'personal' ? 'MY SIGN' : 'LIMIT';
  document.getElementById('rvRoad').textContent = d.road_name || (d.gps_ok ? `${d.lat.toFixed(4)}, ${d.lon.toFixed(4)}` : 'Pacifica Hybrid');

  const g = (d.gear || 'P').toUpperCase();
  ['P','R','N','D'].forEach(k => document.getElementById('g' + k).classList.toggle('on', g === k));
  applyWheelState('rvWheel', d);
  const er = document.getElementById('rvEvRamp');
  if (er) er.classList.toggle('on', !!d.ev_ramp_active);
  updateCurvePills(d);
  updateAlertBanner('rvBanner', d);

  // Tesla bidirectional Regen (0..30%) / Power (30..100%)
  const kw = d.hv_kw;
  const soc = d.ev_soc_pct;
  const rpm = d.engine_rpm || 0;
  const pad = !!d.brake_pad;
  const fill = document.getElementById('rvPwrFill');
  const txt = document.getElementById('rvPwrTxt');
  const socTxt = soc != null ? `${soc}%` : '--%';
  if (kw == null) {
    fill.style.left = '30%'; fill.style.width = '0%';
    txt.textContent = `STANDBY · ${socTxt}`;
  } else {
    const kwi = Math.round(kw);
    if (rpm >= 400) {
      fill.style.left = '30%'; fill.style.width = '70%'; fill.style.background = '#ef4444';
      txt.textContent = `V6 ${rpm} rpm · ${socTxt}`;
    } else if (kw < -0.5) {
      const w = Math.min(30, (Math.abs(kw) / 40) * 30);
      fill.style.left = `${30 - w}%`; fill.style.width = `${w}%`;
      const isIdlePark = g === 'P' && Number(d.v_ego_mph || 0) < 1.0;
      const modeLbl = isIdlePark ? (kw < -3.5 ? 'CHG' : 'IDLE') : (pad ? 'PAD' : 'REGEN');
      fill.style.background = isIdlePark ? (kw < -3.5 ? '#22c55e' : '#38bdf8') : (pad ? '#f97316' : '#22c55e');
      txt.textContent = `${modeLbl === 'CHG' ? Math.abs(kwi) : kwi} kW ${modeLbl} · ${socTxt}`;
    } else {
      const w = Math.min(70, (Math.max(0, kw) / 75) * 70);
      fill.style.left = '30%'; fill.style.width = `${w}%`;
      fill.style.background = kw >= 50 ? '#fbbf24' : '#38bdf8';
      const hr = Math.max(0, Math.round(70 - kw));
      txt.textContent = kw >= 50 ? `HEADROOM ${hr} kW · ${socTxt}` : `${kwi} kW EV · ${socTxt}`;
    }
  }
}

function applyLiveData(d) {
  live = d;
  const connEl = document.getElementById('conn');
  connEl.textContent = 'LIVE';
  connEl.className = 'conn-pill online';
  connEl.style.background = '';
  document.getElementById('road').textContent = d.road_name || (d.gps_ok ? `${d.lat.toFixed(4)}, ${d.lon.toFixed(4)}` : 'Waiting for GPS');
  document.getElementById('spd').textContent = d.v_ego_mph != null ? Math.round(d.v_ego_mph) : '--';
  const gDash = (d.gear || 'P').toUpperCase();
  ['P','R','N','D'].forEach(k => {
    const gel = document.getElementById('dg' + k);
    if (gel) gel.classList.toggle('on', gDash === k);
  });
  document.getElementById('vset').textContent = d.v_cruise_mph > 0 ? d.v_cruise_mph : '--';
  const engEl = document.getElementById('engState');
  engEl.textContent = d.engaged ? 'Engaged' : 'Standby';
  engEl.classList.toggle('on', !!d.engaged);
  document.getElementById('slim').textContent = d.speed_limit_mph > 0 ? d.speed_limit_mph : '--';
  const isPers = d.speed_limit_source === 'personal';
  document.getElementById('slimSrc').textContent = isPers ? 'MY' : 'LIMIT';
  const sbEl = document.getElementById('slimBadge');
  if (sbEl) sbEl.classList.toggle('personal', isPers);
  document.getElementById('gpsStat').textContent = d.gps_ok ? `hdg ${Math.round(d.heading_deg || 0)} deg` : 'No GPS';

  const kw = d.hv_kw;
  const soc = d.ev_soc_pct;
  const rpm = d.engine_rpm || 0;
  const pad = !!d.brake_pad;
  document.getElementById('soc').textContent = soc != null ? `${soc}%` : '--%';
  const rngEl = document.getElementById('dashRange');
  if (rngEl) rngEl.textContent = soc != null ? `· ~${Math.round(soc * 0.32)} mi` : '';
  const badge = document.getElementById('hvBadge');
  const bar = document.getElementById('hvBar');
  if (kw == null) {
    badge.textContent = 'NO CAN';
    badge.style.background = '';
    badge.style.color = '';
    document.getElementById('hvText').textContent = '-- kW';
    bar.style.width = '0%';
  } else {
    const kwi = Math.round(kw);
    let col = '#007aff', bTxt = '#fff', txt = `EV ${kwi} kW`, pct = Math.max(0, kw) / 75 * 100;
    if (rpm >= 400) { col = '#ef4444'; bTxt = '#fff'; txt = `V6 ${rpm} rpm`; pct = 100; }
    else if (pad && kw <= 0) { col = '#f97316'; bTxt = '#fff'; txt = `${kwi} kW PAD`; pct = Math.abs(kw) / 45 * 100; }
    else if (kw < -0.5 && (d.gear || 'P').toUpperCase() === 'P' && Number(d.v_ego_mph || 0) < 1.0) {
      const isChg = kw < -3.5;
      col = isChg ? '#16a34a' : '#007aff';
      bTxt = '#fff';
      txt = isChg ? `${Math.abs(kwi)} kW CHG` : `${kwi} kW IDLE`;
      pct = Math.abs(kw) / 45 * 100;
    }
    else if (kw <= -2) { col = '#16a34a'; bTxt = '#fff'; txt = `${kwi} kW REGEN`; pct = Math.abs(kw) / 45 * 100; }
    else if (kw >= 50) { col = '#f59e0b'; bTxt = '#0f172a'; txt = `${kwi} kW HIGH`; }
    badge.textContent = txt;
    badge.style.background = col;
    badge.style.color = bTxt;
    bar.style.background = col;
    bar.style.width = `${Math.min(100, Math.max(0, pct))}%`;
    document.getElementById('hvText').textContent = `${kwi} kW · V6 threshold ~70 kW`;
  }

  const evB = document.getElementById('togEv');
  evB.textContent = `EV Ramp: ${d.ev_ramp_mode}`;
  evB.className = 'ctrl-tile' + (d.ev_ramp_mode === 'on' ? ' on' : '');
  const hudB = document.getElementById('togHud');
  hudB.textContent = `Hybrid HUD: ${d.hybrid_hud_mode}`;
  hudB.className = 'ctrl-tile' + (d.hybrid_hud_mode === 'on' ? ' on' : '');
  const adB = document.getElementById('togAutoDist');
  if (adB) {
    adB.textContent = `Auto Gap: ${d.auto_distance_mode || 'on'}`;
    adB.className = 'ctrl-tile' + ((d.auto_distance_mode || 'on') === 'on' ? ' on' : '');
  }
  const smB = document.getElementById('togSlaMode');
  if (smB) {
    const sm = d.sla_mode || 'assist';
    const smLbl = sm.charAt(0).toUpperCase() + sm.slice(1);
    smB.textContent = `SLA: ${smLbl}`;
    smB.className = 'ctrl-tile' + (sm === 'assist' ? ' on' : '');
  }
  const soB = document.getElementById('togSlaOff');
  if (soB) {
    const ov = Number(d.sla_offset_mph ?? 0);
    const isPct = d.sla_offset_unit === 'pct';
    soB.textContent = isPct ? `Offset: +${ov}%` : `Offset: +${ov}`;
    soB.className = 'ctrl-tile' + (ov > 0 ? ' on' : '');
  }
  document.getElementById('signCnt').textContent = d.signs_count;
  syncResetOverrideBtn();
  if (d.trip) updateTripUI(d.trip);
  if (rvDemoNav) {
    ensureNavEngine().then(ne => { if (ne) renderNavUI(ne.getDemoNav(d.ev_soc_pct)); });
  } else if (d.nav_dest) {
    syncNavDestination(d.nav_dest).then(() => {
      if (navEngine && navEngine.route && d.gps_ok) {
        navState = navEngine.updatePosition(d.lat, d.lon, d.ev_soc_pct);
        renderNavUI(navState);
      }
    });
  } else if (d.live_maneuver && d.live_maneuver.active) {
    navState = d.live_maneuver;
    renderNavUI(d.live_maneuver);
  } else if (navState) {
    navState = null;
    renderNavUI(null);
  }
  if (rvDemoCurveMph > 0) {
    d.curve_active = true;
    d.curve_speed_mph = rvDemoCurveMph;
  }

  if (audioChimes) audioChimes.processTelemetry(d);
  syncWakeLock(d);
  maybeAutoSwitchArCam(d);
  if (visionAI) visionAI.setSceneData((rvDemo && rvInstance) ? rvInstance.sceneData : ((rvDemo && arInstance) ? arInstance.sceneData : d));

  if (currentView === 'reality') {
    if (rvInstance) {
      rvInstance.updateScene(d);
      updateRealityHUD(rvDemo ? rvInstance.sceneData : d);
    } else {
      updateRealityHUD(d);
    }
  } else if (currentView === 'ar') {
    const ad = (rvDemo && arInstance) ? arInstance.sceneData : d;
    if (arInstance) arInstance.updateScene(d);
    updateArHUD(ad);
  } else if (currentView === 'split') {
    if (rvInstance) {
      rvInstance.updateScene(d);
      updateRealityHUD(rvDemo ? rvInstance.sceneData : d);
    } else {
      updateRealityHUD(d);
    }
    const ad = (rvDemo && arInstance) ? arInstance.sceneData : d;
    if (arInstance) arInstance.updateScene(d);
    updateArHUD(ad);
  }
}

function updateArHUD(d) {
  document.getElementById('arSpd').textContent = d.v_ego_mph != null ? Math.round(d.v_ego_mph) : '--';
  document.getElementById('arMax').textContent = d.v_cruise_mph > 0 ? d.v_cruise_mph : '--';
  document.getElementById('arSlim').textContent = d.speed_limit_mph > 0 ? d.speed_limit_mph : '--';
  document.getElementById('arSlimSrc').textContent = d.speed_limit_source === 'personal' ? 'MY SIGN' : 'LIMIT';
  document.getElementById('arRoad').textContent = d.road_name || (d.gps_ok ? `${d.lat.toFixed(4)}, ${d.lon.toFixed(4)}` : 'Pacifica Hybrid');
  const g = (d.gear || 'P').toUpperCase();
  ['P','R','N','D'].forEach(k => document.getElementById('ag' + k).classList.toggle('on', g === k));
  applyWheelState('arWheel', d);
  const er = document.getElementById('arEvRamp');
  if (er) er.classList.toggle('on', !!d.ev_ramp_active);
  updateCurvePills(d);
  updateAlertBanner('arBanner', d);
  const fill = document.getElementById('arPwrFill');
  const txt = document.getElementById('arPwrTxt');
  const kw = d.hv_kw, soc = d.ev_soc_pct, rpm = d.engine_rpm || 0, pad = !!d.brake_pad;
  const socTxt = soc != null ? `${soc}%` : '--%';
  if (kw == null) { fill.style.left = '30%'; fill.style.width = '0%'; txt.textContent = `STANDBY · ${socTxt}`; }
  else if (rpm >= 400) { fill.style.left = '30%'; fill.style.width = '70%'; fill.style.background = '#ef4444'; txt.textContent = `V6 ${rpm} rpm · ${socTxt}`; }
  else if (kw < -0.5) {
    const w = Math.min(30, (Math.abs(kw)/40)*30); fill.style.left = `${30-w}%`; fill.style.width = `${w}%`;
    const isIdlePark = g === 'P' && Number(d.v_ego_mph || 0) < 1.0;
    const modeLbl = isIdlePark ? (kw < -3.5 ? 'CHG' : 'IDLE') : (pad ? 'PAD' : 'REGEN');
    fill.style.background = isIdlePark ? (kw < -3.5 ? '#22c55e' : '#38bdf8') : (pad ? '#f97316' : '#22c55e');
    txt.textContent = `${modeLbl === 'CHG' ? Math.abs(Math.round(kw)) : Math.round(kw)} kW ${modeLbl} · ${socTxt}`;
  }
  else {
    const w = Math.min(70, (Math.max(0,kw)/75)*70);
    fill.style.left = '30%'; fill.style.width = `${w}%`; fill.style.background = kw>=50?'#fbbf24':'#38bdf8';
    const hr = Math.max(0, Math.round(70 - kw));
    txt.textContent = kw >= 50 ? `HEADROOM ${hr} kW · ${socTxt}` : `${Math.round(kw)} kW EV · ${socTxt}`;
  }
}

async function pollOnce() {
  try {
    const url = (currentView === 'reality' || currentView === 'ar' || currentView === 'split') ? '/api/scene' : '/api/live';
    const r = await fetch(url, {cache:'no-store'});
    const d = await r.json();
    applyLiveData(d);
  } catch (e) {
    const connEl = document.getElementById('conn');
    connEl.textContent = 'RETRYING';
    connEl.className = 'conn-pill offline';
    connEl.style.background = '';
  }
}

function pauseLiveUpdates() {
  if (sseSource) { sseSource.close(); sseSource = null; }
  clearInterval(pollTimer); pollTimer = null;
  clearInterval(tlTimer); tlTimer = null;
  clearTimeout(sseRetryTimer); sseRetryTimer = null;
  if (rvInstance) rvInstance.stop();
  if (arInstance) arInstance.stop();
  if (visionAI) visionAI.pause();
  releaseWakeLock();
}

function resumeLiveUpdates() {
  restartPoller();
  if ((currentView === 'reality' || currentView === 'split') && rvInstance) {
    rvInstance.resize();
    rvInstance.start();
  }
  if ((currentView === 'ar' || currentView === 'split') && arInstance) {
    arInstance.resize();
    arInstance.start();
  }
  if (visionAI && aiEnabled) visionAI.resume();
}

function restartPoller() {
  if (sseSource) { sseSource.close(); sseSource = null; }
  clearInterval(pollTimer); pollTimer = null;
  clearInterval(tlTimer); tlTimer = null;
  clearTimeout(sseRetryTimer); sseRetryTimer = null;
  const mode = (currentView === 'reality' || currentView === 'ar' || currentView === 'split') ? 'scene' : 'live';
  pollOnce();
  if (mode === 'live') {
    fetchTimeline();
    tlTimer = setInterval(fetchTimeline, 2000);
  }
  if (typeof EventSource !== 'undefined' && qs.get('poll') !== '1') {
    try {
      sseSource = new EventSource(`/api/stream?mode=${mode}`);
      sseSource.onmessage = ev => {
        try { applyLiveData(JSON.parse(ev.data)); } catch (e) {}
      };
      sseSource.onerror = () => {
        if (sseSource) { sseSource.close(); sseSource = null; }
        if (!pollTimer) pollTimer = setInterval(pollOnce, mode === 'scene' ? 140 : 500);
        if (!document.hidden && !sseRetryTimer) {
          sseRetryTimer = setTimeout(() => {
            sseRetryTimer = null;
            if (!document.hidden && !sseSource) restartPoller();
          }, 10000);
        }
      };
      return;
    } catch (e) {}
  }
  pollTimer = setInterval(pollOnce, mode === 'scene' ? 140 : 500);
}

async function saveClip() {
  try {
    const r = await fetch('/api/bookmark', {method:'POST', headers:{'Content-Type':'application/json'}, body:JSON.stringify({note:'manual'})});
    if (r.ok) toast('Clip bookmarked!');
    else toast('Bookmark failed');
  } catch (e) {
    toast('Bookmark failed');
  }
}

async function togglePip(force) {
  const pip = document.getElementById('rvPip');
  const open = typeof force === 'boolean' ? force : !pip.classList.contains('open');
  pip.classList.toggle('open', open);
  document.getElementById('rvCamBtn').classList.toggle('on', open);
  if (open && !pc) await startStream();
  else if (!open && pc && currentView === 'reality') await stopStream();
}

// Keep Reality & AR HUD numbers synced even when Demo animation runs smoothly
setInterval(() => {
  if ((currentView === 'reality' || currentView === 'split') && rvDemo && rvInstance) {
    updateRealityHUD(rvInstance.sceneData);
  }
  if ((currentView === 'ar' || currentView === 'split') && rvDemo && arInstance) {
    updateArHUD(arInstance.sceneData);
  }
}, 200);

async function tagSpeed(mph, snap = null) {
  let src = live;
  if (snap) {
    if (snap.gps_ok) src = snap;
    else if (live.gps_ok && (Date.now() - snap.seenAt) < 15000) src = live;
    else { toast('No GPS lock when sign was seen'); return; }
  } else if (!live.gps_ok) {
    toast('No live GPS lock yet');
    return;
  }
  const r = await fetch('/api/signs', {
    method:'POST',
    headers:{'Content-Type':'application/json'},
    body: JSON.stringify({speed_mph:mph, lat:src.lat, lon:src.lon, heading_deg:src.heading_deg, road_name:src.road_name || ''})
  });
  const d = await r.json();
  if (r.ok) {
    let backMsg = `Saved ${mph} mph here`;
    if (snap && snap.fromTimeline) {
      const roadLbl = snap.road_name || 'segment';
      backMsg = `Saved ${mph} mph for ${roadLbl}`;
    } else if (snap && snap.lastDistMi >= 0.05) {
      backMsg = `Saved ${mph} mph (${snap.lastDistMi < 0.10 ? Math.round(snap.lastDistMi * 5280 / 50) * 50 + ' ft' : snap.lastDistMi.toFixed(1) + ' mi'} back)`;
    }
    toast(backMsg);
    refreshSigns();
    fetchTimeline();
    pollOnce();
  } else {
    toast(d.error || 'Save failed');
  }
}

async function toggleOpt(key) {
  const cur = key === 'ev_ramp'
    ? live.ev_ramp_mode
    : (key === 'auto_distance' ? (live.auto_distance_mode || 'on') : live.hybrid_hud_mode);
  const next = cur === 'on' ? 'off' : 'on';
  await fetch('/api/toggles', {method:'POST', headers:{'Content-Type':'application/json'}, body:JSON.stringify({[key]: next})});
  pollOnce();
  const label = key === 'ev_ramp' ? 'EV Ramp' : (key === 'auto_distance' ? 'Auto Gap' : 'Hybrid HUD');
  toast(`${label} -> ${next}`);
}

async function cycleSlaMode() {
  const order = ['assist', 'warn', 'info'];
  const cur = (live && live.sla_mode) || 'assist';
  const next = order[(order.indexOf(cur) + 1) % order.length];
  await fetch('/api/toggles', {method:'POST', headers:{'Content-Type':'application/json'}, body:JSON.stringify({sla_mode: next})});
  pollOnce();
  toast(`SLA Mode -> ${next}`);
}

async function cycleSlaOffset() {
  const order = [
    {v: 0, u: 'mph'},
    {v: 5, u: 'mph'},
    {v: 10, u: 'mph'},
    {v: 10, u: 'pct'},
  ];
  const curV = Number((live && live.sla_offset_mph) ?? 0);
  const curU = (live && live.sla_offset_unit === 'pct' && curV > 0) ? 'pct' : 'mph';
  const idx = order.findIndex(o => o.v === curV && o.u === curU);
  const next = order[(idx >= 0 ? idx + 1 : 0) % order.length];
  await fetch('/api/toggles', {method:'POST', headers:{'Content-Type':'application/json'}, body:JSON.stringify({sla_offset_mph: next.v, sla_offset_unit: next.u})});
  pollOnce();
  toast(next.u === 'pct' ? `SLA Offset -> +${next.v}%` : `SLA Offset -> +${next.v} mph`);
}

let garageState = 'unknown';
let garageConfirmAction = '';
let garageConfirmTimer = null;

function renderGarageTile() {
  const b = document.getElementById('togGarage');
  if (!b) return;
  if (garageConfirmAction) {
    b.textContent = garageConfirmAction === 'open' ? 'Tap to Open' : 'Tap to Close';
    b.className = 'ctrl-tile on';
    return;
  }
  const lbl = garageState === 'open' ? 'Open' : (garageState === 'closed' ? 'Closed' : (garageState === 'unconfigured' ? 'Off' : '--'));
  b.textContent = `Garage: ${lbl}`;
  b.className = 'ctrl-tile' + (garageState === 'open' ? ' on' : '');
}

async function refreshGarage() {
  try {
    const r = await fetch('/api/garage');
    const d = await r.json();
    garageState = d && d.state ? String(d.state).toLowerCase() : 'unknown';
  } catch (e) {
    garageState = 'unknown';
  }
  renderGarageTile();
}

async function tapGarage() {
  if (garageConfirmAction) {
    const act = garageConfirmAction;
    garageConfirmAction = '';
    if (garageConfirmTimer) { clearTimeout(garageConfirmTimer); garageConfirmTimer = null; }
    renderGarageTile();
    try {
      const r = await fetch('/api/garage', {method:'POST', headers:{'Content-Type':'application/json'}, body:JSON.stringify({action: act})});
      const d = await r.json();
      if (d && d.ok) {
        garageState = d.state || (act === 'open' ? 'open' : 'closed');
        toast(`Garage -> ${garageState}`);
      } else {
        toast((d && (d.detail || d.error)) || 'Garage offline');
      }
    } catch (e) {
      toast('Garage offline');
    }
    renderGarageTile();
    return;
  }
  if (garageState === 'unknown' || garageState === 'unconfigured' || garageState === 'unavailable') {
    await refreshGarage();
    if (garageState !== 'open' && garageState !== 'closed') {
      toast('Mac Hub offline');
      return;
    }
  }
  garageConfirmAction = garageState === 'open' ? 'close' : 'open';
  renderGarageTile();
  if (garageConfirmTimer) clearTimeout(garageConfirmTimer);
  garageConfirmTimer = setTimeout(() => {
    garageConfirmAction = '';
    garageConfirmTimer = null;
    renderGarageTile();
  }, 4000);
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
    const info = document.createElement('span');
    const spd = document.createElement('strong');
    spd.textContent = `${s.speed_mph} mph`;
    info.appendChild(spd);
    info.appendChild(document.createTextNode(` \u00b7 ${s.road_name || (s.lat.toFixed(4) + ', ' + s.lon.toFixed(4))}`));
    div.appendChild(info);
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
  const changed = (cam !== name);
  cam = name;
  document.getElementById('camRoad').className = 'btn ' + (cam === 'road' ? 'on' : '');
  document.getElementById('camWide').className = 'btn ' + (cam === 'wideRoad' ? 'on' : '');
  document.getElementById('rvPipSwap').textContent = cam === 'road' ? 'Wide' : 'Road';
  updateArCamButtonLabel();
  if (arInstance) arInstance.setCamera(cam);
  if (pc && changed) {
    stopStream(false, true).then(() => {
      setTimeout(() => {
        if (!document.hidden && !streamUserStopped) startStream();
      }, 250);
    });
  }
}

async function toggleStream() {
  if (pc) {
    streamUserStopped = true;
    await stopStream(true);
  } else {
    streamUserStopped = false;
    streamRetryAttempt = 0;
    await startStream();
  }
}

function scheduleStreamReconnect() {
  if (streamRetryTimer || document.hidden || streamUserStopped || rvDemo) return;
  if (streamRetryAttempt >= 6) {
    toast('Camera lost — tap Live Cam to retry');
    syncArStartOverlay();
    return;
  }
  const delays = [1000, 2000, 3500, 5000, 8000, 8000];
  const delay = delays[Math.min(streamRetryAttempt, delays.length - 1)];
  streamRetryAttempt++;
  toast('Reconnecting live camera...');
  streamRetryTimer = setTimeout(async () => {
    streamRetryTimer = null;
    if (document.hidden || streamUserStopped || rvDemo || pc || streamStarting) return;
    if (currentView !== 'ar' && currentView !== 'split' && !document.getElementById('rvPip').classList.contains('open')) return;
    await startStream();
  }, delay);
}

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
  if (pc || streamStarting) return;
  if (streamRetryTimer) { clearTimeout(streamRetryTimer); streamRetryTimer = null; }
  streamStarting = true;
  const msg = document.getElementById('camMsg');
  const btn = document.getElementById('camToggle');
  const arBtn = document.getElementById('arLiveBtn');
  const vid = document.getElementById('video');
  msg.textContent = 'Starting webrtcd stream...';
  btn.textContent = 'Starting...';
  if (arBtn) arBtn.textContent = 'Starting...';
  syncArStartOverlay();
  const conn = new RTCPeerConnection({iceServers:[]});
  const isStale = () => (pc !== conn || document.hidden || streamUserStopped);
  try {
    pc = conn;
    conn.addTransceiver('video', {direction:'recvonly'});
    conn.onconnectionstatechange = () => {
      if (pc !== conn) return;
      const st = conn.connectionState;
      if (st === 'connected') {
        streamRetryAttempt = 0;
      } else if ((st === 'failed' || st === 'disconnected') && !document.hidden && !streamUserStopped && !rvDemo) {
        stopStream(false).then(() => scheduleStreamReconnect());
      }
    };
    conn.oniceconnectionstatechange = () => {
      if (pc !== conn) return;
      const ist = conn.iceConnectionState;
      if (ist === 'connected' || ist === 'completed') {
        streamRetryAttempt = 0;
      } else if (ist === 'failed' && !document.hidden && !streamUserStopped && !rvDemo) {
        stopStream(false).then(() => scheduleStreamReconnect());
      }
    };
    conn.ontrack = ev => {
      if (pc !== conn) return;
      const stream = ev.streams[0];
      vid.srcObject = stream; vid.style.display = 'block';
      const pipVid = document.getElementById('rvPipVideo');
      if (pipVid) pipVid.srcObject = stream;
      const arVid = document.getElementById('arVideo');
      if (arVid) { arVid.srcObject = stream; arVid.play().catch(()=>{}); }
      if (arBtn) { arBtn.classList.add('on'); arBtn.textContent = 'Stop Cam'; }
      msg.textContent = `Streaming ${cam}`;
      syncArStartOverlay();
    };
    const offer = await conn.createOffer();
    if (isStale()) { conn.close(); if (pc === conn) { pc = null; streamStarting = false; } return; }
    await conn.setLocalDescription(offer);
    if (isStale()) { conn.close(); if (pc === conn) { pc = null; streamStarting = false; } return; }
    await waitForIceComplete(conn, 2500);
    if (isStale()) { conn.close(); if (pc === conn) { pc = null; streamStarting = false; } return; }
    const resp = await fetch('/api/webrtc/start', {
      method:'POST',
      headers:{'Content-Type':'application/json'},
      body: JSON.stringify({sdp: conn.localDescription.sdp, camera: cam})
    });
    if (isStale()) {
      conn.close();
      if (pc === conn) { pc = null; streamStarting = false; }
      if (!pc) fetch('/api/webrtc/stop', {method:'POST'}).catch(()=>{});
      return;
    }
    const ans = await resp.json();
    if (!resp.ok) throw new Error(ans.error || 'webrtcd failed');
    if (isStale()) {
      conn.close();
      if (pc === conn) { pc = null; streamStarting = false; }
      if (!pc) fetch('/api/webrtc/stop', {method:'POST'}).catch(()=>{});
      return;
    }
    await conn.setRemoteDescription({type: ans.type, sdp: ans.sdp});
    if (isStale()) {
      conn.close();
      if (pc === conn) { pc = null; streamStarting = false; }
      if (!pc) fetch('/api/webrtc/stop', {method:'POST'}).catch(()=>{});
      return;
    }
    streamStarting = false;
    btn.textContent = 'Stop';
    btn.className = 'btn stop';
    syncArStartOverlay();
    if (pingTimer) clearInterval(pingTimer);
    pingTimer = setInterval(() => fetch('/api/webrtc/ping', {method:'POST'}).catch(()=>{}), 10000);
  } catch (e) {
    if (pc !== conn) {
      try { conn.close(); } catch (_) {}
      return;
    }
    streamStarting = false;
    msg.textContent = 'Stream error: ' + e.message;
    if (streamRetryAttempt >= 2) toast('Cam: ' + e.message);
    await stopStream(false);
    if (!document.hidden && !streamUserStopped && !rvDemo && (currentView === 'ar' || currentView === 'split')) {
      scheduleStreamReconnect();
    }
  }
}

async function stopStream(userInitiated = false, keepServerAlive = false) {
  streamStarting = false;
  if (streamRetryTimer) { clearTimeout(streamRetryTimer); streamRetryTimer = null; }
  if (userInitiated) streamUserStopped = true;
  clearInterval(pingTimer); pingTimer = null;
  if (pc) { pc.close(); pc = null; }
  document.getElementById('video').style.display = 'none';
  document.getElementById('video').srcObject = null;
  const pipVid = document.getElementById('rvPipVideo');
  if (pipVid) pipVid.srcObject = null;
  const arVid = document.getElementById('arVideo');
  if (arVid) arVid.srcObject = null;
  const arBtn = document.getElementById('arLiveBtn');
  if (arBtn) { arBtn.classList.remove('on'); arBtn.textContent = 'Live Cam'; }
  document.getElementById('rvPip').classList.remove('open');
  document.getElementById('rvCamBtn').classList.remove('on');
  const btn = document.getElementById('camToggle');
  btn.textContent = 'Start';
  btn.className = 'btn';
  syncArStartOverlay();
  if (!keepServerAlive) {
    await fetch('/api/webrtc/stop', {method:'POST'}).catch(()=>{});
  }
}

function stopStreamBeacon() {
  if (streamRetryTimer) { clearTimeout(streamRetryTimer); streamRetryTimer = null; }
  if (!pc) return;
  clearInterval(pingTimer); pingTimer = null;
  pc.close(); pc = null;
  document.getElementById('video').style.display = 'none';
  document.getElementById('video').srcObject = null;
  const pipVid = document.getElementById('rvPipVideo');
  if (pipVid) pipVid.srcObject = null;
  const arVid = document.getElementById('arVideo');
  if (arVid) arVid.srcObject = null;
  document.getElementById('arLiveBtn').classList.remove('on');
  document.getElementById('arLiveBtn').textContent = 'Live Cam';
  document.getElementById('rvPip').classList.remove('open');
  document.getElementById('rvCamBtn').classList.remove('on');
  const btn = document.getElementById('camToggle');
  btn.textContent = 'Start';
  btn.className = 'btn';
  try { navigator.sendBeacon('/api/webrtc/stop', '{}'); } catch (e) {}
}

window.addEventListener('pagehide', () => {
  stopStreamBeacon();
  pauseLiveUpdates();
});
document.addEventListener('visibilitychange', () => {
  if (document.visibilityState === 'hidden') {
    if (streamRetryTimer) { clearTimeout(streamRetryTimer); streamRetryTimer = null; }
    stopStreamBeacon();
    pauseLiveUpdates();
  } else {
    resumeLiveUpdates();
    syncArStartOverlay();
    const mp = document.getElementById('dashMorePanel');
    if (mp && mp.classList.contains('open')) refreshGarage();
    if ((currentView === 'ar' || currentView === 'split') && !rvDemo && !pc && !streamStarting && !streamUserStopped) {
      streamRetryAttempt = 0;
      setTimeout(() => {
        if (!document.hidden && !rvDemo && !pc && !streamStarting && !streamUserStopped && (currentView === 'ar' || currentView === 'split')) {
          startStream();
        }
      }, 350);
    }
  }
});

updateSoundButtons();
updateArCamButtonLabel();
if (soundEnabled) {
  ensureAudioChimes();
  const unlockOnGesture = () => {
    if (audioChimes && soundEnabled) audioChimes.unlock();
    window.removeEventListener('pointerdown', unlockOnGesture);
    window.removeEventListener('keydown', unlockOnGesture);
  };
  window.addEventListener('pointerdown', unlockOnGesture, { passive: true });
  window.addEventListener('keydown', unlockOnGesture, { passive: true });
}
setView(currentView);
refreshSigns();
if (rvDemoNav) {
  ensureNavEngine().then(ne => { if (ne) renderNavUI(ne.getDemoNav(74)); });
}
if (rvDemoCurveMph > 0) {
  updateCurvePills({ curve_active: true, curve_speed_mph: rvDemoCurveMph });
}
if (qs.get('trip') === '1') toggleTripDrawer(true);
if (aiEnabled) {
  setTimeout(() => toggleAI(true), 250);
}
if (rvDemoSignMph > 0) {
  maybePromptDetectedSign([{ label: 'speed sign', mph: rvDemoSignMph }]);
}
</script>
</body>
</html>
"""


class TripTracker:
  """Pure in-memory Pacifica PHEV trip coach & V6 start auto-logger (zero flash writes)."""

  def __init__(self) -> None:
    self._lock = threading.Lock()
    self._reset_locked()

  def _reset_locked(self) -> None:
    self._last_t: float | None = None
    self._parked_s: float = 0.0
    self._prev_v6: bool = False
    self._last_v6_event_t: float = -999.0
    self.trip_miles: float = 0.0
    self.ev_miles: float = 0.0
    self.v6_miles: float = 0.0
    self.regen_wh: float = 0.0
    self.regen_s: float = 0.0
    self.pad_s: float = 0.0
    self.peak_hv_kw: float = 0.0
    self.v6_events: list[dict[str, Any]] = []

  def reset(self) -> dict[str, Any]:
    with self._lock:
      self._reset_locked()
    return self.summary()

  def update(self, snap: dict[str, Any], now_t: float | None = None) -> dict[str, Any] | None:
    t = time.monotonic() if now_t is None else now_t
    v6_event: dict[str, Any] | None = None
    with self._lock:
      if self._last_t is None:
        self._last_t = t
        return None
      dt = min(3.5, max(0.0, t - self._last_t))
      self._last_t = t
      v_mph = float(snap.get("v_ego_mph") or 0.0)
      gear = str(snap.get("gear") or "P").upper()
      rpm = int(snap.get("engine_rpm") or 0)
      kw_raw = snap.get("hv_kw")
      kw = float(kw_raw) if kw_raw is not None else None
      soc = snap.get("ev_soc_pct")
      pad = bool(snap.get("brake_pad", False))

      if gear == "P" and v_mph < 0.5:
        self._parked_s += dt
        if self._parked_s > 600.0 and self.trip_miles > 0.05:
          self._reset_locked()
          self._last_t = t
      else:
        self._parked_s = 0.0

      if v_mph > 0.5:
        dm = (v_mph * dt) / 3600.0
        self.trip_miles += dm
        if rpm >= 400:
          self.v6_miles += dm
        else:
          self.ev_miles += dm

      if kw is not None:
        if kw > self.peak_hv_kw:
          self.peak_hv_kw = kw
        if kw < -0.5 and gear != "P" and v_mph > 0.5:
          if pad:
            self.pad_s += dt
          else:
            self.regen_s += dt
            self.regen_wh += (abs(kw) * 1000.0 * dt) / 3600.0

      v6_on = rpm >= 400
      if v6_on and not self._prev_v6 and (t - self._last_v6_event_t) >= 20.0:
        self._last_v6_event_t = t
        if kw is not None and kw >= 65.0:
          cause = "High Power (>=65 kW)"
        elif soc is not None and int(soc) <= 4:
          cause = "Low EV Battery"
        elif v_mph < 10.0:
          cause = "Cold/Cabin Heat"
        else:
          cause = "Hybrid Demand"
        v6_event = {
          "time": datetime.now(timezone.utc).astimezone().strftime("%H:%M:%S"),
          "v_ego_mph": round(v_mph, 1),
          "hv_kw": round(kw, 1) if kw is not None else None,
          "ev_soc_pct": soc,
          "cause": cause,
        }
        self.v6_events.append(v6_event)
        self.v6_events = self.v6_events[-10:]
      self._prev_v6 = v6_on
    return v6_event

  def summary(self) -> dict[str, Any]:
    with self._lock:
      ev_pct = round((self.ev_miles / self.trip_miles) * 100) if self.trip_miles > 0.05 else 100
      tot_bk = self.regen_s + self.pad_s
      regen_pct = round((self.regen_s / tot_bk) * 100) if tot_bk > 0.5 else 100
      return {
        "trip_miles": round(self.trip_miles, 2),
        "ev_miles": round(self.ev_miles, 2),
        "v6_miles": round(self.v6_miles, 2),
        "ev_pct": ev_pct,
        "regen_wh": round(self.regen_wh, 1),
        "regen_brake_pct": regen_pct,
        "peak_hv_kw": round(self.peak_hv_kw, 1),
        "v6_count": len(self.v6_events),
        "v6_events": list(self.v6_events),
      }


TIMELINE_MAX_ROWS = 60
TIMELINE_SPLIT_DIST_M = 400.0
TIMELINE_HEADING_SPLIT_DEG = 60.0
TIMELINE_MIN_MOVE_MPH = 3.0


class SpeedTimeline:
  """RAM-only rolling drive timeline grouping road/speed-limit segments for effortless retroactive correction."""

  def __init__(self, max_rows: int = TIMELINE_MAX_ROWS) -> None:
    self._lock = threading.Lock()
    self._max_rows = max_rows
    self._rows: list[dict[str, Any]] = []

  def reset(self) -> None:
    with self._lock:
      self._rows.clear()

  def update(self, snap: dict[str, Any], *, trip_miles: float = 0.0, now_epoch: float | None = None) -> None:
    if not snap.get("gps_ok"):
      return
    try:
      lat = float(snap["lat"])
      lon = float(snap["lon"])
    except Exception:
      return
    if abs(lat) < 1.0 and abs(lon) < 1.0:
      return

    t_now = time.monotonic() if now_epoch is None else float(now_epoch)
    road = str(snap.get("road_name") or "").strip()
    v_ego = round(float(snap.get("v_ego_mph") or 0.0), 1)
    v_cruise = int(round(float(snap.get("v_cruise_mph") or 0)))
    hdg = round(float(snap.get("heading_deg") or 0.0) % 360.0, 1)
    sl_mph = int(snap.get("speed_limit_mph") or 0)
    sl_src = str(snap.get("speed_limit_source") or "")
    base_mph = int(snap.get("resolved_speed_limit_mph") or snap.get("osm_speed_limit_mph") or 0)
    base_src = "map" if int(snap.get("resolved_speed_limit_mph") or 0) > 0 else ("osm" if int(snap.get("osm_speed_limit_mph") or 0) > 0 else "")
    if sl_src != "personal" and sl_mph > 0:
      base_mph = sl_mph
      base_src = sl_src

    with self._lock:
      start_new = not self._rows
      if not start_new:
        cur = self._rows[-1]
        cur_road = str(cur.get("road_name") or "").strip()
        if road and cur_road and road.lower() != cur_road.lower():
          start_new = True
        elif int(cur.get("speed_limit_mph") or 0) != sl_mph or str(cur.get("speed_limit_source") or "") != sl_src:
          start_new = True
        elif _haversine_m(float(cur["lat"]), float(cur["lon"]), lat, lon) >= TIMELINE_SPLIT_DIST_M:
          start_new = True
        elif v_ego >= TIMELINE_MIN_MOVE_MPH and _angular_diff_deg(float(cur["heading_deg"]), hdg) > TIMELINE_HEADING_SPLIT_DEG:
          start_new = True

      if start_new:
        self._rows.append({
          "id": uuid.uuid4().hex[:8],
          "road_name": road,
          "lat": round(lat, 6),
          "lon": round(lon, 6),
          "heading_deg": hdg,
          "hdg_locked": v_ego >= TIMELINE_MIN_MOVE_MPH,
          "v_ego_mph": v_ego,
          "v_cruise_mph": v_cruise,
          "speed_limit_mph": sl_mph,
          "speed_limit_source": sl_src,
          "base_speed_limit_mph": base_mph,
          "base_speed_limit_source": base_src,
          "started_at": t_now,
          "updated_at": t_now,
          "end_trip_miles": float(trip_miles),
        })
        if len(self._rows) > self._max_rows:
          self._rows = self._rows[-self._max_rows:]
      else:
        cur = self._rows[-1]
        if not cur.get("road_name") and road:
          cur["road_name"] = road
        if not cur.get("hdg_locked") and v_ego >= 5.0:
          cur["heading_deg"] = hdg
          cur["hdg_locked"] = True
        cur["v_ego_mph"] = v_ego
        if v_cruise > 0:
          cur["v_cruise_mph"] = v_cruise
        if base_mph > 0:
          cur["base_speed_limit_mph"] = base_mph
          cur["base_speed_limit_source"] = base_src
        cur["updated_at"] = t_now
        cur["end_trip_miles"] = float(trip_miles)

  def rows(
    self,
    *,
    sign_map_path: Path,
    cur_lat: float | None = None,
    cur_lon: float | None = None,
    cur_trip_miles: float = 0.0,
    now_epoch: float | None = None,
  ) -> list[dict[str, Any]]:
    t_now = time.monotonic() if now_epoch is None else float(now_epoch)
    with self._lock:
      snap_rows = [dict(r) for r in reversed(self._rows)]
    out: list[dict[str, Any]] = []
    for r in snap_rows:
      pers = None
      try:
        pers = lookup_personal_sign_entry(
          float(r["lat"]),
          float(r["lon"]),
          heading_deg=r.get("heading_deg"),
          road_name=str(r.get("road_name") or ""),
          path=sign_map_path,
        )
      except Exception:
        pers = None
      if pers is not None:
        sl_mph = int(pers["speed_mph"])
        sl_src = "personal"
        pers_id = str(pers.get("id") or "")
      else:
        sl_mph = int(r.get("base_speed_limit_mph") or 0)
        sl_src = str(r.get("base_speed_limit_source") or "")
        pers_id = ""
      if cur_trip_miles > 0.01 and float(r.get("end_trip_miles") or 0.0) <= cur_trip_miles:
        dist_back_mi = max(0.0, cur_trip_miles - float(r.get("end_trip_miles") or 0.0))
      elif cur_lat is not None and cur_lon is not None:
        dist_back_mi = _haversine_m(float(r["lat"]), float(r["lon"]), float(cur_lat), float(cur_lon)) / 1609.344
      else:
        dist_back_mi = 0.0
      out.append({
        "id": r["id"],
        "road_name": r.get("road_name") or "",
        "lat": r["lat"],
        "lon": r["lon"],
        "heading_deg": r["heading_deg"],
        "v_ego_mph": r["v_ego_mph"],
        "v_cruise_mph": r["v_cruise_mph"],
        "speed_limit_mph": sl_mph,
        "speed_limit_source": sl_src,
        "personal_sign_id": pers_id,
        "age_s": max(0, int(t_now - float(r["updated_at"]))),
        "dist_back_mi": round(dist_back_mi, 2),
      })
    return out


def _default_run_cmd(cmd: list[str], timeout: float = 15.0) -> subprocess.CompletedProcess[str]:
  return subprocess.run(cmd, capture_output=True, text=True, timeout=timeout, check=False)


def _default_reboot_fn() -> None:
  def _delayed_reboot() -> None:
    time.sleep(1.0)
    try:
      os.sync()
    except Exception:
      pass
    try:
      subprocess.Popen(["sudo", "reboot"])
    except Exception:
      pass
  threading.Thread(target=_delayed_reboot, name="pacifica-reboot", daemon=True).start()


class SoftwareUpdateManager:
  """Zero-touch parked auto-updater + 1-tap manual update trigger.

  Checks `git ls-remote` (~2 KB, safe on metered hotspot) every `poll_interval_s`
  while the vehicle is continuously parked/offroad for `park_hold_s`.
  Before rebooting, verifies `prebuilt` exists and changed `.py` files pass `py_compile`,
  rolling back cleanly with `git reset --hard <old_sha>` on any error.
  """

  def __init__(
    self,
    *,
    repo_dir: Path = Path("/data/openpilot"),
    branch: str = "pacifica-mici",
    remote: str = "origin",
    is_parked_fn: Callable[[], bool] | None = None,
    run_cmd: Callable[..., subprocess.CompletedProcess[str]] | None = None,
    reboot_fn: Callable[[], None] | None = None,
    poll_interval_s: float = 120.0,
    park_hold_s: float = 45.0,
    python_bin: str = "/usr/local/venv/bin/python",
  ) -> None:
    self.repo_dir = Path(repo_dir)
    self.branch = branch
    self.remote = remote
    self._is_parked_fn = is_parked_fn if is_parked_fn is not None else (lambda: False)
    self._run_cmd = run_cmd if run_cmd is not None else _default_run_cmd
    self._reboot_fn = reboot_fn if reboot_fn is not None else _default_reboot_fn
    self.poll_interval_s = float(poll_interval_s)
    self.park_hold_s = float(park_hold_s)
    self.python_bin = python_bin
    self._lock = threading.Lock()
    self._update_lock = threading.Lock()
    init_commit = ""
    if run_cmd is None and (self.repo_dir / ".git").exists():
      try:
        r = self._run_cmd(["git", "-C", str(self.repo_dir), "rev-parse", "--short", "HEAD"], timeout=5)
        if r.returncode == 0:
          init_commit = (r.stdout or "").strip()[:10]
      except Exception:
        pass
    self._status: dict[str, Any] = {
      "state": "idle",
      "commit": init_commit,
      "remote_commit": "",
      "message": f"Ready ({init_commit}) - auto-updates in Park" if init_commit else "Auto-updates in Park every 2 min.",
      "last_check_ts": 0.0,
      "error": "",
    }

  def is_parked(self) -> bool:
    try:
      return bool(self._is_parked_fn())
    except Exception:
      return False

  def status(self) -> dict[str, Any]:
    with self._lock:
      out = dict(self._status)
    out["parked"] = self.is_parked()
    return out

  def _set_status(self, **kwargs: Any) -> None:
    with self._lock:
      self._status.update(kwargs)

  def _rollback(self, old_sha: str) -> None:
    try:
      self._run_cmd(["git", "-C", str(self.repo_dir), "reset", "--hard", old_sha], timeout=15)
    except Exception:
      pass

  def _system_updater_busy(self) -> bool:
    try:
      from openpilot.common.params import Params
      ust = Params().get("UpdaterState")
      if isinstance(ust, (bytes, str)):
        ust_s = ust.decode("utf-8", errors="ignore").strip().lower() if isinstance(ust, bytes) else ust.strip().lower()
        return bool(ust_s and ust_s != "idle")
    except Exception:
      pass
    return False

  def check_and_update(self, manual: bool = False) -> dict[str, Any]:
    if not self._update_lock.acquire(blocking=False):
      return self.status()
    old_sha = ""
    merged = False
    try:
      if not self.is_parked():
        self._set_status(state="idle", error="Shift to PARK first")
        return self.status()

      if self._system_updater_busy():
        self._set_status(state="idle", message="System updater busy")
        return self.status()

      self._set_status(state="checking", error="", message="Checking GitHub...")
      rev = self._run_cmd(["git", "-C", str(self.repo_dir), "rev-parse", "HEAD"], timeout=10)
      if rev.returncode != 0:
        self._set_status(state="error", error="git rev-parse failed", message="Could not read local commit")
        return self.status()
      old_sha = (rev.stdout or "").strip()
      self._set_status(commit=old_sha[:7])

      ls = self._run_cmd(
        ["git", "-C", str(self.repo_dir), "ls-remote", "--heads", self.remote, self.branch],
        timeout=15,
      )
      now_ts = time.time()
      if ls.returncode != 0:
        self._set_status(state="error", error="check failed", message="Could not reach GitHub", last_check_ts=now_ts)
        return self.status()
      parts = (ls.stdout or "").strip().split()
      remote_sha = parts[0] if parts else ""
      if len(remote_sha) != 40:
        self._set_status(state="error", error="bad remote ref", message="Invalid branch response", last_check_ts=now_ts)
        return self.status()
      if remote_sha == old_sha:
        self._set_status(
          state="up_to_date",
          remote_commit=remote_sha[:7],
          message=f"Up to date ({old_sha[:7]})",
          last_check_ts=now_ts,
        )
        return self.status()

      self._set_status(
        state="updating",
        remote_commit=remote_sha[:7],
        message=f"Downloading {remote_sha[:7]}...",
        last_check_ts=now_ts,
      )
      fetch = self._run_cmd(
        ["git", "-C", str(self.repo_dir), "fetch", self.remote, f"{self.branch}:refs/remotes/{self.remote}/{self.branch}"],
        timeout=45,
      )
      if fetch.returncode != 0:
        self._set_status(state="error", error="fetch failed", message="Download failed")
        return self.status()

      if not self.is_parked():
        self._set_status(state="idle", error="Shift to PARK first", message="Aborted merge - shifted out of Park")
        return self.status()
      if self._system_updater_busy():
        self._set_status(state="idle", message="System updater busy")
        return self.status()

      merge = self._run_cmd(
        ["git", "-C", str(self.repo_dir), "merge", "--ff-only", "FETCH_HEAD"],
        timeout=20,
      )
      if merge.returncode != 0:
        self._set_status(state="error", error="merge failed", message="Fast-forward failed")
        return self.status()
      merged = True

      if not (self.repo_dir / "prebuilt").is_file():
        self._rollback(old_sha)
        merged = False
        self._set_status(state="error", error="prebuilt missing", message="prebuilt missing - rolled back")
        return self.status()

      diff = self._run_cmd(
        ["git", "-C", str(self.repo_dir), "diff", "--name-only", f"{old_sha}..HEAD"],
        timeout=15,
      )
      if diff.returncode != 0:
        self._rollback(old_sha)
        merged = False
        self._set_status(state="error", error="diff check failed", message="Diff check failed - rolled back")
        return self.status()
      _COMPILED_EXTS = (".cc", ".cpp", ".c", ".h", ".hpp", ".capnp", ".pyx", ".pxd", ".rs")
      _BUILD_NAMES = ("SConscript", "SConstruct", "Cargo.toml")
      changed_py = []
      for line in (diff.stdout or "").splitlines():
        rel = line.strip()
        if not rel:
          continue
        if rel.endswith(_COMPILED_EXTS) or Path(rel).name in _BUILD_NAMES:
          self._rollback(old_sha)
          merged = False
          self._set_status(state="error", error="compiled file changed", message="Non-Python change - rolled back")
          return self.status()
        if rel.endswith(".py"):
          fp = self.repo_dir / rel
          if fp.is_file():
            changed_py.append(str(fp))
      if changed_py:
        py_bin = self.python_bin if Path(self.python_bin).is_file() else sys.executable
        chk = self._run_cmd([py_bin, "-m", "py_compile", *changed_py], timeout=30)
        if chk.returncode != 0:
          self._rollback(old_sha)
          merged = False
          self._set_status(state="error", error="compile check failed", message="Compile check failed - rolled back")
          return self.status()

      try:
        (self.repo_dir / ".overlay_init").unlink(missing_ok=True)
      except Exception:
        pass
      try:
        staging_root = os.getenv("UPDATER_STAGING_ROOT", "/data/safe_staging")
        (Path(staging_root) / "finalized" / ".overlay_consistent").unlink(missing_ok=True)
      except Exception:
        pass
      try:
        from openpilot.common.params import Params
        Params().put_bool("UpdateAvailable", False)
      except Exception:
        pass
      try:
        os.sync()
      except Exception:
        pass

      if self.is_parked():
        self._set_status(
          state="rebooting",
          commit=remote_sha[:7],
          message=f"Updated to {remote_sha[:7]} - rebooting...",
        )
        self._reboot_fn()
      else:
        self._set_status(
          state="pending_reboot",
          commit=remote_sha[:7],
          message=f"Updated to {remote_sha[:7]} - applies next boot",
        )
      return self.status()
    except Exception as e:
      if merged and old_sha:
        self._rollback(old_sha)
      self._set_status(state="error", error=str(e)[:120], message="Update error")
      return self.status()
    finally:
      self._update_lock.release()

  def start_async_update(self, manual: bool = True) -> dict[str, Any]:
    if not self.is_parked():
      self._set_status(error="Shift to PARK first")
      return self.status()
    if self._update_lock.locked():
      return self.status()
    self._set_status(state="checking", error="", message="Checking GitHub...")
    threading.Thread(
      target=self.check_and_update,
      kwargs={"manual": manual},
      name="pacifica-sw-update",
      daemon=True,
    ).start()
    return self.status()

  def start_background_loop(self, stop_event: threading.Event) -> threading.Thread:
    def _loop() -> None:
      parked_since: float | None = None
      while not stop_event.is_set():
        now = time.monotonic()
        if self.is_parked():
          if parked_since is None:
            parked_since = now
          st = self.status()
          elapsed_park = now - parked_since
          since_check = time.time() - float(st.get("last_check_ts") or 0.0)
          if (
            elapsed_park >= self.park_hold_s
            and since_check >= self.poll_interval_s
            and st.get("state") not in ("pending_reboot", "rebooting", "checking", "updating")
          ):
            self.check_and_update(manual=False)
        else:
          parked_since = None
        stop_event.wait(2.0)

    th = threading.Thread(target=_loop, name="pacifica-auto-updater", daemon=True)
    th.start()
    return th


RIO_HUB_CONFIG_PATH = Path("/data/pacifica_rio_hub.json")
ROADTRIP_MODES = ("off", "roadtrip", "always")


def _rt_haversine_mi(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
  r_mi = 3958.7613
  p1, p2 = math.radians(lat1), math.radians(lat2)
  dp = math.radians(lat2 - lat1)
  dl = math.radians(lon2 - lon1)
  a = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
  return 2.0 * r_mi * math.asin(min(1.0, math.sqrt(a)))


class RoadTripBridge:
  """Forwards compact GPS+heading pings to the owner's Home Hub over Tailscale.

  Reads optional credentials from `config_path` (never logged or returned in
  status APIs). Zero network activity when unconfigured or mode == 'off'.
  """

  def __init__(
    self,
    config_path: Path = RIO_HUB_CONFIG_PATH,
    on_nav_fn: Callable[[dict[str, Any]], None] | None = None,
    last_nav_id_path: Path | None = None,
  ) -> None:
    self.config_path = Path(config_path)
    self._last_nav_id_path = Path(last_nav_id_path) if last_nav_id_path is not None else (self.config_path.parent / "pacifica_last_nav_id")
    self._on_nav_fn = on_nav_fn
    self._lock = threading.Lock()
    self._hub_url = ""
    self._token = ""
    self._proxy = ""
    self._mode = "roadtrip"
    self._last_ping_ts = 0.0
    self._last_ping_lat: float | None = None
    self._last_ping_lon: float | None = None
    self._last_gear = ""
    self._last_nav_id = self._load_last_nav_id()
    self._last_landmark: dict[str, Any] | None = None
    self._last_error = ""
    self._config_mtime_ns: int = -1
    self._load_config()

  def _load_last_nav_id(self) -> str:
    try:
      if self._last_nav_id_path.is_file():
        return self._last_nav_id_path.read_text(encoding="utf-8").strip()[:80]
    except Exception:
      pass
    return ""

  def _persist_last_nav_id(self, nid: str) -> None:
    try:
      tmp = self._last_nav_id_path.with_suffix(".tmp")
      tmp.write_text(str(nid).strip() + "\n", encoding="utf-8")
      tmp.replace(self._last_nav_id_path)
    except Exception:
      pass

  def _load_config(self) -> None:
    try:
      if not self.config_path.is_file():
        with self._lock:
          self._hub_url = ""
          self._token = ""
          self._proxy = ""
          self._config_mtime_ns = -1
        return
      mtime_ns = self.config_path.stat().st_mtime_ns
      if mtime_ns == self._config_mtime_ns:
        return
      data = json.loads(self.config_path.read_text(encoding="utf-8"))
      if not isinstance(data, dict):
        return
      with self._lock:
        self._hub_url = str(data.get("hub_url") or "").strip().rstrip("/")
        self._token = str(data.get("token") or "").strip()
        self._proxy = str(data.get("proxy") or "").strip()
        mode = str(data.get("mode") or "roadtrip").strip().lower()
        if mode in ROADTRIP_MODES:
          self._mode = mode
        self._config_mtime_ns = mtime_ns
    except Exception:
      pass

  def is_configured(self) -> bool:
    self._load_config()
    with self._lock:
      return bool(self._hub_url and self._token)

  def status(self) -> dict[str, Any]:
    self._load_config()
    with self._lock:
      return {
        "configured": bool(self._hub_url and self._token),
        "mode": self._mode,
        "last_ping_ts": self._last_ping_ts,
        "last_landmark": dict(self._last_landmark) if self._last_landmark else None,
        "last_error": self._last_error,
      }

  def set_mode(self, mode: str) -> dict[str, Any]:
    m = str(mode or "").strip().lower()
    if m not in ROADTRIP_MODES:
      raise ValueError("invalid mode")
    self._load_config()
    with self._lock:
      self._mode = m
      hub_url, token, proxy = self._hub_url, self._token, self._proxy
    if self.config_path.is_file():
      try:
        tmp = self.config_path.with_suffix(".tmp")
        tmp.write_text(json.dumps({
          "hub_url": hub_url, "token": token, "proxy": proxy, "mode": m,
        }, indent=2) + "\n", encoding="utf-8")
        try:
          os.chmod(tmp, 0o600)
        except Exception:
          pass
        tmp.replace(self.config_path)
        with self._lock:
          self._config_mtime_ns = self.config_path.stat().st_mtime_ns
      except Exception:
        pass
    return self.status()

  def send_ping(self, snap: dict[str, Any], force: bool = False) -> dict[str, Any]:
    with self._lock:
      hub_url, token, proxy, mode = self._hub_url, self._token, self._proxy, self._mode
    if not hub_url or not token:
      return self.status()
    if not force and mode == "off":
      return self.status()
    if not snap.get("gps_ok"):
      with self._lock:
        self._last_error = "no GPS fix"
      return self.status()
    payload = {
      "lat": round(float(snap.get("lat") or 0.0), 6),
      "lon": round(float(snap.get("lon") or 0.0), 6),
      "heading_deg": round(float(snap.get("heading_deg") or 0.0), 1),
      "v_ego_mph": round(float(snap.get("v_ego_mph") or 0.0), 1),
      "road_name": str(snap.get("road_name") or "")[:80],
      "gear": str(snap.get("gear") or "").upper(),
      "ev_soc_pct": snap.get("ev_soc_pct"),
      "mode": mode,
      "force": bool(force),
    }
    req = urllib.request.Request(
      f"{hub_url}/api/car/ping",
      data=json.dumps(payload).encode("utf-8"),
      headers={
        "Content-Type": "application/json",
        "Authorization": f"Bearer {token}",
      },
      method="POST",
    )
    opener = urllib.request.build_opener(
      urllib.request.ProxyHandler({"http": proxy, "https": proxy})
    ) if proxy else urllib.request.build_opener()
    try:
      with opener.open(req, timeout=5.0) as resp:
        res = json.loads(resp.read().decode("utf-8"))
      now_ts = time.time()
      with self._lock:
        self._last_ping_ts = now_ts
        self._last_ping_lat = payload["lat"]
        self._last_ping_lon = payload["lon"]
        self._last_gear = payload["gear"]
        self._last_error = ""
        if isinstance(res, dict) and isinstance(res.get("landmark"), dict):
          lm = res["landmark"]
          self._last_landmark = {
            "title": str(lm.get("title") or "")[:80],
            "dist_mi": lm.get("dist_mi"),
            "side": str(lm.get("side") or "ahead"),
          }
        nav_to_apply: dict[str, Any] | None = None
        if isinstance(res, dict) and isinstance(res.get("nav_dest"), dict):
          nd = res["nav_dest"]
          nid = str(nd.get("id") or "")
          if nid and nid != self._last_nav_id:
            self._last_nav_id = nid
            nav_to_apply = dict(nd)
      if nav_to_apply is not None:
        self._persist_last_nav_id(str(nav_to_apply.get("id") or ""))
        if self._on_nav_fn is not None:
          try:
            self._on_nav_fn(nav_to_apply)
          except Exception:
            pass
    except Exception as exc:
      with self._lock:
        self._last_error = type(exc).__name__
    return self.status()

  def _hub_request(self, method: str, endpoint: str, payload: dict[str, Any] | None = None, timeout: float = 5.0) -> dict[str, Any]:
    with self._lock:
      hub_url, token, proxy = self._hub_url, self._token, self._proxy
    if not hub_url or not token:
      return {"ok": False, "state": "unconfigured", "error": "hub not configured"}
    data = json.dumps(payload).encode("utf-8") if payload is not None else None
    headers = {"Authorization": f"Bearer {token}"}
    if data is not None:
      headers["Content-Type"] = "application/json"
    req = urllib.request.Request(f"{hub_url}{endpoint}", data=data, headers=headers, method=method)
    opener = urllib.request.build_opener(
      urllib.request.ProxyHandler({"http": proxy, "https": proxy})
    ) if proxy else urllib.request.build_opener()
    try:
      with opener.open(req, timeout=timeout) as resp:
        return json.loads(resp.read().decode("utf-8"))
    except Exception as exc:
      return {"ok": False, "state": "unavailable", "error": type(exc).__name__}

  def garage_status(self) -> dict[str, Any]:
    return self._hub_request("GET", "/api/car/garage", timeout=5.0)

  def garage_action(self, action: str) -> dict[str, Any]:
    act = str(action or "").strip().lower()
    if act not in ("open", "close", "toggle"):
      return {"ok": False, "error": "invalid action"}
    return self._hub_request("POST", "/api/car/garage", {"action": act}, timeout=8.0)

  def poll_nav(self) -> bool:
    """Pull active Apple Maps / Home Hub destination even when parked or tour guide is off."""
    res = self._hub_request("GET", "/api/car/nav", timeout=4.0)
    if not isinstance(res, dict) or not res.get("ok"):
      return False
    nd = res.get("nav_dest")
    if not isinstance(nd, dict):
      return False
    nid = str(nd.get("id") or "")
    if not nid:
      return False
    nav_to_apply: dict[str, Any] | None = None
    with self._lock:
      if nid != self._last_nav_id:
        self._last_nav_id = nid
        nav_to_apply = dict(nd)
    if nav_to_apply is not None:
      self._persist_last_nav_id(nid)
      if self._on_nav_fn is not None:
        try:
          self._on_nav_fn(nav_to_apply)
        except Exception:
          pass
      return True
    return False

  def start_background_loop(
    self,
    stop_event: threading.Event,
    get_snap_fn: Callable[[], dict[str, Any]],
  ) -> threading.Thread:
    def _loop() -> None:
      while not stop_event.is_set():
        stop_event.wait(15.0)
        if stop_event.is_set():
          break
        self._load_config()
        with self._lock:
          configured = bool(self._hub_url and self._token)
          mode = self._mode
          last_ts = self._last_ping_ts
          last_lat = self._last_ping_lat
          last_lon = self._last_ping_lon
          last_gear = self._last_gear
        if not configured:
          continue
        self.poll_nav()
        if mode == "off":
          continue
        try:
          snap = get_snap_fn()
        except Exception:
          continue
        if not snap.get("gps_ok"):
          continue
        now_ts = time.time()
        gear = str(snap.get("gear") or "").upper()
        spd = float(snap.get("v_ego_mph") or 0.0)
        parked_transition = (gear == "P" and last_gear != "P")
        moved_enough = False
        if last_lat is not None and last_lon is not None:
          moved_enough = _rt_haversine_mi(float(snap["lat"]), float(snap["lon"]), last_lat, last_lon) >= 0.8
        moving_due = spd >= 15.0 and ((now_ts - last_ts) >= 45.0 or moved_enough)
        if parked_transition or moving_due:
          self.send_ping(snap, force=False)

    th = threading.Thread(target=_loop, name="pacifica-roadtrip", daemon=True)
    th.start()
    return th


class CompanionState:
  def __init__(
    self,
    *,
    sign_map_path: Path = DEFAULT_SIGN_MAP_PATH,
    clips_path: Path = DEFAULT_CLIPS_PATH,
    ev_ramp_path: Path = EV_RAMP_MODE_PATH,
    hybrid_hud_path: Path = HYBRID_HUD_MODE_PATH,
    hybrid_shm_path: Path = HYBRID_HUD_SHM_PATH,
    auto_distance_path: Path = AUTO_DISTANCE_MODE_PATH,
    telemetry_fn: Callable[[], dict[str, Any]] | None = None,
    webrtc_start_fn: Callable[[str, str], dict[str, Any]] | None = None,
    webrtc_stop_fn: Callable[[], None] | None = None,
    bookmark_fn: Callable[[dict[str, Any]], None] | None = None,
    updater: SoftwareUpdateManager | None = None,
    roadtrip: RoadTripBridge | None = None,
    stop_event: threading.Event | None = None,
  ) -> None:
    self.sign_map_path = sign_map_path
    self.clips_path = clips_path
    self.ev_ramp_path = ev_ramp_path
    self.hybrid_hud_path = hybrid_hud_path
    self.hybrid_shm_path = hybrid_shm_path
    self.auto_distance_path = Path(auto_distance_path)
    self.stop_event = stop_event if stop_event is not None else threading.Event()
    self._telemetry_fn = telemetry_fn
    self._webrtc_start_fn = webrtc_start_fn
    self._webrtc_stop_fn = webrtc_stop_fn
    self._bookmark_fn = bookmark_fn
    self._lock = threading.Lock()
    self._wake_event = threading.Event()
    self._sla_cache_t = 0.0
    self._sla_cache_val: tuple[str, int, str] = ("assist", 5, "mph")
    self._last_live_req_t: float = 0.0
    self._last_scene_req_t: float = 0.0
    self._last_carstate_ts: float = 0.0
    self._file_cache: dict[str, tuple[float | None, Any]] = {}
    self._bookmark_pm: Any = None
    self.trip = TripTracker()
    self.timeline = SpeedTimeline()
    self.updater = updater if updater is not None else SoftwareUpdateManager(is_parked_fn=self.is_safely_parked)
    self.roadtrip = roadtrip if roadtrip is not None else RoadTripBridge(on_nav_fn=self._apply_remote_nav)
    self._nav_dest: dict[str, Any] | None = None
    self._live_maneuver: dict[str, Any] | None = None
    self._live_maneuver_t: float = 0.0
    self._snapshot: dict[str, Any] = {
      "v_ego_mph": None,
      "v_cruise_mph": 0,
      "engaged": False,
      "mads_enabled": False,
      "mads_active": False,
      "gear": "P",
      "steer_deg": 0.0,
      "a_target": 0.0,
      "should_stop": False,
      "green_light_alert": False,
      "lead_depart_alert": False,
      "ev_ramp_active": False,
      "assist_reason": "",
      "curve_active": False,
      "curve_speed_mph": 0,
      "curve_source": "",
      "left_blinker": False,
      "right_blinker": False,
      "left_blindspot": False,
      "right_blindspot": False,
      "brake_pressed": False,
      "gas_pressed": False,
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
    self._scene: dict[str, Any] = {
      "path": [],
      "lane_lines": [],
      "road_edges": [],
      "leads": [],
      "tracks": [],
      "calib": _default_calib_dict(),
    }
    self._webrtc_active = False
    self._webrtc_last_ping = 0.0
    self._sse_clients: list[threading.Event] = []

  def register_sse_client(self) -> threading.Event:
    ev = threading.Event()
    with self._lock:
      self._sse_clients.append(ev)
      while len(self._sse_clients) > MAX_SSE_CLIENTS:
        old = self._sse_clients.pop(0)
        old.set()
    return ev

  def unregister_sse_client(self, ev: threading.Event) -> None:
    with self._lock:
      try:
        self._sse_clients.remove(ev)
      except ValueError:
        pass

  def stop_all_sse_clients(self) -> None:
    with self._lock:
      for ev in self._sse_clients:
        ev.set()
      self._sse_clients.clear()

  def _read_cached(self, key: str, path: Path, loader: Callable[[], Any]) -> Any:
    try:
      mtime: float | None = path.stat().st_mtime
    except OSError:
      mtime = None
    with self._lock:
      cached = self._file_cache.get(key)
      if cached is not None and cached[0] == mtime:
        return cached[1]
    val = loader()
    with self._lock:
      self._file_cache[key] = (mtime, val)
    return val

  def invalidate_cache(self, *keys: str) -> None:
    with self._lock:
      if not keys:
        self._file_cache.clear()
      else:
        for k in keys:
          self._file_cache.pop(k, None)

  def touch_client(self, mode: str) -> None:
    now = time.monotonic()
    with self._lock:
      if mode == "scene":
        self._last_scene_req_t = now
        self._last_live_req_t = now
      else:
        self._last_live_req_t = now
    self._wake_event.set()

  def desired_poll_mode(self, now: float | None = None) -> tuple[str, float]:
    t = time.monotonic() if now is None else now
    with self._lock:
      if self._last_scene_req_t > 0.0 and (t - self._last_scene_req_t) <= 5.0:
        return ("scene", 0.1)
      if self._last_live_req_t > 0.0 and (t - self._last_live_req_t) <= 5.0:
        return ("live", 0.5)
    return ("idle", 2.0)

  def add_bookmark(self, note: str = "manual", *, publish_cereal: bool = True) -> dict[str, Any]:
    with self._lock:
      snap = dict(self._snapshot)
    entry: dict[str, Any] = {
      "id": uuid.uuid4().hex[:10],
      "timestamp": datetime.now(timezone.utc).astimezone().isoformat(timespec="seconds"),
      "lat": round(float(snap.get("lat") or 0.0), 6),
      "lon": round(float(snap.get("lon") or 0.0), 6),
      "heading_deg": round(float(snap.get("heading_deg") or 0.0), 1),
      "road_name": str(snap.get("road_name") or ""),
      "v_ego_mph": snap.get("v_ego_mph"),
      "hv_kw": snap.get("hv_kw"),
      "note": str(note or "manual")[:80],
    }
    try:
      with _FILE_IO_LOCK:
        rows: list[dict[str, Any]] = []
        if self.clips_path.is_file():
          loaded = json.loads(self.clips_path.read_text(encoding="utf-8"))
          if isinstance(loaded, list):
            rows = [r for r in loaded if isinstance(r, dict)]
        rows.append(entry)
        rows = rows[-100:]
        self.clips_path.parent.mkdir(parents=True, exist_ok=True)
        tmp = self.clips_path.with_suffix(".tmp")
        tmp.write_text(json.dumps(rows, indent=2) + "\n", encoding="utf-8")
        tmp.replace(self.clips_path)
    except Exception:
      pass
    if self._bookmark_fn is not None:
      self._bookmark_fn(entry)
    elif publish_cereal:
      try:
        import openpilot.cereal.messaging as messaging
        if self._bookmark_pm is None:
          self._bookmark_pm = messaging.PubMaster(["userBookmark"])
        msg = messaging.new_message("userBookmark", valid=True)
        self._bookmark_pm.send("userBookmark", msg)
      except Exception:
        pass
    return entry

  def _resolve_snap_speed_limit(self, snap: dict[str, Any]) -> None:
    personal_entry: dict[str, Any] | None = None
    if snap.get("gps_ok"):
      try:
        personal_entry = lookup_personal_sign_entry(
          float(snap["lat"]),
          float(snap["lon"]),
          heading_deg=snap.get("heading_deg"),
          road_name=str(snap.get("road_name") or ""),
          path=self.sign_map_path,
        )
      except Exception:
        personal_entry = None
    if personal_entry is not None:
      snap["speed_limit_mph"] = int(personal_entry["speed_mph"])
      snap["speed_limit_source"] = "personal"
      snap["personal_sign_id"] = str(personal_entry.get("id") or "")
    elif int(snap.get("resolved_speed_limit_mph") or 0) > 0:
      snap["speed_limit_mph"] = int(snap["resolved_speed_limit_mph"])
      snap["speed_limit_source"] = "map"
      snap["personal_sign_id"] = ""
    elif int(snap.get("osm_speed_limit_mph") or 0) > 0:
      snap["speed_limit_mph"] = int(snap["osm_speed_limit_mph"])
      snap["speed_limit_source"] = "osm"
      snap["personal_sign_id"] = ""
    elif int(snap.get("speed_limit_mph") or 0) > 0 and self._telemetry_fn is not None:
      snap["speed_limit_source"] = snap.get("speed_limit_source") or "osm"
      snap["personal_sign_id"] = ""
    else:
      snap["speed_limit_mph"] = 0
      snap["speed_limit_source"] = ""
      snap["personal_sign_id"] = ""

  def get_live(self, *, _touch: bool = True) -> dict[str, Any]:
    if _touch:
      self.touch_client("live")
    with self._lock:
      snap = dict(self._snapshot)
    if self._telemetry_fn is not None:
      try:
        snap.update(self._telemetry_fn())
      except Exception:
        pass
    self._resolve_snap_speed_limit(snap)
    snap["ev_ramp_mode"] = self._read_cached("ev_ramp", self.ev_ramp_path, lambda: read_ev_ramp_mode(self.ev_ramp_path))
    snap["hybrid_hud_mode"] = self._read_cached("hybrid_hud", self.hybrid_hud_path, lambda: read_hybrid_hud_mode(self.hybrid_hud_path))
    snap["auto_distance_mode"] = self._read_cached("auto_distance", self.auto_distance_path, lambda: read_auto_distance_mode(self.auto_distance_path))
    now_m = time.monotonic()
    if (now_m - self._sla_cache_t) >= 2.0:
      self._sla_cache_val = read_sla_settings_full()
      self._sla_cache_t = now_m
    snap["sla_mode"], snap["sla_offset_mph"], snap["sla_offset_unit"] = self._sla_cache_val
    snap["signs_count"] = self._read_cached("signs_count", self.sign_map_path, lambda: len(load_sign_map(self.sign_map_path)))
    snap["trip"] = self.trip.summary()
    with self._lock:
      snap["nav_dest"] = dict(self._nav_dest) if self._nav_dest is not None else None
    snap["live_maneuver"] = self.get_live_maneuver()
    return snap

  def get_timeline(self, now_epoch: float | None = None) -> list[dict[str, Any]]:
    with self._lock:
      snap = dict(self._snapshot)
    cur_lat = float(snap["lat"]) if snap.get("gps_ok") else None
    cur_lon = float(snap["lon"]) if snap.get("gps_ok") else None
    return self.timeline.rows(
      sign_map_path=self.sign_map_path,
      cur_lat=cur_lat,
      cur_lon=cur_lon,
      cur_trip_miles=float(self.trip.summary()["trip_miles"]),
      now_epoch=now_epoch,
    )

  def set_nav_dest(self, dest: dict[str, Any]) -> dict[str, Any]:
    with self._lock:
      self._nav_dest = dict(dest)
      out = dict(self._nav_dest)
    if out.get("lat") is not None and out.get("lon") is not None:
      try:
        from openpilot.common.params import Params
        param_obj: dict[str, Any] = {
          "latitude": float(out["lat"]),
          "longitude": float(out["lon"]),
          "place_name": str(out.get("name") or ""),
        }
        wps = _normalize_waypoints(out.get("waypoints"))
        if wps:
          param_obj["waypoints"] = [
            {"latitude": w["lat"], "longitude": w["lon"], "place_name": w["name"]}
            for w in wps
          ]
        Params().put("NavDestination", json.dumps(param_obj))
      except Exception:
        pass
    return out

  def _apply_remote_nav(self, nav: dict[str, Any]) -> None:
    dest = parse_maps_destination(nav)
    self.set_nav_dest(dest)

  def get_nav_dest(self) -> dict[str, Any]:
    with self._lock:
      return dict(self._nav_dest) if self._nav_dest is not None else {"active": False}

  def set_live_maneuver(self, maneuver: dict[str, Any], now_t: float | None = None) -> dict[str, Any]:
    t = time.monotonic() if now_t is None else now_t
    with self._lock:
      self._live_maneuver = dict(maneuver)
      self._live_maneuver_t = t
      return dict(self._live_maneuver)

  def get_live_maneuver(self, now_t: float | None = None) -> dict[str, Any] | None:
    t = time.monotonic() if now_t is None else now_t
    with self._lock:
      if self._live_maneuver is None:
        return None
      if (t - self._live_maneuver_t) > LIVE_MANEUVER_TTL_S:
        self._live_maneuver = None
        return None
      return dict(self._live_maneuver)

  def clear_nav_dest(self) -> None:
    with self._lock:
      self._nav_dest = None
      self._live_maneuver = None
      self._live_maneuver_t = 0.0
    try:
      from openpilot.common.params import Params
      Params().remove("NavDestination")
    except Exception:
      pass

  def is_safely_parked(self) -> bool:
    try:
      from openpilot.common.params import Params
      if not Params().get_bool("IsOnroad"):
        return True
    except Exception:
      pass
    with self._lock:
      cs_ts = self._last_carstate_ts
      snap = dict(self._snapshot)
    if cs_ts <= 0.0 or (time.monotonic() - cs_ts) > 6.0:
      return False
    gear = str(snap.get("gear") or "").upper()
    v_mph = float(snap.get("v_ego_mph") or 0.0)
    engaged = bool(snap.get("engaged"))
    return gear == "P" and v_mph < 0.5 and not engaged

  def update_snapshot(self, patch: dict[str, Any], scene_patch: dict[str, Any] | None = None) -> None:
    with self._lock:
      self._snapshot.update(patch)
      if "gear" in patch:
        self._last_carstate_ts = time.monotonic()
      snap_copy = dict(self._snapshot)
      if scene_patch is not None:
        self._scene.update(scene_patch)
    v6_ev = self.trip.update(snap_copy)
    self._resolve_snap_speed_limit(snap_copy)
    self.timeline.update(snap_copy, trip_miles=float(self.trip.summary()["trip_miles"]))
    if v6_ev is not None:
      try:
        self.add_bookmark(note=f"v6_start:{v6_ev['cause']}", publish_cereal=False)
      except Exception:
        pass

  def get_scene(self) -> dict[str, Any]:
    self.touch_client("scene")
    out = self.get_live(_touch=False)
    with self._lock:
      for k, v in self._scene.items():
        out[k] = v
    return out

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

    def setup(self) -> None:
      try:
        self.request.settimeout(15.0)
      except Exception:
        pass
      super().setup()

    def _send_bytes(self, code: int, body: bytes, content_type: str, *, cache: str = "no-store", encoding: str | None = None) -> None:
      self.send_response(code)
      self.send_header("Content-Type", content_type)
      self.send_header("Content-Length", str(len(body)))
      self.send_header("Cache-Control", cache)
      if encoding:
        self.send_header("Content-Encoding", encoding)
      self.end_headers()
      if self.command != "HEAD":
        self.wfile.write(body)

    def _send_json(self, obj: Any, code: int = 200) -> None:
      self._send_bytes(code, json.dumps(obj).encode("utf-8"), "application/json")

    def _read_json(self) -> dict[str, Any]:
      length = int(self.headers.get("Content-Length", 0))
      if length <= 0:
        return {}
      if length > MAX_JSON_BODY_BYTES:
        raise ValueError("payload too large")
      return json.loads(self.rfile.read(length).decode("utf-8"))

    def do_GET(self) -> None:
      parsed = urlparse(self.path)
      path = parsed.path
      if path in ("/", "/index.html"):
        self._send_bytes(200, INDEX_HTML.encode("utf-8"), "text/html; charset=utf-8")
      elif path == "/manifest.json":
        self._send_bytes(200, MANIFEST_JSON.encode("utf-8"), "application/manifest+json; charset=utf-8", cache="public, max-age=3600")
      elif path == "/icon.svg":
        self._send_bytes(200, ICON_SVG.encode("utf-8"), "image/svg+xml", cache="public, max-age=86400")
      elif path == "/api/live":
        self._send_json(state.get_live())
      elif path == "/api/scene":
        self._send_json(state.get_scene())
      elif path == "/api/stream":
        q = parse_qs(parsed.query)
        mode = q.get("mode", ["live"])[0]
        is_scene = (mode == "scene")
        interval_s = 0.1 if is_scene else 0.5
        max_events_raw = q.get("max_events", [None])[0]
        max_events = int(max_events_raw) if max_events_raw and max_events_raw.isdigit() else 0
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream; charset=utf-8")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Connection", "close")
        self.send_header("X-Accel-Buffering", "no")
        self.end_headers()
        client_stop = state.register_sse_client()
        sent = 0
        try:
          while not state.stop_event.is_set() and not client_stop.is_set():
            payload = state.get_scene() if is_scene else state.get_live()
            chunk = f"data: {json.dumps(payload)}\n\n".encode("utf-8")
            self.wfile.write(chunk)
            self.wfile.flush()
            sent += 1
            if max_events > 0 and sent >= max_events:
              break
            if client_stop.wait(interval_s) or state.stop_event.is_set():
              break
        except (BrokenPipeError, ConnectionResetError, OSError):
          pass
        finally:
          state.unregister_sse_client(client_stop)
      elif path == "/api/signs":
        self._send_json(load_sign_map(state.sign_map_path))
      elif path == "/api/timeline":
        self._send_json(state.get_timeline())
      elif path == "/api/trip":
        self._send_json(state.trip.summary())
      elif path == "/api/nav":
        self._send_json(state.get_nav_dest())
      elif path == "/api/update":
        self._send_json(state.updater.status())
      elif path == "/api/roadtrip":
        self._send_json(state.roadtrip.status())
      elif path == "/api/garage":
        self._send_json(state.roadtrip.garage_status())
      elif path == "/api/shortcut":
        live_now = state.get_live(_touch=False)
        tr = live_now.get("trip") or {}
        soc = live_now.get("ev_soc_pct")
        ev_pct = tr.get("ev_pct", 100)
        v6_cnt = tr.get("v6_count", 0)
        soc_txt = f"{soc} percent battery" if soc is not None else "battery reading pending"
        spoken = f"Pacifica ready. {soc_txt}. Last trip {ev_pct} percent EV with {v6_cnt} V6 starts."
        self._send_json({
          "spoken": spoken,
          "ev_soc_pct": soc,
          "ev_pct": ev_pct,
          "v6_count": v6_cnt,
        })
      elif path.startswith("/static/"):
        rel = path.removeprefix("/static/")
        if not rel or ".." in rel.split("/") or rel.startswith("/"):
          self._send_json({"error": "not found"}, 404)
          return
        base_dir = STATIC_DIR.resolve()
        target = (base_dir / rel).resolve()
        try:
          target.relative_to(base_dir)
        except ValueError:
          self._send_json({"error": "not found"}, 404)
          return
        ext_types = {
          ".js": "application/javascript; charset=utf-8",
          ".mjs": "application/javascript; charset=utf-8",
          ".glb": "model/gltf-binary",
          ".css": "text/css; charset=utf-8",
          ".md": "text/plain; charset=utf-8",
          ".json": "application/json; charset=utf-8",
        }
        ctype = ext_types.get(target.suffix.lower(), "application/octet-stream")
        cache_hdr = "no-store" if rel in ("reality_view.js", "ar_view.js", "audio_chimes.js", "vision_ai.js", "nav_engine.js") else "public, max-age=86400"
        if target.is_file():
          self._send_bytes(200, target.read_bytes(), ctype, cache=cache_hdr)
          return
        gz_target = target.with_name(target.name + ".gz")
        if gz_target.is_file():
          gz_bytes = gz_target.read_bytes()
          accept = self.headers.get("Accept-Encoding", "")
          if "gzip" in accept.lower():
            self._send_bytes(200, gz_bytes, ctype, cache=cache_hdr, encoding="gzip")
          else:
            self._send_bytes(200, gzip.decompress(gz_bytes), ctype, cache=cache_hdr)
          return
        self._send_json({"error": "not found"}, 404)
      else:
        self._send_json({"error": "not found"}, 404)

    def _is_cross_site_request(self) -> bool:
      sec_fetch = (self.headers.get("Sec-Fetch-Site") or "").strip().lower()
      if sec_fetch == "cross-site":
        return True
      origin = (self.headers.get("Origin") or "").strip()
      if origin:
        if origin.lower() == "null":
          return True
        origin_netloc = urlparse(origin).netloc.lower()
        host = (self.headers.get("Host") or "").strip().lower()
        if host and origin_netloc != host:
          return True
      return False

    def do_POST(self) -> None:
      path = urlparse(self.path).path
      if path != "/api/webrtc/stop" and self._is_cross_site_request():
        self._send_json({"error": "cross-site request blocked"}, 403)
        return
      if path in ("/api/signs", "/api/toggles", "/api/garage", "/api/nav/destination", "/api/nav/maneuver", "/api/webrtc/start", "/api/update", "/api/roadtrip"):
        ctype = (self.headers.get("Content-Type") or "").lower()
        if not ctype.startswith("application/json"):
          self._send_json({"error": "application/json required"}, 415)
          return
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
          state.invalidate_cache("signs_count")
          self._send_json(entry, 201)
        except Exception as e:
          self._send_json({"error": str(e)}, 400)
      elif path == "/api/bookmark":
        try:
          entry = state.add_bookmark(str(body.get("note") or "manual"))
          self._send_json(entry, 201)
        except Exception as e:
          self._send_json({"error": str(e)}, 500)
      elif path == "/api/trip/reset":
        self._send_json(state.trip.reset())
      elif path == "/api/nav/destination":
        try:
          dest = parse_maps_destination(body)
          self._send_json(state.set_nav_dest(dest), 201)
        except Exception as e:
          self._send_json({"error": str(e)}, 400)
      elif path == "/api/nav/maneuver":
        try:
          if body.get("maneuver_arrow") and body.get("next_street"):
            maneuver = {
              "active": True,
              "dest_name": str(body.get("dest_name") or body["next_street"])[:64],
              "maneuver_arrow": str(body["maneuver_arrow"])[:4],
              "next_dist_txt": str(body.get("next_dist_txt") or "NOW")[:24],
              "next_street": str(body["next_street"])[:64],
              "next_instruction": str(body.get("next_instruction") or body["next_street"])[:120],
              "app": str(body.get("app_id") or body.get("source") or "live"),
              "source": str(body.get("source") or "live"),
              "updated_at": datetime.now(timezone.utc).astimezone().isoformat(timespec="seconds"),
            }
          else:
            maneuver = parse_nav_notification(
              title=str(body.get("title") or ""),
              subtitle=str(body.get("subtitle") or ""),
              message=str(body.get("message") or ""),
              app_id=str(body.get("app_id") or ""),
              source=str(body.get("source") or "ancs"),
            )
          if maneuver is None:
            self._send_json({"ignored": True}, 200)
          else:
            self._send_json(state.set_live_maneuver(maneuver), 201)
        except Exception as e:
          self._send_json({"error": str(e)}, 400)
      elif path == "/api/toggles":
        if "ev_ramp" in body and body["ev_ramp"] in EV_RAMP_MODES:
          write_ev_ramp_mode(body["ev_ramp"], path=state.ev_ramp_path)
          state.invalidate_cache("ev_ramp")
        if "hybrid_hud" in body and body["hybrid_hud"] in HYBRID_HUD_MODES:
          write_hybrid_hud_mode(body["hybrid_hud"], path=state.hybrid_hud_path)
          state.invalidate_cache("hybrid_hud")
        if "auto_distance" in body and body["auto_distance"] in AUTO_DISTANCE_MODES:
          write_auto_distance_mode(body["auto_distance"], path=state.auto_distance_path)
          state.invalidate_cache("auto_distance")
        if "sla_mode" in body or "sla_offset_mph" in body:
          m_arg = str(body["sla_mode"]) if "sla_mode" in body else None
          o_arg = None
          if "sla_offset_mph" in body:
            try:
              o_arg = int(body["sla_offset_mph"])
            except (TypeError, ValueError):
              self._send_json({"error": "invalid sla_offset_mph"}, 400)
              return
          u_arg = str(body["sla_offset_unit"]) if "sla_offset_unit" in body else None
          write_sla_settings(mode=m_arg, offset_mph=o_arg, offset_unit=u_arg)
          state._sla_cache_val = read_sla_settings_full()
          state._sla_cache_t = time.monotonic()
        sla_m, sla_o, sla_u = state._sla_cache_val
        self._send_json({
          "ev_ramp": state._read_cached("ev_ramp", state.ev_ramp_path, lambda: read_ev_ramp_mode(state.ev_ramp_path)),
          "hybrid_hud": state._read_cached("hybrid_hud", state.hybrid_hud_path, lambda: read_hybrid_hud_mode(state.hybrid_hud_path)),
          "auto_distance": state._read_cached("auto_distance", state.auto_distance_path, lambda: read_auto_distance_mode(state.auto_distance_path)),
          "sla_mode": sla_m,
          "sla_offset_mph": sla_o,
          "sla_offset_unit": sla_u,
        })
      elif path == "/api/garage":
        self._send_json(state.roadtrip.garage_action(str(body.get("action") or "")))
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
      elif path == "/api/update":
        if not state.updater.is_parked():
          st = state.updater.status()
          st["error"] = "Shift to PARK first"
          self._send_json(st, 409)
          return
        st = state.updater.start_async_update(manual=True)
        self._send_json({"started": True, **st}, 202)
      elif path == "/api/roadtrip":
        if "mode" in body:
          try:
            st = state.roadtrip.set_mode(str(body["mode"]))
          except ValueError as e:
            self._send_json({"error": str(e)}, 400)
            return
          self._send_json(st)
          return
        if body.get("action") == "discover_now":
          if not state.roadtrip.is_configured():
            self._send_json({"error": "Not paired to Home Hub yet"}, 409)
            return
          st = state.roadtrip.send_ping(state.get_live(_touch=False), force=True)
          self._send_json(st)
          return
        self._send_json(state.roadtrip.status())
      else:
        self._send_json({"error": "not found"}, 404)

    def do_DELETE(self) -> None:
      if self._is_cross_site_request():
        self._send_json({"error": "cross-site request blocked"}, 403)
        return
      path = urlparse(self.path).path
      if path == "/api/nav":
        state.clear_nav_dest()
        self._send_json({"ok": True})
      elif path.startswith("/api/signs/"):
        sign_id = path.removeprefix("/api/signs/")
        if delete_sign(sign_id, path=state.sign_map_path):
          state.invalidate_cache("signs_count")
          self._send_json({"ok": True})
        else:
          self._send_json({"error": "not found"}, 404)
      else:
        self._send_json({"error": "not found"}, 404)

    def log_message(self, format: str, *args: object) -> None:  # noqa: A002
      pass

  return Handler


def _sample_xyz(xyzt: Any) -> list[list[float]]:
  xs = getattr(xyzt, "x", None)
  ys = getattr(xyzt, "y", None)
  zs = getattr(xyzt, "z", None)
  if xs is None or ys is None:
    return []
  n = min(len(xs), len(ys))
  if n == 0:
    return []
  nz = len(zs) if zs is not None else 0
  pts: list[list[float]] = []
  for idx in MODEL_SAMPLE_IDXS:
    if idx < n:
      z_val = round(float(zs[idx]), 2) if idx < nz else 0.0
      pts.append([round(float(xs[idx]), 2), round(float(ys[idx]), 2), z_val])
  if (n - 1) not in MODEL_SAMPLE_IDXS and n > 0:
    z_val = round(float(zs[n - 1]), 2) if (n - 1) < nz else 0.0
    pts.append([round(float(xs[n - 1]), 2), round(float(ys[n - 1]), 2), z_val])
  return pts


_sample_xy = _sample_xyz


def _telemetry_poller(state: CompanionState, stop_event: threading.Event) -> None:
  import openpilot.cereal.messaging as messaging
  from openpilot.common.constants import CV

  opt_svcs = [
    "gpsLocationExternal", "gpsLocation", "liveMapDataSP", "longitudinalPlan",
    "longitudinalPlanSP", "selfdriveStateSP",
    "modelV2", "radarState", "radarTracks", "extrinsicsCalibration",
    "deviceState", "narrowRoadCameraState",
  ]
  sm = messaging.SubMaster(
    ["carState", "selfdriveState"] + opt_svcs,
    ignore_alive=opt_svcs,
    ignore_avg_freq=opt_svcs,
    ignore_valid=opt_svcs,
  )
  cam_specs = {
    "road_f": DEFAULT_ROAD_FOCAL, "road_w": DEFAULT_CAM_WIDTH, "road_h": DEFAULT_CAM_HEIGHT,
    "wide_f": DEFAULT_WIDE_FOCAL, "wide_w": DEFAULT_CAM_WIDTH, "wide_h": DEFAULT_CAM_HEIGHT,
    "resolved": False,
  }
  def _read_hybrid_shm_patch() -> dict[str, Any]:
    try:
      hud = json.loads(state.hybrid_shm_path.read_text(encoding="utf-8"))
      if (time.monotonic() - float(hud.get("t", -999.0))) <= 1.5:
        return {
          "hv_kw": float(hud.get("kw", 0.0)),
          "ev_soc_pct": hud.get("soc"),
          "engine_rpm": int(hud.get("rpm", 0)),
          "brake_pad": bool(hud.get("pad", False)),
          "ev_ramp_active": bool(hud.get("ev_ramp", False)),
          "assist_reason": str(hud.get("assist_reason", "") or ""),
        }
    except Exception:
      pass
    return {
      "hv_kw": None,
      "engine_rpm": 0,
      "brake_pad": False,
      "ev_ramp_active": False,
      "assist_reason": "",
    }

  calib_seen_once = False
  while not stop_event.is_set():
    mode, sleep_s = state.desired_poll_mode()
    if mode == "idle":
      try:
        sm.update(0)
        idle_patch: dict[str, Any] = {}
        if sm.updated["carState"]:
          cs = sm["carState"]
          idle_patch["v_ego_mph"] = round(float(cs.vEgo) * CV.MS_TO_MPH, 1)
          idle_patch["v_cruise_mph"] = round(float(cs.vCruise) * CV.KPH_TO_MPH) if 0 < cs.vCruise < 250 else 0
          idle_patch["gear"] = _gear_label(cs.gearShifter)
        if sm.updated["selfdriveState"]:
          idle_patch["engaged"] = bool(sm["selfdriveState"].enabled)
        if sm.recv_frame["longitudinalPlanSP"] > 0:
          res = sm["longitudinalPlanSP"].speedLimit.resolver
          rv = bool(res.speedLimitValid or res.speedLimitLastValid)
          rr = float(res.speedLimit if res.speedLimitValid else res.speedLimitLast)
          idle_patch["resolved_speed_limit_mph"] = round(rr * CV.MS_TO_MPH) if (rv and rr > 0.0) else 0
        for svc in ("gpsLocationExternal", "gpsLocation"):
          if sm.recv_frame[svc] > 0 and sm[svc].hasFix:
            g = sm[svc]
            if not (abs(g.latitude) < 1.0 and abs(g.longitude) < 1.0):
              idle_patch["gps_ok"] = True
              idle_patch["lat"] = float(g.latitude)
              idle_patch["lon"] = float(g.longitude)
              idle_patch["heading_deg"] = float(g.bearingDeg)
            break
        if sm.recv_frame["liveMapDataSP"] > 0:
          lmd = sm["liveMapDataSP"]
          idle_patch["road_name"] = str(getattr(lmd, "roadName", "") or "")
          idle_patch["osm_speed_limit_mph"] = round(float(lmd.speedLimit) * CV.MS_TO_MPH) if lmd.speedLimitValid else 0
        idle_patch.update(_read_hybrid_shm_patch())
        if idle_patch:
          state.update_snapshot(idle_patch)
        state.check_webrtc_watchdog()
      except Exception:
        pass
      state._wake_event.clear()
      state._wake_event.wait(sleep_s)
      continue

    try:
      sm.update(0)
    except Exception:
      pass
    patch: dict[str, Any] = {}
    scene_patch: dict[str, Any] = {}
    v_ego_ms = float(sm["carState"].vEgo) if sm.recv_frame["carState"] > 0 else 0.0
    try:
      if sm.updated["carState"]:
        cs = sm["carState"]
        v_ego_ms = float(cs.vEgo)
        patch["v_ego_mph"] = round(v_ego_ms * CV.MS_TO_MPH, 1)
        patch["v_cruise_mph"] = round(float(cs.vCruise) * CV.KPH_TO_MPH) if 0 < cs.vCruise < 250 else 0
        patch["gear"] = _gear_label(cs.gearShifter)
        patch["steer_deg"] = round(float(cs.steeringAngleDeg), 1)
        patch["left_blinker"] = bool(cs.leftBlinker)
        patch["right_blinker"] = bool(cs.rightBlinker)
        patch["left_blindspot"] = bool(cs.leftBlindspot)
        patch["right_blindspot"] = bool(cs.rightBlindspot)
        patch["brake_pressed"] = bool(cs.brakePressed)
        patch["gas_pressed"] = bool(cs.gasPressed)
    except Exception:
      pass

    try:
      if sm.recv_frame["selfdriveState"] > 0:
        patch["engaged"] = bool(sm["selfdriveState"].enabled)
    except Exception:
      pass

    try:
      if sm.recv_frame["selfdriveStateSP"] > 0:
        mads = sm["selfdriveStateSP"].mads
        patch["mads_enabled"] = bool(mads.enabled)
        patch["mads_active"] = bool(mads.active)
    except Exception:
      pass

    try:
      if sm.recv_frame["longitudinalPlan"] > 0:
        lp = sm["longitudinalPlan"]
        patch["a_target"] = round(float(lp.aTarget), 2)
        patch["should_stop"] = bool(lp.shouldStop)
    except Exception:
      pass

    try:
      if sm.recv_frame["longitudinalPlanSP"] > 0:
        lpsp = sm["longitudinalPlanSP"]
        res = lpsp.speedLimit.resolver
        res_valid = bool(res.speedLimitValid or res.speedLimitLastValid)
        res_raw = float(res.speedLimit if res.speedLimitValid else res.speedLimitLast)
        patch["resolved_speed_limit_mph"] = round(res_raw * CV.MS_TO_MPH) if (res_valid and res_raw > 0.0) else 0
        e2e = lpsp.e2eAlerts
        patch["green_light_alert"] = bool(e2e.greenLightAlert)
        patch["lead_depart_alert"] = bool(e2e.leadDepartAlert)
        scc = lpsp.smartCruiseControl
        cands: list[tuple[float, str]] = []
        if scc.vision.active and 0.0 < float(scc.vision.vTarget) < 50.0:
          cands.append((float(scc.vision.vTarget), "vision"))
        if scc.map.active and 0.0 < float(scc.map.vTarget) < 50.0:
          cands.append((float(scc.map.vTarget), "map"))
        if cands:
          v_tgt, src = min(cands, key=lambda c: c[0])
          patch["curve_active"] = True
          patch["curve_speed_mph"] = round(v_tgt * CV.MS_TO_MPH)
          patch["curve_source"] = src
        else:
          patch["curve_active"] = False
          patch["curve_speed_mph"] = 0
          patch["curve_source"] = ""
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

    if mode == "scene":
      try:
        if sm.recv_frame["modelV2"] > 0:
          md = sm["modelV2"]
          scene_patch["path"] = _sample_xy(md.position)
          probs = list(md.laneLineProbs) if hasattr(md, "laneLineProbs") else []
          lanes = []
          for i, ln in enumerate(md.laneLines):
            p = round(float(probs[i]), 2) if i < len(probs) else 0.5
            lanes.append({"prob": p, "pts": _sample_xy(ln)})
          scene_patch["lane_lines"] = lanes
          stds = list(md.roadEdgeStds) if hasattr(md, "roadEdgeStds") else []
          edges = []
          for i, ed in enumerate(md.roadEdges):
            s = round(float(stds[i]), 2) if i < len(stds) else 1.0
            edges.append({"std": s, "pts": _sample_xy(ed)})
          scene_patch["road_edges"] = edges
      except Exception:
        pass

      leads_out: list[dict[str, Any]] = []
      try:
        if sm.recv_frame["radarState"] > 0:
          rs = sm["radarState"]
          for label, ld, primary in (("lead1", rs.leadOne, True), ("lead2", rs.leadTwo, False)):
            if ld.present and 0.5 < ld.dRel < 130.0:
              x, y = _normalize_radar_point(ld.dRel, ld.yRel)
              t_gap = round(float(ld.dRel) / v_ego_ms, 2) if v_ego_ms > 2.0 else None
              leads_out.append({
                "id": label,
                "x": x,
                "y": y,
                "v_mph": round(float(ld.vLeadK) * CV.MS_TO_MPH, 1),
                "v_rel": round(float(ld.vRel), 2),
                "t_gap": t_gap,
                "a": round(float(ld.aLeadK), 2),
                "primary": primary,
              })
          scene_patch["leads"] = leads_out
      except Exception:
        pass

      try:
        if sm.recv_frame["radarTracks"] > 0:
          rt = sm["radarTracks"]
          tracks_out: list[dict[str, Any]] = []
          for pt in rt.points:
            d_rel = float(pt.dRel)
            y_rel = float(pt.yRel)
            v_rel = float(pt.vRel)
            if not (3.0 < d_rel < 115.0 and abs(y_rel) < 12.0):
              continue
            if v_ego_ms > 5.0 and abs(v_rel + v_ego_ms) < 2.0 and abs(y_rel) > 2.2:
              continue
            x, y = _normalize_radar_point(d_rel, y_rel)
            if any(abs(x - l["x"]) < 3.0 and abs(y - l["y"]) < 1.6 for l in leads_out):
              continue
            tracks_out.append({"id": int(pt.trackId), "x": x, "y": y, "v_rel": round(v_rel, 2)})
            if len(tracks_out) >= 8:
              break
          scene_patch["tracks"] = tracks_out
      except Exception:
        pass

      calib_dirty = False
      try:
        if not cam_specs["resolved"] and sm.recv_frame["deviceState"] > 0 and sm.recv_frame["narrowRoadCameraState"] > 0:
          from openpilot.common.transformations.camera import DEVICE_CAMERAS
          dc = DEVICE_CAMERAS[(str(sm["deviceState"].deviceType), str(sm["narrowRoadCameraState"].sensor))]
          cam_specs["road_f"] = float(dc.narrow_road.focal_length)
          cam_specs["road_w"] = int(dc.narrow_road.width)
          cam_specs["road_h"] = int(dc.narrow_road.height)
          cam_specs["wide_f"] = float(dc.wide_road.focal_length)
          cam_specs["wide_w"] = int(dc.wide_road.width)
          cam_specs["wide_h"] = int(dc.wide_road.height)
          cam_specs["resolved"] = True
          calib_dirty = True
      except Exception:
        pass

      try:
        if sm.recv_frame["extrinsicsCalibration"] > 0 and (
          calib_dirty or not calib_seen_once or sm.updated["extrinsicsCalibration"]
        ):
          cal = sm["extrinsicsCalibration"]
          if len(cal.rpyCalib) == 3:
            rpy = [float(cal.rpyCalib[0]), float(cal.rpyCalib[1]), float(cal.rpyCalib[2])]
            wide_e = [float(cal.wideFromDeviceEuler[0]), float(cal.wideFromDeviceEuler[1]), float(cal.wideFromDeviceEuler[2])] if len(cal.wideFromDeviceEuler) == 3 else None
            hm = float(cal.height[0]) if len(cal.height) > 0 and float(cal.height[0]) > 0.4 else DEFAULT_CAM_HEIGHT_M
            scene_patch["calib"] = {
              "height_m": round(hm, 2),
              "road_uv": _compute_camera_uv_matrix(rpy, cam_specs["road_f"], cam_specs["road_w"], cam_specs["road_h"]),
              "wide_uv": _compute_camera_uv_matrix(rpy, cam_specs["wide_f"], cam_specs["wide_w"], cam_specs["wide_h"], extra_rpy=wide_e),
            }
            calib_seen_once = True
      except Exception:
        pass

    patch.update(_read_hybrid_shm_patch())

    if patch or scene_patch:
      state.update_snapshot(patch, scene_patch or None)
    try:
      state.check_webrtc_watchdog()
    except Exception:
      pass
    state._wake_event.clear()
    state._wake_event.wait(sleep_s)


class CompanionHTTPServer(ThreadingHTTPServer):
  daemon_threads = True
  allow_reuse_address = True


def _demo_poller(state: CompanionState, stop_event: threading.Event) -> None:
  # Seed realistic trip numbers for demo preview
  state.trip.trip_miles = 11.4
  state.trip.ev_miles = 10.95
  state.trip.v6_miles = 0.45
  state.trip.regen_wh = 410.0
  state.trip.regen_s = 47.0
  state.trip.pad_s = 3.0
  state.trip.peak_hv_kw = 58.2
  # Seed realistic timeline segments + 1 personal override for demo preview
  now_ep = time.time()
  demo_rows = [
    ("Carriage Dr", 36.8147, -76.1527, 90.0, 24.0, 0, 25, "map", 420.0, 8.9),
    ("Independence Blvd", 36.8350, -76.1350, 15.0, 44.0, 45, 45, "map", 290.0, 9.8),
    ("Great Neck Rd", 36.8720, -76.0980, 35.0, 46.0, 45, 35, "map", 160.0, 10.6),
    ("I-264 W", 36.8900, -76.1100, 270.0, 58.0, 60, 55, "map", 65.0, 11.1),
  ]
  upsert_sign(speed_mph=45, lat=36.8720, lon=-76.0980, heading_deg=35.0, road_name="Great Neck Rd", path=state.sign_map_path)
  for rname, rlat, rlon, rhdg, rvego, rvc, rlim, rsrc, rage, rtm in demo_rows:
    state.timeline.update(
      {
        "gps_ok": True, "lat": rlat, "lon": rlon, "heading_deg": rhdg,
        "road_name": rname, "v_ego_mph": rvego, "v_cruise_mph": rvc,
        "speed_limit_mph": rlim, "speed_limit_source": rsrc,
        "resolved_speed_limit_mph": rlim, "osm_speed_limit_mph": rlim,
      },
      trip_miles=rtm,
      now_epoch=now_ep - rage,
    )
  t0 = time.monotonic()
  while not stop_event.is_set():
    t = time.monotonic() - t0
    curve = math.sin(t * 0.24) * 0.0032
    xs = [0, 3, 7, 12, 18, 25, 33, 42, 52, 64, 78, 92, 108, 125]
    elev = lambda x: -math.sin(min(math.pi, (x / 120.0) * math.pi)) * 1.45
    path = [[x, round(curve * x * x, 2), round(elev(x), 2)] for x in xs]
    lanes = [{"prob": 0.94, "pts": [[x, round(curve * x * x + off, 2), round(DEFAULT_CAM_HEIGHT_M + elev(x), 2)] for x in xs]} for off in (-5.45, -1.82, 1.82, 5.45)]
    edges = [{"std": 0.2, "pts": [[x, round(curve * x * x + off, 2), round(DEFAULT_CAM_HEIGHT_M + elev(x), 2)] for x in xs]} for off in (-6.2, 6.2)]
    v_mph = round(52.0 + math.sin(t * 0.55) * 4.5, 1)
    v_ms = max(1.0, v_mph * 0.44704)
    hv_kw = round(26.0 + math.sin(t * 0.65) * 19.0, 1)
    lx = round(24.5 + math.sin(t * 0.7) * 3.0, 2)
    state.update_snapshot(
      {
        "v_ego_mph": v_mph, "v_cruise_mph": 55, "engaged": True,
        "mads_enabled": True, "mads_active": True, "gear": "D",
        "steer_deg": round(curve * 3800, 1), "road_name": "Shore Dr (Demo)",
        "osm_speed_limit_mph": 45, "gps_ok": True, "lat": 36.905, "lon": -76.090,
        "heading_deg": 90.0, "hv_kw": hv_kw, "ev_soc_pct": 74, "engine_rpm": 0,
        "brake_pad": False, "a_target": round(math.sin(t * 0.5) * 0.65, 2),
        "should_stop": False, "green_light_alert": False, "lead_depart_alert": False,
        "ev_ramp_active": hv_kw > 32.0, "assist_reason": "",
        "right_blindspot": math.sin(t * 0.42) > 0.15,
      },
      {
        "path": path, "lane_lines": lanes, "road_edges": edges,
        "leads": [{"id": "lead1", "x": lx, "y": round(curve * lx * lx, 2), "v_mph": v_mph - 2, "v_rel": -0.9, "t_gap": round(lx / v_ms, 1), "a": 0.0, "primary": True}],
        "tracks": [{"id": 101, "x": 16.0, "y": round(curve * 256 - 3.65, 2), "v_rel": 2.1}],
      },
    )
    stop_event.wait(0.1)


def main() -> None:
  try:
    os.nice(10)
  except Exception:
    pass
  parser = argparse.ArgumentParser(description="Pacifica iPhone Companion & 3D Reality View server")
  parser.add_argument("--port", type=int, default=COMPANION_PORT)
  parser.add_argument("--demo", action="store_true", help="Serve demo telemetry without cereal/comma hardware")
  args = parser.parse_args()

  stop_event = threading.Event()
  import tempfile
  if args.demo:
    td = tempfile.TemporaryDirectory()
    td_p = Path(td.name)
    state = CompanionState(
      sign_map_path=td_p / "sign_map.json",
      ev_ramp_path=td_p / "ev_ramp",
      hybrid_hud_path=td_p / "hybrid_hud",
      stop_event=stop_event,
    )
    poller = _demo_poller
  else:
    try:
      from openpilot.common.params import Params
      Params().put_bool("IsLiveStreaming", False, block=False)
    except Exception:
      pass
    state = CompanionState(stop_event=stop_event)
    poller = _telemetry_poller
    if (Path("/data/openpilot") / ".git").exists():
      state.updater.start_background_loop(stop_event)
    ts_start = Path("/data/tailscale/start_tailscale.sh")
    if ts_start.is_file():
      try:
        subprocess.Popen(["bash", str(ts_start)], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
      except Exception:
        pass
    state.roadtrip.start_background_loop(stop_event, lambda: state.get_live(_touch=False))

  t = threading.Thread(target=poller, args=(state, stop_event), name="pacifica-companion-sm", daemon=True)
  t.start()
  host = "127.0.0.1" if args.demo else "0.0.0.0"
  server = CompanionHTTPServer((host, args.port), make_handler(state))

  def _handle_sigterm(_signum: int, _frame: object) -> None:
    stop_event.set()
    state.stop_all_sse_clients()
    threading.Thread(target=server.shutdown, daemon=True).start()

  try:
    signal.signal(signal.SIGTERM, _handle_sigterm)
  except Exception:
    pass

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
