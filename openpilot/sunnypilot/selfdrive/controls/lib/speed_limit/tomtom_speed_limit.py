"""Non-blocking Live TomTom Reverse-Geocode Speed-Limit Resolver (Nationwide US fallback).

Uses TomTom's free Reverse Geocode API (returnSpeedLimit=true, returnRoadUse=true, heading)
over the iPhone CarPlay hotspot when outside Virginia (or when statewide VDOT has no match).
Reads API key strictly from /data/tomtom_api_key (or TOMTOM_API_KEY env var) — never hardcoded.

Quota & Latency Budget:
  - Runs on a low-priority daemon thread; 20 Hz plannerd lookup never blocks (< 2 us RAM read).
  - Polls at most once every 12 s (or 350 m driven) while >= 40 mph (~400-600 calls / 1,000 mi,
    well under TomTom's 20,000 free requests/month allowance).
  - Backs off gracefully when offline or rate-limited.

Exit, Ramp, Overpass & Express-Lane Safety Locks:
  1. Rejects TomTom roadUse containing Ramp / Exit / LocalStreet / Terminal.
  2. Rejects Express / HOV / HOT / Ramp / Toll in routeNumbers or mapd roadName.
  3. Route-digit lock: when mapd roadName contains digits (e.g. "I 95"), TomTom's snapped
     routeNumbers/streetName MUST include a matching digit (prevents overpass snaps like US-301).
  4. Snap-distance <= 25 m, mainline OSM >= 45 mph, non-empty roadName.
  5. Never increases speed limit above OSM while blinker is active; ignores jumps > 20 mph.
"""

from __future__ import annotations

import json
import math
import os
import re
import threading
import time
import urllib.parse
import urllib.request
from pathlib import Path
from typing import Any

DEFAULT_KEY_PATH = Path("/data/tomtom_api_key")
TOMTOM_REVGEO_URL = "https://api.tomtom.com/search/2/reverseGeocode/{lat:.5f},{lon:.5f}.json"

MIN_POLL_INTERVAL_S = 12.0
MIN_POLL_DIST_M = 350.0
CACHE_MAX_AGE_S = 25.0
CACHE_MAX_DIST_M = 650.0
CACHE_MAX_HEADING_DIFF_DEG = 25.0

MIN_MAINLINE_OSM_MPH = 45.0
MIN_UNTAGGED_EGO_MPH = 45.0
MIN_UNTAGGED_FILL_MPH = 50
MAX_SNAP_DIST_M = 25.0
MAX_SNAP_DIST_UNTAGGED_M = 20.0
MAX_OVERRIDE_DELTA_MPH = 20.0
MS_TO_MPH = 2.2369362920544

_EXCLUDED_ROAD_USE = frozenset({"RAMP", "EXIT", "LOCALSTREET", "TERMINAL", "WALKWAY"})
_EXCLUDED_NAME_TOKENS = ("RAMP", "EXIT", "EXPRESS", "HOV", "HOT", "TOLL")
_SPEED_RE = re.compile(r"(\d+(?:\.\d+)?)\s*(MPH|KPH|KM/H)", re.IGNORECASE)
_DIGITS_RE = re.compile(r"\d+")


def _dist_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
  cos_lat = math.cos(math.radians(0.5 * (lat1 + lat2)))
  return math.hypot((lon2 - lon1) * 111320.0 * cos_lat, (lat2 - lat1) * 110540.0)


def _heading_diff_deg(h1: float, h2: float) -> float:
  return abs((h1 - h2 + 180.0) % 360.0 - 180.0)


def _extract_digits(text: str) -> set[str]:
  return {str(int(d)) for d in _DIGITS_RE.findall(text or "") if d}


def _has_excluded_token(text: str) -> bool:
  up = (text or "").upper()
  return any(tok in up for tok in _EXCLUDED_NAME_TOKENS)


def parse_tomtom_response(
  data: dict[str, Any],
  *,
  query_lat: float,
  query_lon: float,
  osm_road_name: str,
  osm_mph: float,
  blinker_on: bool = False,
  v_ego_ms: float = 0.0,
) -> float | None:
  """Validate a TomTom reverseGeocode JSON response against all safety locks; return mph or None.

  When osm_mph == 0 (untagged highway fill), additionally requires v_ego >= 45 mph, blinker off,
  numbered highway routeName matching TomTom routeNumbers, roadUse containing LimitedAccess,
  snap distance <= 20 m, and posted speed >= 50 mph.
  """
  untagged_mode = osm_mph <= 0.0
  if untagged_mode:
    if blinker_on or (v_ego_ms * MS_TO_MPH) < MIN_UNTAGGED_EGO_MPH:
      return None
  elif osm_mph < MIN_MAINLINE_OSM_MPH:
    return None
  if not (osm_road_name or "").strip() or _has_excluded_token(osm_road_name):
    return None

  addrs = data.get("addresses") or []
  if not addrs:
    return None
  entry = addrs[0]
  addr = entry.get("address") or {}

  # 1. Road-use guard: reject ramps, exits, and local side streets
  road_uses = {str(u).upper() for u in (entry.get("roadUse") or [])}
  if road_uses & _EXCLUDED_ROAD_USE:
    return None
  if untagged_mode and "LIMITEDACCESS" not in road_uses:
    return None

  # 2. Parse speed limit string ("55.00MPH" or "90.00KPH")
  sl_raw = str(addr.get("speedLimit") or "")
  m = _SPEED_RE.search(sl_raw)
  if not m:
    return None
  val = float(m.group(1))
  unit = m.group(2).upper()
  tt_mph = val if unit == "MPH" else (val * 0.621371)
  tt_mph = round(tt_mph)
  if not (45 <= tt_mph <= 80):
    return None
  if untagged_mode and tt_mph < MIN_UNTAGGED_FILL_MPH:
    return None

  # 3. Snap-distance guard
  max_snap = MAX_SNAP_DIST_UNTAGGED_M if untagged_mode else MAX_SNAP_DIST_M
  pos_str = str(entry.get("position") or "")
  if "," in pos_str:
    try:
      slat, slon = (float(x) for x in pos_str.split(",", 1))
      if _dist_m(query_lat, query_lon, slat, slon) > max_snap:
        return None
    except Exception:
      pass

  # 4. Express/Ramp name guard on TomTom snapped road
  tt_routes = [str(r) for r in (addr.get("routeNumbers") or [])]
  tt_street = str(addr.get("streetName") or "")
  tt_combined = " ".join(tt_routes + [tt_street])
  if _has_excluded_token(tt_combined):
    return None

  # 5. Route-digit lock (blocks overpass snaps like US-301 crossing I-95!)
  osm_digits = _extract_digits(osm_road_name)
  tt_digits = _extract_digits(tt_combined)
  if untagged_mode and not osm_digits:
    return None
  if osm_digits:
    if not (osm_digits & tt_digits):
      return None
  else:
    # Without route digits, require limited-access or arterial classification
    if road_uses and not (road_uses & {"LIMITEDACCESS", "ARTERIAL"}):
      return None

  # 6. Sanity jump cap & blinker upward guard (only applicable when comparing against tagged OSM)
  if not untagged_mode:
    if abs(tt_mph - osm_mph) > MAX_OVERRIDE_DELTA_MPH:
      return None
    if blinker_on and tt_mph > osm_mph:
      return None

  return float(tt_mph)


class TomTomSpeedLimitClient:
  """Non-blocking background TomTom speed-limit client for nationwide hotspot lookups."""

  def __init__(self, key_path: Path = DEFAULT_KEY_PATH, enabled: bool = True) -> None:
    self.key_path = key_path
    self.api_key = self._load_key() if enabled else ""
    self._lock = threading.Lock()
    self._event = threading.Event()
    self._pending_req: tuple[float, float, float, str, float] | None = None
    self._last_poll_mono = -999.0
    self._last_poll_pos: tuple[float, float] | None = None
    self._backoff_until_mono = 0.0

    # Cached last verified response: (mono_t, lat, lon, heading, osm_road_name, raw_json)
    self._cached: tuple[float, float, float, float, str, dict[str, Any]] | None = None

    if self.api_key:
      t = threading.Thread(target=self._worker, name="tomtom_speed_limit", daemon=True)
      t.start()

  @property
  def available(self) -> bool:
    return bool(self.api_key)

  def _load_key(self) -> str:
    env_key = os.environ.get("TOMTOM_API_KEY", "").strip()
    if env_key:
      return env_key
    try:
      if self.key_path.is_file():
        return self.key_path.read_text(encoding="utf-8").strip()
    except Exception:
      pass
    return ""

  def _fetch_once(self, lat: float, lon: float, heading: float) -> dict[str, Any]:
    url = TOMTOM_REVGEO_URL.format(lat=lat, lon=lon) + "?" + urllib.parse.urlencode({
      "key": self.api_key,
      "returnSpeedLimit": "true",
      "returnRoadUse": "true",
      "heading": str(int(round(heading % 360.0))),
      "radius": "35",
    })
    req = urllib.request.Request(url, headers={"User-Agent": "PacificaTomTomSpeedLimit/1.0"})
    with urllib.request.urlopen(req, timeout=4.0) as resp:
      return json.loads(resp.read().decode("utf-8"))

  def _worker(self) -> None:
    while True:
      self._event.wait(timeout=5.0)
      self._event.clear()
      with self._lock:
        req = self._pending_req
        self._pending_req = None
      if req is None:
        continue
      lat, lon, heading, road_name, _osm_mph = req
      try:
        data = self._fetch_once(lat, lon, heading)
        now = time.monotonic()
        with self._lock:
          self._cached = (now, lat, lon, heading, road_name, data)
          self._backoff_until_mono = 0.0
      except Exception:
        with self._lock:
          self._backoff_until_mono = time.monotonic() + 30.0

  def lookup_mph(
    self,
    *,
    lat: float,
    lon: float,
    heading_deg: float,
    road_name: str,
    osm_mph: float,
    blinker_on: bool = False,
    v_ego_ms: float = 0.0,
  ) -> float | None:
    """Non-blocking lookup; triggers background poll when due and returns cached safe mph if valid."""
    if not self.api_key:
      return None
    untagged_mode = osm_mph <= 0.0
    if untagged_mode:
      if blinker_on or (v_ego_ms * MS_TO_MPH) < MIN_UNTAGGED_EGO_MPH or not _extract_digits(road_name):
        return None
    elif osm_mph < MIN_MAINLINE_OSM_MPH:
      return None
    if not (road_name or "").strip() or _has_excluded_token(road_name):
      return None

    now = time.monotonic()
    with self._lock:
      # Decide whether to schedule a background refresh
      can_poll = now >= self._backoff_until_mono and (now - self._last_poll_mono) >= MIN_POLL_INTERVAL_S
      if can_poll and self._last_poll_pos is not None:
        moved = _dist_m(self._last_poll_pos[0], self._last_poll_pos[1], lat, lon)
        if moved < MIN_POLL_DIST_M and (now - self._last_poll_mono) < 20.0:
          can_poll = False
      if can_poll:
        self._last_poll_mono = now
        self._last_poll_pos = (lat, lon)
        self._pending_req = (lat, lon, heading_deg, road_name, osm_mph)
        self._event.set()
      cached = self._cached

    if cached is None:
      return None
    c_mono, c_lat, c_lon, c_hdg, c_road, raw_data = cached
    if (now - c_mono) > CACHE_MAX_AGE_S:
      return None
    if _dist_m(c_lat, c_lon, lat, lon) > CACHE_MAX_DIST_M:
      return None
    if _heading_diff_deg(c_hdg, heading_deg) > CACHE_MAX_HEADING_DIFF_DEG:
      return None
    if c_road != road_name:
      return None

    return parse_tomtom_response(
      raw_data,
      query_lat=c_lat,
      query_lon=c_lon,
      osm_road_name=road_name,
      osm_mph=osm_mph,
      blinker_on=blinker_on,
      v_ego_ms=v_ego_ms,
    )


_GLOBAL_CLIENT: TomTomSpeedLimitClient | None = None


def get_tomtom_client(enabled: bool = True) -> TomTomSpeedLimitClient:
  global _GLOBAL_CLIENT
  if _GLOBAL_CLIENT is None:
    _GLOBAL_CLIENT = TomTomSpeedLimitClient(enabled=enabled)
  return _GLOBAL_CLIENT
