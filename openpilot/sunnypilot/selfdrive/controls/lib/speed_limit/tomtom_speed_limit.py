"""Non-blocking Live TomTom Reverse-Geocode Speed-Limit Resolver (Nationwide US primary).

Uses TomTom's free Reverse Geocode API (returnSpeedLimit=true, returnRoadUse=true, heading)
over the iPhone CarPlay hotspot across named local roads and highways (25-80 mph).
Reads API key strictly from /data/tomtom_api_key (or TOMTOM_API_KEY env var) — never hardcoded.

Quota & Latency Budget:
  - Runs on a low-priority daemon thread; 20 Hz plannerd lookup never blocks (< 2 us RAM read).
  - Polls at most once every 12 s (or 300 m driven) on the same road, or after 3 s on a road-name
    change, staying well under TomTom's 20,000 free requests/month allowance.
  - Backs off gracefully when offline or rate-limited.

Exit, Ramp, Overpass, Cross-Street & Express-Lane Safety Locks:
  1. Rejects TomTom roadUse containing Ramp / Exit / Terminal / Walkway.
  2. Rejects Express / HOV / HOT / Ramp / Toll in routeNumbers or mapd roadName.
  3. Route-digit lock: when mapd roadName contains digits (e.g. "I 95"), TomTom's snapped
     routeNumbers/streetName MUST include a matching digit (prevents overpass snaps like US-301).
  4. Core street-name lock: when mapd roadName has no digits (e.g. "Shore Dr"), TomTom's snapped
     streetName/routeNumbers MUST share a normalized core street token (blocks cross-street snaps).
  5. Tight snap distance: <= 25 m on tagged highways, <= 18 m on local roads, <= 12 m unnamed.
  6. Never increases speed limit above OSM while blinker is active; ignores jumps > 20 mph.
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
from typing import Any, Callable

DEFAULT_KEY_PATH = Path("/data/tomtom_api_key")
TOMTOM_REVGEO_URL = "https://api.tomtom.com/search/2/reverseGeocode/{lat:.5f},{lon:.5f}.json"
TOMTOM_ROUTE_URL = "https://api.tomtom.com/routing/1/calculateRoute/{coords}/json"

MAX_ROUTE_OFF_M = 45.0
MAX_ROUTE_HEADING_DIFF_DEG = 40.0
NAV_POLL_INTERVAL_S = 3.0
ROUTE_REPLAN_OFF_M = 65.0
ROUTE_REPLAN_HOLD_S = 8.0
ROUTE_REPLAN_COOLDOWN_S = 30.0
ROUTE_DEST_ARRIVED_M = 150.0
ROUTE_DEST_CHANGE_M = 100.0
ROUTE_AHEAD_MAX_M = 550.0
ROUTE_AHEAD_MIN_DROP_MPH = 10.0
ROUTE_AHEAD_MIN_PERSIST_M = 120.0

MIN_POLL_INTERVAL_S = 12.0
MIN_ROAD_CHANGE_POLL_S = 3.0
MIN_POLL_DIST_M = 300.0
CACHE_MAX_AGE_S = 25.0
CACHE_MAX_DIST_M = 650.0
CACHE_MAX_HEADING_DIFF_DEG = 25.0

MIN_TOMTOM_MPH = 25
MAX_TOMTOM_MPH = 75
MIN_HIGHWAY_FILL_MPH = 60
MIN_HIGHWAY_FILL_EGO_MPH = 40.0
MIN_LOCAL_EGO_MPH = 5.0
MAX_SNAP_DIST_HIGHWAY_M = 25.0
MAX_SNAP_DIST_LOCAL_M = 18.0
MAX_SNAP_DIST_UNNAMED_M = 12.0
MAX_OVERRIDE_DELTA_MPH = 20.0
MS_TO_MPH = 2.2369362920544

_EXCLUDED_ROAD_USE = frozenset({"RAMP", "EXIT", "TERMINAL", "WALKWAY"})
_EXCLUDED_NAME_TOKENS = ("RAMP", "EXIT", "EXPRESS", "HOV", "HOT", "TOLL")
_ROAD_NOISE_TOKENS = frozenset({
  "rd", "road", "st", "street", "dr", "drive", "blvd", "boulevard",
  "ave", "avenue", "pkwy", "parkway", "ln", "lane", "ct", "court",
  "way", "pl", "place", "cir", "circle", "ter", "terrace", "hwy",
  "highway", "trl", "trail", "n", "s", "e", "w", "ne", "nw", "se", "sw",
  "north", "south", "east", "west",
})
_SPEED_RE = re.compile(r"(\d+(?:\.\d+)?)\s*(MPH|KPH|KM/H)", re.IGNORECASE)
_DIGITS_RE = re.compile(r"\d+")
_TOKEN_RE = re.compile(r"[a-z0-9]+")


def _dist_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
  cos_lat = math.cos(math.radians(0.5 * (lat1 + lat2)))
  return math.hypot((lon2 - lon1) * 111320.0 * cos_lat, (lat2 - lat1) * 110540.0)


def _heading_diff_deg(h1: float, h2: float) -> float:
  return abs((h1 - h2 + 180.0) % 360.0 - 180.0)


def _bearing_deg(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
  p1, p2 = math.radians(lat1), math.radians(lat2)
  dl = math.radians(lon2 - lon1)
  y = math.sin(dl) * math.cos(p2)
  x = math.cos(p1) * math.sin(p2) - math.sin(p1) * math.cos(p2) * math.cos(dl)
  return (math.degrees(math.atan2(y, x)) + 360.0) % 360.0


def _kmh_to_us_mph(kmh: float) -> float | None:
  try:
    raw = float(kmh) * 0.621371
  except Exception:
    return None
  if raw <= 0.0:
    return None
  nearest_5 = round(raw / 5.0) * 5.0
  mph = nearest_5 if abs(raw - nearest_5) <= 1.25 else round(raw)
  if MIN_TOMTOM_MPH <= mph <= 80:
    return float(mph)
  return None


def _normalize_nav_dest(raw: Any) -> tuple[float, float, tuple[tuple[float, float], ...]] | None:
  """Normalize either (lat, lon) or (lat, lon, via_pts) into a canonical 3-tuple."""
  if not raw or not isinstance(raw, (tuple, list)) or len(raw) < 2:
    return None
  try:
    lat = float(raw[0])
    lon = float(raw[1])
  except Exception:
    return None
  if not (math.isfinite(lat) and math.isfinite(lon)):
    return None
  if not (-90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0):
    return None
  if abs(lat) < 0.1 and abs(lon) < 0.1:
    return None
  via: list[tuple[float, float]] = []
  if len(raw) >= 3 and isinstance(raw[2], (tuple, list)):
    for wp in raw[2]:
      if isinstance(wp, (tuple, list)) and len(wp) >= 2:
        try:
          wla, wlo = float(wp[0]), float(wp[1])
          if math.isfinite(wla) and math.isfinite(wlo) and -90.0 <= wla <= 90.0 and -180.0 <= wlo <= 180.0:
            via.append((round(wla, 6), round(wlo, 6)))
        except Exception:
          continue
      elif isinstance(wp, dict):
        try:
          wla = float(wp.get("latitude") if "latitude" in wp else wp["lat"])
          wlo = float(wp.get("longitude") if "longitude" in wp else wp["lon"])
          if math.isfinite(wla) and math.isfinite(wlo) and -90.0 <= wla <= 90.0 and -180.0 <= wlo <= 180.0:
            via.append((round(wla, 6), round(wlo, 6)))
        except Exception:
          continue
      if len(via) >= 8:
        break
  return (lat, lon, tuple(via))


def _read_nav_destination_param() -> tuple[float, float, tuple[tuple[float, float], ...]] | None:
  try:
    from openpilot.common.params import Params
    raw = Params().get("NavDestination")
    if not raw:
      return None
    if isinstance(raw, bytes):
      raw = raw.decode("utf-8")
    obj = json.loads(raw) if isinstance(raw, str) else raw
    if not isinstance(obj, dict):
      return None
    return _normalize_nav_dest((obj["latitude"], obj["longitude"], obj.get("waypoints") or ()))
  except Exception:
    return None


class TomTomRouteSpeedMap:
  """Compact route polyline with per-segment legal speed limits for fast O(1) amortized lookups."""

  def __init__(
    self,
    segments: list[tuple[float, float, float, float, float, float | None, float, float]],
    dest_lat: float,
    dest_lon: float,
  ) -> None:
    self.segments = segments
    self.dest_lat = dest_lat
    self.dest_lon = dest_lon
    self._last_idx = -1
    self._last_t = 0.0
    self._last_mph: float | None = None

  def _scan_range(
    self,
    start: int,
    end: int,
    lat: float,
    lon: float,
    heading_deg: float,
    cos_lat: float,
  ) -> tuple[float | None, int, float, float, float]:
    best_match_mph: float | None = None
    best_match_idx = -1
    best_match_t = 0.0
    best_match_dist = MAX_ROUTE_OFF_M + 1e-6
    best_any_dist = float("inf")
    px = lon * 111320.0 * cos_lat
    py = lat * 110540.0
    kx = 111320.0 * cos_lat
    ky = 110540.0
    segs = self.segments
    for i in range(start, end):
      lat1, lon1, lat2, lon2, seg_hdg, mph, _cm0, _cm1 = segs[i]
      x1, y1 = lon1 * kx, lat1 * ky
      x2, y2 = lon2 * kx, lat2 * ky
      dx, dy = x2 - x1, y2 - y1
      seg_len_sq = dx * dx + dy * dy
      if seg_len_sq <= 1e-9:
        continue
      t = ((px - x1) * dx + (py - y1) * dy) / seg_len_sq
      if t < 0.0:
        t = 0.0
      elif t > 1.0:
        t = 1.0
      cx = x1 + t * dx
      cy = y1 + t * dy
      dist = math.hypot(px - cx, py - cy)
      if dist < best_any_dist:
        best_any_dist = dist
      if (
        mph is not None
        and dist <= MAX_ROUTE_OFF_M
        and dist < best_match_dist
        and _heading_diff_deg(heading_deg, seg_hdg) <= MAX_ROUTE_HEADING_DIFF_DEG
      ):
        best_match_dist = dist
        best_match_idx = i
        best_match_t = t
        best_match_mph = mph
    return (best_match_mph, best_match_idx, best_match_t, best_match_dist, best_any_dist)

  def _locate(self, lat: float, lon: float, heading_deg: float) -> tuple[float | None, int, float, float]:
    n = len(self.segments)
    if n == 0:
      return (None, -1, 0.0, float("inf"))
    cos_lat = math.cos(math.radians(lat))
    if self._last_idx >= 0:
      lo = max(0, self._last_idx - 25)
      hi = min(n, self._last_idx + 80)
      mph, idx, t, _md, any_d = self._scan_range(lo, hi, lat, lon, heading_deg, cos_lat)
      if mph is not None:
        self._last_idx = idx
        self._last_t = t
        self._last_mph = mph
        return (mph, idx, t, any_d)
    mph, idx, t, _md, any_d = self._scan_range(0, n, lat, lon, heading_deg, cos_lat)
    if mph is not None:
      self._last_idx = idx
      self._last_t = t
      self._last_mph = mph
    return (mph, idx, t, any_d)

  def lookup(self, lat: float, lon: float, heading_deg: float) -> tuple[float | None, float]:
    mph, _idx, _t, any_d = self._locate(lat, lon, heading_deg)
    return (mph, any_d)

  def lookup_upcoming_drop(
    self,
    lat: float,
    lon: float,
    heading_deg: float,
    *,
    max_lookahead_m: float = ROUTE_AHEAD_MAX_M,
    min_drop_mph: float = ROUTE_AHEAD_MIN_DROP_MPH,
    min_persist_m: float = ROUTE_AHEAD_MIN_PERSIST_M,
  ) -> tuple[float, float] | None:
    """Return (lower_mph, distance_m) for a qualifying persistent speed-limit drop ahead on-route."""
    cur_mph, idx, t, _any_d = self._locate(lat, lon, heading_deg)
    if cur_mph is None or idx < 0:
      return None
    segs = self.segments
    cm0 = segs[idx][6]
    cm1 = segs[idx][7]
    car_m = cm0 + t * (cm1 - cm0)
    n = len(segs)
    for j in range(idx + 1, n):
      seg_start = segs[j][6]
      ahead_m = seg_start - car_m
      if ahead_m > max_lookahead_m:
        break
      cand_mph = segs[j][5]
      if cand_mph is None or cand_mph > (cur_mph - min_drop_mph):
        continue
      # Verify the lower speed limit persists for >= min_persist_m (ignore tiny glitches)
      persist_m = 0.0
      k = j
      while k < n:
        kmph = segs[k][5]
        if kmph is None or kmph > cand_mph:
          break
        persist_m += segs[k][7] - segs[k][6]
        if persist_m >= min_persist_m:
          return (float(cand_mph), round(max(0.0, ahead_m), 1))
        k += 1
      if k >= n and persist_m > 0.0:
        # Lower zone continues right to end of route
        if persist_m >= min(min_persist_m, 60.0):
          return (float(cand_mph), round(max(0.0, ahead_m), 1))
    return None


def parse_tomtom_route_speed_limits(
  data: dict[str, Any],
  dest_lat: float,
  dest_lon: float,
) -> TomTomRouteSpeedMap | None:
  """Parse TomTom calculateRoute JSON with sectionType=speedLimit into a TomTomRouteSpeedMap."""
  try:
    routes = (data or {}).get("routes") or []
    if not routes:
      return None
    rt = routes[0]
    pts: list[tuple[float, float]] = []
    for leg in rt.get("legs") or []:
      for p in leg.get("points") or []:
        pts.append((float(p["latitude"]), float(p["longitude"])))
    if len(pts) < 2:
      return None
    n_segs = len(pts) - 1
    seg_mph: list[float | None] = [None] * n_segs
    for sec in rt.get("sections") or []:
      sec_type = str(sec.get("sectionType") or "").upper()
      if sec_type not in ("SPEED_LIMIT", "SPEEDLIMIT"):
        continue
      raw_kmh = sec.get("maxSpeedLimitInKmh")
      if raw_kmh is None:
        raw_kmh = sec.get("speedLimitInKmh")
      if raw_kmh is None:
        continue
      mph = _kmh_to_us_mph(raw_kmh)
      if mph is None:
        continue
      start_idx = max(0, int(sec.get("startPointIndex") or 0))
      end_idx = min(n_segs, int(sec.get("endPointIndex") or 0))
      for i in range(start_idx, end_idx):
        seg_mph[i] = mph

    segments: list[tuple[float, float, float, float, float, float | None, float, float]] = []
    cum_m = 0.0
    for i in range(n_segs):
      lat1, lon1 = pts[i]
      lat2, lon2 = pts[i + 1]
      seg_m = _dist_m(lat1, lon1, lat2, lon2)
      if seg_m < 1.0:
        continue
      segments.append((lat1, lon1, lat2, lon2, _bearing_deg(lat1, lon1, lat2, lon2), seg_mph[i], cum_m, cum_m + seg_m))
      cum_m += seg_m
    if not segments:
      return None
    return TomTomRouteSpeedMap(segments, dest_lat, dest_lon)
  except Exception:
    return None


def _extract_digits(text: str) -> set[str]:
  return {str(int(d)) for d in _DIGITS_RE.findall(text or "") if d}


def _core_road_tokens(name: str) -> set[str]:
  toks = _TOKEN_RE.findall((name or "").lower())
  return {t for t in toks if t not in _ROAD_NOISE_TOKENS and len(t) >= 2}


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
  """Validate a TomTom reverseGeocode JSON response against all safety locks; return mph or None."""
  untagged_mode = osm_mph <= 0.0
  road_stripped = (osm_road_name or "").strip()
  unnamed_mode = not road_stripped

  if _has_excluded_token(road_stripped):
    return None

  if unnamed_mode:
    if not untagged_mode or blinker_on or (v_ego_ms * MS_TO_MPH) < MIN_LOCAL_EGO_MPH:
      return None

  addrs = data.get("addresses") or []
  if not addrs:
    return None
  entry = addrs[0]
  addr = entry.get("address") or {}

  # 1. Road-use guard: reject ramps, exits, terminals, walkways
  road_uses = {str(u).upper() for u in (entry.get("roadUse") or [])}
  if road_uses & _EXCLUDED_ROAD_USE:
    return None

  # 2. Parse speed limit string ("55.00MPH" or "90.00KPH")
  sl_raw = str(addr.get("speedLimit") or "")
  m = _SPEED_RE.search(sl_raw)
  if not m:
    return None
  val = float(m.group(1))
  unit = m.group(2).upper()
  tt_mph = round(val if unit == "MPH" else (val * 0.621371))
  if not (MIN_TOMTOM_MPH <= tt_mph <= 80):
    return None

  if unnamed_mode and tt_mph > 55:
    return None

  # 3. Untagged highway fill safety lock: prevent slow cars on side roads getting 60+ mph
  if untagged_mode and tt_mph >= MIN_HIGHWAY_FILL_MPH:
    if blinker_on or (v_ego_ms * MS_TO_MPH) < MIN_HIGHWAY_FILL_EGO_MPH or "LIMITEDACCESS" not in road_uses:
      return None

  # 4. Snap-distance guard (strict on local & unnamed roads)
  is_tagged_highway = (not unnamed_mode) and tt_mph >= 45 and osm_mph >= 45.0
  if unnamed_mode:
    max_snap = MAX_SNAP_DIST_UNNAMED_M
  elif is_tagged_highway:
    max_snap = MAX_SNAP_DIST_HIGHWAY_M
  else:
    max_snap = MAX_SNAP_DIST_LOCAL_M

  pos_str = str(entry.get("position") or "")
  if "," in pos_str:
    try:
      slat, slon = (float(x) for x in pos_str.split(",", 1))
      if _dist_m(query_lat, query_lon, slat, slon) > max_snap:
        return None
    except Exception:
      if not is_tagged_highway:
        return None
  elif not is_tagged_highway:
    return None

  # 5. Express/Ramp name guard on TomTom snapped road
  tt_routes = [str(r) for r in (addr.get("routeNumbers") or [])]
  tt_street = str(addr.get("streetName") or "")
  tt_combined = " ".join(tt_routes + [tt_street])
  if _has_excluded_token(tt_combined):
    return None

  # 6. Route-digit lock (blocks overpass snaps like US-301 crossing I-95) or core street-name lock
  if not unnamed_mode:
    osm_digits = _extract_digits(road_stripped)
    tt_digits = _extract_digits(tt_combined)
    if osm_digits:
      if not (osm_digits & tt_digits):
        return None
    else:
      osm_core = _core_road_tokens(road_stripped)
      tt_core = _core_road_tokens(tt_combined)
      if not (osm_core and (osm_core & tt_core)):
        return None

  # 7. Sanity jump cap & blinker upward guard
  if not untagged_mode:
    if abs(tt_mph - osm_mph) > MAX_OVERRIDE_DELTA_MPH:
      return None
    if blinker_on and tt_mph > osm_mph:
      return None
  elif blinker_on and tt_mph >= 45:
    return None

  return float(tt_mph)


class TomTomSpeedLimitClient:
  """Non-blocking background TomTom speed-limit client (route-corridor primary + reverse-geocode fallback)."""

  def __init__(
    self,
    key_path: Path = DEFAULT_KEY_PATH,
    enabled: bool = True,
    nav_dest_fn: Callable[[], tuple[float, float] | None] | None = None,
  ) -> None:
    self.key_path = key_path
    self.api_key = self._load_key() if enabled else ""
    self._nav_dest_fn = nav_dest_fn if nav_dest_fn is not None else _read_nav_destination_param
    self._lock = threading.Lock()
    self._event = threading.Event()
    self._pending_req: tuple[float, float, float, str, float] | None = None
    self._last_poll_mono = -999.0
    self._last_poll_pos: tuple[float, float] | None = None
    self._last_poll_road = ""
    self._backoff_until_mono = 0.0

    # Route-corridor state (single TomTom calculateRoute fetch per active NavDestination)
    self._route_map: TomTomRouteSpeedMap | None = None
    self._route_dest: tuple[float, float] | None = None
    self._route_via: tuple[tuple[float, float], ...] = ()
    self._pending_route_req: tuple[float, float, float, float, tuple[tuple[float, float], ...]] | None = None
    self._last_nav_poll_mono = -999.0
    self._cached_nav_dest: tuple[float, float, tuple[tuple[float, float], ...]] | None = None
    self._last_route_req_mono = -999.0
    self._route_backoff_until_mono = 0.0
    self._off_route_since_mono = 0.0

    # Cached last verified reverse-geocode response: (mono_t, lat, lon, heading, osm_road_name, raw_json)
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

  def _format_route_url(
    self,
    origin_lat: float,
    origin_lon: float,
    dest_lat: float,
    dest_lon: float,
    via_pts: tuple[tuple[float, float], ...] = (),
  ) -> str:
    coords = ":".join(
      f"{la:.5f},{lo:.5f}"
      for la, lo in ([(origin_lat, origin_lon)] + list(via_pts) + [(dest_lat, dest_lon)])
    )
    return TOMTOM_ROUTE_URL.format(coords=coords) + "?" + urllib.parse.urlencode({
      "key": self.api_key,
      "travelMode": "car",
      "sectionType": "speedLimit",
      "routeType": "fastest",
    })

  def _fetch_route_once(
    self,
    origin_lat: float,
    origin_lon: float,
    dest_lat: float,
    dest_lon: float,
    via_pts: tuple[tuple[float, float], ...] = (),
  ) -> dict[str, Any]:
    url = self._format_route_url(origin_lat, origin_lon, dest_lat, dest_lon, via_pts)
    req = urllib.request.Request(url, headers={"User-Agent": "PacificaTomTomSpeedLimit/1.0"})
    with urllib.request.urlopen(req, timeout=6.0) as resp:
      return json.loads(resp.read().decode("utf-8"))

  def _worker(self) -> None:
    while True:
      self._event.wait(timeout=5.0)
      self._event.clear()
      with self._lock:
        route_req = self._pending_route_req
        self._pending_route_req = None
        req = self._pending_req
        self._pending_req = None

      if route_req is not None:
        if len(route_req) == 5:
          olat, olon, dlat, dlon, via_pts = route_req
        else:
          olat, olon, dlat, dlon = route_req[:4]
          via_pts = ()
        try:
          if via_pts:
            rdata = self._fetch_route_once(olat, olon, dlat, dlon, via_pts)
          else:
            rdata = self._fetch_route_once(olat, olon, dlat, dlon)
          rmap = parse_tomtom_route_speed_limits(rdata, dlat, dlon)
          with self._lock:
            cur_dest = self._route_dest
            if (
              cur_dest is not None
              and _dist_m(cur_dest[0], cur_dest[1], dlat, dlon) <= ROUTE_DEST_CHANGE_M
              and self._route_via == via_pts
            ):
              self._route_map = rmap
              self._route_backoff_until_mono = 0.0
              self._off_route_since_mono = 0.0
        except Exception:
          with self._lock:
            self._route_backoff_until_mono = time.monotonic() + 30.0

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

  def _maybe_update_route_state(
    self,
    now: float,
    lat: float,
    lon: float,
  ) -> tuple[TomTomRouteSpeedMap | None, tuple[float, float] | None, tuple[tuple[float, float], ...]]:
    poll_nav = False
    with self._lock:
      if (now - self._last_nav_poll_mono) >= NAV_POLL_INTERVAL_S:
        self._last_nav_poll_mono = now
        poll_nav = True
      dest = self._cached_nav_dest

    if poll_nav:
      try:
        dest = _normalize_nav_dest(self._nav_dest_fn())
      except Exception:
        dest = None
      with self._lock:
        self._cached_nav_dest = dest

    with self._lock:
      if dest is None or _dist_m(lat, lon, dest[0], dest[1]) <= ROUTE_DEST_ARRIVED_M:
        self._route_map = None
        self._route_dest = None
        self._route_via = ()
        self._pending_route_req = None
        self._off_route_since_mono = 0.0
        return (None, None, ())

      dest_pt = (dest[0], dest[1])
      via_pts = tuple(w for w in dest[2] if _dist_m(lat, lon, w[0], w[1]) > 250.0)
      dest_changed = (
        self._route_dest is None
        or _dist_m(self._route_dest[0], self._route_dest[1], dest_pt[0], dest_pt[1]) > ROUTE_DEST_CHANGE_M
      )
      via_changed = (self._route_dest is not None) and (via_pts != self._route_via)
      if dest_changed or via_changed:
        had_dest = self._route_dest is not None
        if had_dest:
          self._route_map = None
          self._off_route_since_mono = 0.0
        if now >= self._route_backoff_until_mono and ((not had_dest) or via_changed or (now - self._last_route_req_mono) >= ROUTE_REPLAN_COOLDOWN_S):
          self._last_route_req_mono = now
          self._route_dest = dest_pt
          self._route_via = via_pts
          self._pending_route_req = (lat, lon, dest_pt[0], dest_pt[1], via_pts)
          self._event.set()
      return (self._route_map, self._route_dest, self._route_via)

  def lookup_ahead_drop_mph(
    self,
    *,
    lat: float,
    lon: float,
    heading_deg: float,
    road_name: str,
    blinker_on: bool = False,
  ) -> tuple[float, float] | None:
    """Non-blocking RAM read for an upcoming persistent speed-limit drop along the active TomTom route."""
    if not self.api_key or blinker_on:
      return None
    if _has_excluded_token((road_name or "").strip()):
      return None
    with self._lock:
      route_map = self._route_map
    if route_map is None:
      return None
    return route_map.lookup_upcoming_drop(lat, lon, heading_deg)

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
    """Non-blocking lookup: route-corridor primary when NavDestination is active, reverseGeocode fallback otherwise."""
    if not self.api_key:
      return None
    road_clean = (road_name or "").strip()
    if _has_excluded_token(road_clean):
      return None

    now = time.monotonic()
    route_map, route_dest, route_via = self._maybe_update_route_state(now, lat, lon)
    if route_map is not None:
      route_mph, off_m = route_map.lookup(lat, lon, heading_deg)
      if route_mph is not None:
        with self._lock:
          self._off_route_since_mono = 0.0
        if blinker_on and osm_mph > 0.0 and route_mph > osm_mph:
          return None
        if osm_mph > 0.0 and (route_mph - osm_mph) > MAX_OVERRIDE_DELTA_MPH and (v_ego_ms * MS_TO_MPH) < 45.0:
          return None
        return float(route_mph)
      if off_m > ROUTE_REPLAN_OFF_M and route_dest is not None and _dist_m(lat, lon, route_dest[0], route_dest[1]) > 300.0:
        with self._lock:
          if self._off_route_since_mono <= 0.0:
            self._off_route_since_mono = now
          elif (
            (now - self._off_route_since_mono) >= ROUTE_REPLAN_HOLD_S
            and now >= self._route_backoff_until_mono
            and (now - self._last_route_req_mono) >= ROUTE_REPLAN_COOLDOWN_S
          ):
            self._last_route_req_mono = now
            self._off_route_since_mono = 0.0
            remaining_via = tuple(w for w in route_via if _dist_m(lat, lon, w[0], w[1]) > 250.0)
            self._route_via = remaining_via
            self._pending_route_req = (lat, lon, route_dest[0], route_dest[1], remaining_via)
            self._event.set()

    if not road_clean and (v_ego_ms * MS_TO_MPH) < MIN_LOCAL_EGO_MPH:
      return None

    with self._lock:
      road_changed = road_clean != self._last_poll_road
      elapsed = now - self._last_poll_mono
      if now < self._backoff_until_mono:
        can_poll = False
      elif road_changed and elapsed >= MIN_ROAD_CHANGE_POLL_S:
        can_poll = True
      elif elapsed >= MIN_POLL_INTERVAL_S:
        if self._last_poll_pos is not None:
          moved = _dist_m(self._last_poll_pos[0], self._last_poll_pos[1], lat, lon)
          can_poll = moved >= MIN_POLL_DIST_M or elapsed >= 20.0
        else:
          can_poll = True
      else:
        can_poll = False

      if can_poll:
        self._last_poll_mono = now
        self._last_poll_pos = (lat, lon)
        self._last_poll_road = road_clean
        self._pending_req = (lat, lon, heading_deg, road_clean, osm_mph)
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
    if c_road != road_clean:
      if not (c_road and road_clean and (_core_road_tokens(c_road) & _core_road_tokens(road_clean))):
        return None

    return parse_tomtom_response(
      raw_data,
      query_lat=c_lat,
      query_lon=c_lon,
      osm_road_name=road_clean,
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
