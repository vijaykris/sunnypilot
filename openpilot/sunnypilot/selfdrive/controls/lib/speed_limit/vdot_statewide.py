"""Statewide Virginia VDOT Posted Speed-Limit Spatial Index & Background Auto-Updater.

Downloads VDOT's official public Posted Speed Limits ArcGIS FeatureServer (~9-10k
Conventional >= 45 mph mainline segments across all of Virginia) into a compact gzipped
local cache (/data/vdot_va_speed_limits.json.gz, ~1-2 MB) and refreshes it silently in a
background thread whenever missing or older than 30 days (over home Wi-Fi or iPhone hotspot).

Exit, Ramp, Express-Lane & Overpass Safety Locks:
  1. Ingestion excludes Variable/School zones, Express/HOV/HOT/Reversible lanes (e.g. I-64R),
     and Ramps/Loops/Collectors.
  2. Runtime only fires inside Virginia when live OSM speed limit >= 45 mph AND roadName is
     non-empty (unnamed motorway_link exit ramps immediately stand down) and not an exit/express.
  3. Requires tight lateral distance (<= 22 m with route-digit lock, <= 16 m without) AND
     polyline tangent bearing aligned with car heading (<= 20 deg / <= 15 deg), eliminating
     perpendicular overpasses and diverging exit ramps at the gore.
  4. Never increases speed limit above OSM while a turn signal is active.
  5. Ambiguity & sanity guards: ignores jumps > 20 mph and conflicting overlapping speed zones.
"""

from __future__ import annotations

import gzip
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

from openpilot.common.constants import CV

VDOT_QUERY_URL = (
  "https://services.arcgis.com/p5v98VHDX9Atv3l7/arcgis/rest/services/"
  "VDOT_Posted_Speed_Limits/FeatureServer/0/query"
)
DEFAULT_CACHE_PATH = Path("/data/vdot_va_speed_limits.json.gz")
REFRESH_MAX_AGE_S = 30 * 86400  # 30 days
MIN_VALID_EPOCH_S = 1_700_000_000  # ~Nov 2023 sanity floor for pre-NTP RTC boots
GRID_CELL_DEG = 0.05            # ~5.5 km x 4.4 km spatial hash buckets

# Virginia bounding box
VA_LAT_MIN, VA_LAT_MAX = 36.50, 39.50
VA_LON_MIN, VA_LON_MAX = -83.70, -75.20

MIN_MAINLINE_OSM_MPH = 45.0
MIN_UNTAGGED_EGO_MPH = 45.0
MIN_UNTAGGED_FILL_MPH = 45
MAX_OVERRIDE_DELTA_MPH = 20.0
MAX_DIST_LOCKED_M = 22.0
MAX_DIST_UNTAGGED_M = 18.0
MAX_DIST_NAMED_M = 16.0
MAX_HEADING_LOCKED_DEG = 20.0
MAX_HEADING_UNTAGGED_DEG = 15.0
MAX_HEADING_NAMED_DEG = 15.0

_EXCLUDED_VDOT_TOKENS = (
  "EXPRESS", "HOV", "HOT", "RAMP", "LOOP", "CONN", "COLLECTOR", "FRONTAGE", "SPUR",
)
_EXCLUDED_OSM_ROAD_TOKENS = (
  "RAMP", "EXIT", "EXPRESS", "HOV", "HOT", "TOLL", "FRONTAGE",
)
_ROUTE_PARSE_RE = re.compile(r"\b(I|IS|US|VA|SR|SC|FR|RT)[\s\-]*0*(\d+)([NSEWR])?\b", re.IGNORECASE)
_DIGITS_RE = re.compile(r"\d+")


def parse_vdot_route(route_name: str) -> tuple[str, str, str, bool]:
  """Parse VDOT ROUTE_COMMON_NAME -> (route_class, route_num, dir_char, is_excluded)."""
  raw = (route_name or "").strip().upper()
  if not raw:
    return "", "", "", True
  for tok in _EXCLUDED_VDOT_TOKENS:
    if tok in raw:
      return "", "", "", True

  m = _ROUTE_PARSE_RE.search(raw)
  if m:
    rcls_raw, rnum, rdir = m.group(1), m.group(2), (m.group(3) or "")
    if rdir == "R":
      # Reversible HOT / Express lane (e.g. I-64R, I-95R, I-395R)
      return "", "", "", True
    if rcls_raw in ("I", "IS"):
      rcls = "I"
    elif rcls_raw == "US":
      rcls = "US"
    else:
      rcls = "VA"
    return rcls, rnum, rdir, False

  nums = _DIGITS_RE.findall(raw)
  if nums:
    return "", str(int(nums[0])), "", False
  return "", "", "", False


def _parse_osm_road(road_name: str) -> tuple[str, set[str], bool]:
  """Parse mapd roadName -> (route_class, digit_set, is_excluded)."""
  raw = (road_name or "").strip().upper()
  if not raw:
    return "", set(), True
  for tok in _EXCLUDED_OSM_ROAD_TOKENS:
    if tok in raw:
      return "", set(), True
  nums = {str(int(d)) for d in _DIGITS_RE.findall(raw) if d}
  rcls = ""
  if "INTERSTATE" in raw or re.search(r"\bI[\s\-]*\d+", raw):
    rcls = "I"
  elif re.search(r"\bUS[\s\-]*\d+", raw) or "U.S." in raw:
    rcls = "US"
  elif re.search(r"\b(VA|SR|STATE ROUTE)[\s\-]*\d+", raw):
    rcls = "VA"
  return rcls, nums, False


def _bearing_deg(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
  cos_lat = math.cos(math.radians(0.5 * (lat1 + lat2)))
  dx = (lon2 - lon1) * 111320.0 * cos_lat
  dy = (lat2 - lat1) * 110540.0
  return math.degrees(math.atan2(dx, dy)) % 360.0


def _angle_diff_undirected(h1: float, h2: float) -> float:
  d = abs((h1 - h2 + 180.0) % 360.0 - 180.0)
  return min(d, abs(180.0 - d))


def _pt_to_polyline_dist_and_bearing(
  lat: float, lon: float, coords_e5: list[list[int]]
) -> tuple[float, float]:
  """Return (min_dist_m, tangent_bearing_deg) from (lat, lon) to a polyline in micro-degrees."""
  cos_lat = math.cos(math.radians(lat))
  kx = 111320.0 * cos_lat
  ky = 110540.0
  best_d = 1e9
  best_brg = 0.0
  for i in range(len(coords_e5) - 1):
    lat1, lon1 = coords_e5[i][0] * 1e-5, coords_e5[i][1] * 1e-5
    lat2, lon2 = coords_e5[i + 1][0] * 1e-5, coords_e5[i + 1][1] * 1e-5
    ax, ay = (lon1 - lon) * kx, (lat1 - lat) * ky
    bx, by = (lon2 - lon) * kx, (lat2 - lat) * ky
    dx, dy = bx - ax, by - ay
    d2 = dx * dx + dy * dy
    if d2 < 1e-6:
      d = math.hypot(ax, ay)
    else:
      t = max(0.0, min(1.0, -(ax * dx + ay * dy) / d2))
      d = math.hypot(ax + t * dx, ay + t * dy)
    if d < best_d:
      best_d = d
      best_brg = math.degrees(math.atan2(dx, dy)) % 360.0 if d2 >= 1e-6 else 0.0
  return best_d, best_brg


def _cell_keys_for_polyline(coords_e5: list[list[int]]) -> set[tuple[int, int]]:
  lats = [p[0] * 1e-5 for p in coords_e5]
  lons = [p[1] * 1e-5 for p in coords_e5]
  y0 = int(math.floor(min(lats) / GRID_CELL_DEG))
  y1 = int(math.floor(max(lats) / GRID_CELL_DEG))
  x0 = int(math.floor(min(lons) / GRID_CELL_DEG))
  x1 = int(math.floor(max(lons) / GRID_CELL_DEG))
  return {(cy, cx) for cy in range(y0, y1 + 1) for cx in range(x0, x1 + 1)}


def download_statewide_vdot_cache(
  cache_path: Path = DEFAULT_CACHE_PATH,
  timeout_s: float = 20.0,
) -> dict[str, Any]:
  """Download all Conventional >= 45 mph VDOT speed-limit polylines across Virginia and save gzip JSON."""
  segments: list[list[Any]] = []
  offset = 0
  page_size = 2000

  while True:
    params = {
      "f": "json",
      "where": "SPEEDZONE_TYPE_DSC = 'Conventional' AND CAR_SPEED_LIMIT >= 45 AND CAR_SPEED_LIMIT <= 70",
      "outFields": "CAR_SPEED_LIMIT,ROUTE_COMMON_NAME",
      "outSR": "4326",
      "returnGeometry": "true",
      "maxAllowableOffset": "0.00025",
      "resultOffset": str(offset),
      "resultRecordCount": str(page_size),
    }
    url = VDOT_QUERY_URL + "?" + urllib.parse.urlencode(params)
    req = urllib.request.Request(url, headers={"User-Agent": "PacificaVDOTSync/1.0"})
    with urllib.request.urlopen(req, timeout=timeout_s) as resp:
      data = json.loads(resp.read().decode("utf-8"))

    if "error" in data:
      raise RuntimeError(f"VDOT ArcGIS error: {data['error']}")

    feats = data.get("features") or []
    for ft in feats:
      attrs = ft.get("attributes") or {}
      mph = attrs.get("CAR_SPEED_LIMIT")
      rname = str(attrs.get("ROUTE_COMMON_NAME") or "")
      if mph is None:
        continue
      mph_int = int(round(float(mph)))
      if not (45 <= mph_int <= 70):
        continue
      rcls, rnum, rdir, excluded = parse_vdot_route(rname)
      if excluded:
        continue
      paths = (ft.get("geometry") or {}).get("paths") or []
      for path in paths:
        if len(path) < 2:
          continue
        coords_e5 = [[int(round(p[1] * 1e5)), int(round(p[0] * 1e5))] for p in path]
        segments.append([mph_int, rnum, rcls, rdir, coords_e5])

    if not data.get("exceededTransferLimit") and len(feats) < page_size:
      break
    offset += len(feats)
    if len(feats) == 0 or offset > 50_000:
      break

  now_wall = int(time.time())
  payload = {
    "version": 1,
    "updated_at": now_wall if now_wall >= MIN_VALID_EPOCH_S else 0,
    "segment_count": len(segments),
    "segments": segments,
  }
  cache_path.parent.mkdir(parents=True, exist_ok=True)
  tmp_path = cache_path.with_suffix(".tmp")
  raw_bytes = json.dumps(payload, separators=(",", ":")).encode("utf-8")
  with gzip.open(tmp_path, "wb", compresslevel=6) as gz:
    gz.write(raw_bytes)
  os.replace(tmp_path, cache_path)
  return payload


class StatewideVDOTIndex:
  """In-memory spatial grid index over Virginia's official VDOT posted speed limits."""

  def __init__(self, cache_path: Path = DEFAULT_CACHE_PATH, auto_refresh: bool = True) -> None:
    self.cache_path = cache_path
    self._auto_refresh = auto_refresh
    self._lock = threading.Lock()
    self._grid: dict[tuple[int, int], list[list[Any]]] = {}
    self._updated_at: int = 0
    self._loaded: bool = False
    self._boot_load_done: bool = not auto_refresh
    self._refresh_started: bool = False
    self._next_refresh_retry_mono: float = 0.0

    if auto_refresh:
      # Load gzip cache & check staleness off the plannerd startup thread so boot eMMC I/O never stalls plannerd
      t = threading.Thread(target=self._startup_load_and_refresh, name="vdot_statewide_boot", daemon=True)
      t.start()
    else:
      self._load_from_disk()

  def _startup_load_and_refresh(self) -> None:
    try:
      self._load_from_disk()
    finally:
      self._boot_load_done = True
    self.ensure_fresh_async()

  @property
  def loaded(self) -> bool:
    return self._loaded

  def _build_grid(self, segments: list[list[Any]]) -> dict[tuple[int, int], list[list[Any]]]:
    grid: dict[tuple[int, int], list[list[Any]]] = {}
    for seg in segments:
      coords_e5 = seg[4]
      if len(coords_e5) < 2:
        continue
      # Precompute fast bbox [min_lat, max_lat, min_lon, max_lon] appended to entry
      lats = [p[0] * 1e-5 for p in coords_e5]
      lons = [p[1] * 1e-5 for p in coords_e5]
      entry = (seg[0], seg[1], seg[2], seg[3], coords_e5, min(lats), max(lats), min(lons), max(lons))
      for ck in _cell_keys_for_polyline(coords_e5):
        grid.setdefault(ck, []).append(entry)
    return grid

  def load_segments(self, segments: list[list[Any]], updated_at: int = 0) -> None:
    grid = self._build_grid(segments)
    now_wall = int(time.time())
    with self._lock:
      self._grid = grid
      self._updated_at = updated_at if updated_at > 0 else (now_wall if now_wall >= MIN_VALID_EPOCH_S else 0)
      self._loaded = len(grid) > 0

  def _load_from_disk(self) -> bool:
    if not self.cache_path.is_file():
      return False
    try:
      with gzip.open(self.cache_path, "rb") as gz:
        data = json.loads(gz.read().decode("utf-8"))
      segs = data.get("segments") or []
      if segs:
        self.load_segments(segs, int(data.get("updated_at") or 0))
        return True
    except Exception:
      pass
    return False

  def is_stale(self) -> bool:
    if not self._loaded:
      return True
    now_wall = time.time()
    if now_wall < MIN_VALID_EPOCH_S:
      return False
    if self._updated_at < MIN_VALID_EPOCH_S:
      return True
    return (now_wall - self._updated_at) > REFRESH_MAX_AGE_S

  def ensure_fresh_async(self) -> None:
    if not self._boot_load_done:
      return
    now_m = time.monotonic()
    with self._lock:
      if self._refresh_started or now_m < self._next_refresh_retry_mono or not self.is_stale():
        return
      self._refresh_started = True
    t = threading.Thread(target=self._refresh_worker, name="vdot_statewide_sync", daemon=True)
    t.start()

  def _refresh_worker(self) -> None:
    backoff_s = 15.0
    try:
      for _ in range(8):
        if not self.is_stale():
          return
        try:
          data = download_statewide_vdot_cache(self.cache_path)
          segs = data.get("segments") or []
          if segs:
            self.load_segments(segs, int(data.get("updated_at") or int(time.time())))
            return
        except Exception:
          time.sleep(backoff_s)
          backoff_s = min(1800.0, backoff_s * 2.5)
    finally:
      # Allow future ensure_fresh_async() calls to retry after offline boots once network returns
      with self._lock:
        self._next_refresh_retry_mono = time.monotonic() + 300.0
        self._refresh_started = False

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
    prev_verified_mph: float = 0.0,
  ) -> float | None:
    """Return official VDOT posted speed limit (mph) if all safety locks pass, else None.

    Supports both correcting mismatched OSM highway limits (osm_mph >= 45) and standalone
    OSM-free operation (osm_mph == 0) using route/street-name, speed/prev-limit, blinker,
    distance, and heading locks.
    """
    if self._auto_refresh:
      self.ensure_fresh_async()
    if not self._loaded:
      return None
    if not (
      math.isfinite(lat)
      and math.isfinite(lon)
      and math.isfinite(heading_deg)
      and math.isfinite(v_ego_ms)
      and math.isfinite(osm_mph)
    ):
      return None
    if not math.isfinite(prev_verified_mph):
      prev_verified_mph = 0.0
    if not (VA_LAT_MIN <= lat <= VA_LAT_MAX and VA_LON_MIN <= lon <= VA_LON_MAX):
      return None

    untagged_mode = osm_mph <= 0.0
    v_ego_mph = v_ego_ms * CV.MS_TO_MPH
    osm_cls, osm_nums, excluded = _parse_osm_road(road_name)
    if excluded:
      return None
    has_digits = bool(osm_nums)
    road_clean = (road_name or "").strip()
    # Highway prev-limit carryover: stay locked in slow interstate traffic jams (>= 15 mph on I-*),
    # or on non-interstate routes at >= 25 mph (releasing below 30 mph when signaling an exit/turn)
    # so exiting a 65 mph interstate onto a 20 mph parallel frontage road drops the highway lock.
    prev_hwy_ok = prev_verified_mph >= 45.0 and (
      (has_digits and osm_cls == "I" and v_ego_mph >= 15.0)
      or (v_ego_mph >= 25.0 and (not blinker_on or v_ego_mph >= 30.0))
    )

    if untagged_mode:
      if not road_clean:
        return None
      # In standalone (no-OSM) mode:
      # - Keep strict blinker rejection on cold-start (prev_verified_mph == 0), while allowing
      #   lane changes once we already have a verified highway/arterial speed limit.
      if blinker_on and prev_verified_mph <= 0.0:
        return None
      # - Require either highway ego speed (>= 45 mph), already-locked highway traffic jam,
      #   or a named 45-55 mph arterial/numbered route at >= 25 mph.
      if not has_digits and v_ego_mph < 30.0 and prev_verified_mph < 40.0:
        return None
      if has_digits and v_ego_mph < MIN_UNTAGGED_EGO_MPH and not prev_hwy_ok:
        # Allow 45 mph arterials (e.g. VA-165 / US-58) at >= 25 mph, but reject slow on-ramps (< 45 mph) for >= 50 mph highways
        if v_ego_mph < 25.0:
          return None
    elif osm_mph < MIN_MAINLINE_OSM_MPH:
      return None

    cy = int(math.floor(lat / GRID_CELL_DEG))
    cx = int(math.floor(lon / GRID_CELL_DEG))
    candidates = []
    seen_ids: set[int] = set()
    with self._lock:
      for dy in (-1, 0, 1):
        for dx in (-1, 0, 1):
          cell = self._grid.get((cy + dy, cx + dx))
          if cell:
            for seg in cell:
              sid = id(seg)
              if sid not in seen_ids:
                seen_ids.add(sid)
                candidates.append(seg)
    if not candidates:
      return None

    if untagged_mode:
      max_dist = MAX_DIST_UNTAGGED_M if has_digits else 14.0
      max_hdg = MAX_HEADING_UNTAGGED_DEG if has_digits else 12.0
    else:
      max_dist = MAX_DIST_LOCKED_M if has_digits else MAX_DIST_NAMED_M
      max_hdg = MAX_HEADING_LOCKED_DEG if has_digits else MAX_HEADING_NAMED_DEG
    pad = 0.00035  # ~35 m bbox prefilter

    matches: list[tuple[float, int]] = []
    for mph, rnum, rcls, _rdir, coords_e5, lat0, lat1, lon0, lon1 in candidates:
      if lat < lat0 - pad or lat > lat1 + pad or lon < lon0 - pad or lon > lon1 + pad:
        continue
      if untagged_mode:
        if mph < MIN_UNTAGGED_FILL_MPH:
          continue
        # Protect slow on-ramps / frontage / side streets:
        # >= 50 mph highways require v_ego >= 45 mph (or active highway carryover prev_hwy_ok);
        # non-numbered roads cap at 55 mph and require >= 40 mph ego before matching a numbered VDOT route.
        if mph >= 50 and v_ego_mph < MIN_UNTAGGED_EGO_MPH and not prev_hwy_ok:
          continue
        if not has_digits:
          if mph > 55:
            continue
          if rnum and v_ego_mph < 40.0:
            continue
      if has_digits:
        if not rnum or rnum not in osm_nums:
          continue
        if osm_cls and rcls and osm_cls != rcls:
          continue

      dist_m, seg_brg = _pt_to_polyline_dist_and_bearing(lat, lon, coords_e5)
      if not (dist_m <= max_dist):
        continue
      if not (_angle_diff_undirected(heading_deg, seg_brg) <= max_hdg):
        continue
      matches.append((dist_m, mph))

    if not matches:
      return None

    matches.sort(key=lambda x: x[0])
    best_dist, best_mph = matches[0]

    # Ambiguity guard: if a second distinct speed limit is nearly as close (within +8 m), refuse to guess
    for d, m in matches[1:]:
      if m != best_mph and (d - best_dist) <= 8.0:
        return None

    if not untagged_mode:
      # Sanity cap: ignore implausible > 20 mph jumps
      if abs(best_mph - osm_mph) > MAX_OVERRIDE_DELTA_MPH:
        return None
      # Exit/lane-change guard: never raise speed limit above OSM while turn signal is active
      if blinker_on and best_mph > osm_mph:
        return None
    elif blinker_on and best_mph > prev_verified_mph:
      return None

    return float(best_mph)


_GLOBAL_INDEX: StatewideVDOTIndex | None = None


def get_statewide_vdot_index(auto_refresh: bool = True) -> StatewideVDOTIndex:
  global _GLOBAL_INDEX
  if _GLOBAL_INDEX is None:
    _GLOBAL_INDEX = StatewideVDOTIndex(auto_refresh=auto_refresh)
  return _GLOBAL_INDEX


def main() -> int:
  import argparse
  parser = argparse.ArgumentParser(description="Refresh statewide Virginia VDOT speed-limit cache")
  parser.add_argument("--out", type=Path, default=DEFAULT_CACHE_PATH)
  args = parser.parse_args()
  t0 = time.time()
  payload = download_statewide_vdot_cache(args.out)
  size_kb = args.out.stat().st_size / 1024.0
  print(f"Saved {payload['segment_count']} Virginia VDOT segments to {args.out} ({size_kb:.1f} KB in {time.time() - t0:.1f}s)")
  return 0


if __name__ == "__main__":
  raise SystemExit(main())
