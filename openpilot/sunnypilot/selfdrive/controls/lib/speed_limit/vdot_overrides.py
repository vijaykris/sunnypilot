"""Verified VDOT official speed-limit overrides for OSM mismatches on Hampton Roads / I-64 / I-95 / I-295.

Each tuple is (lat, lon, expected_wrong_osm_mph, official_vdot_mph, route_number).
Overrides ONLY apply when:
  1. GPS is within 220 m of a verified point,
  2. Live OSM mapd speed limit still matches expected_wrong_osm_mph (+/- 2 mph) so
     overpass cross-streets are never affected and future OSM fixes auto-supersede, and
  3. If mapd provides currentRoadName with digits, it matches route_number.
"""
import json
import math
import re
import time
from pathlib import Path

from openpilot.common.constants import CV

MAX_MATCH_DIST_M = 220.0
MAX_PERSONAL_CROSS_TRACK_M = 22.0
MAX_PERSONAL_BACK_M = 35.0
PERSONAL_SIGN_MAP_PATH = Path("/data/pacifica_sign_map.json")
PERSONAL_STAT_INTERVAL_S = 2.0
_PERSONAL_CACHE: dict[str, tuple[float, tuple[int, int, int] | None, list[dict]]] = {}
_ROAD_NOISE_TOKENS = frozenset({
  "rd", "road", "st", "street", "dr", "drive", "blvd", "boulevard",
  "ave", "avenue", "pkwy", "parkway", "ln", "lane", "ct", "court",
  "way", "pl", "place", "cir", "circle", "ter", "terrace", "hwy",
  "highway", "trl", "trail", "n", "s", "e", "w", "ne", "nw", "se", "sw",
  "north", "south", "east", "west",
})
_TOKEN_RE = re.compile(r"[a-z0-9]+")
_DIGITS_RE = re.compile(r"\d+")


def _angular_diff_deg(a: float, b: float) -> float:
  return abs((a - b + 180.0) % 360.0 - 180.0)


def _core_road_tokens(name: str) -> set[str]:
  toks = _TOKEN_RE.findall((name or "").lower())
  return {t for t in toks if t not in _ROAD_NOISE_TOKENS and len(t) >= 2}


def _extract_digits(name: str) -> set[str]:
  return {str(int(d)) for d in _DIGITS_RE.findall(name or "") if d}


def _load_personal_sign_map(path: Path = PERSONAL_SIGN_MAP_PATH) -> list[dict]:
  key = str(path)
  now = time.monotonic()
  cached = _PERSONAL_CACHE.get(key)
  if path == PERSONAL_SIGN_MAP_PATH and cached is not None and (now - cached[0]) < PERSONAL_STAT_INTERVAL_S:
    return cached[2]
  try:
    st = path.stat()
    sig = (st.st_mtime_ns, st.st_size, st.st_ino)
  except OSError:
    _PERSONAL_CACHE[key] = (now, None, [])
    return []
  if cached is not None and cached[1] == sig:
    _PERSONAL_CACHE[key] = (now, sig, cached[2])
    return cached[2]
  try:
    data = json.loads(path.read_text(encoding="utf-8"))
    rows = [r for r in data if isinstance(r, dict)] if isinstance(data, list) else []
  except Exception:
    rows = []
  _PERSONAL_CACHE[key] = (now, sig, rows)
  return rows


def lookup_personal_sign_entry(
  lat: float,
  lon: float,
  heading_deg: float | None = None,
  *,
  road_name: str = "",
  path: Path | None = None,
  max_dist_m: float = MAX_MATCH_DIST_M,
) -> dict | None:
  if path is None:
    path = PERSONAL_SIGN_MAP_PATH
  if not (math.isfinite(lat) and math.isfinite(lon) and -90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0):
    return None
  rows = _load_personal_sign_map(path)
  if not rows:
    return None
  cos_lat = math.cos(math.radians(lat))
  q_road = (road_name or "").strip()
  q_core = _core_road_tokens(q_road)
  q_digits = _extract_digits(q_road)
  best_dist = max_dist_m
  best_row: dict | None = None
  for r in rows:
    try:
      plat = float(r["lat"])
      plon = float(r["lon"])
      mph = int(r["speed_mph"])
    except Exception:
      continue
    if not (15 <= mph <= 75):
      continue
    if abs(lat - plat) > 0.0025 or abs(lon - plon) > 0.003:
      continue
    r_road = str(r.get("road_name") or "").strip()
    if q_road and r_road:
      r_digits = _extract_digits(r_road)
      if q_digits and r_digits:
        if not (q_digits & r_digits):
          continue
      else:
        r_core = _core_road_tokens(r_road)
        if q_core and r_core and not (q_core & r_core):
          continue
    dx = (lon - plon) * 111320.0 * cos_lat
    dy = (lat - plat) * 110540.0
    r_hdg = r.get("heading_deg")
    if r_hdg is not None:
      try:
        r_hdg_f = float(r_hdg)
        if not math.isfinite(r_hdg_f):
          continue
        if heading_deg is not None and not (_angular_diff_deg(float(heading_deg), r_hdg_f) <= 45.0):
          continue
        h_rad = math.radians(r_hdg_f)
        along_m = dx * math.sin(h_rad) + dy * math.cos(h_rad)
        cross_m = abs(dx * math.cos(h_rad) - dy * math.sin(h_rad))
        if not (-MAX_PERSONAL_BACK_M <= along_m <= max_dist_m) or not (cross_m <= MAX_PERSONAL_CROSS_TRACK_M):
          continue
      except Exception:
        continue
    dist = math.hypot(dx, dy)
    if dist < best_dist:
      best_dist = dist
      best_row = r
  return best_row


def lookup_personal_sign_mph(
  lat: float,
  lon: float,
  heading_deg: float | None = None,
  *,
  road_name: str = "",
  path: Path | None = None,
  max_dist_m: float = MAX_MATCH_DIST_M,
) -> int | None:
  entry = lookup_personal_sign_entry(
    lat,
    lon,
    heading_deg=heading_deg,
    road_name=road_name,
    path=path,
    max_dist_m=max_dist_m,
  )
  if entry is None:
    return None
  return int(entry["speed_mph"])

VDOT_OVERRIDES: tuple[tuple[float, float, int, int, str], ...] = (
  (37.67521, -77.49953, 70, 65, '295'),
  (37.51748, -77.20958, 65, 70, '64'),
  (37.51776, -77.20527, 65, 70, '64'),
  (37.35247, -76.73132, 60, 45, '199'),
  (37.26601, -76.65235, 70, 65, '64'),
  (37.26104, -76.64873, 70, 65, '64'),
  (37.25866, -76.64699, 70, 65, '64'),
  (37.12771, -76.52006, 60, 65, '64'),
  (37.03237, -76.38034, 55, 60, '64'),
  (37.03166, -76.37519, 55, 60, '64'),
  (36.91503, -76.26553, 65, 55, '64'),
  (36.9113, -76.26232, 65, 55, '64'),
  (36.90796, -76.25858, 65, 55, '64'),
  (36.90631, -76.25652, 65, 55, '64'),
  (36.90495, -76.25472, 65, 55, '64'),
  (36.90324, -76.24882, 65, 55, '64'),
  (36.90325, -76.2436, 65, 55, '64'),
  (36.90324, -76.24101, 65, 55, '64'),
  (36.90305, -76.23941, 65, 55, '64'),
  (36.89921, -76.2349, 65, 55, '64'),
  (36.88887, -76.22963, 65, 55, '64'),
  (36.88456, -76.22347, 65, 55, '64'),
  (36.88402, -76.22173, 65, 55, '64'),
  (36.88315, -76.21892, 65, 55, '64'),
  (36.88253, -76.21689, 65, 55, '64'),
  (36.87573, -76.19832, 65, 55, '64'),
  (36.86443, -76.19542, 65, 55, '64'),
  (36.85544, -76.19595, 65, 55, '64'),
  (36.85394, -76.19605, 65, 55, '64'),
  (36.85155, -76.19623, 65, 55, '64'),
  (36.84504, -76.19624, 60, 55, '64'),
  (37.54983, -77.43478, 50, 55, '64'),
  (37.60249, -77.45781, 60, 55, '95'),
  (37.6052, -77.4554, 60, 65, '95'),
  (37.60674, -77.454, 60, 65, '95'),
  (37.60836, -77.45183, 60, 65, '95'),
  (37.6114, -77.44734, 60, 65, '95'),
  (37.61534, -77.44437, 60, 65, '95'),
  (37.61698, -77.44391, 60, 65, '95'),
  (37.6198, -77.44393, 60, 65, '95'),
  (37.62246, -77.44494, 60, 65, '95'),
  (37.27065, -76.65544, 70, 65, '64'),
)


def apply_vdot_speed_limit_override(
  lat: float,
  lon: float,
  road_name: str,
  osm_speed_limit_ms: float,
  *,
  heading_deg: float | None = None,
  blinker_on: bool = False,
  v_ego_ms: float = 0.0,
  statewide_index=None,
  tomtom_client=None,
  personal_map_path: Path | None = None,
  prev_verified_mph: float = 0.0,
) -> float:
  """TomTom-first speed-limit resolver: Personal confirmed exceptions -> Live TomTom -> Statewide VDOT -> spot overrides -> OSM.

  Also supports filling missing/untagged segments (osm_speed_limit_ms == 0).
  """
  if not math.isfinite(osm_speed_limit_ms):
    osm_speed_limit_ms = 0.0
  if not math.isfinite(v_ego_ms):
    v_ego_ms = 0.0
  if not math.isfinite(prev_verified_mph):
    prev_verified_mph = 0.0
  if not (math.isfinite(lat) and math.isfinite(lon) and -90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0):
    return osm_speed_limit_ms
  if osm_speed_limit_ms < 0.0 or (abs(lat) < 1.0 and abs(lon) < 1.0):
    return osm_speed_limit_ms
  osm_mph = osm_speed_limit_ms * CV.MS_TO_MPH
  heading_valid = heading_deg is not None and math.isfinite(float(heading_deg))

  # Tier 0: Personal confirmed exceptions (/data/pacifica_sign_map.json, road-name + 22 m lateral corridor locked)
  personal_mph = lookup_personal_sign_mph(
    lat,
    lon,
    heading_deg=heading_deg,
    road_name=road_name,
    path=personal_map_path,
  )
  if personal_mph is not None:
    if blinker_on and osm_mph > 0.0 and personal_mph > osm_mph:
      return osm_speed_limit_ms
    return float(personal_mph) * CV.MPH_TO_MS

  # Tier 1: Live TomTom Reverse Geocode over hotspot (all named roads 25-80 mph, road-name + snap locked)
  if tomtom_client is not None and heading_valid and getattr(tomtom_client, "available", False):
    tt_kw = dict(
      lat=lat,
      lon=lon,
      heading_deg=float(heading_deg),
      road_name=road_name,
      osm_mph=osm_mph,
      blinker_on=blinker_on,
      v_ego_ms=v_ego_ms,
    )
    try:
      tt_mph = tomtom_client.lookup_mph(**tt_kw, prev_verified_mph=prev_verified_mph)
    except TypeError:
      tt_mph = tomtom_client.lookup_mph(**tt_kw)
    if tt_mph is not None:
      return float(tt_mph) * CV.MPH_TO_MS

  # Tier 2: Statewide Virginia VDOT spatial index (offline fallback, exit/overpass/express-lane safe)
  if statewide_index is not None and not getattr(statewide_index, "loaded", False):
    if getattr(statewide_index, "_auto_refresh", False) and hasattr(statewide_index, "ensure_fresh_async"):
      statewide_index.ensure_fresh_async()
  if statewide_index is not None and heading_valid and getattr(statewide_index, "loaded", False):
    vdot_kw = dict(
      lat=lat,
      lon=lon,
      heading_deg=float(heading_deg),
      road_name=road_name,
      osm_mph=osm_mph,
      blinker_on=blinker_on,
      v_ego_ms=v_ego_ms,
    )
    try:
      vdot_mph = statewide_index.lookup_mph(**vdot_kw, prev_verified_mph=prev_verified_mph)
    except TypeError:
      vdot_mph = statewide_index.lookup_mph(**vdot_kw)
    if vdot_mph is not None:
      return float(vdot_mph) * CV.MPH_TO_MS

  # Tier 3: Built-in verified Hampton Roads spot overrides (offline VA fallback when OSM is tagged wrong)
  if osm_mph > 0.0:
    road_nums = set(re.findall(r"\d+", road_name or ""))
    cos_lat = math.cos(math.radians(lat))
    best_dist = MAX_MATCH_DIST_M
    best_vdot_mph = None
    for plat, plon, wrong_osm, vdot_mph, rnum in VDOT_OVERRIDES:
      if abs(osm_mph - wrong_osm) > 2.0:
        continue
      if abs(lat - plat) > 0.0025 or abs(lon - plon) > 0.003:
        continue
      if road_nums and rnum not in road_nums:
        continue
      dist = math.hypot((lon - plon) * 111320.0 * cos_lat, (lat - plat) * 111320.0)
      if dist < best_dist:
        best_dist = dist
        best_vdot_mph = vdot_mph
    if best_vdot_mph is not None:
      if blinker_on and best_vdot_mph > osm_mph:
        return osm_speed_limit_ms
      return float(best_vdot_mph) * CV.MPH_TO_MS

  return osm_speed_limit_ms
