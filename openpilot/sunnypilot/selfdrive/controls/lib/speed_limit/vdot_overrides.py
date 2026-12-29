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
from pathlib import Path

from openpilot.common.constants import CV

MAX_MATCH_DIST_M = 220.0
PERSONAL_SIGN_MAP_PATH = Path("/data/pacifica_sign_map.json")
_PERSONAL_CACHE: dict[str, tuple[float, list[dict]]] = {}


def _angular_diff_deg(a: float, b: float) -> float:
  return abs((a - b + 180.0) % 360.0 - 180.0)


def _load_personal_sign_map(path: Path = PERSONAL_SIGN_MAP_PATH) -> list[dict]:
  key = str(path)
  try:
    mtime = path.stat().st_mtime
  except OSError:
    _PERSONAL_CACHE.pop(key, None)
    return []
  cached = _PERSONAL_CACHE.get(key)
  if cached is not None and cached[0] == mtime:
    return cached[1]
  try:
    data = json.loads(path.read_text(encoding="utf-8"))
    rows = [r for r in data if isinstance(r, dict)] if isinstance(data, list) else []
  except Exception:
    rows = []
  _PERSONAL_CACHE[key] = (mtime, rows)
  return rows


def lookup_personal_sign_mph(
  lat: float,
  lon: float,
  heading_deg: float | None = None,
  *,
  path: Path = PERSONAL_SIGN_MAP_PATH,
  max_dist_m: float = MAX_MATCH_DIST_M,
) -> int | None:
  rows = _load_personal_sign_map(path)
  if not rows:
    return None
  cos_lat = math.cos(math.radians(lat))
  best_dist = max_dist_m
  best_mph: int | None = None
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
    r_hdg = r.get("heading_deg")
    if heading_deg is not None and r_hdg is not None:
      try:
        if _angular_diff_deg(float(heading_deg), float(r_hdg)) > 45.0:
          continue
      except Exception:
        pass
    dist = math.hypot((lon - plon) * 111320.0 * cos_lat, (lat - plat) * 111320.0)
    if dist < best_dist:
      best_dist = dist
      best_mph = mph
  return best_mph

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
  personal_map_path: Path = PERSONAL_SIGN_MAP_PATH,
) -> float:
  """4-tier speed-limit resolver: Personal confirmed signs -> Statewide VDOT -> spot overrides -> TomTom -> OSM.

  Also supports filling missing/untagged segments (osm_speed_limit_ms == 0).
  """
  if osm_speed_limit_ms < 0.0 or (abs(lat) < 1.0 and abs(lon) < 1.0):
    return osm_speed_limit_ms
  osm_mph = osm_speed_limit_ms * CV.MS_TO_MPH

  # Tier 0: Personal confirmed signs (/data/pacifica_sign_map.json, updated live from iPhone companion / Mac)
  personal_mph = lookup_personal_sign_mph(lat, lon, heading_deg=heading_deg, path=personal_map_path)
  if personal_mph is not None:
    if blinker_on and osm_mph > 0.0 and personal_mph > osm_mph:
      return osm_speed_limit_ms
    return float(personal_mph) * CV.MPH_TO_MS

  # Tier 1: Statewide Virginia VDOT spatial index (offline, instant, exit/overpass/express-lane safe)
  if statewide_index is not None and heading_deg is not None and getattr(statewide_index, "loaded", False):
    vdot_mph = statewide_index.lookup_mph(
      lat=lat,
      lon=lon,
      heading_deg=heading_deg,
      road_name=road_name,
      osm_mph=osm_mph,
      blinker_on=blinker_on,
      v_ego_ms=v_ego_ms,
    )
    if vdot_mph is not None:
      return float(vdot_mph) * CV.MPH_TO_MS

  # Tier 2: Built-in verified Hampton Roads spot overrides (only when OSM is tagged with known wrong speed)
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

  # Tier 3: Live TomTom Reverse Geocode over hotspot (nationwide US outside VA or VDOT gaps, 6-lock safe)
  if tomtom_client is not None and heading_deg is not None and getattr(tomtom_client, "available", False):
    tt_mph = tomtom_client.lookup_mph(
      lat=lat,
      lon=lon,
      heading_deg=heading_deg,
      road_name=road_name,
      osm_mph=osm_mph,
      blinker_on=blinker_on,
      v_ego_ms=v_ego_ms,
    )
    if tt_mph is not None:
      return float(tt_mph) * CV.MPH_TO_MS

  return osm_speed_limit_ms
