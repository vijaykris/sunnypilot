"""Self-Learning Curve Memory for Pacifica Hybrid (sunnypilot ICBM).

Silently learns GPS entry points where EPS steering torque saturates (>= 94% for >= 0.6 s
while undershooting a real >= 40 mph curve with hands off), and on future passes along the
same heading gently trims ACC target speed (at most -5 to -7 mph below set speed, never
below 35 mph) via ICBM before the apex — zero chimes, zero sudden braking, immediately
overridden by gas pedal, and self-relaxing if future passes clear cleanly.
"""

from __future__ import annotations

import json
import math
import os
import time
from collections import deque
from pathlib import Path
from typing import Any

from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL

DEFAULT_MEMORY_PATH = Path("/data/pacifica_curve_memory.json")

MIN_LEARN_SPEED_MS = 40.0 * CV.MPH_TO_MS          # 17.88 m/s (highway/arterial curves only)
MIN_TARGET_SPEED_MS = 35.0 * CV.MPH_TO_MS         # 15.65 m/s hard floor
TRIM_STEP_MS = 5.0 * CV.MPH_TO_MS                 # -5 mph below speed that saturated EPS
MAX_TRIM_BELOW_CRUISE_MS = 7.0 * CV.MPH_TO_MS     # never trim > 7 mph below ACC set speed
SAT_TORQUE_THRESHOLD = 0.94
SAT_LAT_ACCEL_MIN = 0.90                          # m/s^2
SAT_UNDERSHOOT_RATIO = 1.15
SAT_HOLD_SECONDS = 0.6                            # 12 frames @ 20 Hz
UPSTREAM_LOOKBACK_M = 130.0                       # place entry point ~130 m before apex
MATCH_RADIUS_M = 180.0
MERGE_RADIUS_M = 250.0
MAX_HEADING_DIFF_DEG = 35.0
MAX_STORED_CURVES = 64
SAVE_COOLDOWN_S = 30.0
RELAX_TORQUE_THRESHOLD = 0.72
RELAX_STEP_MS = 1.0 * CV.MPH_TO_MS


def _dist_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
  cos_lat = math.cos(math.radians(0.5 * (lat1 + lat2)))
  return math.hypot((lon2 - lon1) * 111320.0 * cos_lat, (lat2 - lat1) * 111320.0)


def _heading_diff_deg(h1: float, h2: float) -> float:
  d = (h1 - h2 + 180.0) % 360.0 - 180.0
  return abs(d)


class CurveMemoryController:
  def __init__(self, storage_path: Path = DEFAULT_MEMORY_PATH):
    self.storage_path = storage_path
    self.curves: list[dict[str, Any]] = []
    self._gps_ring: deque[tuple[float, float, float]] = deque(maxlen=300)  # ~15 s @ 20 Hz
    self._sat_frames = 0
    self._learn_cooldown_frames = 0
    self._last_save_mono = -999.0
    self._dirty = False

    # Active zone tracking for closed-loop relaxation
    self._active_curve_idx: int | None = None
    self._active_peak_torque = 0.0
    self._active_lat_engaged = False

    self.output_v_target = 0.0
    self.active = False
    self._load()

  def _load(self) -> None:
    try:
      if self.storage_path.exists():
        data = json.loads(self.storage_path.read_text(encoding="utf-8"))
        if isinstance(data, list):
          self.curves = [c for c in data if isinstance(c, dict) and "lat" in c and "lon" in c][:MAX_STORED_CURVES]
    except Exception:
      self.curves = []

  def _save_if_due(self, force: bool = False) -> None:
    if not self._dirty:
      return
    now = time.monotonic()
    if not force and (now - self._last_save_mono) < SAVE_COOLDOWN_S:
      return
    try:
      self.storage_path.parent.mkdir(parents=True, exist_ok=True)
      tmp = self.storage_path.with_suffix(".tmp")
      tmp.write_text(json.dumps(self.curves[:MAX_STORED_CURVES], indent=2), encoding="utf-8")
      os.replace(tmp, self.storage_path)
      self._last_save_mono = now
      self._dirty = False
    except Exception:
      pass

  def _find_matching_curve(self, lat: float, lon: float, heading: float, radius_m: float = MATCH_RADIUS_M) -> int | None:
    best_i: int | None = None
    best_d = radius_m
    for idx, c in enumerate(self.curves):
      if abs(lat - c["lat"]) > 0.003 or abs(lon - c["lon"]) > 0.004:
        continue
      if _heading_diff_deg(heading, c["heading"]) > MAX_HEADING_DIFF_DEG:
        continue
      d = _dist_m(lat, lon, c["lat"], c["lon"])
      if d < best_d:
        best_d = d
        best_i = idx
    return best_i

  def _pick_upstream_entry(self, cur_lat: float, cur_lon: float, cur_heading: float) -> tuple[float, float, float]:
    best = (cur_lat, cur_lon, cur_heading)
    for lat, lon, hdg in reversed(self._gps_ring):
      d = _dist_m(lat, lon, cur_lat, cur_lon)
      best = (lat, lon, hdg)
      if d >= UPSTREAM_LOOKBACK_M:
        break
    return best

  def _record_curve(self, lat: float, lon: float, heading: float, sat_speed_ms: float) -> None:
    entry_lat, entry_lon, entry_hdg = self._pick_upstream_entry(lat, lon, heading)
    new_target = max(MIN_TARGET_SPEED_MS, sat_speed_ms - TRIM_STEP_MS)

    existing = self._find_matching_curve(entry_lat, entry_lon, entry_hdg, radius_m=MERGE_RADIUS_M)
    if existing is not None:
      c = self.curves[existing]
      c["target_ms"] = round(min(float(c["target_ms"]), new_target), 2)
      c["sat_ms"] = round(max(float(c.get("sat_ms", sat_speed_ms)), sat_speed_ms), 2)
      c["hits"] = int(c.get("hits", 1)) + 1
      c["clean_passes"] = 0
    else:
      if len(self.curves) >= MAX_STORED_CURVES:
        # Evict oldest least-hit curve
        self.curves.sort(key=lambda x: int(x.get("hits", 1)))
        self.curves.pop(0)
      self.curves.append({
        "lat": round(entry_lat, 5),
        "lon": round(entry_lon, 5),
        "heading": round(entry_hdg % 360.0, 1),
        "target_ms": round(new_target, 2),
        "sat_ms": round(sat_speed_ms, 2),
        "hits": 1,
        "clean_passes": 0,
      })
    self._dirty = True
    self._save_if_due()

  def _finish_active_pass(self) -> None:
    if self._active_curve_idx is None:
      return
    idx = self._active_curve_idx
    if 0 <= idx < len(self.curves) and self._active_lat_engaged:
      c = self.curves[idx]
      if self._active_peak_torque < RELAX_TORQUE_THRESHOLD:
        c["clean_passes"] = int(c.get("clean_passes", 0)) + 1
        if c["clean_passes"] >= 2:
          c["target_ms"] = round(float(c["target_ms"]) + RELAX_STEP_MS, 2)
          c["clean_passes"] = 0
          if c["target_ms"] >= float(c.get("sat_ms", 99.0)):
            self.curves.pop(idx)
          self._dirty = True
          self._save_if_due()
      else:
        c["clean_passes"] = 0
    self._active_curve_idx = None
    self._active_peak_torque = 0.0
    self._active_lat_engaged = False

  def update_step(
    self,
    *,
    lat: float,
    lon: float,
    heading: float,
    gps_valid: bool,
    v_ego: float,
    v_cruise: float,
    long_enabled: bool,
    long_override: bool,
    lat_active: bool,
    steering_pressed: bool,
    act_torque: float,
    desired_curv: float,
    actual_curv: float,
  ) -> float:
    """Update learning & recall for one 20 Hz step; returns safe curve target speed (m/s)."""
    self.output_v_target = v_cruise
    self.active = False

    if self._learn_cooldown_frames > 0:
      self._learn_cooldown_frames -= 1

    if not gps_valid or (abs(lat) < 1.0 and abs(lon) < 1.0):
      self._sat_frames = 0
      self._finish_active_pass()
      return v_cruise

    if v_ego > 3.0:
      self._gps_ring.append((lat, lon, heading))

    # 1. Silent curve saturation learning
    clipped_v = max(v_ego, 0.3)
    desired_lat_accel = desired_curv * (clipped_v ** 2)
    actual_lat_accel = actual_curv * (clipped_v ** 2)
    same_dir_actual = actual_lat_accel * (1.0 if desired_lat_accel >= 0.0 else -1.0)
    undershoot_ratio = abs(desired_lat_accel) / (1e-3 + max(same_dir_actual, 0.0))

    sat_now = (
      lat_active
      and not steering_pressed
      and v_ego >= MIN_LEARN_SPEED_MS
      and abs(act_torque) >= SAT_TORQUE_THRESHOLD
      and abs(desired_lat_accel) >= SAT_LAT_ACCEL_MIN
      and undershoot_ratio > SAT_UNDERSHOOT_RATIO
    )
    if sat_now:
      self._sat_frames += 1
      if self._sat_frames >= int(SAT_HOLD_SECONDS / DT_MDL) and self._learn_cooldown_frames == 0:
        self._record_curve(lat, lon, heading, v_ego)
        self._learn_cooldown_frames = int(12.0 / DT_MDL)
        self._sat_frames = 0
    else:
      self._sat_frames = max(0, self._sat_frames - 2)

    # 2. Match learned curves for gentle pre-apex speed trim
    match_idx = self._find_matching_curve(lat, lon, heading)
    if match_idx != self._active_curve_idx:
      self._finish_active_pass()
      self._active_curve_idx = match_idx
      self._active_peak_torque = 0.0
      self._active_lat_engaged = False

    if match_idx is not None:
      if lat_active:
        self._active_lat_engaged = True
        self._active_peak_torque = max(self._active_peak_torque, abs(act_torque))
      if long_enabled and not long_override and v_cruise >= MIN_LEARN_SPEED_MS:
        learned_target = float(self.curves[match_idx]["target_ms"])
        safe_floor = max(MIN_TARGET_SPEED_MS, v_cruise - MAX_TRIM_BELOW_CRUISE_MS)
        clamped_target = max(safe_floor, learned_target)
        if clamped_target < v_cruise - 0.4:
          self.output_v_target = clamped_target
          self.active = True

    self._save_if_due()
    return self.output_v_target

  def update(self, sm: Any, gps_service: str, long_enabled: bool, long_override: bool, v_ego: float, v_cruise: float) -> float:
    gps = sm[gps_service]
    has_fix = bool(getattr(gps, "hasFix", True)) and ((int(getattr(gps, "flags", 1)) & 1) != 0)
    h_acc = float(getattr(gps, "horizontalAccuracy", 0.0) or 0.0)
    gps_valid = has_fix and h_acc <= 25.0
    cs = sm['carState']
    cc = sm['carControl']
    ctrl = sm['controlsState']
    return self.update_step(
      lat=float(gps.latitude),
      lon=float(gps.longitude),
      heading=float(gps.bearingDeg),
      gps_valid=gps_valid,
      v_ego=v_ego,
      v_cruise=v_cruise,
      long_enabled=long_enabled,
      long_override=long_override,
      lat_active=bool(cc.latActive),
      steering_pressed=bool(cs.steeringPressed),
      act_torque=float(cc.actuators.torque),
      desired_curv=float(ctrl.desiredCurvature),
      actual_curv=float(ctrl.curvature),
    )
