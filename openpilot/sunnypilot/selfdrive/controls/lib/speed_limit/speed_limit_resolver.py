"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import time

import openpilot.cereal.messaging as messaging
from openpilot.cereal import custom
from openpilot.common.constants import CV
from openpilot.common.gps import get_gps_location_service
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot import PARAMS_UPDATE_PERIOD, get_sanitize_int_param
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit import LIMIT_MAX_MAP_DATA_AGE, LIMIT_MAX_LAST_AGE, LIMIT_ADAPT_ACC
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.common import Policy, OffsetType
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.vdot_overrides import apply_vdot_speed_limit_override
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.vdot_statewide import get_statewide_vdot_index
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.tomtom_speed_limit import get_tomtom_client

SpeedLimitSource = custom.LongitudinalPlanSP.SpeedLimit.Source

ALL_SOURCES = tuple(SpeedLimitSource.schema.enumerants.values())
ROUTE_GLIDE_DECEL_ACC = -0.75  # m/s^2 smooth Pacifica Hybrid regen deceleration for upcoming route drops
ROUTE_GLIDE_MAX_DIST_M = 550.0


class SpeedLimitResolver:
  limit_solutions: dict[custom.LongitudinalPlanSP.SpeedLimit.Source, float]
  distance_solutions: dict[custom.LongitudinalPlanSP.SpeedLimit.Source, float]
  v_ego: float
  speed_limit: float
  speed_limit_last: float
  speed_limit_final: float
  speed_limit_final_last: float
  distance: float
  source: custom.LongitudinalPlanSP.SpeedLimit.Source
  speed_limit_offset: float

  def __init__(self):
    self.params = Params()
    self.frame = -1

    self._gps_location_service = get_gps_location_service(self.params)
    self._vdot_index = get_statewide_vdot_index(auto_refresh=True)
    self._tomtom_client = get_tomtom_client(enabled=True)
    self.limit_solutions = {}  # Store for speed limit solutions from different sources
    self.distance_solutions = {}  # Store for distance to current speed limit start for different sources

    self.policy = self.params.get("SpeedLimitPolicy", return_default=True)
    self.policy = get_sanitize_int_param(
      "SpeedLimitPolicy",
      Policy.min().value,
      Policy.max().value,
      self.params
    )
    self._policy_to_sources_map = {
      Policy.car_state_only: [SpeedLimitSource.car],
      Policy.map_data_only: [SpeedLimitSource.map],
      Policy.car_state_priority: [SpeedLimitSource.car, SpeedLimitSource.map],
      Policy.map_data_priority: [SpeedLimitSource.map, SpeedLimitSource.car],
      Policy.combined: [SpeedLimitSource.car, SpeedLimitSource.map],
    }
    self.source = SpeedLimitSource.none
    for source in ALL_SOURCES:
      self._reset_limit_sources(source)

    self.is_metric = self.params.get_bool("IsMetric")
    self.offset_type = get_sanitize_int_param(
      "SpeedLimitOffsetType",
      OffsetType.min().value,
      OffsetType.max().value,
      self.params
    )
    self.offset_value = self.params.get("SpeedLimitValueOffset", return_default=True)

    self.speed_limit = 0.
    self.speed_limit_last = 0.
    self.speed_limit_final = 0.
    self.speed_limit_final_last = 0.
    self.speed_limit_offset = 0.
    self._no_limit_frames = 0
    self._route_glide_latched_limit = 0.

  def update_speed_limit_states(self) -> None:
    self.speed_limit_final = self.speed_limit + self.speed_limit_offset

    if self.speed_limit > 0.:
      self.speed_limit_last = self.speed_limit
      self.speed_limit_final_last = self.speed_limit_final
      self._no_limit_frames = 0
    elif self.speed_limit_last > 0.:
      self._no_limit_frames += 1
      if self._no_limit_frames >= int(LIMIT_MAX_LAST_AGE / DT_MDL):
        self.speed_limit_last = 0.
        self.speed_limit_final_last = 0.

  @property
  def speed_limit_valid(self) -> bool:
    return self.speed_limit > 0.

  @property
  def speed_limit_last_valid(self) -> bool:
    return self.speed_limit_last > 0.

  def update_params(self):
    if self.frame % int(PARAMS_UPDATE_PERIOD / DT_MDL) == 0:
      self.policy = self.params.get("SpeedLimitPolicy", return_default=True)
      self.is_metric = self.params.get_bool("IsMetric")
      self.offset_type = self.params.get("SpeedLimitOffsetType", return_default=True)
      self.offset_value = self.params.get("SpeedLimitValueOffset", return_default=True)

  def _get_speed_limit_offset(self) -> float:
    if self.offset_type == OffsetType.off:
      return 0
    elif self.offset_type == OffsetType.fixed:
      return float(self.offset_value * (CV.KPH_TO_MS if self.is_metric else CV.MPH_TO_MS))
    elif self.offset_type == OffsetType.percentage:
      return float(self.offset_value * 0.01 * self.speed_limit)
    else:
      raise NotImplementedError("Offset not supported")

  def _reset_limit_sources(self, source: custom.LongitudinalPlanSP.SpeedLimit.Source) -> None:
    self.limit_solutions[source] = 0.
    self.distance_solutions[source] = 0.

  def _get_from_car_state(self, sm: messaging.SubMaster) -> None:
    self._reset_limit_sources(SpeedLimitSource.car)
    self.limit_solutions[SpeedLimitSource.car] = sm['carStateSP'].speedLimit
    self.distance_solutions[SpeedLimitSource.car] = 0.

  def _get_from_map_data(self, sm: messaging.SubMaster) -> None:
    self._reset_limit_sources(SpeedLimitSource.map)
    self._process_map_data(sm)

  def _gps_fix_age_s(self, sm: messaging.SubMaster, gps_data) -> float:
    recv_times = getattr(sm, "recv_time", None)
    if isinstance(recv_times, dict):
      recv_t = float(recv_times.get(self._gps_location_service, 0.0))
      if recv_t > 0.0:
        return max(0.0, time.monotonic() - recv_t)
    ts_ms = float(getattr(gps_data, "unixTimestampMillis", 0.0))
    if ts_ms <= 0.0:
      return float("inf")
    if ts_ms > 1e11:
      return abs(time.time() - ts_ms * 1e-3)
    return max(0.0, time.monotonic() - ts_ms * 1e-3)

  def _process_map_data(self, sm: messaging.SubMaster) -> None:
    gps_data = sm[self._gps_location_service]
    map_data = sm['liveMapDataSP']

    if hasattr(gps_data, "hasFix") and not gps_data.hasFix:
      self._route_glide_latched_limit = 0.
      return

    gps_fix_age = self._gps_fix_age_s(sm, gps_data)
    if gps_fix_age > LIMIT_MAX_MAP_DATA_AGE:
      self._route_glide_latched_limit = 0.
      return

    # Intentionally ignore raw OSM map_data.speedLimit (crowd-sourced OSM speed tags are unreliable).
    # Keep only offline map_data.roadName for road-name locking in Personal Signs -> TomTom -> VDOT.
    blinker_on = False
    left_blinker = False
    right_blinker = False
    try:
      cs = sm['carState']
      left_blinker = bool(cs.leftBlinker)
      right_blinker = bool(cs.rightBlinker)
      blinker_on = left_blinker or right_blinker
    except Exception:
      pass
    road_name = str(getattr(map_data, "roadName", "") or "")
    heading_deg = float(getattr(gps_data, "bearingDeg", 0.0))
    prev_verified_mph = (
      float(self.speed_limit_last) * CV.MS_TO_MPH
      if (self.speed_limit_last_valid and self.speed_limit_last > 0.0)
      else 0.0
    )
    speed_limit = apply_vdot_speed_limit_override(
      float(gps_data.latitude),
      float(gps_data.longitude),
      road_name,
      0.0,
      heading_deg=heading_deg,
      blinker_on=blinker_on,
      v_ego_ms=float(self.v_ego),
      statewide_index=self._vdot_index,
      tomtom_client=self._tomtom_client,
      prev_verified_mph=prev_verified_mph,
    )
    route_ahead_ms = 0.
    route_ahead_dist = 0.
    if self._tomtom_client is not None and hasattr(self._tomtom_client, "lookup_ahead_drop_mph"):
      # Keep an already-latched predictive glide active if driver signals a lane change mid-glide
      glide_latched = self._route_glide_latched_limit > 0.
      drop_kw = dict(
        lat=float(gps_data.latitude),
        lon=float(gps_data.longitude),
        heading_deg=heading_deg,
        road_name=road_name,
        blinker_on=(blinker_on and not glide_latched),
      )
      try:
        drop = self._tomtom_client.lookup_ahead_drop_mph(
          lat=float(gps_data.latitude),
          lon=float(gps_data.longitude),
          heading_deg=heading_deg,
          road_name=road_name,
          blinker_on=blinker_on,
          allow_blinker=glide_latched,
          left_blinker=left_blinker,
          right_blinker=right_blinker,
        )
      except TypeError:
        drop = self._tomtom_client.lookup_ahead_drop_mph(**drop_kw)
      if drop is not None:
        route_ahead_ms = float(drop[0]) * CV.MPH_TO_MS
        route_ahead_dist = float(drop[1])
      elif hasattr(self._tomtom_client, "lookup_ahead_rise_mph"):
        rise = self._tomtom_client.lookup_ahead_rise_mph(
          lat=float(gps_data.latitude),
          lon=float(gps_data.longitude),
          heading_deg=heading_deg,
          road_name=road_name,
          blinker_on=blinker_on,
        )
        if rise is not None:
          route_ahead_ms = float(rise[0]) * CV.MPH_TO_MS
          route_ahead_dist = float(rise[1])
    next_speed_limit = 0.

    self._calculate_map_data_limits(
      sm,
      speed_limit,
      next_speed_limit,
      route_ahead_limit=route_ahead_ms,
      route_ahead_distance=route_ahead_dist,
    )

  def _calculate_map_data_limits(
    self,
    sm: messaging.SubMaster,
    speed_limit: float,
    next_speed_limit: float,
    route_ahead_limit: float = 0.,
    route_ahead_distance: float = 0.,
  ) -> None:
    self.limit_solutions[SpeedLimitSource.map] = speed_limit
    self.distance_solutions[SpeedLimitSource.map] = 0.

    # Predictive speed-limit pre-trigger along active TomTom route (~3.5 s before sign)
    if route_ahead_limit > 0. and (speed_limit == 0. or route_ahead_limit < speed_limit):
      already_latched = (
        self._route_glide_latched_limit > 0.
        and abs(self._route_glide_latched_limit - route_ahead_limit) < 0.25
        and route_ahead_distance <= ROUTE_GLIDE_MAX_DIST_M
        and self.v_ego >= max(0., route_ahead_limit - 3.0)
      )
      if already_latched:
        self.limit_solutions[SpeedLimitSource.map] = route_ahead_limit
        self.distance_solutions[SpeedLimitSource.map] = route_ahead_distance
        return
      if route_ahead_limit < self.v_ego:
        glide_time = (route_ahead_limit - self.v_ego) / ROUTE_GLIDE_DECEL_ACC
        glide_dist = min(
          ROUTE_GLIDE_MAX_DIST_M,
          max(self.v_ego * 3.5, self.v_ego * glide_time + 0.5 * ROUTE_GLIDE_DECEL_ACC * glide_time ** 2),
        )
        if route_ahead_distance <= glide_dist:
          self._route_glide_latched_limit = route_ahead_limit
          self.limit_solutions[SpeedLimitSource.map] = route_ahead_limit
          self.distance_solutions[SpeedLimitSource.map] = route_ahead_distance
          return
    if route_ahead_limit > speed_limit and route_ahead_limit > 0. and self.v_ego >= 5.0:
      # Pre-trigger ~3.5 s before entering a higher-speed road (works even from an unmapped connector!)
      pre_rise_dist = min(180.0, max(35.0, self.v_ego * 3.5))
      if route_ahead_distance <= pre_rise_dist:
        self._route_glide_latched_limit = 0.
        self.limit_solutions[SpeedLimitSource.map] = route_ahead_limit
        self.distance_solutions[SpeedLimitSource.map] = route_ahead_distance
        return
    self._route_glide_latched_limit = 0.
    # Intentionally do NOT apply unfiltered OSM map_data.speedLimitAhead here:
    # OSM ahead tags bypass TomTom/VDOT/Personal verification and can inject bad/exit-ramp drops
    # (e.g. 55 -> 25 mph or 25 km/h typos). Predictive ahead drops come exclusively from
    # route-locked TomTom Routing above when an Apple Maps route is active.

  def _get_source_solution_according_to_policy(self) -> custom.LongitudinalPlanSP.SpeedLimit.Source:
    sources_for_policy = self._policy_to_sources_map[Policy(self.policy)]

    if Policy(self.policy) != Policy.combined:
      # They are ordered in the order of preference, so we pick the first that's non-zero
      for source in sources_for_policy:
        if self.limit_solutions[source] > 0.:
          return source
      return SpeedLimitSource.none

    sources_with_limits = [(s, limit) for s, limit in [(s, self.limit_solutions[s]) for s in sources_for_policy] if limit > 0.]
    if sources_with_limits:
      return min(sources_with_limits, key=lambda x: x[1])[0]

    return SpeedLimitSource.none

  def _resolve_limit_sources(self, sm: messaging.SubMaster) -> tuple[float, float, custom.LongitudinalPlanSP.SpeedLimit.Source]:
    """Get limit solutions from each data source"""
    self._get_from_car_state(sm)
    self._get_from_map_data(sm)

    source = self._get_source_solution_according_to_policy()
    speed_limit = self.limit_solutions[source] if source else 0.
    distance = self.distance_solutions[source] if source else 0.

    return speed_limit, distance, source

  def update(self, v_ego: float, sm: messaging.SubMaster) -> None:
    self.v_ego = v_ego
    self.update_params()

    self.speed_limit, self.distance, self.source = self._resolve_limit_sources(sm)
    self.speed_limit_offset = self._get_speed_limit_offset()

    self.update_speed_limit_states()

    self.frame += 1
