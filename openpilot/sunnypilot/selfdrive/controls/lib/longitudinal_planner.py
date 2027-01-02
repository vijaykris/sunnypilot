"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

import time

from openpilot.cereal import messaging, custom
from opendbc.car import structs
from openpilot.common.constants import CV
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX, V_CRUISE_UNSET
from openpilot.selfdrive.controls.lib.curve_speed import CurveSpeed
from openpilot.sunnypilot.selfdrive.controls.lib.e2e_alerts_helper import E2EAlertsHelper
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.smart_cruise_control import SmartCruiseControl
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.speed_limit_assist import SpeedLimitAssist
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.speed_limit_resolver import SpeedLimitResolver
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.pacifica_sla_countdown import (
  HIGHWAY_MIN_LIMIT_MPH,
  HighwaySpeedCountdown,
)
from openpilot.sunnypilot.selfdrive.controls.lib.stop_hold import StopHold
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP
from openpilot.sunnypilot.models.helpers import get_active_bundle

LongitudinalPlanSource = custom.LongitudinalPlanSP.LongitudinalPlanSource
SpeedLimitAssistState = custom.LongitudinalPlanSP.SpeedLimit.AssistState
ButtonType = structs.CarState.ButtonEvent.Type
EventNameSP = custom.OnroadEventSP.EventName
_CANCEL_BUTTON_TYPES = (ButtonType.accelCruise, ButtonType.decelCruise, ButtonType.resumeCruise)


class NoCurveSpeed:
  def reset(self):
    pass

  def update(self, model, roll) -> float:
    return 0.0


class LongitudinalPlannerSP:
  dt: float

  def __init__(self, CP: structs.CarParams, CP_SP: structs.CarParamsSP, mpc):
    self.events_sp = EventsSP()
    self.resolver = SpeedLimitResolver()
    self.scc = SmartCruiseControl()
    self.sla = SpeedLimitAssist(CP, CP_SP)
    self.sla_countdown = HighwaySpeedCountdown()
    self.generation = int(model_bundle.generation) if (model_bundle := get_active_bundle()) else None
    self.source = LongitudinalPlanSource.cruise
    self.e2e_alerts_helper = E2EAlertsHelper()
    self.openpilot_longitudinal = CP.openpilotLongitudinalControl

    self.output_v_target = 0.
    self.output_a_target = 0.
    self.stop_hold = StopHold()
    self._route_curve_v_target = V_CRUISE_UNSET
    self._route_curve_active = False

  # LongitudinalPlanner assigns this every frame: a release shorter than the debounce keeps the stop
  @property
  def output_should_stop(self) -> bool:
    return self.stop_hold.should_stop

  @output_should_stop.setter
  def output_should_stop(self, should_stop: bool) -> None:
    self.stop_hold.update(should_stop)

  def update_targets(self, sm: messaging.SubMaster, v_ego: float, a_ego: float, v_cruise: float) -> tuple[float, float]:
    CS = sm['carState']
    v_cruise_cluster_kph = min(CS.vCruiseCluster, V_CRUISE_MAX)
    v_cruise_cluster = v_cruise_cluster_kph * CV.KPH_TO_MS
    # On stock-ACC + ICBM cars, controlsState.forceDecel (3 s soft-disable alert) sets v_cruise=0.0,
    # which would cause ICBM to spam ACC_Decel down to 20 mph on the highway. Hold cluster speed instead.
    if not self.openpilot_longitudinal and v_cruise <= 0.0 and v_cruise_cluster > 0.0:
      v_cruise = v_cruise_cluster

    long_enabled = sm['carControl'].enabled
    long_override = sm['carControl'].cruiseControl.override

    # Smart Cruise Control
    self.scc.update(sm, long_enabled, long_override, v_ego, a_ego, v_cruise)

    # Route-locked curve ACC pre-slowdown (2-tier exit confirmed, instant gas override)
    self._route_curve_v_target = V_CRUISE_UNSET
    self._route_curve_active = False
    tt_client = getattr(self.resolver, "_tomtom_client", None)
    if long_enabled and not long_override and tt_client is not None and hasattr(tt_client, "lookup_upcoming_curve_ms"):
      try:
        gps_svc = self.resolver._gps_location_service
        gps_data = sm[gps_svc]
        has_fix = bool(getattr(gps_data, "hasFix", True))
        recv_times = getattr(sm, "recv_time", None)
        recv_t = float(recv_times.get(gps_svc, 0.0)) if isinstance(recv_times, dict) else 0.0
        if recv_t > 0.0:
          gps_age = max(0.0, time.monotonic() - recv_t)
        elif gps_data.unixTimestampMillis <= 0.0:
          gps_age = float("inf")
        elif gps_data.unixTimestampMillis > 1e11:
          gps_age = abs(time.time() - gps_data.unixTimestampMillis * 1e-3)
        else:
          gps_age = max(0.0, time.monotonic() - gps_data.unixTimestampMillis * 1e-3)
        lat = float(gps_data.latitude)
        lon = float(gps_data.longitude)
        if has_fix and gps_age <= 10.0 and not (abs(lat) < 1.0 and abs(lon) < 1.0):
          curve = tt_client.lookup_upcoming_curve_ms(
            lat=lat,
            lon=lon,
            heading_deg=float(getattr(gps_data, "bearingDeg", 0.0)),
            v_ego_ms=float(v_ego),
            v_cruise_ms=float(v_cruise),
            left_blinker=bool(CS.leftBlinker),
            right_blinker=bool(CS.rightBlinker),
          )
          if curve is not None and 0. < curve[0] < v_cruise:
            self._route_curve_v_target = float(curve[0])
            self._route_curve_active = True
      except Exception:
        pass

    # Speed Limit Resolver
    self.resolver.update(v_ego, sm)

    # Speed Limit Assist
    has_speed_limit = self.resolver.speed_limit_valid or self.resolver.speed_limit_last_valid
    self.sla.update(long_enabled, long_override, v_ego, a_ego, v_cruise_cluster, self.resolver.speed_limit,
                    self.resolver.speed_limit_final_last, has_speed_limit, self.resolver.distance, self.events_sp)

    # Opt-out 3-2-1 highway speed-limit countdown (non-PCM stock ACC + ICBM)
    effective_cruise = v_cruise
    sla_v_target = self.sla.output_v_target
    if not self.sla.pcm_op_long:
      cancel_btn = any(
        bool(getattr(ev, "pressed", True)) and ev.type in _CANCEL_BUTTON_TYPES
        for ev in (getattr(CS, "buttonEvents", None) or ())
      )
      raw_lim_mph = (self.resolver.speed_limit * CV.MS_TO_MPH) if self.resolver.speed_limit_valid else 0.0
      target_lim_mph = round(self.resolver.speed_limit_final_last * CV.MS_TO_MPH) if has_speed_limit else 0
      curve_active = bool(
        self._route_curve_active
        or self.scc.vision.is_active
        or self.scc.map.is_active
        or abs(float(getattr(CS, "steeringAngleDeg", 0.0))) > 35.0
      )
      phys_speed_ms = float(getattr(CS.cruiseState, "speedCluster", 0.0) or getattr(CS.cruiseState, "speed", 0.0) or 0.0)
      phys_cluster_mph = round(phys_speed_ms * CV.MS_TO_MPH) if phys_speed_ms > 0.0 else round(v_cruise_cluster * CV.MS_TO_MPH)
      cd = self.sla_countdown.update(
        enabled=bool(self.sla.enabled),
        long_enabled=bool(long_enabled),
        long_override=bool(long_override),
        v_cruise_cluster_mph=round(v_cruise_cluster * CV.MS_TO_MPH),
        raw_limit_mph=raw_lim_mph,
        target_mph=target_lim_mph,
        physical_cluster_mph=phys_cluster_mph,
        v_ego_mph=float(v_ego * CV.MS_TO_MPH),
        blinking=bool(CS.leftBlinker or CS.rightBlinker),
        cancel_btn_pressed=cancel_btn,
        curve_active=curve_active,
      )
      if cd.sync_sla_active and cd.state == "applying" and cd.target_v_ms is not None:
        # Briefly pulse SLA active so card.py syncs VCruiseHelper.v_cruise_kph to the new target speed
        self.events_sp.remove(EventNameSP.speedLimitPreActive)
        self.sla._plus_hold = 0.0
        self.sla._minus_hold = 0.0
        self.sla.state = SpeedLimitAssistState.active
        self.sla.is_active = True
        self.sla.is_enabled = True
        sla_v_target = float(cd.target_v_ms)
        effective_cruise = float(cd.target_v_ms)
      else:
        if cd.suppress_sla or cd.state in ("counting", "applying"):
          self.events_sp.remove(EventNameSP.speedLimitPreActive)
          self.sla._plus_hold = 0.0
          self.sla._minus_hold = 0.0
          if raw_lim_mph >= HIGHWAY_MIN_LIMIT_MPH and self.sla.state in (SpeedLimitAssistState.preActive, SpeedLimitAssistState.active):
            self.sla.state = SpeedLimitAssistState.inactive
            self.sla.is_active = False
        if cd.chime:
          self.events_sp.add(EventNameSP.e2eChime)
        if cd.suppress_sla:
          sla_v_target = V_CRUISE_UNSET
        if cd.state == "applying" and cd.target_v_ms is not None:
          effective_cruise = float(cd.target_v_ms)

    map_v_target = min(self.scc.map.output_v_target, self._route_curve_v_target)
    targets = {
      LongitudinalPlanSource.cruise: (effective_cruise, a_ego),
      LongitudinalPlanSource.sccVision: (self.scc.vision.output_v_target, self.scc.vision.output_a_target),
      LongitudinalPlanSource.sccMap: (map_v_target, self.scc.map.output_a_target),
      LongitudinalPlanSource.speedLimitAssist: (sla_v_target, self.sla.output_a_target),
    }

    self.source = min(targets, key=lambda k: targets[k][0])
    self.output_v_target, self.output_a_target = targets[self.source]
    return self.output_v_target, self.output_a_target

  def _update_curve_speed(self) -> None:
    # with Smart Cruise Control vision on, curve slowdown is its job, not upstream's e2e curve offset
    scc_curves = self.scc.vision.enabled and self.openpilot_longitudinal
    if scc_curves != isinstance(self.curve_speed, NoCurveSpeed):
      self.curve_speed = NoCurveSpeed() if scc_curves else CurveSpeed(self.dt)

  def update(self, sm: messaging.SubMaster) -> None:
    self._update_curve_speed()

    self.events_sp.clear()
    self.e2e_alerts_helper.update(sm, self.events_sp)

  def publish_longitudinal_plan_sp(self, sm: messaging.SubMaster, pm: messaging.PubMaster) -> None:
    plan_sp_send = messaging.new_message('longitudinalPlanSP')

    plan_sp_send.valid = sm.all_checks(service_list=['carState', 'controlsState'])

    longitudinalPlanSP = plan_sp_send.longitudinalPlanSP
    longitudinalPlanSP.longitudinalPlanSource = self.source
    longitudinalPlanSP.vTarget = float(self.output_v_target)
    longitudinalPlanSP.aTarget = float(self.output_a_target)
    longitudinalPlanSP.events = self.events_sp.to_msg()

    # Smart Cruise Control
    smartCruiseControl = longitudinalPlanSP.smartCruiseControl
    # Vision Control
    sccVision = smartCruiseControl.vision
    sccVision.state = self.scc.vision.state
    sccVision.vTarget = float(self.scc.vision.output_v_target)
    sccVision.aTarget = float(self.scc.vision.output_a_target)
    sccVision.currentLateralAccel = float(self.scc.vision.current_lat_acc)
    sccVision.maxPredictedLateralAccel = float(self.scc.vision.max_pred_lat_acc)
    sccVision.enabled = self.scc.vision.is_enabled
    sccVision.active = self.scc.vision.is_active
    # Map Control
    sccMap = smartCruiseControl.map
    sccMap.state = self.scc.map.state
    sccMap.vTarget = float(min(self.scc.map.output_v_target, self._route_curve_v_target))
    sccMap.aTarget = float(self.scc.map.output_a_target)
    sccMap.enabled = bool(self.scc.map.is_enabled or self._route_curve_active)
    sccMap.active = bool(self.scc.map.is_active or self._route_curve_active)

    # Speed Limit
    speedLimit = longitudinalPlanSP.speedLimit
    resolver = speedLimit.resolver
    resolver.speedLimit = float(self.resolver.speed_limit)
    resolver.speedLimitLast = float(self.resolver.speed_limit_last)
    resolver.speedLimitFinal = float(self.resolver.speed_limit_final)
    resolver.speedLimitFinalLast = float(self.resolver.speed_limit_final_last)
    resolver.speedLimitValid = self.resolver.speed_limit_valid
    resolver.speedLimitLastValid = self.resolver.speed_limit_last_valid
    resolver.speedLimitOffset = float(self.resolver.speed_limit_offset)
    resolver.distToSpeedLimit = float(self.resolver.distance)
    resolver.source = self.resolver.source
    assist = speedLimit.assist
    assist.state = self.sla.state
    assist.enabled = self.sla.is_enabled
    assist.active = self.sla.is_active
    assist.vTarget = float(self.sla.output_v_target)
    assist.aTarget = float(self.sla.output_a_target)

    # E2E Alerts
    e2eAlerts = longitudinalPlanSP.e2eAlerts
    e2eAlerts.greenLightAlert = self.e2e_alerts_helper.green_light_alert
    e2eAlerts.leadDepartAlert = self.e2e_alerts_helper.lead_depart_alert

    pm.send('longitudinalPlanSP', plan_sp_send)
