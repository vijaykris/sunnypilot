"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

import time
from collections.abc import Callable

from openpilot.cereal import log, custom
from opendbc.car import structs

from opendbc.car.chrysler.values import ChryslerFlags, RAM_DT
from openpilot.selfdrive.selfdrived.events import Events
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP

EventName = log.OnroadEvent.EventName
EventNameSP = custom.OnroadEventSP.EventName
GearShifter = structs.CarState.GearShifter

# Matches opendbc/car/chrysler/carcontroller.py, which keeps lkas_control_bit latched down to
# minSteerSpeed - 3.0 m/s (14.5 m/s, ~32.4 mph) after exceeding minSteerSpeed (17.5 m/s, ~39.1 mph),
# and enforces a mandatory 2.0 s EPS lockout after any falling edge before re-asserting.
# Keep a small 0.2 m/s cushion so latActive resets cleanly just before lkas_control_bit drops.
CHRYSLER_HIGHER_MIN_STEER_DROP_OFFSET = 2.8  # m/s
CHRYSLER_MIN_STEER_REENABLE_COOLDOWN_S = 2.0
MID_CURVE_DROP_STEER_DEG = 15.0
MID_CURVE_DROP_ALERT_S = 1.5


class ChryslerMinSteerSpeedHysteresis:
  def __init__(
    self,
    CP: structs.CarParams,
    clock_fn: Callable[[], float] = time.monotonic,
    cooldown_s: float = CHRYSLER_MIN_STEER_REENABLE_COOLDOWN_S,
  ):
    self.enabled = (
      CP.brand == 'chrysler'
      and bool(CP.flags & ChryslerFlags.HIGHER_MIN_STEERING_SPEED)
      and CP.minSteerSpeed > 0.
    )
    self.min_steer_speed = CP.minSteerSpeed
    self.drop_speed = max(CP.minSteerSpeed - CHRYSLER_HIGHER_MIN_STEER_DROP_OFFSET, 0.3)
    self.below_steer_speed = self.enabled
    self._clock = clock_fn
    self._cooldown_s = float(cooldown_s)
    self._last_drop_t = -999.0

  def update(self, CS: structs.CarState) -> bool:
    if not self.enabled:
      return abs(CS.vEgo) <= max(self.min_steer_speed, 0.3)

    now = float(self._clock())
    prev = self.below_steer_speed
    if CS.standstill or CS.steerFaultTemporary or CS.steerFaultPermanent:
      self.below_steer_speed = True
    elif abs(CS.vEgo) > self.min_steer_speed:
      if not prev or (now - self._last_drop_t) >= self._cooldown_s:
        self.below_steer_speed = False
    elif abs(CS.vEgo) < self.drop_speed:
      self.below_steer_speed = True

    if not prev and self.below_steer_speed:
      self._last_drop_t = now
    return self.below_steer_speed


class CarSpecificEventsSP:
  def __init__(self, CP: structs.CarParams, CP_SP: structs.CarParamsSP):
    self.CP = CP
    self.CP_SP = CP_SP

    self.low_speed_alert = False
    self.chrysler_steer_hysteresis = ChryslerMinSteerSpeedHysteresis(CP)
    self._prev_below_steer = self.chrysler_steer_hysteresis.below_steer_speed
    self._curve_drop_alert_until = -999.0

  def update(self, CS: structs.CarState, events: Events):
    events_sp = EventsSP()

    if self.CP.brand == 'chrysler':
      if self.CP.carFingerprint in RAM_DT:
        # remove belowSteerSpeed event from CarSpecificEvents as RAM_DT uses a different logic
        if events.has(EventName.belowSteerSpeed):
          events.remove(EventName.belowSteerSpeed)

        # TODO-SP: use if/elif to have the gear shifter condition takes precedence over the speed condition
        # TODO-SP: add 1 m/s hysteresis
        if CS.vEgo >= self.CP.minEnableSpeed:
          self.low_speed_alert = False
        if self.CP.minEnableSpeed >= 14.5 and CS.gearShifter != GearShifter.drive:
          self.low_speed_alert = True
      elif self.chrysler_steer_hysteresis.enabled:
        # Suppress noisy belowSteerSpeed alerts on straight/low-speed decelerations, EXCEPT for a
        # brief 1.5 s cue when lateral steering actively drops mid-curve (|steer| > 15 deg) so the
        # driver gets a heads-up even with OnroadScreenOff active.
        now = float(self.chrysler_steer_hysteresis._clock())
        cur_below = self.chrysler_steer_hysteresis.update(CS)
        steer_deg = abs(float(getattr(CS, "steeringAngleDeg", 0.0)))
        if not self._prev_below_steer and cur_below and steer_deg > MID_CURVE_DROP_STEER_DEG:
          self._curve_drop_alert_until = now + MID_CURVE_DROP_ALERT_S
        elif not cur_below:
          self._curve_drop_alert_until = -999.0
        self._prev_below_steer = cur_below

        if events.has(EventName.belowSteerSpeed):
          events.remove(EventName.belowSteerSpeed)
        self.low_speed_alert = bool(cur_below and now < self._curve_drop_alert_until)
      if self.low_speed_alert:
        events.add(EventName.belowSteerSpeed)

    elif self.CP.brand == 'toyota':
      if self.CP.openpilotLongitudinalControl:
        if CS.cruiseState.standstill and not CS.brakePressed and self.CP_SP.enableGasInterceptor:
          if events.has(EventName.resumeRequired):
            events.remove(EventName.resumeRequired)

    return events_sp
