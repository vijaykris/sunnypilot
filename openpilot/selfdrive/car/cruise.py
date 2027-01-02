import math
import time
import numpy as np

from opendbc.car.structs import car
from openpilot.common.constants import CV
from openpilot.sunnypilot.selfdrive.car.cruise_ext import VCruiseHelperSP


# WARNING: this value was determined based on the model's training distribution,
#          model predictions above this speed can be unpredictable
# V_CRUISE's are in kph
V_CRUISE_MIN = 8
V_CRUISE_MAX = 145
V_CRUISE_UNSET = 255
V_CRUISE_INITIAL = 40
IMPERIAL_INCREMENT = round(CV.MPH_TO_KPH, 1)  # round here to avoid rounding errors incrementing set speed

ButtonEvent = car.CarState.ButtonEvent
ButtonType = car.CarState.ButtonEvent.Type
CRUISE_LONG_PRESS = 50
CRUISE_NEAREST_FUNC = {
  ButtonType.accelCruise: math.ceil,
  ButtonType.decelCruise: math.floor,
}
CRUISE_INTERVAL_SIGN = {
  ButtonType.accelCruise: +1,
  ButtonType.decelCruise: -1,
}


class VCruiseHelper(VCruiseHelperSP):
  def __init__(self, CP, CP_SP):
    VCruiseHelperSP.__init__(self, CP, CP_SP)
    self.CP = CP
    self.v_cruise_kph = V_CRUISE_UNSET
    self.v_cruise_cluster_kph = V_CRUISE_UNSET
    self.v_cruise_kph_last = 0
    self._non_pcm_enabled_prev = False
    self._last_engage_button = None
    self._last_engage_button_t = 0.0
    self._last_non_pcm_v_cruise_kph = None
    self._last_non_pcm_road_limit_mph = None
    self.button_timers = {ButtonType.decelCruise: 0, ButtonType.accelCruise: 0}
    self.button_change_states = {btn: {"standstill": False, "enabled": False} for btn in self.button_timers}

  @property
  def v_cruise_initialized(self):
    return self.v_cruise_kph != V_CRUISE_UNSET

  def _snap_mph_up_5(self, v_kph: float) -> float:
    v_mph = round(v_kph * CV.KPH_TO_MS * CV.MS_TO_MPH)
    snapped_mph = max(25, int(self.v_cruise_min), ((v_mph + 4) // 5) * 5)
    return float(np.clip(round(snapped_mph * CV.MPH_TO_KPH, 1), self._min_v_cruise_kph(False), V_CRUISE_MAX))

  def update_v_cruise(self, CS, enabled, is_metric):
    self.v_cruise_kph_last = self.v_cruise_kph

    self.get_minimum_set_speed(is_metric)

    _enabled = self.update_enabled_state(CS, enabled)
    for b in CS.buttonEvents:
      if b.type.raw in (
        ButtonType.resumeCruise, ButtonType.setCruise, ButtonType.decelCruise, ButtonType.accelCruise
      ):
        if not _enabled and b.pressed:
          self._last_engage_button = b.type.raw
          self._last_engage_button_t = time.monotonic()
        elif not b.pressed and self._last_engage_button == b.type.raw:
          self._last_engage_button_t = time.monotonic()
    if (
      not _enabled
      and self._last_engage_button is not None
      and self.enable_button_timers.get(self._last_engage_button, 0) > 0
    ):
      self._last_engage_button_t = time.monotonic()

    if CS.cruiseState.available:
      if not self.CP.pcmCruise or (not self.CP_SP.pcmCruiseSpeed and _enabled):
        # On initial ICBM engagement: RES restores last true openpilot set speed (immune to EV Ramp / SCC-V
        # cluster dips clobbering Chrysler's PCM memory), while SET seeds from live vEgo (immune to stale DAS_4).
        if (
          not self.CP_SP.pcmCruiseSpeed
          and _enabled
          and not self._non_pcm_enabled_prev
        ):
          if self._last_engage_button is not None and (time.monotonic() - self._last_engage_button_t) > 1.5:
            self._last_engage_button = None
          step_5_engage = (
            not is_metric
            and self.custom_acc_enabled
            and int(np.clip(self.short_increment, 1, 10)) == 5
          )
          sl_engage_kph = self._engage_speed_limit_kph(CS, is_metric)
          cur_road_lim_mph = round(self.live_speed_limit_ms * CV.MS_TO_MPH) if self.live_speed_limit_valid else None
          if self._last_engage_button == ButtonType.resumeCruise:
            new_road = (
              cur_road_lim_mph is not None
              and (
                self._last_non_pcm_road_limit_mph is None
                or abs(cur_road_lim_mph - self._last_non_pcm_road_limit_mph) >= 5
              )
            )
            # Safety guard on unmapped side/suburban streets (left a mapped highway -> no live speed limit):
            # never let RES snap back to a stale highway set speed (> 45 mph) when much slower (< 45 mph, >= 15 mph gap).
            v_ego_mph = CS.vEgo * CV.MS_TO_MPH
            last_v_cruise_mph = (
              (self._last_non_pcm_v_cruise_kph * CV.KPH_TO_MS * CV.MS_TO_MPH)
              if self._last_non_pcm_v_cruise_kph is not None
              else 0.0
            )
            stale_highway_on_side_street = (
              self.sla_assist_mode
              and sl_engage_kph is None
              and self._last_non_pcm_road_limit_mph is not None
              and self._last_non_pcm_v_cruise_kph is not None
              and last_v_cruise_mph > 45.0
              and v_ego_mph < 45.0
              and (last_v_cruise_mph - v_ego_mph) >= 15.0
            )
            if sl_engage_kph is not None and (self._last_non_pcm_v_cruise_kph is None or new_road):
              self.v_cruise_kph = sl_engage_kph
            elif stale_highway_on_side_street:
              self._last_non_pcm_v_cruise_kph = None
              if step_5_engage:
                self.v_cruise_kph = self._snap_mph_up_5(CS.vEgo * CV.MS_TO_KPH)
              else:
                min_kph = self._min_v_cruise_kph(is_metric)
                self.v_cruise_kph = float(np.clip(round(CS.vEgo * CV.MS_TO_KPH, 1), min_kph, V_CRUISE_MAX))
            elif self._last_non_pcm_v_cruise_kph is not None:
              self.v_cruise_kph = self._last_non_pcm_v_cruise_kph
          elif self._last_engage_button in (ButtonType.setCruise, ButtonType.accelCruise, ButtonType.decelCruise):
            if sl_engage_kph is not None:
              self.v_cruise_kph = sl_engage_kph
            elif step_5_engage:
              self.v_cruise_kph = self._snap_mph_up_5(CS.vEgo * CV.MS_TO_KPH)
            else:
              min_kph = self._min_v_cruise_kph(is_metric)
              self.v_cruise_kph = float(np.clip(round(CS.vEgo * CV.MS_TO_KPH, 1), min_kph, V_CRUISE_MAX))
          elif (
            self._last_engage_button != ButtonType.resumeCruise
            and sl_engage_kph is not None
          ):
            self.v_cruise_kph = sl_engage_kph
          elif (
            self._last_engage_button != ButtonType.resumeCruise
            and step_5_engage
            and self.v_cruise_kph not in (V_CRUISE_UNSET, -1)
            and self.v_cruise_kph > 0
          ):
            self.v_cruise_kph = self._snap_mph_up_5(self.v_cruise_kph)
          self._last_engage_button = None
        self._non_pcm_enabled_prev = _enabled

        # if stock cruise is completely disabled, then we can use our own set speed logic
        self._update_v_cruise_non_pcm(CS, _enabled, is_metric)
        self.update_speed_limit_assist_v_cruise_non_pcm()
        if self.v_cruise_kph not in (V_CRUISE_UNSET, -1) and self.v_cruise_kph > 0:
          self._last_non_pcm_v_cruise_kph = self.v_cruise_kph
          if self.live_speed_limit_valid and self.live_speed_limit_ms >= (24.5 * CV.MPH_TO_MS):
            self._last_non_pcm_road_limit_mph = round(self.live_speed_limit_ms * CV.MS_TO_MPH)
          elif not self.live_speed_limit_valid:
            self._last_non_pcm_road_limit_mph = None
        self.v_cruise_cluster_kph = self.v_cruise_kph
      else:
        self._non_pcm_enabled_prev = False
        self.v_cruise_kph = CS.cruiseState.speed * CV.MS_TO_KPH
        self.v_cruise_cluster_kph = CS.cruiseState.speedCluster * CV.MS_TO_KPH
        if CS.cruiseState.speed == 0:
          self.v_cruise_kph = V_CRUISE_UNSET
          self.v_cruise_cluster_kph = V_CRUISE_UNSET
        elif CS.cruiseState.speed == -1:
          self.v_cruise_kph = -1
          self.v_cruise_cluster_kph = -1
    else:
      self._non_pcm_enabled_prev = False
      self._last_engage_button = None
      self._last_non_pcm_v_cruise_kph = None
      self._last_non_pcm_road_limit_mph = None
      self.v_cruise_kph = V_CRUISE_UNSET
      self.v_cruise_cluster_kph = V_CRUISE_UNSET

    if not self.CP.pcmCruise or not self.CP_SP.pcmCruiseSpeed:
      self.update_button_timers(CS, enabled)

  def _update_v_cruise_non_pcm(self, CS, enabled, is_metric):
    # handle button presses. TODO: this should be in state_control, but a decelCruise press
    # would have the effect of both enabling and changing speed is checked after the state transition
    if not enabled:
      return

    long_press = False
    button_type = None

    v_cruise_delta = 1. if is_metric else IMPERIAL_INCREMENT

    for b in CS.buttonEvents:
      if b.type.raw in self.button_timers and not b.pressed:
        if self.button_timers[b.type.raw] > CRUISE_LONG_PRESS:
          return  # end long press
        button_type = b.type.raw
        break
    else:
      for k, timer in self.button_timers.items():
        if timer and timer % CRUISE_LONG_PRESS == 0:
          button_type = k
          long_press = True
          break

    if button_type is None:
      return

    # Don't adjust speed when pressing resume to exit standstill
    cruise_standstill = self.button_change_states[button_type]["standstill"] or CS.cruiseState.standstill
    if button_type == ButtonType.accelCruise and cruise_standstill:
      return

    # Don't adjust speed if we've enabled since the button was depressed (some ports enable on rising edge)
    if not self.button_change_states[button_type]["enabled"]:
      return

    # Speed Limit Assist for Non PCM long cars.
    # True: Disallow set speed changes when user confirmed the target set speed during preActive state
    # False: Allow set speed changes as SLA is not requesting user confirmation
    if self.update_speed_limit_assist_pre_active_confirmed(button_type):
      return

    pre_button_v_cruise_kph = self.v_cruise_kph
    jve_inverted_imperial = (
      not is_metric
      and self.custom_acc_enabled
      and int(np.clip(self.short_increment, 1, 10)) == 5
    )
    if jve_inverted_imperial:
      v_mph = round(self.v_cruise_kph * CV.KPH_TO_MS * CV.MS_TO_MPH)
      if long_press:
        # jvePilot inverted mapping: 0.5 s hold fine-tunes by exact +/-1 mph
        if button_type == ButtonType.accelCruise:
          next_mph = v_mph + 1
        else:
          next_mph = max(int(self.v_cruise_min), v_mph - 1)
      else:
        # jvePilot inverted mapping: quick tap jumps to next/prev 5 mph multiple (+/-5 mph)
        if button_type == ButtonType.accelCruise:
          next_mph = ((v_mph // 5) + 1) * 5
        else:
          next_mph = max(int(self.v_cruise_min), ((v_mph - 1) // 5) * 5)
      self.v_cruise_kph = next_mph * CV.MPH_TO_KPH
    else:
      long_press, v_cruise_delta = VCruiseHelperSP.update_v_cruise_delta(self, long_press, v_cruise_delta)
      if long_press and self.v_cruise_kph % v_cruise_delta != 0:  # partial interval
        self.v_cruise_kph = CRUISE_NEAREST_FUNC[button_type](self.v_cruise_kph / v_cruise_delta) * v_cruise_delta
      else:
        self.v_cruise_kph += v_cruise_delta * CRUISE_INTERVAL_SIGN[button_type]

    # On SET+/setCruise when already driving faster than set speed (e.g., after gas override,
    # even if driver lifted off gas > 0.8s before tapping), jump to at least vEgo (next 5 mph)
    # so openpilot matches Chrysler's PCM instead of dragging cluster speed back down.
    # On SET- (decelCruise), only jump up to vEgo when foot is actively pressing the gas pedal.
    v_ego_kph = CS.vEgo * CV.MS_TO_KPH
    jump_to_ego = (
      not long_press
      and v_ego_kph > pre_button_v_cruise_kph
      and (
        button_type in (ButtonType.accelCruise, ButtonType.setCruise)
        or (button_type == ButtonType.decelCruise and CS.gasPressed)
      )
    )
    if jump_to_ego:
      target_kph = self._snap_mph_up_5(v_ego_kph) if (jve_inverted_imperial and not long_press) else v_ego_kph
      self.v_cruise_kph = max(self.v_cruise_kph, target_kph)

    self.v_cruise_kph = float(np.clip(round(self.v_cruise_kph, 1), self._min_v_cruise_kph(is_metric), V_CRUISE_MAX))

  def update_button_timers(self, CS, enabled):
    # increment timer for buttons still pressed
    for k in self.button_timers:
      if self.button_timers[k] > 0:
        self.button_timers[k] += 1

    for b in CS.buttonEvents:
      if b.type.raw in self.button_timers:
        # Start/end timer and store current state on change of button pressed
        self.button_timers[b.type.raw] = 1 if b.pressed else 0
        self.button_change_states[b.type.raw] = {
          "standstill": CS.cruiseState.standstill,
          "enabled": enabled,
        }

  def initialize_v_cruise(self, CS, initial_speed: int) -> None:
    # initializing is handled by the PCM
    if self.CP.pcmCruise:
      return

    if any(b.type in (ButtonType.accelCruise, ButtonType.resumeCruise) for b in CS.buttonEvents) and self.v_cruise_initialized:
      self.v_cruise_kph = self.v_cruise_kph_last
    else:
      self.v_cruise_kph = int(round(np.clip(max(CS.vEgo * CV.MS_TO_KPH, initial_speed), V_CRUISE_INITIAL, V_CRUISE_MAX)))

    self.v_cruise_cluster_kph = self.v_cruise_kph
