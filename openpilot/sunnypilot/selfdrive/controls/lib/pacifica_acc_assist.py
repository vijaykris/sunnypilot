"""Pacifica Hybrid Stock-ACC + ICBM Practical Driving Assist (pure Python).

Four tightly-gated quality-of-life layers for stock Chrysler ACC with ICBM + openpilot 1.0:
  1. EV-Only Smooth Acceleration Ramp: caps ICBM cluster set speed ahead of vEgo so stock
     Chrysler ACC accelerates smoothly on electric motors instead of flooring throttle and
     firing up the cold V6 gas engine on large speed gaps (e.g. RES 20 -> 55 mph).
  2. Lead-Vanished Anti-Surge Guard: when a slower lead holding you >= 10 mph below set speed
     suddenly turns off/changes lanes and modelV2 does not see open acceleration ahead, clamps
     cluster speed near vEgo (or cancels ACC if a stop is ahead) to prevent lunging.
  3. Red-Light / Stop-Sign Coast-Cancel: on surface streets (20-56 mph, never highway > 56 mph)
     with no close lead ahead, when Scarab (modelV2) confidently predicts a full stop ahead for
     >= 0.65 s, smoothly cancels stock ACC (+ soft prompt chime) so hybrid regen starts slowing.
  4. Turn-Lane / Off-Ramp Blinker Auto-Coast: when blinking and either turning the wheel >= 22 deg
     in the blinker direction or modelV2 predicts turn deceleration on surface streets, silently
     cancels stock ACC so hybrid regen coasts cleanly into the turn (never fires on straight
     highway lane changes).

Driver always has instant override: pressing gas or brake immediately resets/suppresses all guards.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path

from openpilot.common.constants import CV
from openpilot.common.realtime import DT_CTRL

EV_RAMP_MODE_PATH = Path("/data/pacifica_ev_ramp_mode")
EV_RAMP_MODE_ON = "on"
EV_RAMP_MODE_OFF = "off"
EV_RAMP_MODES = (
  EV_RAMP_MODE_ON,
  EV_RAMP_MODE_OFF,
)


def read_ev_ramp_mode(path: Path = EV_RAMP_MODE_PATH) -> str:
  try:
    val = path.read_text(encoding="utf-8").strip()
    if val in EV_RAMP_MODES:
      return val
    # Migrate any earlier mode value cleanly
    if val in ("always + popup", "res + traffic"):
      return EV_RAMP_MODE_ON
  except Exception:
    pass
  return EV_RAMP_MODE_ON


def write_ev_ramp_mode(mode: str, path: Path = EV_RAMP_MODE_PATH) -> None:
  if mode not in EV_RAMP_MODES:
    return
  try:
    tmp = path.with_suffix(".tmp")
    tmp.write_text(mode + "\n", encoding="utf-8")
    tmp.replace(path)
  except Exception:
    pass


HYBRID_HUD_MODE_PATH = Path("/data/pacifica_hybrid_hud_mode")
HYBRID_HUD_SHM_PATH = Path("/dev/shm/pacifica_hybrid_hud.json")
HYBRID_HUD_MODE_ON = "on"
HYBRID_HUD_MODE_OFF = "off"
HYBRID_HUD_MODES = (
  HYBRID_HUD_MODE_ON,
  HYBRID_HUD_MODE_OFF,
)


def read_hybrid_hud_mode(path: Path = HYBRID_HUD_MODE_PATH) -> str:
  try:
    val = path.read_text(encoding="utf-8").strip()
    if val in HYBRID_HUD_MODES:
      return val
  except Exception:
    pass
  return HYBRID_HUD_MODE_ON


def write_hybrid_hud_mode(mode: str, path: Path = HYBRID_HUD_MODE_PATH) -> None:
  if mode not in HYBRID_HUD_MODES:
    return
  try:
    tmp = path.with_suffix(".tmp")
    tmp.write_text(mode + "\n", encoding="utf-8")
    tmp.replace(path)
  except Exception:
    pass

# --- 1. Power-Aware EV Smooth Ramp (3-zone deadband: brisk low-speed, zero hunting, stays under ~70 kW V6 line) ---
EV_RAMP_LOW_SPEED_LEAD_MPH = 12    # Brisk electric pull below 30 mph (plenty of kW headroom!)
EV_RAMP_HIGH_SPEED_LEAD_MPH = 5    # Smooth base lead at 45+ mph where P = F*v rises fast
EV_RAMP_POWER_TIGHT_LEAD_MPH = 3   # Tight lead when live HV kW approaches the V6 kick-on line
EV_RAMP_PULLDOWN_GAP_MPH = 10      # Hysteresis before pulling cluster cap down
EV_RAMP_STEP_HYST_MPH = 2          # Avoid 1 mph cluster chatter while climbing
EV_RAMP_FLOOR_MPH = 25             # Never hold below the 25 mph local-road SET floor
EV_POWER_SOFT_KW = 48.0            # Fallback wheel-kW Zone 2 hold threshold
EV_POWER_HARD_KW = 58.0            # Fallback wheel-kW Zone 3 active pulldown threshold
EV_HV_SOFT_KW = 50.0               # Live CAN 0x2BD Zone 2 hold threshold (holds steady -> zero reversals!)
EV_HV_HARD_KW = 60.0               # Live CAN 0x2BD Zone 3 active pulldown threshold (V6 cranks at ~70-73 kW HV)
EV_PULLDOWN_COOLDOWN_S = 1.2       # Brief hold after a Zone 3 pulldown so cap never bounces right back up
EV_CAN_KW_TAU_S = 0.10             # Fast filter for already-clean 10 Hz CAN 0x2BD HV kW
EV_EST_KW_TAU_S = 0.25             # Smoother filter for physics aEgo fallback
EV_LEAD_ATTACK_TAU_S = 0.20        # Fast lead tightening when kW climbs toward V6 line
EV_LEAD_RELEASE_TAU_S = 2.0        # Smooth slow lead release when kW drops (prevents sawtooth chatter)
PACIFICA_MASS_KG = 2350.0
ENGAGE_SETTLE_S = 0.25             # Wait for plannerd vTarget to settle (avoids 90 mph boot-placeholder flash)
PAC_MIN_ACC_MPH = 20

# --- 2. Lead-Vanished Anti-Surge ---
HOLD_LEAD_MAX_DREL_M = 45.0
HOLD_LEAD_MIN_GAP_MPH = 10.0
HOLD_LEAD_CONFIRM_S = 1.0
LEAD_JUMP_M = 18.0
ANTI_SURGE_DURATION_S = 4.0
ANTI_SURGE_OPEN_ROAD_DV_MS = 3.0  # modelV2 3s speed must be < vEgo + 3 m/s to hold anti-surge

# --- 3. Red-Light / Stop-Sign Coast-Cancel ---
RED_LIGHT_MIN_V_MS = 20.0 * CV.MPH_TO_MS   # 8.94 m/s
RED_LIGHT_MAX_V_MS = 56.0 * CV.MPH_TO_MS   # 25.03 m/s (surface streets only, never highway)
RED_LIGHT_LEAD_CLEAR_M = 65.0
RED_LIGHT_V7S_MAX_MS = 5.0                 # ~11.2 mph predicted at t ~ 7.7 s (idx 28)
RED_LIGHT_VEND_MAX_MS = 2.0                # ~4.5 mph predicted at t = 10 s (idx 32)
RED_LIGHT_DECEL_DROP_MS = 2.5              # model wants at least 2.5 m/s slower by t ~ 3.2 s (idx 18)
RED_LIGHT_CONFIRM_S = 0.50
RED_LIGHT_COOLDOWN_S = 6.0

# --- 5. Early Traffic-Block / Queue Pre-Slow (surface streets only) ---
QUEUE_SLOW_MIN_V_MS = 20.0 * CV.MPH_TO_MS
QUEUE_SLOW_MAX_V_MS = 56.0 * CV.MPH_TO_MS
QUEUE_SLOW_MIN_DREL_M = 25.0
QUEUE_SLOW_MAX_DREL_M = 115.0
QUEUE_SLOW_MAX_VLEAD_MS = 11.2             # ~25 mph slow/stopped queue ahead
QUEUE_SLOW_MIN_CLOSING_MS = -8.5           # ~-19 mph closing rate
QUEUE_SLOW_CONFIRM_S = 0.35
QUEUE_SLOW_MAX_AEGO = -0.45                # Skip if stock ACC is already braking meaningfully

# --- 4. Turn-Lane / Off-Ramp Blinker Auto-Coast ---
BLINKER_MIN_V_MS = 15.0 * CV.MPH_TO_MS
BLINKER_STEER_MAX_V_MS = 45.0 * CV.MPH_TO_MS  # never fire steer-based cancel on highway ramps > 45 mph
BLINKER_STEER_DEG = 28.0                      # real turn / tight ramp (highway curve lane change is < 22 deg)
BLINKER_STEER_CONFIRM_S = 0.25
BLINKER_DECEL_MAX_V_MS = 52.0 * CV.MPH_TO_MS
BLINKER_DECEL_DROP_MS = 3.5                   # ~8 mph predicted drop by t ~ 3.9 s (idx 20)
BLINKER_DECEL_V5S_MAX_MS = 12.0               # ~27 mph predicted at t ~ 5.6 s (idx 24)
BLINKER_DECEL_CONFIRM_S = 0.50
BLINKER_COOLDOWN_S = 4.0


@dataclass
class AccAssistOutput:
  cluster_speed_cap_mph: int | None = None
  popup_target_mph: int | None = None
  ev_power_kw: float = 0.0
  cancel_acc: bool = False
  soft_chime: bool = False
  reason: str = ""


class PacificaAccAssist:
  def __init__(self, dt: float = DT_CTRL, mode_path: Path = EV_RAMP_MODE_PATH, poll_disk: bool = True) -> None:
    self.dt = dt
    self._mode_path = mode_path
    self._poll_disk = bool(poll_disk)
    self._mode_poll_frames = 0
    self.ev_ramp_mode: str = read_ev_ramp_mode(self._mode_path)
    # Feature 1 state
    self._ev_ramp_cap_mph: int | None = None
    self._ev_power_kw_filt: float = 0.0
    self._ev_power_trim_mph: float = 0.0
    self._ev_pulldown_cd_s: float = 0.0
    self._enabled_s: float = 0.0
    # Feature 2 state
    self._holding_lead_s: float = 0.0
    self._prev_lead_present: bool = False
    self._prev_lead_drel: float = 999.0
    self._anti_surge_timer_s: float = 0.0
    self._anti_surge_cap_mph: int | None = None
    self._lead_vanished_stop_s: float = 0.0
    self._lead_vanished_stop_armed: bool = False
    # Feature 3 state
    self._red_light_s: float = 0.0
    self._red_light_cooldown_s: float = 0.0
    # Feature 4 state
    self._blinker_steer_s: float = 0.0
    self._blinker_decel_s: float = 0.0
    self._blinker_cooldown_s: float = 0.0
    # Feature 5 state
    self._queue_slow_s: float = 0.0
    self._queue_slow_cap_mph: int | None = None

  def reset(self) -> None:
    self._ev_ramp_cap_mph = None
    self._ev_power_kw_filt = 0.0
    self._ev_power_trim_mph = 0.0
    self._ev_pulldown_cd_s = 0.0
    self._enabled_s = 0.0
    self._holding_lead_s = 0.0
    self._prev_lead_present = False
    self._prev_lead_drel = 999.0
    self._anti_surge_timer_s = 0.0
    self._anti_surge_cap_mph = None
    self._lead_vanished_stop_s = 0.0
    self._lead_vanished_stop_armed = False
    self._red_light_s = 0.0
    self._blinker_steer_s = 0.0
    self._blinker_decel_s = 0.0
    self._queue_slow_s = 0.0
    self._queue_slow_cap_mph = None

  @staticmethod
  def _extract_model_profile(
    model_v_x: list[float] | tuple[float, ...] | None,
    model_x: list[float] | tuple[float, ...] | None,
  ) -> tuple[float, float, float, float, float, float] | None:
    if not model_v_x or not model_x or len(model_v_x) < 33 or len(model_x) < 33:
      return None
    # ModelConstants.T_IDXS: idx 18 (~3.2s), 20 (~3.9s), 24 (~5.6s), 28 (~7.7s), 32 (10.0s)
    return (
      float(model_v_x[18]),
      float(model_v_x[20]),
      float(model_v_x[24]),
      float(model_v_x[28]),
      float(model_v_x[32]),
      float(model_x[32]),
    )

  @staticmethod
  def estimate_ev_power_kw(v_ego: float, a_ego: float, climb_mps: float = 0.0) -> float:
    """Estimate live wheel propulsion power (kW) for a 2023 Pacifica Hybrid (~2350 kg), including uphill climb."""
    v = max(0.0, v_ego)
    a = max(0.0, a_ego)
    climb = max(0.0, climb_mps) if v > 3.0 else 0.0
    return (PACIFICA_MASS_KG * (a * v + 9.81 * climb) + 220.0 * v + 0.42 * (v ** 3)) / 1000.0

  def update_step(
    self,
    *,
    enabled: bool,
    is_metric: bool,
    v_ego: float,
    v_target_mph: int,
    v_cluster_mph: int,
    gas_pressed: bool,
    brake_pressed: bool,
    standstill: bool,
    left_blinker: bool,
    right_blinker: bool,
    steer_angle_deg: float,
    lead_present: bool,
    lead_drel: float,
    model_v_x: list[float] | tuple[float, ...] | None,
    model_x: list[float] | tuple[float, ...] | None,
    user_speed_button: bool = False,
    a_ego: float = 0.0,
    climb_mps: float = 0.0,
    hv_power_kw: float | None = None,
    engine_rpm: int = 0,
    ev_soc_pct: int | None = None,
    lead_vlead: float = 0.0,
    lead_vrel: float = 0.0,
    lead_yrel: float = 0.0,
    lead_prob: float = 0.0,
    ev_ramp_mode: str | None = None,
  ) -> AccAssistOutput:
    if ev_ramp_mode is not None:
      self.ev_ramp_mode = ev_ramp_mode
    elif self._poll_disk:
      self._mode_poll_frames += 1
      if self._mode_poll_frames >= int(1.0 / self.dt):
        self._mode_poll_frames = 0
        self.ev_ramp_mode = read_ev_ramp_mode(self._mode_path)

    self._red_light_cooldown_s = max(0.0, self._red_light_cooldown_s - self.dt)
    self._blinker_cooldown_s = max(0.0, self._blinker_cooldown_s - self.dt)

    if not enabled or is_metric or brake_pressed or gas_pressed or v_cluster_mph < PAC_MIN_ACC_MPH:
      self.reset()
      return AccAssistOutput()

    self._enabled_s = min(self._enabled_s + self.dt, 10.0)

    if user_speed_button:
      # Driver tapped +/- directly -> release anti-surge & queue pre-slow holds immediately (EV ramp stays active)
      self._anti_surge_timer_s = 0.0
      self._anti_surge_cap_mph = None
      self._queue_slow_s = 0.0
      self._queue_slow_cap_mph = None

    v_ego_mph = v_ego * CV.MS_TO_MPH
    profile = self._extract_model_profile(model_v_x, model_x)

    # ------------------------------------------------------------------
    # Feature 4: Turn-Lane / Off-Ramp Blinker Auto-Coast
    # ------------------------------------------------------------------
    blinking = left_blinker or right_blinker
    if blinking and not standstill and v_ego >= BLINKER_MIN_V_MS and self._blinker_cooldown_s <= 0.0:
      # Path A: Steering into a real turn in the same direction as the blinker (surface streets <= 45 mph)
      turning_into_blinker = (
        v_ego <= BLINKER_STEER_MAX_V_MS
        and (
          (left_blinker and steer_angle_deg >= BLINKER_STEER_DEG)
          or (right_blinker and steer_angle_deg <= -BLINKER_STEER_DEG)
        )
      )
      if turning_into_blinker:
        self._blinker_steer_s += self.dt
      else:
        self._blinker_steer_s = 0.0

      # Path B: Surface-street blinker + Scarab predicts turn deceleration
      if profile is not None and v_ego <= BLINKER_DECEL_MAX_V_MS:
        _v3s, v4s, v5s, _v7s, _vend, _xend = profile
        if v4s < (v_ego - BLINKER_DECEL_DROP_MS) and v5s < BLINKER_DECEL_V5S_MAX_MS:
          self._blinker_decel_s += self.dt
        else:
          self._blinker_decel_s = 0.0
      else:
        self._blinker_decel_s = 0.0

      if self._blinker_steer_s >= BLINKER_STEER_CONFIRM_S or self._blinker_decel_s >= BLINKER_DECEL_CONFIRM_S:
        self._blinker_cooldown_s = BLINKER_COOLDOWN_S
        self.reset()
        return AccAssistOutput(cancel_acc=True, soft_chime=False, reason="blinker_turn_coast")
    else:
      self._blinker_steer_s = 0.0
      self._blinker_decel_s = 0.0

    # ------------------------------------------------------------------
    # Feature 3: Red-Light / Stop-Sign Coast-Cancel (surface streets only)
    # ------------------------------------------------------------------
    no_close_lead = (not lead_present) or (lead_drel > RED_LIGHT_LEAD_CLEAR_M)
    max_stop_dist_m = max(70.0, min(125.0, v_ego * 5.5))
    if (
      profile is not None
      and not standstill
      and not blinking
      and abs(steer_angle_deg) < 20.0
      and no_close_lead
      and RED_LIGHT_MIN_V_MS <= v_ego <= RED_LIGHT_MAX_V_MS
      and self._red_light_cooldown_s <= 0.0
    ):
      v3s, _v4s, _v5s, v7s, vend, xend = profile
      stop_predicted = (
        v7s < RED_LIGHT_V7S_MAX_MS
        and vend < RED_LIGHT_VEND_MAX_MS
        and xend < max_stop_dist_m
        and v3s < (v_ego - RED_LIGHT_DECEL_DROP_MS)
      )
      if stop_predicted:
        self._red_light_s += self.dt
        if self._red_light_s >= RED_LIGHT_CONFIRM_S:
          self._red_light_cooldown_s = RED_LIGHT_COOLDOWN_S
          self.reset()
          return AccAssistOutput(cancel_acc=True, soft_chime=True, reason="red_light_coast")
      else:
        self._red_light_s = 0.0
    else:
      self._red_light_s = 0.0

    # ------------------------------------------------------------------
    # Feature 2: Lead-Vanished Anti-Surge Guard
    # ------------------------------------------------------------------
    holding_lead_now = (
      lead_present
      and lead_drel <= HOLD_LEAD_MAX_DREL_M
      and (v_target_mph - v_ego_mph) >= HOLD_LEAD_MIN_GAP_MPH
    )
    lead_vanished = (
      self._holding_lead_s >= HOLD_LEAD_CONFIRM_S
      and (
        (not lead_present and self._prev_lead_present)
        or (lead_present and self._prev_lead_present and (lead_drel - self._prev_lead_drel) >= LEAD_JUMP_M)
      )
    )

    stop_predicted = (
      profile is not None
      and profile[3] < RED_LIGHT_V7S_MAX_MS
      and profile[4] < RED_LIGHT_VEND_MAX_MS
      and profile[5] < max_stop_dist_m
      and v_ego <= RED_LIGHT_MAX_V_MS
    )

    if lead_vanished and profile is not None:
      v3s = profile[0]
      if stop_predicted or v3s < (v_ego + ANTI_SURGE_OPEN_ROAD_DV_MS):
        self._anti_surge_timer_s = ANTI_SURGE_DURATION_S
        self._anti_surge_cap_mph = max(PAC_MIN_ACC_MPH, int(round(v_ego_mph)))
      if stop_predicted:
        # Arm debounced lead-vanished stop cancel (0.18 s) so a 1-frame radar track flicker holds
        # speed via anti-surge without spuriously disengaging stock ACC.
        self._lead_vanished_stop_armed = True
        self._lead_vanished_stop_s = 0.0

    if self._lead_vanished_stop_armed:
      if (lead_present and lead_drel <= HOLD_LEAD_MAX_DREL_M) or not stop_predicted:
        self._lead_vanished_stop_armed = False
        self._lead_vanished_stop_s = 0.0
      else:
        self._lead_vanished_stop_s += self.dt
        if self._lead_vanished_stop_s >= 0.18:
          self._red_light_cooldown_s = RED_LIGHT_COOLDOWN_S
          self.reset()
          return AccAssistOutput(cancel_acc=True, soft_chime=True, reason="lead_vanished_stop")

    if holding_lead_now:
      self._holding_lead_s = min(self._holding_lead_s + self.dt, 5.0)
    else:
      self._holding_lead_s = 0.0

    self._prev_lead_present = lead_present
    self._prev_lead_drel = lead_drel if lead_present else 999.0

    if self._anti_surge_timer_s > 0.0:
      self._anti_surge_timer_s = max(0.0, self._anti_surge_timer_s - self.dt)
      if profile is not None and profile[0] > (v_ego + ANTI_SURGE_OPEN_ROAD_DV_MS + 1.0):
        # Road opened up cleanly ahead -> release anti-surge into smooth EV ramp
        self._anti_surge_timer_s = 0.0
        self._anti_surge_cap_mph = None
      elif self._anti_surge_timer_s <= 0.0:
        self._anti_surge_cap_mph = None

    # ------------------------------------------------------------------
    # Feature 1: Power-Aware Smooth Ramp (live CAN 0x2BD HV kW in EV mode,
    #            physics+GPS mechanical wheel-power estimator in Hybrid/V6 mode)
    # ------------------------------------------------------------------
    is_ev_power_mode = (ev_soc_pct is None or ev_soc_pct > 2) and engine_rpm < 400
    hv_valid = is_ev_power_mode and hv_power_kw is not None and math.isfinite(float(hv_power_kw))
    if hv_valid:
      raw_kw = min(250.0, max(0.0, float(hv_power_kw)))
      soft_kw = EV_HV_SOFT_KW
      hard_kw = EV_HV_HARD_KW
      kw_tau = EV_CAN_KW_TAU_S
    else:
      # When V6 is already running (not EV mode) and cruising steadily up a hill (a_ego <= 0.15),
      # exclude gravitational hill-climb power so mountain grades never bleed highway cruise speed down.
      eff_climb = climb_mps if (is_ev_power_mode or a_ego > 0.15) else 0.0
      est_kw = self.estimate_ev_power_kw(v_ego, a_ego, climb_mps=eff_climb)
      raw_kw = min(250.0, max(0.0, float(est_kw))) if math.isfinite(est_kw) else 0.0
      soft_kw = EV_POWER_SOFT_KW
      hard_kw = EV_POWER_HARD_KW
      kw_tau = EV_EST_KW_TAU_S
    alpha = min(1.0, self.dt / kw_tau)
    if not math.isfinite(self._ev_power_kw_filt):
      self._ev_power_kw_filt = 0.0
    self._ev_power_kw_filt = (1.0 - alpha) * self._ev_power_kw_filt + alpha * raw_kw
    self._ev_pulldown_cd_s = max(0.0, self._ev_pulldown_cd_s - self.dt)

    ev_cap: int | None = None
    ev_ramp_allowed = (self.ev_ramp_mode == EV_RAMP_MODE_ON)
    if ev_ramp_allowed and self._enabled_s >= ENGAGE_SETTLE_S and v_target_mph > EV_RAMP_FLOOR_MPH:
      # Speed-aware base lead: +12 mph below 30 mph, linearly tapering to +5 mph by 45+ mph
      t_spd = min(1.0, max(0.0, (v_ego_mph - 30.0) / 15.0))
      base_lead = EV_RAMP_LOW_SPEED_LEAD_MPH - t_spd * (EV_RAMP_LOW_SPEED_LEAD_MPH - EV_RAMP_HIGH_SPEED_LEAD_MPH)
      # Live EV power feedback: trim target lead smoothly between soft_kw and hard_kw+3
      if self._ev_power_kw_filt > soft_kw:
        t_kw = min(1.0, (self._ev_power_kw_filt - soft_kw) / ((hard_kw + 3.0) - soft_kw))
        target_trim = t_kw * max(0.0, base_lead - EV_RAMP_POWER_TIGHT_LEAD_MPH)
      else:
        target_trim = 0.0

      tau = EV_LEAD_ATTACK_TAU_S if target_trim > self._ev_power_trim_mph else EV_LEAD_RELEASE_TAU_S
      beta = min(1.0, self.dt / tau)
      self._ev_power_trim_mph = (1.0 - beta) * self._ev_power_trim_mph + beta * target_trim
      eff_lead = max(float(EV_RAMP_POWER_TIGHT_LEAD_MPH), base_lead - self._ev_power_trim_mph)

      desired_cap = max(EV_RAMP_FLOOR_MPH, int(math.ceil(v_ego_mph + eff_lead)))
      if desired_cap >= v_target_mph and self._ev_power_kw_filt < soft_kw and self._ev_pulldown_cd_s <= 0.0:
        self._ev_ramp_cap_mph = None
      elif self._ev_ramp_cap_mph is None:
        accel_gap = (v_target_mph - v_ego_mph) >= 4.0 or a_ego > 0.2
        if (
          (self._ev_power_kw_filt >= soft_kw and accel_gap)
          or (v_target_mph - v_ego_mph) > max(EV_RAMP_PULLDOWN_GAP_MPH, eff_lead + 2.0)
          or (v_cluster_mph - v_ego_mph) > max(EV_RAMP_PULLDOWN_GAP_MPH, eff_lead + 2.0)
        ):
          self._ev_ramp_cap_mph = min(v_target_mph, desired_cap)
      else:
        floor_cap = int(math.ceil(v_ego_mph + 2.0))
        if self._ev_power_kw_filt >= hard_kw:
          # Zone 3 (>= 60 kW HV): actively pull cap down so V6 never cranks (never below v_ego+2 so it won't brake)
          new_cap = min(v_target_mph, max(floor_cap, min(self._ev_ramp_cap_mph, desired_cap)))
          if new_cap < self._ev_ramp_cap_mph:
            self._ev_pulldown_cd_s = EV_PULLDOWN_COOLDOWN_S
          self._ev_ramp_cap_mph = new_cap
        elif self._ev_power_kw_filt >= soft_kw:
          # Zone 2 (50..60 kW HV): HOLD cap steady! Let v_ego catch up naturally (zero up-down hunting!)
          if self._ev_ramp_cap_mph < floor_cap:
            self._ev_ramp_cap_mph = min(v_target_mph, floor_cap)
          elif self._ev_ramp_cap_mph > int(math.ceil(v_ego_mph + max(EV_RAMP_PULLDOWN_GAP_MPH, eff_lead + 4.0))):
            self._ev_ramp_cap_mph = min(v_target_mph, desired_cap)
        else:
          # Zone 1 (< 50 kW HV): step smoothly upward
          if self._ev_pulldown_cd_s <= 0.0 and desired_cap >= self._ev_ramp_cap_mph + EV_RAMP_STEP_HYST_MPH:
            self._ev_ramp_cap_mph = min(v_target_mph, desired_cap)
          elif self._ev_ramp_cap_mph > int(math.ceil(v_ego_mph + max(EV_RAMP_PULLDOWN_GAP_MPH, eff_lead + 4.0))):
            self._ev_ramp_cap_mph = min(v_target_mph, desired_cap)
        self._ev_ramp_cap_mph = min(self._ev_ramp_cap_mph, v_target_mph)
      ev_cap = self._ev_ramp_cap_mph
    else:
      self._ev_ramp_cap_mph = None
      self._ev_power_trim_mph = 0.0
      self._ev_pulldown_cd_s = 0.0

    # ------------------------------------------------------------------
    # Feature 5: Early Traffic-Block / Queue Pre-Slow (surface streets only)
    # ------------------------------------------------------------------
    queue_hold_ok = (
      not standstill
      and not blinking
      and abs(steer_angle_deg) < 18.0
      and v_ego <= QUEUE_SLOW_MAX_V_MS
    )
    queue_trigger = (
      queue_hold_ok
      and v_ego >= QUEUE_SLOW_MIN_V_MS
      and lead_present
      and lead_prob >= 0.70
      and abs(lead_yrel) < 1.3
      and QUEUE_SLOW_MIN_DREL_M <= lead_drel <= QUEUE_SLOW_MAX_DREL_M
      and lead_vlead <= QUEUE_SLOW_MAX_VLEAD_MS
      and lead_vrel <= QUEUE_SLOW_MIN_CLOSING_MS
      and a_ego > QUEUE_SLOW_MAX_AEGO
    )
    if self._queue_slow_cap_mph is not None:
      if (
        not queue_hold_ok
        or not lead_present
        or lead_vlead >= 13.0
        or lead_vrel >= 2.0
        or (lead_vrel >= 0.5 and lead_vlead > 3.0)
        or (lead_vrel >= 0.0 and lead_vlead >= 9.0)
        or lead_drel > 120.0
      ):
        self._queue_slow_cap_mph = None
        self._queue_slow_s = 0.0
      else:
        gentle_cap = max(PAC_MIN_ACC_MPH, int(round(v_ego_mph)) - 10, int(round(lead_vlead * CV.MS_TO_MPH)) + 5)
        self._queue_slow_cap_mph = min(self._queue_slow_cap_mph, min(v_target_mph, gentle_cap))
    elif queue_trigger:
      self._queue_slow_s += self.dt
      if self._queue_slow_s >= QUEUE_SLOW_CONFIRM_S:
        gentle_cap = max(PAC_MIN_ACC_MPH, int(round(v_ego_mph)) - 10, int(round(lead_vlead * CV.MS_TO_MPH)) + 5)
        self._queue_slow_cap_mph = min(v_target_mph, gentle_cap)
    else:
      self._queue_slow_s = 0.0

    # Combine caps (Anti-Surge > Queue Pre-Slow > EV Ramp)
    caps = [c for c in (ev_cap, self._queue_slow_cap_mph, self._anti_surge_cap_mph) if c is not None]
    final_cap = min(caps) if caps else None
    if self._anti_surge_cap_mph is not None and final_cap == self._anti_surge_cap_mph:
      reason = "anti_surge"
    elif self._queue_slow_cap_mph is not None and final_cap == self._queue_slow_cap_mph:
      reason = "queue_slow"
    elif final_cap is not None:
      reason = "ev_ramp"
    else:
      reason = ""
    popup_target = (
      v_target_mph
      if (self.ev_ramp_mode == EV_RAMP_MODE_ON and reason == "ev_ramp" and final_cap is not None and final_cap < v_target_mph)
      else None
    )
    display_kw = 0.0 if (standstill or v_ego_mph < 1.5) else round(self._ev_power_kw_filt, 1)
    return AccAssistOutput(
      cluster_speed_cap_mph=final_cap,
      popup_target_mph=popup_target,
      ev_power_kw=display_kw,
      cancel_acc=False,
      soft_chime=False,
      reason=reason,
    )


# Safety-hardened stop-and-go ACC auto-resume for Chrysler Pacifica (replaces stock 0.1 s spam).
RESUME_CLEAR_CONFIRM_S = 0.60
RESUME_DEPART_CONFIRM_S = 0.35
RESUME_PULSE_S = 0.15
RESUME_COOLDOWN_S = 2.0
RESUME_MAX_ATTEMPTS = 2
RESUME_LEAD_ARM_DREL_MAX_M = 12.0
RESUME_LEAD_ARM_VLEAD_MAX_MS = 1.5
RESUME_LEAD_MIN_MOVE_M = 1.5
RESUME_LEAD_MIN_VLEAD_MS = 1.8  # ~4.0 mph
RESUME_LEAD_MIN_DREL_M = 4.5
RESUME_LEAD_MAX_DREL_M = 25.0
RESUME_LEAD_MAX_YREL_M = 1.3
RESUME_LEAD_MIN_PROB = 0.75
RESUME_MAX_STEER_DEG = 25.0


class StandstillAutoResume:
  """Edge-triggered, lead-gated ACC_Resume pulse generator for stop-and-go traffic.

  Unlike stock controlsd.py (which fires continuous 20 Hz ACC_Resume whenever
  shouldStop flips False for 0.1 s), this controller:
    - Arms ONLY after witnessing a stopped, centered, high-confidence in-lane lead.
    - Never resumes as the first car at a red light or when the lead turns off the lane.
    - Suppresses immediately on should_stop, brake/gas, door open, seatbelt unlatched,
      either turn signal, or steering wheel turned > 25 deg.
    - Sends a crisp 150 ms pulse (~3 CAN frames at 50 ms spacing), max 2 attempts per stop.
  """

  def __init__(self, dt: float = DT_CTRL) -> None:
    self.dt = float(dt)
    self.reset_all()

  def reset_all(self) -> None:
    self._clear_s: float = 0.0
    self._depart_s: float = 0.0
    self._pulse_rem_s: float = 0.0
    self._cooldown_s: float = 0.0
    self._attempts: int = 0
    self._min_lead_drel: float | None = None
    self._had_stopped_lead: bool = False

  def _reset_stop_state(self) -> None:
    self._clear_s = 0.0
    self._depart_s = 0.0
    self._pulse_rem_s = 0.0
    self._min_lead_drel = None
    self._had_stopped_lead = False

  def update(
    self,
    *,
    enabled: bool,
    cruise_standstill: bool,
    v_ego: float,
    should_stop: bool,
    brake_pressed: bool = False,
    gas_pressed: bool = False,
    door_open: bool = False,
    seatbelt_unlatched: bool = False,
    left_blinker: bool = False,
    right_blinker: bool = False,
    steer_angle_deg: float = 0.0,
    lead_present: bool = False,
    lead_drel: float = 999.0,
    lead_yrel: float = 999.0,
    lead_vlead: float = 0.0,
    lead_prob: float = 0.0,
  ) -> bool:
    if not enabled or v_ego > 1.0:
      self._attempts = 0

    if not enabled or not cruise_standstill or v_ego > 0.3:
      self._reset_stop_state()
      self._cooldown_s = max(0.0, self._cooldown_s - self.dt)
      return False

    in_lane_lead = (
      lead_present
      and lead_prob >= RESUME_LEAD_MIN_PROB
      and abs(lead_yrel) < RESUME_LEAD_MAX_YREL_M
      and 2.0 <= lead_drel <= RESUME_LEAD_MAX_DREL_M
    )

    # Track stopped in-lane lead BEFORE should_stop gate (should_stop is True while waiting!)
    if in_lane_lead and lead_drel <= RESUME_LEAD_ARM_DREL_MAX_M:
      if self._min_lead_drel is None or lead_drel < self._min_lead_drel:
        self._min_lead_drel = lead_drel
      if lead_vlead <= RESUME_LEAD_ARM_VLEAD_MAX_MS:
        self._had_stopped_lead = True

    # Hard safety suppressors: immediately abort any active pulse and reset timers
    if (
      should_stop
      or brake_pressed
      or gas_pressed
      or door_open
      or seatbelt_unlatched
      or left_blinker
      or right_blinker
      or abs(steer_angle_deg) > RESUME_MAX_STEER_DEG
    ):
      self._clear_s = 0.0
      self._depart_s = 0.0
      self._pulse_rem_s = 0.0
      self._cooldown_s = max(0.0, self._cooldown_s - self.dt)
      return False

    # Continue an active 150 ms resume pulse only while the departing in-lane lead remains valid
    if self._pulse_rem_s > 0.0:
      if not in_lane_lead:
        self._pulse_rem_s = 0.0
        return False
      self._pulse_rem_s = max(0.0, self._pulse_rem_s - self.dt)
      return True

    self._cooldown_s = max(0.0, self._cooldown_s - self.dt)
    self._clear_s += self.dt

    lead_departing = (
      self._had_stopped_lead
      and in_lane_lead
      and self._min_lead_drel is not None
      and (lead_drel - self._min_lead_drel) >= RESUME_LEAD_MIN_MOVE_M
      and lead_drel >= RESUME_LEAD_MIN_DREL_M
      and lead_vlead >= RESUME_LEAD_MIN_VLEAD_MS
    )
    self._depart_s = (self._depart_s + self.dt) if lead_departing else 0.0

    if (
      self._clear_s >= RESUME_CLEAR_CONFIRM_S
      and self._depart_s >= RESUME_DEPART_CONFIRM_S
      and self._cooldown_s <= 0.0
      and self._attempts < RESUME_MAX_ATTEMPTS
    ):
      self._pulse_rem_s = max(0.0, RESUME_PULSE_S - self.dt)
      self._cooldown_s = RESUME_COOLDOWN_S
      self._attempts += 1
      return True

    return False
