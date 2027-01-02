"""Opt-out 3-2-1 highway speed-limit countdown for stock ACC + ICBM (pure Python).

When Speed Limit Mode = Assist and cruise is engaged on a highway (>= 50 mph),
instead of silently snapping cruise speed or nagging for manual confirmation,
this module triggers a 3-2-1 full-screen countdown on the mici display with a
single soft chime and instant veto:
  - Steering-wheel SET+ / SET- / RES
  - Gas pedal tap (on slowdowns)
  - Screen tap anywhere on the mici overlay

Zero-nag re-arm rules after cancel:
  1. Same speed zone: stay silent indefinitely.
  2. New highway speed zone: re-arm only after >= 3 s steady AND >= 15 s post-cancel.
  3. Two cancels within 5 minutes: 10-minute quiet mode.
  4. Disengaging cruise: resets cancel memory cleanly for the next session.
"""

from __future__ import annotations

import json
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Callable

from openpilot.common.constants import CV

try:
  from opendbc.car import structs as _car_structs
  _BTN_TYPE = _car_structs.CarState.ButtonEvent.Type
  _CANCEL_BUTTON_BITS = (
    (1 << int(getattr(_BTN_TYPE.accelCruise, "raw", _BTN_TYPE.accelCruise)))
    | (1 << int(getattr(_BTN_TYPE.decelCruise, "raw", _BTN_TYPE.decelCruise)))
    | (1 << int(getattr(_BTN_TYPE.resumeCruise, "raw", _BTN_TYPE.resumeCruise)))
  )
except Exception:
  _CANCEL_BUTTON_BITS = 0

SLA_COUNTDOWN_SHM_PATH = Path("/dev/shm/pacifica_sla_countdown.json")
SLA_CANCEL_SHM_PATH = Path("/dev/shm/pacifica_sla_cancel")

COUNTDOWN_DURATION_S = 0.0  # Immediate auto-adjust (Option B); set > 0.0 to re-enable opt-out countdown
HIGHWAY_MIN_LIMIT_MPH = 24.5  # >= 25 mph (covers local 25-45 mph + highways; ignores < 25 mph / bad 15.5 mph OSM tags)
MIN_DELTA_MPH = 3
MIN_VALID_CLUSTER_MPH = 20
MAX_VALID_CLUSTER_MPH = 89
STABLE_NORMAL_S = 0.5
STABLE_AFTER_CANCEL_S = 3.0
MANUAL_CRUISE_HOLD_S = 5.0
POST_CANCEL_COOLDOWN_S = 15.0
DOUBLE_CANCEL_WINDOW_S = 300.0
DOUBLE_CANCEL_QUIET_S = 600.0
APPLY_STALL_S = 5.0
APPLY_MAX_UP_S = 25.0
APPLY_MAX_DOWN_S = 10.0
SYNC_SLA_MAX_S = 1.0
SHM_WRITE_INTERVAL_S = 0.1


@dataclass
class CountdownOutput:
  state: str = "idle"
  target_v_ms: float | None = None
  suppress_sla: bool = False
  sync_sla_active: bool = False
  chime: bool = False
  from_mph: int = 0
  to_mph: int = 0
  rem_s: float = 0.0


class HighwaySpeedCountdown:
  """Manages 3-2-1 countdown, instant cancel, and zero-nag re-arming for highway SLA."""

  def __init__(
    self,
    countdown_path: Path = SLA_COUNTDOWN_SHM_PATH,
    cancel_path: Path = SLA_CANCEL_SHM_PATH,
    clock_fn: Callable[[], float] = time.monotonic,
    countdown_duration_s: float = COUNTDOWN_DURATION_S,
  ) -> None:
    self.countdown_path = Path(countdown_path)
    self.cancel_path = Path(cancel_path)
    self._clock = clock_fn
    self.countdown_duration_s = max(0.0, float(countdown_duration_s))

    self.state: str = "idle"
    self.countdown_from_mph: int = 0
    self.countdown_to_mph: int = 0
    self.countdown_start_t: float = 0.0
    self.chime_triggered: bool = False

    self.applying_target_mph: int = 0
    self.applying_from_mph: int = 0
    self.applying_start_t: float = 0.0
    self.applying_last_progress_t: float = 0.0
    self.applying_best_err: int = 999
    self._vcruise_synced: bool = False
    self._vcruise_synced_mph: int | None = None
    self._dash_close_since_t: float = -1.0

    self.suppressed_target_mph: int | None = None
    self.last_cancel_t: float = -999.0
    self.cancel_timestamps: list[float] = []
    self.quiet_until_t: float = 0.0

    self.cand_target_mph: int | None = None
    self.cand_since_t: float = 0.0

    self.prev_cluster_mph: int | None = None
    self.last_manual_change_t: float = -999.0
    self._last_apply_exit_t: float = -999.0
    self._engage_t: float = -999.0
    self.prev_long_enabled: bool = False
    self._cancel_btn_mask: int = int(_CANCEL_BUTTON_BITS)
    self._release_toggle_prev: int = 0
    self._pressed_prev: int = 0
    self._engage_held_mask: int = 0
    self._pending_cancel_btn: bool = False
    self.last_cancel_token: tuple[int, str] = self._read_cancel_token()
    self.last_shm_write_t: float = -999.0
    self._shm_active: bool = False

  def update_buttons(self, buttons_pressed: int, release_toggle: int) -> None:
    """Latch 100 Hz steering-wheel cancel edges from selfdriveStateSP bitmasks."""
    bp = int(buttons_pressed or 0)
    rt = int(release_toggle or 0)
    pressed_rise = bp & (~self._pressed_prev)
    released = rt ^ self._release_toggle_prev
    self._pressed_prev = bp
    self._release_toggle_prev = rt
    if not self.prev_long_enabled:
      # Track buttons held while disengaged (e.g., RES/SET engage press) so their subsequent
      # release right after engaging never self-suppresses immediate SLA.
      self._engage_held_mask = bp
      return
    non_engage_release = released & (~self._engage_held_mask)
    if released:
      self._engage_held_mask &= ~released
    if self._cancel_btn_mask and ((pressed_rise | non_engage_release) & self._cancel_btn_mask):
      self._pending_cancel_btn = True

  def _read_cancel_token(self) -> tuple[int, str]:
    try:
      st = self.cancel_path.stat()
      txt = self.cancel_path.read_text(encoding="utf-8").strip()
      return (int(st.st_mtime_ns), txt)
    except OSError:
      return (0, "")

  def _write_shm(self, now: float, from_mph: int, to_mph: int, rem_s: float) -> None:
    if self._shm_active and (now - self.last_shm_write_t) < SHM_WRITE_INTERVAL_S:
      return
    self.last_shm_write_t = now
    self._shm_active = True
    payload = {
      "t": round(now, 2),
      "from_mph": int(from_mph),
      "to_mph": int(to_mph),
      "rem_s": round(max(0.0, rem_s), 2),
      "total_s": self.countdown_duration_s,
    }
    try:
      tmp = self.countdown_path.with_suffix(".tmp")
      tmp.write_text(json.dumps(payload), encoding="utf-8")
      tmp.replace(self.countdown_path)
    except OSError:
      pass

  def _clear_shm(self) -> None:
    if not self._shm_active:
      return
    self._shm_active = False
    try:
      self.countdown_path.unlink(missing_ok=True)
    except OSError:
      pass

  def _record_cancel(self, now: float, target_mph: int) -> None:
    self.suppressed_target_mph = int(target_mph)
    self.last_cancel_t = now
    cutoff = now - DOUBLE_CANCEL_WINDOW_S
    self.cancel_timestamps = [t for t in self.cancel_timestamps if t >= cutoff]
    self.cancel_timestamps.append(now)
    if len(self.cancel_timestamps) >= 2:
      self.quiet_until_t = now + DOUBLE_CANCEL_QUIET_S
    self.state = "idle"
    self.countdown_from_mph = 0
    self.countdown_to_mph = 0
    self.chime_triggered = False
    self._clear_shm()

  def _enter_applying(self, now: float, dash_mph: int, v_cruise_cluster_mph: int, target_mph: int) -> CountdownOutput:
    self.state = "applying"
    self.applying_from_mph = int(dash_mph)
    self.applying_target_mph = int(target_mph)
    self.applying_start_t = now
    self.applying_last_progress_t = now
    self.applying_best_err = abs(self.applying_target_mph - dash_mph)
    self._vcruise_synced = abs(v_cruise_cluster_mph - self.applying_target_mph) <= 1
    self._vcruise_synced_mph = int(v_cruise_cluster_mph) if self._vcruise_synced else None
    self._dash_close_since_t = -1.0
    self.chime_triggered = False
    self._clear_shm()
    sync_sla = not self._vcruise_synced
    return CountdownOutput(
      state="applying",
      target_v_ms=float(self.applying_target_mph) * CV.MPH_TO_MS,
      suppress_sla=(not sync_sla),
      sync_sla_active=sync_sla,
      from_mph=self.applying_from_mph,
      to_mph=self.applying_target_mph,
      rem_s=0.0,
    )

  def _reset_session(self) -> None:
    self.state = "idle"
    self.countdown_from_mph = 0
    self.countdown_to_mph = 0
    self.countdown_start_t = 0.0
    self.chime_triggered = False
    self.applying_target_mph = 0
    self.applying_from_mph = 0
    self.applying_start_t = 0.0
    self.applying_last_progress_t = 0.0
    self.applying_best_err = 999
    self._vcruise_synced = False
    self._vcruise_synced_mph = None
    self._dash_close_since_t = -1.0
    self.suppressed_target_mph = None
    self.last_cancel_t = -999.0
    self.cancel_timestamps = []
    self.quiet_until_t = 0.0
    self.cand_target_mph = None
    self.cand_since_t = 0.0
    self.prev_cluster_mph = None
    self.last_manual_change_t = -999.0
    self._last_apply_exit_t = -999.0
    self._engage_t = -999.0
    self._pending_cancel_btn = False
    self._clear_shm()

  def update(
    self,
    *,
    enabled: bool,
    long_enabled: bool,
    long_override: bool,
    v_cruise_cluster_mph: int,
    raw_limit_mph: float,
    target_mph: int,
    physical_cluster_mph: int | None = None,
    v_ego_mph: float | None = None,
    blinking: bool = False,
    cancel_btn_pressed: bool = False,
    curve_active: bool = False,
  ) -> CountdownOutput:
    now = float(self._clock())
    dash_mph = int(v_cruise_cluster_mph) if physical_cluster_mph is None else int(physical_cluster_mph)
    latched_btn = self._pending_cancel_btn
    self._pending_cancel_btn = False
    btn_canceled = bool(cancel_btn_pressed or latched_btn)
    if not enabled or not long_enabled:
      self._reset_session()
      self.prev_long_enabled = False
      return CountdownOutput(state="idle", target_v_ms=None, suppress_sla=False)

    just_engaged = not self.prev_long_enabled
    if just_engaged:
      self._engage_t = now
    self.prev_long_enabled = True
    # Ignore cancel_btn_pressed only on the single rising engage tick; _engage_held_mask + ev.pressed
    # already block engage-button release edges, so intentional SET-/SET+ trims even 0.25 s after engage take effect.
    effective_btn_cancel = bool(btn_canceled and not just_engaged)
    cluster_changed = self.prev_cluster_mph is not None and v_cruise_cluster_mph != self.prev_cluster_mph
    post_apply_or_engage_grace = (
      (now - self._last_apply_exit_t) < 1.0
      or (now - self._engage_t) < 1.0
    )
    if cluster_changed and self.state != "applying" and not post_apply_or_engage_grace:
      self.last_manual_change_t = now
    self.prev_cluster_mph = int(v_cruise_cluster_mph)

    cur_token = self._read_cancel_token()
    screen_canceled = False
    if cur_token != self.last_cancel_token and cur_token != (0, ""):
      self.last_cancel_token = cur_token
      screen_canceled = True

    is_highway = raw_limit_mph >= HIGHWAY_MIN_LIMIT_MPH and target_mph > 0

    # In immediate mode (countdown_duration_s == 0), a genuine manual speed edit in idle suppresses
    # re-applying the SAME speed zone indefinitely so we never fight the driver's manual trim.
    # Ignore internal VCruiseHelper cluster syncs during the 1.0 s grace window after engaging or exiting applying.
    manual_trim_in_idle = bool(
      effective_btn_cancel
      or (cluster_changed and not post_apply_or_engage_grace)
    )
    if self.countdown_duration_s <= 0.0 and self.state == "idle" and is_highway and manual_trim_in_idle:
      self.suppressed_target_mph = int(target_mph)
      if effective_btn_cancel:
        self.last_manual_change_t = now

    # --- State: COUNTING (3-2-1 opt-out countdown) ---
    if self.state == "counting":
      driver_canceled = (
        btn_canceled
        or v_cruise_cluster_mph != self.countdown_from_mph
        or (long_override and self.countdown_to_mph < self.countdown_from_mph)
        or screen_canceled
      )
      if driver_canceled:
        self._record_cancel(now, self.countdown_to_mph)
        return CountdownOutput(state="idle", target_v_ms=None, suppress_sla=True)

      abort = (
        not is_highway
        or target_mph != self.countdown_to_mph
        or abs(target_mph - v_cruise_cluster_mph) < MIN_DELTA_MPH
        or blinking
      )
      if abort:
        self.state = "idle"
        self.chime_triggered = False
        if blinking:
          self.cand_since_t = now
        self._clear_shm()
        return CountdownOutput(state="idle", target_v_ms=None, suppress_sla=is_highway)

      rem_s = self.countdown_duration_s - (now - self.countdown_start_t)
      if rem_s <= 0.0:
        return self._enter_applying(now, dash_mph, v_cruise_cluster_mph, self.countdown_to_mph)

      self._write_shm(now, self.countdown_from_mph, self.countdown_to_mph, rem_s)
      return CountdownOutput(
        state="counting",
        target_v_ms=None,
        suppress_sla=True,
        chime=False,
        from_mph=self.countdown_from_mph,
        to_mph=self.countdown_to_mph,
        rem_s=rem_s,
      )

    # --- State: APPLYING (ICBM dialing cluster to target) ---
    if self.state == "applying":
      if not self._vcruise_synced and abs(v_cruise_cluster_mph - self.applying_target_mph) <= 1:
        self._vcruise_synced = True
        self._vcruise_synced_mph = int(v_cruise_cluster_mph)
      manual_vcruise_edit = (
        self._vcruise_synced
        and self._vcruise_synced_mph is not None
        and v_cruise_cluster_mph != self._vcruise_synced_mph
      )
      err = abs(self.applying_target_mph - dash_mph)
      if err < self.applying_best_err:
        self.applying_best_err = err
        self.applying_last_progress_t = now
      if err <= 1:
        if self._dash_close_since_t < 0.0:
          self._dash_close_since_t = now
      else:
        self._dash_close_since_t = -1.0
      max_s = APPLY_MAX_UP_S if self.applying_target_mph > self.applying_from_mph else APPLY_MAX_DOWN_S
      exact_match = (dash_mph == self.applying_target_mph)
      close_settled = (
        self._vcruise_synced
        and self._dash_close_since_t >= 0.0
        and (now - self._dash_close_since_t) >= 0.5
      )
      unsynced_settled = (
        not self._vcruise_synced
        and exact_match
        and (now - self.applying_start_t) > SYNC_SLA_MAX_S
        and self._dash_close_since_t >= 0.0
        and (now - self._dash_close_since_t) >= 0.5
      )
      is_upward = self.applying_target_mph > self.applying_from_mph
      reached = (exact_match and self._vcruise_synced) or close_settled
      target_dropped = is_highway and target_mph > 0 and target_mph < self.applying_target_mph
      # On upward transitions once vCruise is synced, EV Smooth Ramp may intentionally hold Zone 2
      # (> 5 s on a grade or behind traffic) — don't false-stall or suppress the synced target.
      stalled = (not (is_upward and self._vcruise_synced)) and ((now - self.applying_last_progress_t) >= APPLY_STALL_S)
      timed_out = (now - self.applying_start_t) >= max_s
      upward_handoff = is_upward and self._vcruise_synced and timed_out
      done = reached or unsynced_settled or not is_highway or target_dropped or stalled or timed_out
      canceled = (
        btn_canceled
        or screen_canceled
        or manual_vcruise_edit
        or (long_override and self.applying_target_mph < self.applying_from_mph)
      )
      if canceled:
        self._record_cancel(now, self.applying_target_mph)
        return CountdownOutput(state="idle", target_v_ms=None, suppress_sla=True)
      if done:
        if is_highway and not reached and not target_dropped and not upward_handoff and (stalled or timed_out or unsynced_settled):
          # Suppress same target without adding to cancel_timestamps (no double-countdown loop)
          self.suppressed_target_mph = int(self.applying_target_mph)
        self.state = "idle"
        self._last_apply_exit_t = now
        self._clear_shm()
        return CountdownOutput(state="idle", target_v_ms=None, suppress_sla=bool(is_highway and not (reached or upward_handoff)))
      sync_sla = (not self._vcruise_synced) and ((now - self.applying_start_t) <= SYNC_SLA_MAX_S)
      return CountdownOutput(
        state="applying",
        target_v_ms=float(self.applying_target_mph) * CV.MPH_TO_MS,
        suppress_sla=(not sync_sla),
        sync_sla_active=sync_sla,
        from_mph=self.applying_from_mph,
        to_mph=self.applying_target_mph,
        rem_s=0.0,
      )

    # --- State: IDLE ---
    if is_highway:
      if self.cand_target_mph != target_mph:
        self.cand_target_mph = int(target_mph)
        self.cand_since_t = now
    else:
      self.cand_target_mph = None
      self.cand_since_t = now

    # Re-arm after cancel or manual trim ONLY on a DIFFERENT steady speed zone
    if self.suppressed_target_mph is not None and is_highway and target_mph != self.suppressed_target_mph:
      if self.last_cancel_t > 0.0:
        if (now - self.cand_since_t) >= STABLE_AFTER_CANCEL_S and (now - self.last_cancel_t) >= POST_CANCEL_COOLDOWN_S:
          self.suppressed_target_mph = None
      elif (now - self.cand_since_t) >= STABLE_NORMAL_S and (now - self.last_manual_change_t) >= MANUAL_CRUISE_HOLD_S:
        self.suppressed_target_mph = None

    delta = abs(target_mph - v_cruise_cluster_mph)
    valid_cluster = MIN_VALID_CLUSTER_MPH <= v_cruise_cluster_mph <= MAX_VALID_CLUSTER_MPH
    suppress_sla = bool(
      (self.suppressed_target_mph is not None and target_mph == self.suppressed_target_mph)
      or now < self.quiet_until_t
      or (is_highway and delta >= MIN_DELTA_MPH)
    )

    # Instant upward jump when driver is already accelerating past old cruise on gas (e.g. expressway merge 25 -> 61 mph)
    accel_merge_up = (
      is_highway
      and valid_cluster
      and target_mph > v_cruise_cluster_mph
      and delta >= MIN_DELTA_MPH
      and not curve_active
      and now >= self.quiet_until_t
      and (self.suppressed_target_mph is None or target_mph != self.suppressed_target_mph)
      and (now - self.last_manual_change_t) >= MANUAL_CRUISE_HOLD_S
      and (now - self.last_cancel_t) >= POST_CANCEL_COOLDOWN_S
      and (long_override or (v_ego_mph is not None and float(v_ego_mph) >= v_cruise_cluster_mph + 3.0))
    )
    if accel_merge_up:
      return self._enter_applying(now, dash_mph, v_cruise_cluster_mph, target_mph)

    stable_req = STABLE_AFTER_CANCEL_S if self.last_cancel_t > 0.0 else STABLE_NORMAL_S
    can_start = (
      is_highway
      and valid_cluster
      and delta >= MIN_DELTA_MPH
      and not blinking
      and not (curve_active and target_mph > v_cruise_cluster_mph)
      and not (long_override and target_mph < v_cruise_cluster_mph)
      and now >= self.quiet_until_t
      and (self.suppressed_target_mph is None or target_mph != self.suppressed_target_mph)
      and (now - self.last_manual_change_t) >= MANUAL_CRUISE_HOLD_S
      and (now - self.last_cancel_t) >= POST_CANCEL_COOLDOWN_S
      and (now - self.cand_since_t) >= stable_req
    )
    if can_start:
      if self.countdown_duration_s <= 0.0:
        return self._enter_applying(now, dash_mph, v_cruise_cluster_mph, target_mph)
      self.state = "counting"
      self.countdown_from_mph = int(v_cruise_cluster_mph)
      self.countdown_to_mph = int(target_mph)
      self.countdown_start_t = now
      self.chime_triggered = True
      self._shm_active = False
      self._write_shm(now, self.countdown_from_mph, self.countdown_to_mph, self.countdown_duration_s)
      return CountdownOutput(
        state="counting",
        target_v_ms=None,
        suppress_sla=True,
        chime=True,
        from_mph=self.countdown_from_mph,
        to_mph=self.countdown_to_mph,
        rem_s=self.countdown_duration_s,
      )

    return CountdownOutput(state="idle", target_v_ms=None, suppress_sla=suppress_sla)
