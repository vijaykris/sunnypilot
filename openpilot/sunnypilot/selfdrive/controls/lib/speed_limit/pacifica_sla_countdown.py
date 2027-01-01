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

SLA_COUNTDOWN_SHM_PATH = Path("/dev/shm/pacifica_sla_countdown.json")
SLA_CANCEL_SHM_PATH = Path("/dev/shm/pacifica_sla_cancel")

COUNTDOWN_DURATION_S = 3.0
HIGHWAY_MIN_LIMIT_MPH = 49.5
MIN_DELTA_MPH = 3
STABLE_NORMAL_S = 0.5
STABLE_AFTER_CANCEL_S = 3.0
MANUAL_CRUISE_HOLD_S = 5.0
POST_CANCEL_COOLDOWN_S = 15.0
DOUBLE_CANCEL_WINDOW_S = 300.0
DOUBLE_CANCEL_QUIET_S = 600.0
APPLY_MAX_S = 8.0
SHM_WRITE_INTERVAL_S = 0.1


@dataclass
class CountdownOutput:
  state: str = "idle"
  target_v_ms: float | None = None
  suppress_sla: bool = False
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
  ) -> None:
    self.countdown_path = Path(countdown_path)
    self.cancel_path = Path(cancel_path)
    self._clock = clock_fn

    self.state: str = "idle"
    self.countdown_from_mph: int = 0
    self.countdown_to_mph: int = 0
    self.countdown_start_t: float = 0.0
    self.chime_triggered: bool = False

    self.applying_target_mph: int = 0
    self.applying_from_mph: int = 0
    self.applying_start_t: float = 0.0

    self.suppressed_target_mph: int | None = None
    self.last_cancel_t: float = -999.0
    self.cancel_timestamps: list[float] = []
    self.quiet_until_t: float = 0.0

    self.cand_target_mph: int | None = None
    self.cand_since_t: float = 0.0

    self.prev_cluster_mph: int | None = None
    self.last_manual_change_t: float = -999.0
    self.prev_long_enabled: bool = False
    self.last_cancel_file_mtime: float = self._read_cancel_mtime()
    self.last_shm_write_t: float = -999.0
    self._shm_active: bool = False

  def _read_cancel_mtime(self) -> float:
    try:
      return float(self.cancel_path.stat().st_mtime)
    except OSError:
      return 0.0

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
      "total_s": COUNTDOWN_DURATION_S,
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

  def _reset_session(self) -> None:
    self.state = "idle"
    self.countdown_from_mph = 0
    self.countdown_to_mph = 0
    self.countdown_start_t = 0.0
    self.chime_triggered = False
    self.applying_target_mph = 0
    self.applying_from_mph = 0
    self.applying_start_t = 0.0
    self.suppressed_target_mph = None
    self.last_cancel_t = -999.0
    self.cancel_timestamps = []
    self.quiet_until_t = 0.0
    self.cand_target_mph = None
    self.cand_since_t = 0.0
    self.prev_cluster_mph = None
    self.last_manual_change_t = -999.0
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
    blinking: bool = False,
    cancel_btn_pressed: bool = False,
  ) -> CountdownOutput:
    now = float(self._clock())
    if not enabled or not long_enabled:
      self._reset_session()
      self.prev_long_enabled = False
      return CountdownOutput(state="idle", target_v_ms=None, suppress_sla=False)

    self.prev_long_enabled = True
    cluster_changed = self.prev_cluster_mph is not None and v_cruise_cluster_mph != self.prev_cluster_mph
    if cluster_changed and self.state != "applying":
      self.last_manual_change_t = now
    self.prev_cluster_mph = int(v_cruise_cluster_mph)

    cur_mtime = self._read_cancel_mtime()
    screen_canceled = False
    if cur_mtime > self.last_cancel_file_mtime:
      self.last_cancel_file_mtime = cur_mtime
      screen_canceled = True

    is_highway = raw_limit_mph >= HIGHWAY_MIN_LIMIT_MPH and target_mph > 0

    # --- State: COUNTING (3-2-1 opt-out countdown) ---
    if self.state == "counting":
      driver_canceled = (
        cancel_btn_pressed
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
        self._clear_shm()
        return CountdownOutput(state="idle", target_v_ms=None, suppress_sla=is_highway)

      rem_s = COUNTDOWN_DURATION_S - (now - self.countdown_start_t)
      if rem_s <= 0.0:
        self.state = "applying"
        self.applying_from_mph = self.countdown_from_mph
        self.applying_target_mph = self.countdown_to_mph
        self.applying_start_t = now
        self.chime_triggered = False
        self._clear_shm()
        return CountdownOutput(
          state="applying",
          target_v_ms=float(self.applying_target_mph) * CV.MPH_TO_MS,
          suppress_sla=False,
          from_mph=self.applying_from_mph,
          to_mph=self.applying_target_mph,
          rem_s=0.0,
        )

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
      done = (
        v_cruise_cluster_mph == self.applying_target_mph
        or (now - self.applying_start_t) >= APPLY_MAX_S
        or not is_highway
      )
      canceled = (
        cancel_btn_pressed
        or screen_canceled
        or (long_override and self.applying_target_mph < self.applying_from_mph)
      )
      if canceled:
        self._record_cancel(now, self.applying_target_mph)
        return CountdownOutput(state="idle", target_v_ms=None, suppress_sla=True)
      if done:
        self.state = "idle"
        self._clear_shm()
        return CountdownOutput(state="idle", target_v_ms=None, suppress_sla=False)
      return CountdownOutput(
        state="applying",
        target_v_ms=float(self.applying_target_mph) * CV.MPH_TO_MS,
        suppress_sla=False,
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

    # Re-arm after cancel ONLY on a DIFFERENT steady highway zone + post-cancel cooldown
    if self.suppressed_target_mph is not None and is_highway and target_mph != self.suppressed_target_mph:
      if (now - self.cand_since_t) >= STABLE_AFTER_CANCEL_S and (now - self.last_cancel_t) >= POST_CANCEL_COOLDOWN_S:
        self.suppressed_target_mph = None

    delta = abs(target_mph - v_cruise_cluster_mph)
    suppress_sla = bool(
      (self.suppressed_target_mph is not None and target_mph == self.suppressed_target_mph)
      or now < self.quiet_until_t
      or (is_highway and delta >= MIN_DELTA_MPH)
    )

    stable_req = STABLE_AFTER_CANCEL_S if self.last_cancel_t > 0.0 else STABLE_NORMAL_S
    can_start = (
      is_highway
      and delta >= MIN_DELTA_MPH
      and not blinking
      and not (long_override and target_mph < v_cruise_cluster_mph)
      and now >= self.quiet_until_t
      and (self.suppressed_target_mph is None or target_mph != self.suppressed_target_mph)
      and (now - self.last_manual_change_t) >= MANUAL_CRUISE_HOLD_S
      and (now - self.last_cancel_t) >= POST_CANCEL_COOLDOWN_S
      and (now - self.cand_since_t) >= stable_req
    )
    if can_start:
      self.state = "counting"
      self.countdown_from_mph = int(v_cruise_cluster_mph)
      self.countdown_to_mph = int(target_mph)
      self.countdown_start_t = now
      self.chime_triggered = True
      self._shm_active = False
      self._write_shm(now, self.countdown_from_mph, self.countdown_to_mph, COUNTDOWN_DURATION_S)
      return CountdownOutput(
        state="counting",
        target_v_ms=None,
        suppress_sla=True,
        chime=True,
        from_mph=self.countdown_from_mph,
        to_mph=self.countdown_to_mph,
        rem_s=COUNTDOWN_DURATION_S,
      )

    return CountdownOutput(state="idle", target_v_ms=None, suppress_sla=suppress_sla)
