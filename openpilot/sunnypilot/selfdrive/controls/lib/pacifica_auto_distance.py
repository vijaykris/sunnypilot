"""True Dynamic Auto-Follow Distance Controller for 2023 Chrysler Pacifica Hybrid (1-4 dash bars).

Pure Python (no capnp changes). Uses jvePilot-proven speed bands and live
DAS_4.ACC_DISTANCE_CONFIG_2 bar feedback (0 = 1 bar .. 3 = 4 bars) with a 3 mph
hysteresis deadband and 3 s dwell so the cluster never flickers around boundaries:

  - < 15 mph:   1 bar  (stop-and-go, blocks cut-ins)
  - 15-30 mph:  2 bars (slow city traffic)
  - 30-65 mph:  3 bars (arterial / highway cruise)
  - >= 65 mph:  4 bars (fast highway)

Safety & driver-override guarantees:
  - Toggleable via /data/pacifica_auto_distance_mode ("on" / "off", default "on").
  - Tap-to-pause / Hold-to-resume (matching jvePilot): a quick tap (< 0.5 s) of
    Distance+ or Distance- pauses Auto-Follow for manual control; holding for
    >= 0.5 s re-enables Auto-Follow immediately (also resets on ACC disengage).
  - Never collides with ICBM, cancel, resume, or gas override (`busy=True`).
  - Crisp 150 ms pulse with 0.75 s cooldown between steps (max 3 steps per target).
  - Feedback sanity lock: if live DAS_4 bar feedback fails to move toward the target
    after 2 consecutive pulses, locks out for the session (zero CAN spam).
"""

from __future__ import annotations

import threading
import time
import weakref
from dataclasses import dataclass
from pathlib import Path

AUTO_DISTANCE_MODE_PATH = Path("/data/pacifica_auto_distance_mode")
AUTO_DISTANCE_MODE_ON = "on"
AUTO_DISTANCE_MODE_OFF = "off"
AUTO_DISTANCE_MODES = (
  AUTO_DISTANCE_MODE_ON,
  AUTO_DISTANCE_MODE_OFF,
)

MS_TO_MPH = 2.2369362920544
DEFAULT_DT_CTRL = 0.01

# Band boundaries (mph) separating bars 0|1, 1|2, 2|3 (jvePilot defaults)
BAND_THRESHOLDS_MPH = (15.0, 30.0, 65.0)
HYST_HALF_MPH = 1.5  # +/-1.5 mph (3 mph total deadband per boundary)
DWELL_S = 3.0
ENGAGE_SETTLE_S = 2.0  # Wait 2.0 s after ACC engage before firing the first step
MANUAL_HOLD_REENABLE_S = 0.5  # 50 frames at 100 Hz (jvePilot Tap-to-Pause / Hold-to-Resume)
PULSE_DURATION_S = 0.15
STEP_COOLDOWN_S = 0.75
MAX_STEPS_PER_TRANSITION = 3
MAX_UNCONFIRMED_STEPS = 2


def read_auto_distance_mode(path: Path = AUTO_DISTANCE_MODE_PATH) -> str:
  try:
    val = path.read_text(encoding="utf-8").strip().lower()
    if val in AUTO_DISTANCE_MODES:
      return val
  except Exception:
    pass
  return AUTO_DISTANCE_MODE_ON


def write_auto_distance_mode(mode: str, path: Path = AUTO_DISTANCE_MODE_PATH) -> None:
  if mode not in AUTO_DISTANCE_MODES:
    return
  try:
    tmp = path.with_suffix(".tmp")
    tmp.write_text(mode + "\n", encoding="utf-8")
    tmp.replace(path)
  except Exception:
    pass


def desired_bar_for_speed(v_mph: float, prev_bar: int | None = None) -> int:
  """Return target ACC bar index (0..3 -> 1..4 bars) with +/-2 mph hysteresis."""
  b0, b1, b2 = BAND_THRESHOLDS_MPH
  if prev_bar is None or prev_bar not in (0, 1, 2, 3):
    if v_mph < b0:
      return 0
    if v_mph < b1:
      return 1
    if v_mph < b2:
      return 2
    return 3

  bar = prev_bar
  while bar < 3 and v_mph >= (BAND_THRESHOLDS_MPH[bar] + HYST_HALF_MPH):
    bar += 1
  while bar > 0 and v_mph < (BAND_THRESHOLDS_MPH[bar - 1] - HYST_HALF_MPH):
    bar -= 1
  return bar


@dataclass
class AutoDistanceOutput:
  dist_inc: bool = False
  dist_dec: bool = False
  target_bars: int | None = None
  manual_override: bool = False


class PacificaAutoDistance:
  """Closed-loop Chrysler ACC follow-distance button controller (100 Hz)."""

  def __init__(self, dt: float = DEFAULT_DT_CTRL, mode_path: Path = AUTO_DISTANCE_MODE_PATH, bg_poll: bool = True) -> None:
    self.dt = float(dt)
    self._mode_path = Path(mode_path)
    self._stop_event = threading.Event()
    self.mode = read_auto_distance_mode(self._mode_path)
    self.reset()
    if bg_poll:
      ref = weakref.ref(self)
      stop_ev = self._stop_event
      mode_p = self._mode_path

      def _poll_loop() -> None:
        while not stop_ev.wait(1.0):
          inst = ref()
          if inst is None:
            return
          inst.mode = read_auto_distance_mode(mode_p)
          del inst

      t = threading.Thread(target=_poll_loop, name="pacifica_auto_distance_mode", daemon=True)
      t.start()

  def close(self) -> None:
    self._stop_event.set()

  def refresh_mode(self) -> None:
    self.mode = read_auto_distance_mode(self._mode_path)

  def reset(self) -> None:
    self.manual_override: bool = False
    self.feedback_locked: bool = False
    self._engaged_s: float = 0.0
    self._band_bar: int | None = None
    self._cand_bar: int | None = None
    self._cand_dwell_s: float = 0.0
    self._active_target_bar: int | None = None
    self._steps_in_transition: int = 0
    self._pulse_rem_s: float = 0.0
    self._pulse_dir: int = 0  # +1 inc, -1 dec
    self._cooldown_rem_s: float = 0.0
    self._bars_before_pulse: int | None = None
    self._awaiting_feedback: bool = False
    self._unconfirmed_steps: int = 0
    self._manual_hold_s: float = 0.0
    self._prev_manual_pressed: bool = False
    self._reenabled_on_hold: bool = False

  def _check_feedback(self, current_bars: int) -> None:
    if not self._awaiting_feedback or self._bars_before_pulse is None:
      return
    self._awaiting_feedback = False
    moved_toward = (
      (self._pulse_dir > 0 and current_bars > self._bars_before_pulse)
      or (self._pulse_dir < 0 and current_bars < self._bars_before_pulse)
    )
    if moved_toward:
      self._unconfirmed_steps = 0
    else:
      self._unconfirmed_steps += 1
      if self._unconfirmed_steps >= MAX_UNCONFIRMED_STEPS:
        self.feedback_locked = True
    self._bars_before_pulse = None

  def update(
    self,
    *,
    acc_enabled: bool,
    v_ego_ms: float,
    current_bars: int | None,
    manual_distance_pressed: bool = False,
    busy: bool = False,
  ) -> AutoDistanceOutput:
    if not acc_enabled:
      self.reset()
      return AutoDistanceOutput()

    self._engaged_s = min(self._engaged_s + self.dt, 10.0)

    if manual_distance_pressed:
      self._pulse_rem_s = 0.0
      self._pulse_dir = 0
      self._awaiting_feedback = False
      self._bars_before_pulse = None
      self._manual_hold_s += self.dt
      if self.manual_override and self._manual_hold_s >= MANUAL_HOLD_REENABLE_S:
        self.manual_override = False
        self.feedback_locked = False
        self._unconfirmed_steps = 0
        self._reenabled_on_hold = True
      self._prev_manual_pressed = True
      return AutoDistanceOutput(manual_override=self.manual_override)

    if self._prev_manual_pressed:
      if not self._reenabled_on_hold and self._manual_hold_s < MANUAL_HOLD_REENABLE_S:
        self.manual_override = True
      self._manual_hold_s = 0.0
      self._prev_manual_pressed = False
      self._reenabled_on_hold = False

    if self.mode != AUTO_DISTANCE_MODE_ON or self.manual_override or self.feedback_locked:
      self._pulse_rem_s = 0.0
      self._pulse_dir = 0
      self._awaiting_feedback = False
      self._bars_before_pulse = None
      return AutoDistanceOutput(manual_override=self.manual_override)

    if current_bars is None or current_bars not in (0, 1, 2, 3):
      self._pulse_rem_s = 0.0
      self._pulse_dir = 0
      return AutoDistanceOutput()

    cur = int(current_bars)
    v_mph = max(0.0, float(v_ego_ms) * MS_TO_MPH)
    raw_bar = desired_bar_for_speed(v_mph, self._band_bar)

    if self._band_bar is None:
      self._band_bar = raw_bar
      self._cand_bar = raw_bar
      self._cand_dwell_s = DWELL_S
    elif raw_bar != self._band_bar:
      if raw_bar != self._cand_bar:
        self._cand_bar = raw_bar
        self._cand_dwell_s = 0.0
      else:
        self._cand_dwell_s += self.dt
        if self._cand_dwell_s >= DWELL_S:
          self._band_bar = raw_bar
          self._active_target_bar = raw_bar
          self._steps_in_transition = 0
    else:
      self._cand_bar = raw_bar
      self._cand_dwell_s = DWELL_S

    target = self._band_bar
    if self._active_target_bar != target and self._pulse_rem_s <= 0.0 and not self._awaiting_feedback:
      self._active_target_bar = target
      self._steps_in_transition = 0

    # Continue an active 150 ms pulse unless interrupted by ICBM / cancel / resume
    if self._pulse_rem_s > 0.0:
      if busy:
        self._pulse_rem_s = 0.0
        self._pulse_dir = 0
        self._awaiting_feedback = False
        self._bars_before_pulse = None
        self._steps_in_transition = max(0, self._steps_in_transition - 1)
        return AutoDistanceOutput(target_bars=target)
      self._pulse_rem_s = max(0.0, self._pulse_rem_s - self.dt)
      if self._pulse_rem_s <= 0.0:
        self._cooldown_rem_s = STEP_COOLDOWN_S
      return AutoDistanceOutput(
        dist_inc=(self._pulse_dir > 0),
        dist_dec=(self._pulse_dir < 0),
        target_bars=target,
      )

    # Cooldown between pulses; verify live DAS_4 feedback once cooldown finishes
    if self._cooldown_rem_s > 0.0:
      self._cooldown_rem_s = max(0.0, self._cooldown_rem_s - self.dt)
      if self._cooldown_rem_s <= 0.0:
        self._check_feedback(cur)
      return AutoDistanceOutput(target_bars=target)

    if self.feedback_locked:
      return AutoDistanceOutput(target_bars=target)

    if cur == target:
      self._steps_in_transition = 0
      return AutoDistanceOutput(target_bars=target)

    if busy or (self._engaged_s + 1e-6) < ENGAGE_SETTLE_S or self._steps_in_transition >= MAX_STEPS_PER_TRANSITION:
      return AutoDistanceOutput(target_bars=target)

    self._pulse_dir = 1 if target > cur else -1
    self._bars_before_pulse = cur
    self._awaiting_feedback = True
    self._steps_in_transition += 1
    self._pulse_rem_s = max(0.0, PULSE_DURATION_S - self.dt)
    if self._pulse_rem_s <= 0.0:
      self._cooldown_rem_s = STEP_COOLDOWN_S
    return AutoDistanceOutput(
      dist_inc=(self._pulse_dir > 0),
      dist_dec=(self._pulse_dir < 0),
      target_bars=target,
    )
