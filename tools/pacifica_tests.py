#!/usr/bin/env python3
"""Standalone regression suite for the pacifica-mici patch stack.

Runs with stock Python 3 (no Cython/cereal build required) so both local checks
and the GitHub Actions sync workflow can verify every custom patch semantically
after cherry-picking onto a new sunnypilot/release-mici snapshot.
"""
from __future__ import annotations

import enum
import importlib.util
from pathlib import Path
import sys
import types

REPO_ROOT = Path(__file__).resolve().parent.parent
MPH_TO_MS = 0.44704
MS_TO_MPH = 2.2369362920544
KPH_TO_MS = 1.0 / 3.6
MS_TO_KPH = 3.6


def _install_stubs():
  """Install lightweight stubs for cereal/openpilot/opendbc C extensions."""
  class _Enum(enum.IntEnum):
    @property
    def raw(self):
      return self

  class AssistState(_Enum):
    disabled = 0
    inactive = 1
    preActive = 2
    pending = 3
    adapting = 4
    active = 5

  class SpeedLimitSource(_Enum):
    none = 0
    car = 1
    map = 2

  SpeedLimitSource.schema = types.SimpleNamespace(
    enumerants={m.name: m for m in SpeedLimitSource}
  )

  class ButtonType(_Enum):
    accelCruise = 1
    decelCruise = 2
    resumeCruise = 3
    setCruise = 4
    cancel = 5
    mainCruise = 6

  class EventName(_Enum):
    belowSteerSpeed = 1
    steerSaturated = 2
    resumeRequired = 3

  class EventNameSP(_Enum):
    speedLimitPreActive = 1
    speedLimitPending = 2
    speedLimitActive = 3
    speedLimitChanged = 4

  class GearShifter(_Enum):
    park = 0
    drive = 1
    neutral = 2
    reverse = 3

  class ChryslerFlags(enum.IntFlag):
    HIGHER_MIN_STEERING_SPEED = 1

  class Policy(_Enum):
    car_state_only = 0
    map_data_only = 1
    car_state_priority = 2
    map_data_priority = 3
    combined = 4

    @classmethod
    def min(cls):
      return cls.car_state_only

    @classmethod
    def max(cls):
      return cls.combined

  class OffsetType(_Enum):
    off = 0
    fixed = 1
    percentage = 2

    @classmethod
    def min(cls):
      return cls.off

    @classmethod
    def max(cls):
      return cls.percentage

  class FakeParams:
    def __init__(self):
      self._store = {
        "IsMetric": False,
        "SpeedLimitMode": 2,
        "SpeedLimitPolicy": int(Policy.map_data_priority),
        "SpeedLimitOffsetType": int(OffsetType.percentage),
        "SpeedLimitValueOffset": 10,
        "CustomAccIncrementsEnabled": True,
        "CustomAccShortPressIncrement": 5,
        "CustomAccLongPressIncrement": 5,
      }

    def get_bool(self, k):
      return bool(self._store.get(k, False))

    def get(self, k, return_default=False):
      return self._store.get(k, 0)

  class FakeEvents:
    def __init__(self):
      self.names = set()

    def add(self, n):
      self.names.add(n)

    def remove(self, n):
      self.names.discard(n)

    def has(self, n):
      return n in self.names

    def clear(self):
      self.names.clear()

  class FakeEventsSP:
    def __init__(self):
      self.names = []

    def add(self, n):
      self.names.append(n)

    def clear(self):
      self.names.clear()

  # cereal (+ openpilot.cereal aliases for openpilot 1.0 layout)
  cereal = types.ModuleType("cereal")
  cereal.__path__ = []
  cereal.messaging = types.SimpleNamespace(SubMaster=object)
  cereal.log = types.SimpleNamespace(OnroadEvent=types.SimpleNamespace(EventName=EventName))
  cereal.custom = types.SimpleNamespace(
    OnroadEventSP=types.SimpleNamespace(EventName=EventNameSP),
    CarParamsSP=object,
    LongitudinalPlanSP=types.SimpleNamespace(
      SpeedLimit=types.SimpleNamespace(AssistState=AssistState, Source=SpeedLimitSource),
    ),
  )
  cereal.car = types.SimpleNamespace(
    CarParams=object,
    CarState=types.SimpleNamespace(ButtonEvent=types.SimpleNamespace(Type=ButtonType)),
  )
  for prefix in ("cereal", "openpilot.cereal"):
    sys.modules[prefix] = cereal
    sys.modules[f"{prefix}.messaging"] = cereal.messaging
    sys.modules[f"{prefix}.log"] = cereal.log
    sys.modules[f"{prefix}.custom"] = cereal.custom
    sys.modules[f"{prefix}.car"] = cereal.car

  # opendbc
  opendbc = types.ModuleType("opendbc")
  opendbc.__path__ = []
  opendbc_car = types.ModuleType("opendbc.car")
  opendbc_car.__path__ = []
  opendbc_car.structs = types.SimpleNamespace(
    car=cereal.car,
    CarParams=object,
    CarParamsSP=object,
    CarState=types.SimpleNamespace(GearShifter=GearShifter),
  )
  sys.modules["opendbc.car.structs"] = opendbc_car.structs
  opendbc_chrysler = types.ModuleType("opendbc.car.chrysler")
  opendbc_chrysler.__path__ = []
  opendbc_chrysler_values = types.ModuleType("opendbc.car.chrysler.values")
  opendbc_chrysler_values.ChryslerFlags = ChryslerFlags
  opendbc_chrysler_values.RAM_DT = frozenset({"RAM_1500_5TH_GEN"})
  sys.modules["opendbc"] = opendbc
  sys.modules["opendbc.car"] = opendbc_car
  sys.modules["opendbc.car.chrysler"] = opendbc_chrysler
  sys.modules["opendbc.car.chrysler.values"] = opendbc_chrysler_values

  # openpilot + sunnypilot helper stubs
  for name in (
    "openpilot",
    "openpilot.common",
    "openpilot.selfdrive",
    "openpilot.selfdrive.selfdrived",
    "openpilot.selfdrive.controls",
    "openpilot.selfdrive.controls.lib",
    "openpilot.selfdrive.modeld",
    "openpilot.sunnypilot",
    "openpilot.sunnypilot.selfdrive",
    "openpilot.sunnypilot.selfdrive.car",
    "openpilot.sunnypilot.selfdrive.car.intelligent_cruise_button_management",
    "openpilot.sunnypilot.selfdrive.selfdrived",
    "openpilot.sunnypilot.selfdrive.controls",
    "openpilot.sunnypilot.selfdrive.controls.lib",
    "openpilot.sunnypilot.selfdrive.controls.lib.speed_limit",
  ):
    m = types.ModuleType(name)
    m.__path__ = []
    sys.modules[name] = m
  sys.modules["openpilot"].cereal = cereal

  sys.modules["openpilot.common.params"] = types.SimpleNamespace(Params=FakeParams)
  sys.modules["openpilot.common.gps"] = types.SimpleNamespace(get_gps_location_service=lambda p: "gpsLocationExternal")
  sys.modules["openpilot.common.constants"] = types.SimpleNamespace(
    CV=types.SimpleNamespace(
      MPH_TO_MS=MPH_TO_MS, MS_TO_MPH=MS_TO_MPH, KPH_TO_MS=KPH_TO_MS, MS_TO_KPH=MS_TO_KPH,
      MPH_TO_KPH=MPH_TO_MS * MS_TO_KPH,
    )
  )
  sys.modules["openpilot.common.realtime"] = types.SimpleNamespace(DT_MDL=0.05, DT_CTRL=0.01)
  sys.modules["openpilot.selfdrive.selfdrived.events"] = types.SimpleNamespace(Events=FakeEvents)
  sys.modules["openpilot.selfdrive.controls.lib.drive_helpers"] = types.SimpleNamespace(CONTROL_N=17)
  sys.modules["openpilot.selfdrive.modeld.constants"] = types.SimpleNamespace(
    ModelConstants=types.SimpleNamespace(T_IDXS=[i * 0.1 for i in range(33)])
  )
  sys.modules["openpilot.sunnypilot"].PARAMS_UPDATE_PERIOD = 1.0
  sys.modules["openpilot.sunnypilot"].get_sanitize_int_param = lambda k, lo, hi, p: max(lo, min(hi, int(p.get(k, return_default=True))))
  sys.modules["openpilot.sunnypilot.selfdrive.selfdrived.events"] = types.SimpleNamespace(EventsSP=FakeEventsSP)

  # Load real speed_limit/__init__.py and vdot_overrides.py
  sl_init = _load_module(
    "openpilot.sunnypilot.selfdrive.controls.lib.speed_limit",
    REPO_ROOT / "openpilot/sunnypilot/selfdrive/controls/lib/speed_limit/__init__.py",
  )
  sys.modules["openpilot.sunnypilot.selfdrive.controls.lib.speed_limit"] = sl_init
  vdot_mod = _load_module(
    "openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.vdot_overrides",
    REPO_ROOT / "openpilot/sunnypilot/selfdrive/controls/lib/speed_limit/vdot_overrides.py",
  )
  sys.modules["openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.vdot_overrides"] = vdot_mod
  vdot_sw_mod = _load_module(
    "openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.vdot_statewide",
    REPO_ROOT / "openpilot/sunnypilot/selfdrive/controls/lib/speed_limit/vdot_statewide.py",
  )
  # Disable live network refresh during offline unit tests
  vdot_sw_mod._GLOBAL_INDEX = vdot_sw_mod.StatewideVDOTIndex(
    cache_path=Path("/tmp/nonexistent_vdot_test_cache.json.gz"), auto_refresh=False
  )
  sys.modules["openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.vdot_statewide"] = vdot_sw_mod
  tt_mod = _load_module(
    "openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.tomtom_speed_limit",
    REPO_ROOT / "openpilot/sunnypilot/selfdrive/controls/lib/speed_limit/tomtom_speed_limit.py",
  )
  tt_mod._GLOBAL_CLIENT = tt_mod.TomTomSpeedLimitClient(
    key_path=Path("/tmp/nonexistent_tomtom_key"), enabled=False
  )
  sys.modules["openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.tomtom_speed_limit"] = tt_mod
  sys.modules["openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.common"] = types.SimpleNamespace(
    Mode=types.SimpleNamespace(off=0, information=1, assist=2),
    Policy=Policy,
    OffsetType=OffsetType,
  )

  def compare_cluster_target(v_cluster, v_target, is_metric):
    conv = MS_TO_KPH if is_metric else MS_TO_MPH
    c, t = round(v_cluster * conv), round(v_target * conv)
    return (c < t, c > t)

  sys.modules["openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.helpers"] = types.SimpleNamespace(
    compare_cluster_target=compare_cluster_target,
    set_speed_limit_assist_availability=lambda *a, **k: None,
  )
  sys.modules["openpilot.sunnypilot.selfdrive.car.intelligent_cruise_button_management.helpers"] = types.SimpleNamespace(
    get_minimum_set_speed=lambda is_metric: 30 if is_metric else 20,
  )

  return types.SimpleNamespace(
    AssistState=AssistState,
    ButtonType=ButtonType,
    EventName=EventName,
    EventNameSP=EventNameSP,
    GearShifter=GearShifter,
    ChryslerFlags=ChryslerFlags,
    FakeEvents=FakeEvents,
    FakeEventsSP=FakeEventsSP,
    sl_init=sl_init,
  )


def _load_module(name: str, path: Path):
  spec = importlib.util.spec_from_file_location(name, str(path))
  assert spec is not None and spec.loader is not None, f"Failed to load {path}"
  mod = importlib.util.module_from_spec(spec)
  sys.modules[name] = mod
  spec.loader.exec_module(mod)
  return mod


def test_stale_speed_limit_expiration(env):
  mod = _load_module(
    "speed_limit_resolver_mod",
    REPO_ROOT / "openpilot/sunnypilot/selfdrive/controls/lib/speed_limit/speed_limit_resolver.py",
  )
  assert env.sl_init.LIMIT_MAX_LAST_AGE == 30.0
  res = mod.SpeedLimitResolver()
  res.speed_limit = 55.0 * MPH_TO_MS
  res.speed_limit_offset = 5.5 * MPH_TO_MS
  res.update_speed_limit_states()
  assert res.speed_limit_last_valid and res.speed_limit_last == 55.0 * MPH_TO_MS

  # Drop live speed limit to 0: must hold for < 30 s, expire cleanly at 30 s (600 frames @ 20 Hz)
  res.speed_limit = 0.0
  res.speed_limit_offset = 0.0
  for _ in range(599):
    res.update_speed_limit_states()
  assert res.speed_limit_last_valid, "speed_limit_last expired too early"
  res.update_speed_limit_states()
  assert not res.speed_limit_last_valid and res.speed_limit_final_last == 0.0, "speed_limit_last did not expire at 30 s"


def test_chrysler_min_steer_hysteresis(env):
  mod = _load_module(
    "car_specific_mod",
    REPO_ROOT / "openpilot/sunnypilot/selfdrive/car/car_specific.py",
  )
  cp_pacifica = types.SimpleNamespace(
    brand="chrysler",
    carFingerprint="CHRYSLER_PACIFICA_2019_HYBRID",
    flags=int(env.ChryslerFlags.HIGHER_MIN_STEERING_SPEED),
    minSteerSpeed=17.5,
    minEnableSpeed=0.0,
    openpilotLongitudinalControl=False,
  )
  cp_wp_mod = types.SimpleNamespace(**{**cp_pacifica.__dict__, "minSteerSpeed": 0.0})
  cp_toyota = types.SimpleNamespace(**{**cp_pacifica.__dict__, "brand": "toyota"})

  def cs(v, standstill=False, tmp_fault=False, perm_fault=False, steer_deg=0.0):
    return types.SimpleNamespace(
      vEgo=v,
      standstill=standstill,
      steerFaultTemporary=tmp_fault,
      steerFaultPermanent=perm_fault,
      steeringAngleDeg=steer_deg,
      gearShifter=env.GearShifter.drive,
    )

  t_now = [100.0]
  h = mod.ChryslerMinSteerSpeedHysteresis(cp_pacifica, clock_fn=lambda: t_now[0])
  assert h.enabled and abs(h.drop_speed - 14.7) < 1e-6
  assert not mod.ChryslerMinSteerSpeedHysteresis(cp_wp_mod).enabled
  assert not mod.ChryslerMinSteerSpeedHysteresis(cp_toyota).enabled

  # Rising: stays below_steer_speed until > 17.5 m/s
  assert h.update(cs(17.5)) is True
  assert h.update(cs(17.6)) is False
  # Falling: holds active down to 14.7 m/s (0.2 m/s cushion before carcontroller 14.5 m/s drop)
  assert h.update(cs(16.0)) is False
  assert h.update(cs(14.75)) is False
  assert h.update(cs(14.65)) is True
  # 2.0 s Chrysler EPS re-enable lockout: accelerating back > 17.5 within 2.0 s stays True (no ghost-green!)
  t_now[0] += 1.0
  assert h.update(cs(17.6)) is True
  t_now[0] += 1.1
  assert h.update(cs(16.5)) is True
  assert h.update(cs(17.6)) is False
  # Faults & standstill immediately reset hysteresis + start 2.0 s cooldown
  assert h.update(cs(16.5, tmp_fault=True)) is True
  assert h.update(cs(16.5)) is True
  t_now[0] += 2.1
  assert h.update(cs(17.6)) is False
  assert h.update(cs(16.5, standstill=True)) is True

  # CarSpecificEventsSP stays silent on straight decelerations (0 noise/0 screen wake),
  # and pulses belowSteerSpeed briefly (1.5 s) ONLY when lateral steering drops mid-curve (|steer| > 15 deg)
  csp = mod.CarSpecificEventsSP(cp_pacifica, types.SimpleNamespace())
  csp.chrysler_steer_hysteresis._clock = lambda: t_now[0]
  ev = env.FakeEvents()
  for v_test in (18.0, 15.5, 14.5, 5.0):
    ev.add(env.EventName.belowSteerSpeed)
    csp.update(cs(v_test, steer_deg=2.0), ev)
    assert not ev.has(env.EventName.belowSteerSpeed), f"belowSteerSpeed leaked on straight at v={v_test}"
  # Mid-curve drop at 32 mph (|steer| = 22 deg): brief alert fires, then expires after 1.5 s
  t_now[0] += 3.0
  csp.update(cs(18.0, steer_deg=22.0), ev)
  assert not ev.has(env.EventName.belowSteerSpeed)
  csp.update(cs(14.5, steer_deg=22.0), ev)
  assert ev.has(env.EventName.belowSteerSpeed), "Mid-curve lateral torque drop failed to emit brief cue!"
  t_now[0] += 1.6
  csp.update(cs(14.0, steer_deg=22.0), ev)
  assert not ev.has(env.EventName.belowSteerSpeed), "Mid-curve alert did not expire after 1.5 s!"

  # Semantic guard: controlsd.py still calls is_below_min_steer_speed(CS)
  controlsd_src = (REPO_ROOT / "openpilot/selfdrive/controls/controlsd.py").read_text()
  assert "self.is_below_min_steer_speed(CS)" in controlsd_src, "controlsd.py lost hysteresis hook"


def test_highway_only_sla(env):
  mod = _load_module(
    "speed_limit_assist_mod",
    REPO_ROOT / "openpilot/sunnypilot/selfdrive/controls/lib/speed_limit/speed_limit_assist.py",
  )
  AssistState = env.AssistState
  ButtonType = env.ButtonType
  EventNameSP = env.EventNameSP
  CP = types.SimpleNamespace(openpilotLongitudinalControl=False, pcmCruise=True)
  CP_SP = types.SimpleNamespace()

  def step(sla, v_cruise_mph, limit_mph, offset_mult=1.10, long_on=True,
           has_limit_override=None, final_mph_override=None, confirm_minus=False, confirm_plus=False):
    ev = env.FakeEventsSP()
    if confirm_minus:
      sla.update_buttons(sla._release_toggle_prev ^ (1 << ButtonType.decelCruise))
    if confirm_plus:
      sla.update_buttons(sla._release_toggle_prev ^ (1 << ButtonType.accelCruise))
    lim = limit_mph * MPH_TO_MS
    fin = (final_mph_override * MPH_TO_MS) if final_mph_override is not None else (
      (limit_mph * offset_mult * MPH_TO_MS) if limit_mph > 0 else 0.0
    )
    has_lim = (limit_mph > 0) if has_limit_override is None else has_limit_override
    sla.update(long_on, False, v_cruise_mph * MPH_TO_MS, 0.0, v_cruise_mph * MPH_TO_MS, lim, fin, has_lim, 0.0, ev)
    return sla.state, ev.names

  # 1. Stale limit (speed_limit=0, has_speed_limit=True, final=60.5) MUST NOT initiate SLA
  sla = mod.SpeedLimitAssist(CP, CP_SP)
  for _ in range(15):
    st, _ = step(sla, 40, 0, has_limit_override=True, final_mph_override=60.5)
  assert st == AssistState.inactive, f"Stale limit initiated SLA: {st}"

  # 2. Pressing SET on < 25 mph neighborhood / bad 15.5 mph OSM road stays manual (inactive)
  sla = mod.SpeedLimitAssist(CP, CP_SP)
  for _ in range(15):
    st, _ = step(sla, 20, 15.5)
  assert st == AssistState.inactive

  # 3. Sub-25 mph limit changes (15 <-> 20 <-> 0) stay manual
  for lim in (15, 15, 20, 20, 0, 0, 15.5, 15.5):
    st, _ = step(sla, 20, lim)
    assert st == AssistState.inactive

  # 4. 1-frame 25 mph OSM blip on a 15 mph road immediately aborts preActive when back to 15
  st, _ = step(sla, 20, 25)
  assert st == AssistState.preActive and not sla._pre_active_from_active
  st, _ = step(sla, 20, 15)
  assert st == AssistState.inactive

  # 5. Entering a >= 25 mph road (15 -> 45) prompts preActive, pressing + activates
  st, ev = step(sla, 22, 45)
  assert st == AssistState.preActive and EventNameSP.speedLimitPreActive in ev
  st, _ = step(sla, 22, 45, confirm_plus=True)
  assert st == AssistState.active

  # 6. Highway-to-highway (55 -> 65 -> 55) stays active automatically; local 45 -> 35 enters preActive (intercepted by 3-2-1 countdown)
  sla = mod.SpeedLimitAssist(CP, CP_SP)
  for _ in range(15):
    st, _ = step(sla, 60, 55)
  assert st == AssistState.active
  st, _ = step(sla, 60, 65)
  assert st == AssistState.active
  st, _ = step(sla, 60, 45)
  assert st == AssistState.preActive

  # 7. Active 35 mph road -> drops to bogus 15.5 mph (< 25 mph): MUST prompt, NOT auto-brake
  sla = mod.SpeedLimitAssist(CP, CP_SP)
  for _ in range(15):
    st, _ = step(sla, 39, 35, final_mph_override=39.0)
  st, ev = step(sla, 39, 15.5)
  assert st == AssistState.preActive and sla._pre_active_from_active and not sla.is_active
  assert EventNameSP.speedLimitPreActive in ev

  # 7a. Ignoring prompt times out cleanly to inactive
  for _ in range(105):
    st, _ = step(sla, 39, 15.5)
  assert st == AssistState.inactive and not sla._pre_active_from_active

  # 7b. Pressing '-' confirms slowdown, then v_cruise update hands off to inactive on < 25 mph road
  sla = mod.SpeedLimitAssist(CP, CP_SP)
  for _ in range(15):
    step(sla, 39, 35, final_mph_override=39.0)
  st, _ = step(sla, 39, 20)
  assert st == AssistState.preActive
  st, _ = step(sla, 39, 20, confirm_minus=True)
  assert st == AssistState.active
  st, _ = step(sla, 22, 20)
  assert st == AssistState.inactive
  st, _ = step(sla, 22, 20)
  assert st == AssistState.inactive

  # 7c. Dropping to untagged 0 mid-prompt aborts immediately; bouncing back 15.5 -> 35 resumes active
  sla = mod.SpeedLimitAssist(CP, CP_SP)
  for _ in range(15):
    step(sla, 39, 35, final_mph_override=39.0)
  step(sla, 39, 15.5)
  st, _ = step(sla, 39, 0)
  assert st == AssistState.inactive

  sla = mod.SpeedLimitAssist(CP, CP_SP)
  for _ in range(15):
    step(sla, 39, 35, final_mph_override=39.0)
  step(sla, 39, 15.5)
  st, _ = step(sla, 39, 35, final_mph_override=39.0)
  assert st == AssistState.active


def test_curve_pre_saturation_logic():
  src = (REPO_ROOT / "openpilot/selfdrive/selfdrived/selfdrived.py").read_text()
  assert "pre_sat_frames" not in src and "pre_saturated" not in src, "Custom early pre_saturated trigger should be removed"
  assert "if undershooting and turning and lac.saturated:" in src, "Stock steerSaturated check must remain intact"
  assert "desired_lateral_accel = self.sm['modelV2'].action.desiredCurvature * (clipped_speed**2)" in src
  assert "desired_lateral_accel = controlstate.desiredCurvature" not in src, "Should use unclipped modelV2.action.desiredCurvature (commaai/openpilot#34651)"
  assert "same_dir_actual" in src, "Missing directional undershoot check for S-curves"


def test_exceptional_only_alerts():
  ev_src = (REPO_ROOT / "openpilot/selfdrive/selfdrived/events.py").read_text()
  ev_sp_src = (REPO_ROOT / "openpilot/sunnypilot/selfdrive/selfdrived/events.py").read_text()

  def block(src: str, key: str) -> str:
    idx = src.index(f"{key}: {{")
    end = src.index("\n  },", idx)
    return src[idx:end]

  # Routine alerts must be silent and AlertSize.none (no chime, no Screen Off wake)
  for k in ("EventName.preLaneChangeLeft", "EventName.preLaneChangeRight", "EventName.laneChange"):
    b = block(ev_src, k)
    assert "AlertSize.none" in b and "AudibleAlert.none" in b, f"{k} not silenced"
  for k in ("EventName.pcmEnable", "EventName.buttonEnable", "EventName.pcmDisable", "EventName.buttonCancel", "EventName.pedalPressed"):
    b = block(ev_src, k)
    assert "EngagementAlert(AudibleAlert.none)" in b, f"{k} chime not silenced"
  for k in ("EventNameSP.lkasEnable", "EventNameSP.lkasDisable"):
    b = block(ev_sp_src, k)
    assert "EngagementAlert(AudibleAlert.none)" in b, f"{k} chime not silenced"
  for k in ("EventNameSP.silentReverseGear", "EventNameSP.speedLimitActive", "EventNameSP.speedLimitChanged", "EventNameSP.speedLimitPending"):
    b = block(ev_sp_src, k)
    assert "AlertSize.none" in b and "AudibleAlert.none" in b, f"{k} not silenced"

  # Exceptional & safety alerts must remain intact (steerSaturated softened to single prompt chime in default + mici)
  def all_blocks(src: str, key: str) -> list[str]:
    out = []
    pos = 0
    needle = f"{key}: {{"
    while True:
      idx = src.find(needle, pos)
      if idx == -1:
        break
      end = src.find("\n    },", idx) if src[max(0, idx - 4):idx] == "    " else src.find("\n  },", idx)
      out.append(src[idx:end if end != -1 else len(src)])
      pos = idx + len(needle)
    return out

  sat_blocks = all_blocks(ev_src, "EventName.steerSaturated")
  assert len(sat_blocks) == 2, f"Expected default + mici steerSaturated blocks, got {len(sat_blocks)}"
  for b in sat_blocks:
    assert "AudibleAlert.prompt," in b and "AudibleAlert.promptRepeat" not in b, f"steerSaturated not softened: {b}"
  assert "AudibleAlert.prompt" in block(ev_src, "EventName.laneChangeBlocked")
  assert "AudibleAlert.warningSoft" in block(ev_src, "EventName.fcw")
  assert "AlertSize.small" in block(ev_src, "EventName.driverDistracted1")
  assert "speed_limit_pre_active_alert" in block(ev_sp_src, "EventNameSP.speedLimitPreActive")
  assert "AudibleAlert.prompt" in block(ev_sp_src, "EventNameSP.e2eChime")


def test_vision_stopped_car_guard():
  src = (REPO_ROOT / "openpilot/selfdrive/selfdrived/selfdrived.py").read_text()
  assert "self.stopped_guard_frames" in src
  assert "lead.present" in src and "lead.status" not in src
  assert "abs(lead.yRel) < 1.3" in src
  assert "self.events.add(EventName.fcw)" in src
  assert "self.events.add(EventName.buttonCancel)" in src
  assert "not CS.leftBlinker" in src and "not CS.rightBlinker" in src

  # Simulate exact guard state machine @ 100 Hz
  def sim(frames):
    cnt = 0
    start_d = 0.0
    hits = []
    for enabled, v, a, gas, brk, blink, steer, prob, yrel, vlead, vrel, drel in frames:
      if (
        enabled and not brk and not gas and not blink and abs(steer) < 15.0
        and v > 12.5 and a > -0.8 and prob >= 0.75 and abs(yrel) < 1.3 and abs(vlead) < 2.0
        and vrel < -8.0 and 5.0 < drel <= 65.0 and (drel / (-vrel)) <= 3.2
      ):
        if cnt == 0:
          start_d = drel
        cnt += 1
        if cnt >= 40 and (start_d - drel) >= 1.5:
          hits.append(True)
          cnt = 0
          continue
      else:
        cnt = 0
      hits.append(False)
    return hits

  # Closing at 20 m/s (45 mph) toward centered stopped car starting at 55 m -> fires at frame 40 (0.4 s)
  approach = [(True, 20.0, 0.0, False, False, False, 1.0, 0.92, 0.2, 0.0, -20.0, 55.0 - 0.2 * i) for i in range(45)]
  out = sim(approach)
  assert not any(out[:39]) and out[39], "Stopped-car guard failed to trigger at 0.4 s"

  # Car already shifting into left-turn lane (yRel = 1.8 m >= 1.3 m) -> suppressed!
  turn_lane = [(True, 20.0, 0.0, False, False, False, 1.0, 0.92, 1.8, 0.0, -20.0, 55.0 - 0.2 * i) for i in range(60)]
  assert not any(sim(turn_lane)), "Adjacent turn-lane vehicle should not trigger stopped-car guard"

  # Frozen phantom lead (dRel never shrinks) -> never fires!
  frozen = [(True, 20.0, 0.0, False, False, False, 1.0, 0.92, 0.1, 0.0, -20.0, 40.0)] * 60
  assert not any(sim(frozen)), "Frozen sensor glitch should not fire"

  # Driver blinking to change lanes around stopped car -> suppressed!
  blinking = [(True, 20.0, 0.0, False, False, True, 1.0, 0.92, 0.1, 0.0, -20.0, 55.0 - 0.2 * i) for i in range(60)]
  assert not any(sim(blinking)), "Should not fire when driver blinker is ON"

  # Stock ACC already braking (-1.2 m/s^2) -> suppressed!
  braking = [(True, 20.0, -1.2, False, False, False, 1.0, 0.92, 0.1, 0.0, -20.0, 55.0 - 0.2 * i) for i in range(60)]
  assert not any(sim(braking)), "Should not fire when stock ACC is already braking"


def test_vdot_speed_limit_overrides(env):
  vdot = sys.modules["openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.vdot_overrides"]

  # 1. Verified Hampton Roads I-64 Beltway (OSM 65 -> VDOT 55)
  out_ms = vdot.apply_vdot_speed_limit_override(36.90324, -76.24882, "I 64", 65.0 * MPH_TO_MS)
  assert abs(out_ms * MS_TO_MPH - 55.0) < 0.01, f"Expected 55 mph, got {out_ms * MS_TO_MPH:.1f}"

  # 2. Overpass cross-street at exact same GPS with OSM 35 mph -> untouched!
  out_cross = vdot.apply_vdot_speed_limit_override(36.90324, -76.24882, "N Military Hwy", 35.0 * MPH_TO_MS)
  assert abs(out_cross * MS_TO_MPH - 35.0) < 0.01, "Cross-street 35 mph should never be overridden"

  # 3. Wrong route digits at same GPS even with 65 mph -> untouched!
  out_wrong_rt = vdot.apply_vdot_speed_limit_override(36.90324, -76.24882, "VA 168", 65.0 * MPH_TO_MS)
  assert abs(out_wrong_rt * MS_TO_MPH - 65.0) < 0.01, "Different route number should not be overridden"

  # 4. Future OSM correction (already 55 mph) -> no-op!
  out_fixed = vdot.apply_vdot_speed_limit_override(36.90324, -76.24882, "I 64", 55.0 * MPH_TO_MS)
  assert abs(out_fixed * MS_TO_MPH - 55.0) < 0.01

  # 5. York County I-64 (OSM 70 -> VDOT 65) and VA-199 (OSM 60 -> VDOT 45)
  out_york = vdot.apply_vdot_speed_limit_override(37.26601, -76.65235, "I-64", 70.0 * MPH_TO_MS)
  assert abs(out_york * MS_TO_MPH - 65.0) < 0.01
  out_199 = vdot.apply_vdot_speed_limit_override(37.35247, -76.73132, "VA 199", 60.0 * MPH_TO_MS)
  assert abs(out_199 * MS_TO_MPH - 45.0) < 0.01

  # 6. Semantic guard: speed_limit_resolver.py calls apply_vdot_speed_limit_override with roadName
  slr_src = (REPO_ROOT / "openpilot/sunnypilot/selfdrive/controls/lib/speed_limit/speed_limit_resolver.py").read_text()
  assert "apply_vdot_speed_limit_override(" in slr_src
  assert 'getattr(map_data, "roadName"' in slr_src

  # 7. Statewide VDOT index: exit ramps, express lanes, overpasses, blinker, ambiguity
  sw = sys.modules["openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.vdot_statewide"]
  assert sw.parse_vdot_route("I-64R")[3] is True, "Reversible express lane I-64R must be excluded"
  assert sw.parse_vdot_route("I-64W Express ")[3] is True, "Express lane must be excluded"
  assert sw.parse_vdot_route("I-64W Ramp")[3] is True, "Ramp must be excluded"
  assert sw.parse_vdot_route("I-64W") == ("I", "64", "W", False)
  assert sw.parse_vdot_route("US-58E") == ("US", "58", "E", False)

  idx = sw.StatewideVDOTIndex(cache_path=Path("/tmp/nonexistent_vdot_unit.json.gz"), auto_refresh=False)
  # Synthetic east-west I-64W mainline segment at 36.90000 N (bearing 270/90 deg), posted 55 mph
  idx.load_segments([
    [55, "64", "I", "W", [[3690000, -7626000], [3690000, -7624000]]],
    [65, "95", "I", "N", [[3760000, -7745000], [3762000, -7745000]]],
  ])

  # Aligned on I-64 mainline -> overrides wrong OSM 65 to 55
  assert idx.lookup_mph(lat=36.90005, lon=-76.2500, heading_deg=272.0, road_name="I 64", osm_mph=65.0) == 55.0
  # Across 0.05 deg grid cell border (36.89995 is in cell below 36.90000, ~5.5 m away) -> still matches via 3x3!
  assert idx.lookup_mph(lat=36.89995, lon=-76.2500, heading_deg=272.0, road_name="I 64", osm_mph=65.0) == 55.0
  # Unnamed exit ramp (blank roadName) -> stands down!
  assert idx.lookup_mph(lat=36.90005, lon=-76.2500, heading_deg=272.0, road_name="", osm_mph=55.0) is None
  # Slow exit ramp (OSM < 45 mph) -> stands down!
  assert idx.lookup_mph(lat=36.90005, lon=-76.2500, heading_deg=272.0, road_name="I 64", osm_mph=35.0) is None
  # Diverging onto exit ramp (+30 deg off mainline) -> stands down!
  assert idx.lookup_mph(lat=36.90005, lon=-76.2500, heading_deg=300.0, road_name="I 64", osm_mph=65.0) is None
  # Laterally departed onto exit ramp (30 m north of mainline) -> stands down!
  assert idx.lookup_mph(lat=36.90027, lon=-76.2500, heading_deg=270.0, road_name="I 64", osm_mph=65.0) is None
  # Perpendicular overpass -> stands down!
  assert idx.lookup_mph(lat=36.90000, lon=-76.2500, heading_deg=0.0, road_name="N Military Hwy", osm_mph=45.0) is None
  # Wrong route number (I-264 vs I-64) -> stands down!
  assert idx.lookup_mph(lat=36.90000, lon=-76.2500, heading_deg=270.0, road_name="I 264", osm_mph=65.0) is None
  # Blinker ON when VDOT would raise limit (I-95: OSM 60 -> VDOT 65) -> suppressed on exit signal!
  assert idx.lookup_mph(lat=37.61000, lon=-77.4500, heading_deg=0.0, road_name="I 95", osm_mph=60.0, blinker_on=False) == 65.0
  assert idx.lookup_mph(lat=37.61000, lon=-77.4500, heading_deg=0.0, road_name="I 95", osm_mph=60.0, blinker_on=True) is None
  # Outside Virginia (North Carolina) -> None
  assert idx.lookup_mph(lat=35.80000, lon=-78.6000, heading_deg=0.0, road_name="I 40", osm_mph=65.0) is None

  # 8. Live TomTom parser: valid highway, real I-95/US-301 overpass rejection, exit ramp rejection, blinker guard
  tt = sys.modules["openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.tomtom_speed_limit"]
  # Valid I-64 Beltway match
  tt_i64 = {
    "addresses": [{
      "address": {"routeNumbers": ["I-64 West"], "speedLimit": "55.00MPH"},
      "position": "36.90328,-76.24880",
      "roadUse": ["Arterial", "LimitedAccess"],
    }]
  }
  assert tt.parse_tomtom_response(tt_i64, query_lat=36.90324, query_lon=-76.24882, osm_road_name="I 64", osm_mph=65.0) == 55.0
  # Real-world trap caught live: TomTom snaps to crossing US-301 (45 mph) while car is on I-95 -> REJECTED!
  tt_overpass = {
    "addresses": [{
      "address": {"routeNumbers": ["US-301 North", "Virginia 2"], "streetName": "Chamberlayne Road", "speedLimit": "45.00MPH"},
      "position": "37.61535,-77.44437",
      "roadUse": ["Arterial"],
    }]
  }
  assert tt.parse_tomtom_response(tt_overpass, query_lat=37.61534, query_lon=-77.44437, osm_road_name="I 95", osm_mph=65.0) is None
  # Exit ramp roadUse=["Ramp"] -> REJECTED!
  tt_ramp = {
    "addresses": [{
      "address": {"routeNumbers": ["I-64 West"], "speedLimit": "55.00MPH"},
      "position": "36.90328,-76.24880",
      "roadUse": ["Ramp"],
    }]
  }
  assert tt.parse_tomtom_response(tt_ramp, query_lat=36.90324, query_lon=-76.24882, osm_road_name="I 64", osm_mph=50.0) is None
  # Express lane -> REJECTED!
  tt_exp = {
    "addresses": [{
      "address": {"routeNumbers": ["I-64 Express"], "speedLimit": "65.00MPH"},
      "position": "36.90328,-76.24880",
      "roadUse": ["LimitedAccess"],
    }]
  }
  assert tt.parse_tomtom_response(tt_exp, query_lat=36.90324, query_lon=-76.24882, osm_road_name="I 64", osm_mph=55.0) is None
  # Blinker ON suppresses upward TomTom override (I-40 NC: OSM 60 -> TomTom 70)
  tt_i40 = {
    "addresses": [{
      "address": {"routeNumbers": ["I-40 West"], "speedLimit": "70.00MPH"},
      "position": "35.75001,-78.65000",
      "roadUse": ["LimitedAccess"],
    }]
  }
  assert tt.parse_tomtom_response(tt_i40, query_lat=35.75000, query_lon=-78.65000, osm_road_name="I 40", osm_mph=60.0, blinker_on=False) == 70.0
  assert tt.parse_tomtom_response(tt_i40, query_lat=35.75000, query_lon=-78.65000, osm_road_name="I 40", osm_mph=60.0, blinker_on=True) is None

  # 9. All-roads TomTom (25-80 mph) + street-name/snap locks + untagged fill + TomTom-first priority
  v_55 = 55.0 * MPH_TO_MS
  v_30 = 30.0 * MPH_TO_MS
  v_20 = 20.0 * MPH_TO_MS
  # VDOT fills untagged I-64 mainline when driving >= 45 mph, aligned, blinker off
  assert idx.lookup_mph(lat=36.90005, lon=-76.2500, heading_deg=272.0, road_name="I 64", osm_mph=0.0, v_ego_ms=v_55) == 55.0
  # VDOT rejects untagged when driving slow (< 45 mph), blinking, blank roadName, or diverging > 15 deg
  assert idx.lookup_mph(lat=36.90005, lon=-76.2500, heading_deg=272.0, road_name="I 64", osm_mph=0.0, v_ego_ms=v_30) is None
  assert idx.lookup_mph(lat=36.90005, lon=-76.2500, heading_deg=272.0, road_name="I 64", osm_mph=0.0, blinker_on=True, v_ego_ms=v_55) is None
  assert idx.lookup_mph(lat=36.90005, lon=-76.2500, heading_deg=272.0, road_name="", osm_mph=0.0, v_ego_ms=v_55) is None
  assert idx.lookup_mph(lat=36.90005, lon=-76.2500, heading_deg=290.0, road_name="I 64", osm_mph=0.0, v_ego_ms=v_55) is None
  # TomTom fills untagged LimitedAccess I-40 NC at 55 mph, rejects untagged 70 mph highway when driving 30 mph
  assert tt.parse_tomtom_response(tt_i40, query_lat=35.75000, query_lon=-78.65000, osm_road_name="I 40", osm_mph=0.0, v_ego_ms=v_55) == 70.0
  assert tt.parse_tomtom_response(tt_i40, query_lat=35.75000, query_lon=-78.65000, osm_road_name="I 40", osm_mph=0.0, v_ego_ms=v_30) is None
  # TomTom fills untagged Arterial US-58 (55 mph < 60 mph) at 55 mph, rejects when blinking
  tt_non_la = {
    "addresses": [{
      "address": {"routeNumbers": ["US-58"], "speedLimit": "55.00MPH"},
      "position": "35.75001,-78.65000",
      "roadUse": ["Arterial"],
    }]
  }
  assert tt.parse_tomtom_response(tt_non_la, query_lat=35.75000, query_lon=-78.65000, osm_road_name="US 58", osm_mph=0.0, v_ego_ms=v_55) == 55.0
  assert tt.parse_tomtom_response(tt_non_la, query_lat=35.75000, query_lon=-78.65000, osm_road_name="US 58", osm_mph=0.0, blinker_on=True, v_ego_ms=v_55) is None

  # Local roads (25-45 mph): matching core street token allowed; mismatched cross-street & >18 m snap rejected
  tt_shore = {
    "addresses": [{
      "address": {"streetName": "Shore Drive", "speedLimit": "35.00MPH"},
      "position": "36.90005,-76.10000",
      "roadUse": ["Arterial"],
    }]
  }
  assert tt.parse_tomtom_response(tt_shore, query_lat=36.90000, query_lon=-76.10000, osm_road_name="Shore Dr", osm_mph=0.0, v_ego_ms=v_30) == 35.0
  assert tt.parse_tomtom_response(tt_shore, query_lat=36.90000, query_lon=-76.10000, osm_road_name="Great Neck Rd", osm_mph=0.0, v_ego_ms=v_30) is None
  tt_shore_far = {
    "addresses": [{
      "address": {"streetName": "Shore Drive", "speedLimit": "35.00MPH"},
      "position": "36.90025,-76.10000",  # ~27.6 m away > 18 m local snap cap
      "roadUse": ["Arterial"],
    }]
  }
  assert tt.parse_tomtom_response(tt_shore_far, query_lat=36.90000, query_lon=-76.10000, osm_road_name="Shore Dr", osm_mph=0.0, v_ego_ms=v_30) is None

  # Unnamed neighborhood road within 12 m at 20 mph -> 25 mph allowed; > 12 m rejected
  tt_local = {
    "addresses": [{
      "address": {"streetName": "Carriage Drive", "speedLimit": "25.00MPH"},
      "position": "36.81475,-76.15270",  # ~5.5 m away
      "roadUse": ["LocalStreet"],
    }]
  }
  assert tt.parse_tomtom_response(tt_local, query_lat=36.81470, query_lon=-76.15270, osm_road_name="", osm_mph=0.0, v_ego_ms=v_20) == 25.0
  assert tt.parse_tomtom_response(tt_shore_far, query_lat=36.90000, query_lon=-76.10000, osm_road_name="", osm_mph=0.0, v_ego_ms=v_20) is None

  # TomTom-first priority: Personal beats TomTom, TomTom beats OSM & spot overrides
  class _FakeTT:
    available = True
    def __init__(self, mph):
      self._mph = mph
    def lookup_mph(self, **_kw):
      return self._mph

  import tempfile
  with tempfile.TemporaryDirectory() as td_pri:
    pmap = Path(td_pri) / "signs.json"
    pmap.write_text('[{"id":"p1","speed_mph":40,"lat":36.90324,"lon":-76.24882,"heading_deg":90.0,"road_name":"I 64"}]', encoding="utf-8")
    # TomTom beats OSM & VDOT spot table when no personal override matches
    out_tt = vdot.apply_vdot_speed_limit_override(
      36.90324, -76.24882, "I 64", 65.0 * MPH_TO_MS,
      heading_deg=90.0, tomtom_client=_FakeTT(60.0), personal_map_path=Path(td_pri) / "empty.json",
    )
    assert abs(out_tt * MS_TO_MPH - 60.0) < 0.01, f"TomTom must beat VDOT/OSM, got {out_tt * MS_TO_MPH}"
    # Personal exception beats TomTom
    out_p = vdot.apply_vdot_speed_limit_override(
      36.90324, -76.24882, "I 64", 65.0 * MPH_TO_MS,
      heading_deg=90.0, tomtom_client=_FakeTT(60.0), personal_map_path=pmap,
    )
    assert abs(out_p * MS_TO_MPH - 40.0) < 0.01, f"Personal must beat TomTom, got {out_p * MS_TO_MPH}"


def test_acc_five_mph_snap_and_increments(env):
  # Verify custom curve memory was cleanly removed
  assert not (REPO_ROOT / "openpilot/sunnypilot/selfdrive/controls/lib/curve_memory.py").exists()
  lp_src = (REPO_ROOT / "openpilot/sunnypilot/selfdrive/controls/lib/longitudinal_planner.py").read_text()
  assert "CurveMemoryController" not in lp_src

  # Ensure real speed_limit_assist ACTIVE_STATES is registered for cruise_ext import
  if "openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.speed_limit_assist" not in sys.modules:
    sla_mod = _load_module(
      "openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.speed_limit_assist",
      REPO_ROOT / "openpilot/sunnypilot/selfdrive/controls/lib/speed_limit/speed_limit_assist.py",
    )
    sys.modules["openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.speed_limit_assist"] = sla_mod

  cruise_ext = _load_module(
    "openpilot.sunnypilot.selfdrive.car.cruise_ext",
    REPO_ROOT / "openpilot/sunnypilot/selfdrive/car/cruise_ext.py",
  )
  sys.modules["openpilot.sunnypilot.selfdrive.car.cruise_ext"] = cruise_ext
  cruise_mod = _load_module(
    "openpilot.selfdrive.car.cruise",
    REPO_ROOT / "openpilot/selfdrive/car/cruise.py",
  )

  CP = types.SimpleNamespace(pcmCruise=True)
  CP_SP = types.SimpleNamespace(pcmCruiseSpeed=False)
  BT = env.ButtonType

  def make_cs(speed_mph, v_ego_mph=None, events=(), gas=False, available=True):
    v_set = speed_mph * MPH_TO_MS
    v_ego = (speed_mph if v_ego_mph is None else v_ego_mph) * MPH_TO_MS
    return types.SimpleNamespace(
      cruiseState=types.SimpleNamespace(available=available, speed=v_set, speedCluster=v_set, standstill=False),
      buttonEvents=[types.SimpleNamespace(type=t, pressed=p) for t, p in events],
      gasPressed=gas,
      vEgo=v_ego,
    )

  def to_mph(h):
    return round(h.v_cruise_kph * KPH_TO_MS * MS_TO_MPH)

  # 1. SET ceil-to-5 with 25 mph floor across all representative speeds (including 2 mph & 20 mph)
  for raw_mph, expected_mph in [
    (2, 25), (20, 25), (24, 25), (25, 25), (26, 30),
    (40, 40), (41, 45), (44, 45), (45, 45), (46, 50), (53, 55), (54, 55), (89, 90),
  ]:
    h = cruise_mod.VCruiseHelper(CP, CP_SP)
    h.update_v_cruise(make_cs(0), enabled=False, is_metric=False)
    # Press SET- while PCM latches raw_mph
    h.update_v_cruise(make_cs(raw_mph, events=[(BT.decelCruise, True)]), enabled=True, is_metric=False)
    # Release SET-
    h.update_v_cruise(make_cs(raw_mph, events=[(BT.decelCruise, False)]), enabled=True, is_metric=False)
    # Next frame: ICBM engagement active -> must snap UP to multiple of 5 (min 25 mph)
    h.update_v_cruise(make_cs(raw_mph), enabled=True, is_metric=False)
    assert to_mph(h) == expected_mph, f"SET at {raw_mph} mph: expected {expected_mph}, got {to_mph(h)}"

  # 2. Exact +5 short-press up to 90, -1 short-press fine control, and +5 snap-back from non-5
  h = cruise_mod.VCruiseHelper(CP, CP_SP)
  h.update_v_cruise(make_cs(0), enabled=False, is_metric=False)
  h.update_v_cruise(make_cs(41, events=[(BT.decelCruise, True)]), enabled=True, is_metric=False)
  h.update_v_cruise(make_cs(41, events=[(BT.decelCruise, False)]), enabled=True, is_metric=False)
  h.update_v_cruise(make_cs(41), enabled=True, is_metric=False)
  assert to_mph(h) == 45

  def tap(btn):
    h.update_v_cruise(make_cs(to_mph(h), events=[(btn, True)]), enabled=True, is_metric=False)
    h.update_v_cruise(make_cs(to_mph(h), events=[(btn, False)]), enabled=True, is_metric=False)

  def hold(btn):
    h.update_v_cruise(make_cs(to_mph(h), events=[(btn, True)]), enabled=True, is_metric=False)
    for _ in range(50):
      h.update_v_cruise(make_cs(to_mph(h)), enabled=True, is_metric=False)
    h.update_v_cruise(make_cs(to_mph(h), events=[(btn, False)]), enabled=True, is_metric=False)

  for exp in range(50, 95, 5):
    tap(BT.accelCruise)
    assert to_mph(h) == exp, f"+5 tap expected {exp}, got {to_mph(h)}"

  # jvePilot inverted mapping: long-press (0.5 s) steps exact +/-1 mph (90 -> 89 -> 88), quick tap + snaps back to 90
  hold(BT.decelCruise)
  assert to_mph(h) == 89, f"Long-press -1 expected 89, got {to_mph(h)}"
  hold(BT.decelCruise)
  assert to_mph(h) == 88, f"Long-press -1 expected 88, got {to_mph(h)}"
  tap(BT.accelCruise)
  assert to_mph(h) == 90, f"Short-press +5 snap from 88 expected 90, got {to_mph(h)}"

  # Short-press - drops by -5 mph from 90 -> 85, and from 83 snaps down to 80
  tap(BT.decelCruise)
  assert to_mph(h) == 85, f"Short-press -5 from 90 expected 85, got {to_mph(h)}"
  hold(BT.decelCruise)  # 84
  hold(BT.decelCruise)  # 83
  assert to_mph(h) == 83
  tap(BT.decelCruise)
  assert to_mph(h) == 80, f"Short-press -5 from 83 expected 80, got {to_mph(h)}"

  # Walk down to 20 mph floor via short-press -, verify 20 mph floor on both short & long -
  for exp in range(75, 15, -5):
    tap(BT.decelCruise)
    assert to_mph(h) == exp, f"Short-press -5 expected {exp}, got {to_mph(h)}"
  tap(BT.decelCruise)
  assert to_mph(h) == 20, f"Short-press - floor expected 20, got {to_mph(h)}"
  hold(BT.decelCruise)
  assert to_mph(h) == 20, f"Long-press - floor expected 20, got {to_mph(h)}"

  # 3. Long-press +1 (20 -> 21 -> 22), then quick tap +5 snaps to 25
  hold(BT.accelCruise)
  assert to_mph(h) == 21, f"Long-press +1 expected 21, got {to_mph(h)}"
  hold(BT.accelCruise)
  assert to_mph(h) == 22, f"Long-press +1 expected 22, got {to_mph(h)}"
  tap(BT.accelCruise)
  assert to_mph(h) == 25, f"Short-press +5 snap from 22 expected 25, got {to_mph(h)}"

  # 4. Gas-pressed SET- at 52 mph rounds UP to 55 mph; at 18 mph rounds UP to 25 mph
  h.update_v_cruise(make_cs(25, v_ego_mph=52, events=[(BT.decelCruise, True)], gas=True), enabled=True, is_metric=False)
  h.update_v_cruise(make_cs(25, v_ego_mph=52, events=[(BT.decelCruise, False)], gas=True), enabled=True, is_metric=False)
  assert to_mph(h) == 55, f"Gas-pressed SET- at 52 mph expected 55, got {to_mph(h)}"

  # 5. RES preserves exact trimmed speed (e.g. 42 mph) while SET snaps up (42 -> 45 mph)
  h_res = cruise_mod.VCruiseHelper(CP, CP_SP)
  h_res.update_v_cruise(make_cs(0), enabled=False, is_metric=False)
  # Brake disengage, then press RES at stored 42 mph -> must stay exact 42 mph
  h_res.update_v_cruise(make_cs(42, events=[(BT.resumeCruise, True)]), enabled=True, is_metric=False)
  h_res.update_v_cruise(make_cs(42, events=[(BT.resumeCruise, False)]), enabled=True, is_metric=False)
  h_res.update_v_cruise(make_cs(42), enabled=True, is_metric=False)
  assert to_mph(h_res) == 42, f"RES at 42 mph should stay 42, got {to_mph(h_res)}"
  # Disengage again, now press SET- at 42 mph -> must snap UP to 45 mph
  h_res.update_v_cruise(make_cs(0), enabled=False, is_metric=False)
  h_res.update_v_cruise(make_cs(42, events=[(BT.decelCruise, True)]), enabled=True, is_metric=False)
  h_res.update_v_cruise(make_cs(42, events=[(BT.decelCruise, False)]), enabled=True, is_metric=False)
  h_res.update_v_cruise(make_cs(42), enabled=True, is_metric=False)
  assert to_mph(h_res) == 45, f"SET at 42 mph after RES should snap to 45, got {to_mph(h_res)}"

  # 6. Disabled CustomAccIncrementsEnabled preserves stock PCM speed (no snap)
  h_off = cruise_mod.VCruiseHelper(CP, CP_SP)
  h_off.custom_acc_enabled = False
  h_off.update_v_cruise(make_cs(0), enabled=False, is_metric=False)
  h_off.update_v_cruise(make_cs(41, events=[(BT.decelCruise, True)]), enabled=True, is_metric=False)
  h_off.update_v_cruise(make_cs(41, events=[(BT.decelCruise, False)]), enabled=True, is_metric=False)
  h_off.update_v_cruise(make_cs(41), enabled=True, is_metric=False)
  assert to_mph(h_off) == 41, f"Disabled custom increments should stay 41, got {to_mph(h_off)}"

  # 7. Stale DAS_4 lower speed race (35 mph / 0 mph) on fresh SET+ at 52 mph -> snaps straight to 55 mph
  for stale_mph in (35, 0):
    h_stale = cruise_mod.VCruiseHelper(CP, CP_SP)
    h_stale.update_v_cruise(make_cs(stale_mph, v_ego_mph=52), enabled=False, is_metric=False)
    h_stale.update_v_cruise(make_cs(stale_mph, v_ego_mph=52, events=[(BT.accelCruise, True)]), enabled=True, is_metric=False)
    h_stale.update_v_cruise(make_cs(stale_mph, v_ego_mph=52, events=[(BT.accelCruise, False)]), enabled=True, is_metric=False)
    h_stale.update_v_cruise(make_cs(stale_mph, v_ego_mph=52), enabled=True, is_metric=False)
    assert to_mph(h_stale) == 55, f"Stale DAS_4 {stale_mph} mph on SET+ at 52 mph: expected 55, got {to_mph(h_stale)}"

  # 8. Stale DAS_4 higher speed race (65 mph) on fresh SET+ at 33 mph -> snaps to 35 mph (not 65 mph)
  h_stale_hi = cruise_mod.VCruiseHelper(CP, CP_SP)
  h_stale_hi.update_v_cruise(make_cs(65, v_ego_mph=33), enabled=False, is_metric=False)
  h_stale_hi.update_v_cruise(make_cs(65, v_ego_mph=33, events=[(BT.accelCruise, True)]), enabled=True, is_metric=False)
  h_stale_hi.update_v_cruise(make_cs(65, v_ego_mph=33, events=[(BT.accelCruise, False)]), enabled=True, is_metric=False)
  h_stale_hi.update_v_cruise(make_cs(65, v_ego_mph=33), enabled=True, is_metric=False)
  assert to_mph(h_stale_hi) == 35, f"Stale DAS_4 65 mph on SET+ at 33 mph: expected 35, got {to_mph(h_stale_hi)}"

  # 9. Gas-override SET+ (accelCruise) while engaged at 30 mph, accelerating to 52 mph -> jumps to 55 mph in 1 tap
  for release_gas in (True, False):
    h_gas = cruise_mod.VCruiseHelper(CP, CP_SP)
    h_gas.update_v_cruise(make_cs(0), enabled=False, is_metric=False)
    h_gas.update_v_cruise(make_cs(30, v_ego_mph=30, events=[(BT.decelCruise, True)]), enabled=True, is_metric=False)
    h_gas.update_v_cruise(make_cs(30, v_ego_mph=30, events=[(BT.decelCruise, False)]), enabled=True, is_metric=False)
    h_gas.update_v_cruise(make_cs(30, v_ego_mph=30), enabled=True, is_metric=False)
    assert to_mph(h_gas) == 30
    h_gas.update_v_cruise(make_cs(30, v_ego_mph=52, events=[(BT.accelCruise, True)], gas=True), enabled=True, is_metric=False)
    h_gas.update_v_cruise(make_cs(30, v_ego_mph=52, events=[(BT.accelCruise, False)], gas=release_gas), enabled=True, is_metric=False)
    assert to_mph(h_gas) == 55, f"Gas-override SET+ (release_gas={release_gas}) expected 55, got {to_mph(h_gas)}"

  # 10. No false jump on SET- when below set speed with recent gas (55 -> 50 mph at vEgo 52 mph)
  h_dn = cruise_mod.VCruiseHelper(CP, CP_SP)
  h_dn.update_v_cruise(make_cs(0), enabled=False, is_metric=False)
  h_dn.update_v_cruise(make_cs(55, v_ego_mph=55, events=[(BT.decelCruise, True)]), enabled=True, is_metric=False)
  h_dn.update_v_cruise(make_cs(55, v_ego_mph=55, events=[(BT.decelCruise, False)]), enabled=True, is_metric=False)
  h_dn.update_v_cruise(make_cs(55, v_ego_mph=55), enabled=True, is_metric=False)
  h_dn.update_v_cruise(make_cs(55, v_ego_mph=52, gas=True), enabled=True, is_metric=False)
  h_dn.update_v_cruise(make_cs(55, v_ego_mph=52, events=[(BT.decelCruise, True)], gas=False), enabled=True, is_metric=False)
  h_dn.update_v_cruise(make_cs(55, v_ego_mph=52, events=[(BT.decelCruise, False)], gas=False), enabled=True, is_metric=False)
  assert to_mph(h_dn) == 50, f"SET- below set speed with recent gas expected 50, got {to_mph(h_dn)}"

  # 11. Exact seg51 scenario: engaged at 64 mph, lifted off gas > 1.0s ago at 72.7 mph, tap SET+ -> jumps straight to 75 mph
  h_seg51 = cruise_mod.VCruiseHelper(CP, CP_SP)
  h_seg51.update_v_cruise(make_cs(0), enabled=False, is_metric=False)
  h_seg51.update_v_cruise(make_cs(64, v_ego_mph=64, events=[(BT.resumeCruise, True)]), enabled=True, is_metric=False)
  h_seg51.update_v_cruise(make_cs(64, v_ego_mph=64, events=[(BT.resumeCruise, False)]), enabled=True, is_metric=False)
  h_seg51.update_v_cruise(make_cs(64, v_ego_mph=64), enabled=True, is_metric=False)
  h_seg51.update_v_cruise(make_cs(64, v_ego_mph=72.7, gas=True), enabled=True, is_metric=False)
  for _ in range(120):  # 1.2s after releasing gas (past old 0.8s grace)
    h_seg51.update_v_cruise(make_cs(64, v_ego_mph=72.7, gas=False), enabled=True, is_metric=False)
  h_seg51.update_v_cruise(make_cs(64, v_ego_mph=72.7, events=[(BT.accelCruise, True)], gas=False), enabled=True, is_metric=False)
  h_seg51.update_v_cruise(make_cs(64, v_ego_mph=72.7, events=[(BT.accelCruise, False)], gas=False), enabled=True, is_metric=False)
  assert to_mph(h_seg51) == 75, f"seg51 late SET+ at 72.7 mph over 64 mph expected 75, got {to_mph(h_seg51)}"

  # 11b. When vEgo (48 mph) is within the next 5-mph step of vCruise (45 mph), SET+ still steps normally to 50 mph
  h_norm = cruise_mod.VCruiseHelper(CP, CP_SP)
  h_norm.update_v_cruise(make_cs(0), enabled=False, is_metric=False)
  h_norm.update_v_cruise(make_cs(45, v_ego_mph=45, events=[(BT.decelCruise, True)]), enabled=True, is_metric=False)
  h_norm.update_v_cruise(make_cs(45, v_ego_mph=45, events=[(BT.decelCruise, False)]), enabled=True, is_metric=False)
  h_norm.update_v_cruise(make_cs(45, v_ego_mph=45), enabled=True, is_metric=False)
  h_norm.update_v_cruise(make_cs(45, v_ego_mph=48, events=[(BT.accelCruise, True)], gas=False), enabled=True, is_metric=False)
  h_norm.update_v_cruise(make_cs(45, v_ego_mph=48, events=[(BT.accelCruise, False)], gas=False), enabled=True, is_metric=False)
  assert to_mph(h_norm) == 50, f"SET+ at 48 mph over 45 mph expected 50, got {to_mph(h_norm)}"

  # 12. SET- right after lifting off gas while vEgo > vCruise (53 > 50 mph) -> drops to 45 mph, never jumps to 55
  h_lift = cruise_mod.VCruiseHelper(CP, CP_SP)
  h_lift.update_v_cruise(make_cs(0), enabled=False, is_metric=False)
  h_lift.update_v_cruise(make_cs(50, v_ego_mph=50, events=[(BT.decelCruise, True)]), enabled=True, is_metric=False)
  h_lift.update_v_cruise(make_cs(50, v_ego_mph=50, events=[(BT.decelCruise, False)]), enabled=True, is_metric=False)
  h_lift.update_v_cruise(make_cs(50, v_ego_mph=50), enabled=True, is_metric=False)
  assert to_mph(h_lift) == 50
  h_lift.update_v_cruise(make_cs(50, v_ego_mph=53, gas=True), enabled=True, is_metric=False)
  for _ in range(30):  # 0.3s after releasing gas (inside 0.8s grace)
    h_lift.update_v_cruise(make_cs(50, v_ego_mph=53, gas=False), enabled=True, is_metric=False)
  h_lift.update_v_cruise(make_cs(50, v_ego_mph=53, events=[(BT.decelCruise, True)], gas=False), enabled=True, is_metric=False)
  h_lift.update_v_cruise(make_cs(50, v_ego_mph=53, events=[(BT.decelCruise, False)], gas=False), enabled=True, is_metric=False)
  assert to_mph(h_lift) == 45, f"SET- right after lifting off gas expected 45, got {to_mph(h_lift)}"

  # 13. Stale DAS_4 guard works even when custom_acc_enabled=False (35 mph stale at 52 mph vEgo -> 52 mph)
  h_off_stale = cruise_mod.VCruiseHelper(CP, CP_SP)
  h_off_stale.custom_acc_enabled = False
  h_off_stale.update_v_cruise(make_cs(35, v_ego_mph=52), enabled=False, is_metric=False)
  h_off_stale.update_v_cruise(make_cs(35, v_ego_mph=52, events=[(BT.accelCruise, True)]), enabled=True, is_metric=False)
  h_off_stale.update_v_cruise(make_cs(35, v_ego_mph=52, events=[(BT.accelCruise, False)]), enabled=True, is_metric=False)
  h_off_stale.update_v_cruise(make_cs(35, v_ego_mph=52), enabled=True, is_metric=False)
  assert to_mph(h_off_stale) == 52, f"custom_acc_enabled=False stale DAS_4 35 at 52 mph expected 52, got {to_mph(h_off_stale)}"

  # 14. EV-Ramp/SCC-V-corrupted PCM speed on brake + RES (seg38 65->25, seg51 75->64) restores true openpilot set speed
  for orig_mph, dipped_pcm_mph, res_ego_mph in [(65, 25, 10), (75, 64, 56)]:
    h_mem = cruise_mod.VCruiseHelper(CP, CP_SP)
    h_mem.update_v_cruise(make_cs(0), enabled=False, is_metric=False)
    h_mem.update_v_cruise(make_cs(orig_mph, v_ego_mph=orig_mph, events=[(BT.decelCruise, True)]), enabled=True, is_metric=False)
    h_mem.update_v_cruise(make_cs(orig_mph, v_ego_mph=orig_mph, events=[(BT.decelCruise, False)]), enabled=True, is_metric=False)
    h_mem.update_v_cruise(make_cs(orig_mph, v_ego_mph=orig_mph), enabled=True, is_metric=False)
    assert to_mph(h_mem) == orig_mph
    # Driver brakes while EV Ramp / SCC-V had dash dipped to dipped_pcm_mph
    h_mem.update_v_cruise(make_cs(dipped_pcm_mph, v_ego_mph=res_ego_mph), enabled=False, is_metric=False)
    # Press RES -> must restore orig_mph (NOT stuck at dipped_pcm_mph)
    h_mem.update_v_cruise(make_cs(dipped_pcm_mph, v_ego_mph=res_ego_mph, events=[(BT.resumeCruise, True)]), enabled=True, is_metric=False)
    h_mem.update_v_cruise(make_cs(dipped_pcm_mph, v_ego_mph=res_ego_mph, events=[(BT.resumeCruise, False)]), enabled=True, is_metric=False)
    h_mem.update_v_cruise(make_cs(dipped_pcm_mph, v_ego_mph=res_ego_mph), enabled=True, is_metric=False)
    assert to_mph(h_mem) == orig_mph, f"RES after {orig_mph}->{dipped_pcm_mph} dip expected {orig_mph}, got {to_mph(h_mem)}"

  # 15. SET after brake still uses live vEgo (NOT old RES memory), and updates RES memory
  h_mem.update_v_cruise(make_cs(64, v_ego_mph=33), enabled=False, is_metric=False)
  h_mem.update_v_cruise(make_cs(64, v_ego_mph=33, events=[(BT.accelCruise, True)]), enabled=True, is_metric=False)
  h_mem.update_v_cruise(make_cs(64, v_ego_mph=33, events=[(BT.accelCruise, False)]), enabled=True, is_metric=False)
  h_mem.update_v_cruise(make_cs(64, v_ego_mph=33), enabled=True, is_metric=False)
  assert to_mph(h_mem) == 35, f"SET+ after brake with 75 mph memory expected 35, got {to_mph(h_mem)}"

  # 16. Cruise Main OFF (available=False) clears RES memory -> fresh RES uses PCM 42 mph
  h_mem.update_v_cruise(make_cs(0, available=False), enabled=False, is_metric=False)
  h_mem.update_v_cruise(make_cs(42, v_ego_mph=42), enabled=False, is_metric=False)
  h_mem.update_v_cruise(make_cs(42, v_ego_mph=42, events=[(BT.resumeCruise, True)]), enabled=True, is_metric=False)
  h_mem.update_v_cruise(make_cs(42, v_ego_mph=42, events=[(BT.resumeCruise, False)]), enabled=True, is_metric=False)
  h_mem.update_v_cruise(make_cs(42, v_ego_mph=42), enabled=True, is_metric=False)
  assert to_mph(h_mem) == 42, f"RES after Cruise Main OFF expected PCM 42, got {to_mph(h_mem)}"


def test_pacifica_acc_assist(env):
  mod = _load_module(
    "openpilot.sunnypilot.selfdrive.controls.lib.pacifica_acc_assist",
    REPO_ROOT / "openpilot/sunnypilot/selfdrive/controls/lib/pacifica_acc_assist.py",
  )

  def mk_model(v3s, v4s, v5s, vend, xend, v7s=None):
    vx = [v3s] * 33
    vx[18] = v3s
    vx[20] = v4s
    vx[24] = v5s
    vx[28] = v5s if v7s is None else v7s
    vx[32] = vend
    px = [xend] * 33
    px[32] = xend
    return vx, px

  def base_kw(**over):
    vx, px = mk_model(20.0, 20.0, 20.0, 20.0, 150.0)
    kw = dict(
      enabled=True, is_metric=False, v_ego=40.0 * MPH_TO_MS,
      v_target_mph=45, v_cluster_mph=45, gas_pressed=False, brake_pressed=False,
      standstill=False, left_blinker=False, right_blinker=False, steer_angle_deg=0.0,
      lead_present=False, lead_drel=999.0, model_v_x=vx, model_x=px,
    )
    kw.update(over)
    return kw

  # 1. Simple Always-On EV Ramp (+6 mph ahead of vEgo, even behind traffic so lead pull-away stays EV)
  import tempfile
  with tempfile.TemporaryDirectory() as td:
    mp = Path(td) / "ev_ramp_mode"
    a = mod.PacificaAccAssist(dt=0.01, mode_path=mp)
    assert a.ev_ramp_mode == mod.EV_RAMP_MODE_ON
    # Unset PCM / settling plannerd frames (vTarget=90 for first 0.1 s after SET) must NEVER flash Target: 90 mph!
    for _ in range(15):
      r_unset = a.update_step(**base_kw(v_ego=18.0 * MPH_TO_MS, v_target_mph=90, v_cluster_mph=20))
      assert r_unset.cluster_speed_cap_mph is None and r_unset.popup_target_mph is None
    # Advance past 0.25 s settle window
    for _ in range(15):
      a.update_step(**base_kw(v_ego=18.0 * MPH_TO_MS, v_target_mph=25, v_cluster_mph=20))
    # SET 2->25 and 41->45 are NOT held back
    r_25 = a.update_step(**base_kw(v_ego=2.0 * MPH_TO_MS, v_target_mph=25, v_cluster_mph=20))
    assert r_25.cluster_speed_cap_mph is None and not r_25.cancel_acc
    r_45 = a.update_step(**base_kw(v_ego=41.0 * MPH_TO_MS, v_target_mph=45, v_cluster_mph=41))
    assert r_45.cluster_speed_cap_mph is None
    # Behind a 15 mph lead with target 55 mph -> brisk low-speed lead (+12 mph -> 27 mph)
    r_lead = a.update_step(**base_kw(v_ego=15.0 * MPH_TO_MS, v_target_mph=55, v_cluster_mph=55, lead_present=True, lead_drel=18.0))
    assert r_lead.cluster_speed_cap_mph == 27 and r_lead.popup_target_mph == 55 and r_lead.reason == "ev_ramp", f"Got {r_lead}"
    # Manual + taps at 25 mph -> 55 mph: brisk low-speed pull (+12 mph -> 37 mph), tapering to +6 at 45+ mph
    a_tap = mod.PacificaAccAssist(dt=0.01, mode_path=mp)
    for _ in range(26):
      a_tap.update_step(**base_kw(v_ego=25.0 * MPH_TO_MS, v_target_mph=25, v_cluster_mph=25))
    r_tap = a_tap.update_step(**base_kw(v_ego=25.0 * MPH_TO_MS, v_target_mph=55, v_cluster_mph=31, user_speed_button=True))
    assert r_tap.cluster_speed_cap_mph == 37 and r_tap.popup_target_mph == 55 and r_tap.reason == "ev_ramp", f"Got {r_tap}"
    # At 38 mph pulling hard (+1.55 m/s^2 -> ~68 kW, near V6 line!) -> power guard tightens lead fast down to ~+3 mph (41-42 mph)!
    for _ in range(120):
      r_kw = a_tap.update_step(**base_kw(v_ego=38.0 * MPH_TO_MS, a_ego=1.55, v_target_mph=55, v_cluster_mph=48))
    assert r_kw.ev_power_kw >= 60.0 and r_kw.cluster_speed_cap_mph in (41, 42), f"Expected tight 41-42 mph cap at >=60 kW, got {r_kw}"
    # Uphill climb power check (5% bridge at 40 mph -> climb_mps ~ 0.90 m/s adds ~20.7 kW!)
    kw_flat = mod.PacificaAccAssist.estimate_ev_power_kw(40.0 * MPH_TO_MS, 0.8, climb_mps=0.0)
    kw_hill = mod.PacificaAccAssist.estimate_ev_power_kw(40.0 * MPH_TO_MS, 0.8, climb_mps=0.9)
    assert kw_hill - kw_flat > 19.0, f"Expected ~20.7 kW climb power, got flat={kw_flat} hill={kw_hill}"
    # Live CAN 0x2BD HV battery kW check: at 32 mph pulling 66 kW HV (>= 64 kW hard) -> tightens to 35-36 mph!
    a_can = mod.PacificaAccAssist(dt=0.01, mode_path=mp)
    for _ in range(30):
      a_can.update_step(**base_kw(v_ego=32.0 * MPH_TO_MS, v_target_mph=55, v_cluster_mph=44, hv_power_kw=40.0))
    for _ in range(120):
      r_can = a_can.update_step(**base_kw(v_ego=32.0 * MPH_TO_MS, v_target_mph=55, v_cluster_mph=44, hv_power_kw=66.0))
    assert r_can.ev_power_kw >= 64.0 and r_can.cluster_speed_cap_mph in (35, 36), f"Expected tight 35-36 mph cap at 66 kW HV, got {r_can}"
    # At standstill with 5 kW cabin heater -> display ev_power_kw is 0.0 (clean 'EV Ramp' label, no idle heater clutter)
    r_stop = a_can.update_step(**base_kw(v_ego=0.0, standstill=True, v_target_mph=55, v_cluster_mph=25, hv_power_kw=5.0))
    assert r_stop.ev_power_kw == 0.0 and r_stop.cluster_speed_cap_mph == 25, f"Got {r_stop}"
    # Smooth release check (no sawtooth snap!): 0.3s after kW eases to ~40 kW, cap must NOT jump immediately to 47 mph
    cap_before_ease = r_kw.cluster_speed_cap_mph
    for _ in range(30):
      r_ease = a_tap.update_step(**base_kw(v_ego=38.0 * MPH_TO_MS, a_ego=0.85, v_target_mph=55, v_cluster_mph=cap_before_ease))
    assert r_ease.cluster_speed_cap_mph is not None and r_ease.cluster_speed_cap_mph <= cap_before_ease + 2, f"Cap jumped too fast on ease: {r_ease}"
    # Once cruising gently at 51 mph -> clears cap cleanly
    for _ in range(250):
      r_top = a_tap.update_step(**base_kw(v_ego=51.0 * MPH_TO_MS, a_ego=0.2, v_target_mph=55, v_cluster_mph=51))
    assert r_top.cluster_speed_cap_mph is None and r_top.popup_target_mph is None

    # Toggle to "off" mode -> EV ramp disabled completely
    mod.write_ev_ramp_mode(mod.EV_RAMP_MODE_OFF, path=mp)
    assert mod.read_ev_ramp_mode(mp) == mod.EV_RAMP_MODE_OFF
    a_off = mod.PacificaAccAssist(dt=0.01, mode_path=mp)
    for _ in range(30):
      assert a_off.update_step(**base_kw(v_ego=20.0 * MPH_TO_MS, v_target_mph=55, v_cluster_mph=55)).cluster_speed_cap_mph is None

    # Smooth Ramp stays active in BOTH EV mode (50% SOC, rpm=0) and Hybrid/V6 mode (0% SOC or V6 running >= 400 RPM)
    mod.write_ev_ramp_mode(mod.EV_RAMP_MODE_ON, path=mp)
    a_soc = mod.PacificaAccAssist(dt=0.01, mode_path=mp)
    for _ in range(30):
      r_zero = a_soc.update_step(**base_kw(v_ego=30.0 * MPH_TO_MS, v_target_mph=65, v_cluster_mph=65, ev_soc_pct=0, engine_rpm=0))
    assert r_zero.cluster_speed_cap_mph is not None and r_zero.reason == "ev_ramp", f"Expected smooth ramp at 0% SOC, got {r_zero}"
    r_ev = a_soc.update_step(**base_kw(v_ego=30.0 * MPH_TO_MS, v_target_mph=65, v_cluster_mph=65, ev_soc_pct=50, engine_rpm=0))
    assert r_ev.cluster_speed_cap_mph is not None and r_ev.reason == "ev_ramp", f"Expected EV Ramp at 50% SOC, got {r_ev}"
    r_v6 = a_soc.update_step(**base_kw(v_ego=30.0 * MPH_TO_MS, v_target_mph=65, v_cluster_mph=65, ev_soc_pct=50, engine_rpm=1800, hv_power_kw=-5.0, a_ego=1.5))
    assert r_v6.cluster_speed_cap_mph is not None and r_v6.reason == "ev_ramp", f"Expected smooth ramp with V6 running, got {r_v6}"

    # Verify noisy EV Ramp permanent banner is removed from selfdrived.py
    sd_txt = (REPO_ROOT / "openpilot/selfdrive/selfdrived/selfdrived.py").read_text()
    assert "pacificaEvRamp/permanent" not in sd_txt, "Noisy EV Ramp permanent banner should be removed"

  # 2. Lead-Vanished Anti-Surge: follow slow 30 mph lead (target 50) -> lead vanishes with slow road ahead
  a2 = mod.PacificaAccAssist(dt=0.01)
  vx_hold, px_hold = mk_model(30.0 * MPH_TO_MS, 30.0 * MPH_TO_MS, 28.0 * MPH_TO_MS, 25.0 * MPH_TO_MS, 100.0)
  for _ in range(110):  # 1.1 s following lead at 20 m
    a2.update_step(**base_kw(
      v_ego=30.0 * MPH_TO_MS, v_target_mph=50, v_cluster_mph=38,
      lead_present=True, lead_drel=20.0, model_v_x=vx_hold, model_x=px_hold,
    ))
  r_surge = a2.update_step(**base_kw(
    v_ego=30.0 * MPH_TO_MS, v_target_mph=50, v_cluster_mph=38,
    lead_present=False, lead_drel=999.0, model_v_x=vx_hold, model_x=px_hold,
  ))
  assert r_surge.cluster_speed_cap_mph == 30 and r_surge.reason == "anti_surge", f"Got {r_surge}"
  # Open road releases anti-surge
  vx_open, px_open = mk_model(45.0 * MPH_TO_MS, 48.0 * MPH_TO_MS, 50.0 * MPH_TO_MS, 50.0 * MPH_TO_MS, 180.0)
  r_open = a2.update_step(**base_kw(
    v_ego=30.0 * MPH_TO_MS, v_target_mph=50, v_cluster_mph=30,
    lead_present=False, lead_drel=999.0, model_v_x=vx_open, model_x=px_open,
  ))
  assert r_open.reason != "anti_surge"

  # Lead vanishes right into a red light -> immediate cancel + soft chime
  a2b = mod.PacificaAccAssist(dt=0.01)
  vx_stop, px_stop = mk_model(10.0, 6.0, 2.0, 0.0, 50.0)
  for _ in range(110):
    a2b.update_step(**base_kw(
      v_ego=30.0 * MPH_TO_MS, v_target_mph=50, v_cluster_mph=38,
      lead_present=True, lead_drel=20.0, lead_vlead=30.0 * MPH_TO_MS, model_v_x=vx_stop, model_x=px_stop,
    ))
  # 1-frame radar flicker must NOT immediately cancel ACC (holds speed via anti-surge cap instead)
  r_flicker = a2b.update_step(**base_kw(
    v_ego=30.0 * MPH_TO_MS, v_target_mph=50, v_cluster_mph=38,
    lead_present=False, lead_drel=999.0, model_v_x=vx_stop, model_x=px_stop,
  ))
  assert not r_flicker.cancel_acc and r_flicker.cluster_speed_cap_mph == 30, (
    f"1-frame radar dropout should hold anti-surge without immediate cancel: {r_flicker}"
  )
  # Sustained vanished lead + stop predicted (>= 0.18 s) fires lead_vanished_stop cancel cleanly
  r_lstop = r_flicker
  for _ in range(20):
    r_lstop = a2b.update_step(**base_kw(
      v_ego=30.0 * MPH_TO_MS, v_target_mph=50, v_cluster_mph=38,
      lead_present=False, lead_drel=999.0, model_v_x=vx_stop, model_x=px_stop,
    ))
    if r_lstop.cancel_acc:
      break
  assert r_lstop.cancel_acc and r_lstop.soft_chime and r_lstop.reason == "lead_vanished_stop"

  # 3. Red-Light / Stop-Sign Coast-Cancel (surface streets only, never highway > 56 mph)
  a3 = mod.PacificaAccAssist(dt=0.01)
  # Highway 62 mph -> MUST NOT fire even if model sees stop
  for _ in range(100):
    r_hw = a3.update_step(**base_kw(v_ego=62.0 * MPH_TO_MS, v_target_mph=65, v_cluster_mph=65, model_v_x=vx_stop, model_x=px_stop))
    assert not r_hw.cancel_acc, "Red-light coast must NEVER fire on highway > 56 mph"
  # Surface 40 mph with gas pressed -> MUST NOT fire
  for _ in range(100):
    r_gas = a3.update_step(**base_kw(v_ego=40.0 * MPH_TO_MS, gas_pressed=True, model_v_x=vx_stop, model_x=px_stop))
    assert not r_gas.cancel_acc
  # Surface 40 mph, no lead, foot off gas -> fires cleanly at 0.50 s (50 frames)
  fired = False
  for i in range(60):
    r_rl = a3.update_step(**base_kw(v_ego=40.0 * MPH_TO_MS, model_v_x=vx_stop, model_x=px_stop))
    if r_rl.cancel_acc:
      assert i >= 49 and r_rl.soft_chime and r_rl.reason == "red_light_coast"
      fired = True
      break
  assert fired, "Red-light coast did not fire at 0.50 s"

  # 5. Early Traffic-Block / Queue Pre-Slow (reproduces real a3/seg_04: 45 mph -> 97m stopped/slowing queue)
  a5 = mod.PacificaAccAssist(dt=0.01)
  # Highway (> 56 mph) MUST NEVER trigger queue_slow
  for _ in range(50):
    r_hw_q = a5.update_step(**base_kw(
      v_ego=62.0 * MPH_TO_MS, v_target_mph=65, v_cluster_mph=65,
      lead_present=True, lead_drel=97.0, lead_vlead=21.0 * MPH_TO_MS,
      lead_vrel=-41.0 * MPH_TO_MS, lead_yrel=0.1, lead_prob=0.85, a_ego=-0.03,
    ))
    assert r_hw_q.reason != "queue_slow", f"Queue pre-slow must never fire on highway: {r_hw_q}"
  # Surface 45 mph closing rapidly on 21 mph queue at 97 m -> steps down gently to 35 mph (v_ego - 10)
  q_fired = False
  for _ in range(40):
    r_q = a5.update_step(**base_kw(
      v_ego=45.0 * MPH_TO_MS, v_target_mph=45, v_cluster_mph=45,
      lead_present=True, lead_drel=97.0, lead_vlead=21.0 * MPH_TO_MS,
      lead_vrel=-24.0 * MPH_TO_MS, lead_yrel=0.1, lead_prob=0.78, a_ego=-0.03,
    ))
    if r_q.reason == "queue_slow":
      assert r_q.cluster_speed_cap_mph == 35 and r_q.popup_target_mph is None, f"Got {r_q}"
      q_fired = True
      break
  assert q_fired, "Expected queue_slow to trigger on a3/seg_04 scenario"
  # As ego slows to 32 mph, tracks down gently to 26 mph (lead_speed + 5)
  r_qmid = a5.update_step(**base_kw(
    v_ego=32.0 * MPH_TO_MS, v_target_mph=45, v_cluster_mph=35,
    lead_present=True, lead_drel=65.0, lead_vlead=21.0 * MPH_TO_MS,
    lead_vrel=-11.0 * MPH_TO_MS, lead_yrel=0.1, lead_prob=0.85, a_ego=-0.6,
  ))
  assert r_qmid.reason == "queue_slow" and r_qmid.cluster_speed_cap_mph == 26, f"Got {r_qmid}"
  # Stays held (no premature release) when closing speed drops while still behind 21 mph lead at 40 m
  r_qhold = a5.update_step(**base_kw(
    v_ego=22.0 * MPH_TO_MS, v_target_mph=45, v_cluster_mph=26,
    lead_present=True, lead_drel=40.0, lead_vlead=21.0 * MPH_TO_MS,
    lead_vrel=-1.0 * MPH_TO_MS, lead_yrel=0.1, lead_prob=0.85, a_ego=0.0,
  ))
  assert r_qhold.reason == "queue_slow" and r_qhold.cluster_speed_cap_mph == 26, f"Expected hold, got {r_qhold}"
  # Stays held even when slowing below 20 mph (e.g. 15 mph) behind the queue so it never bumps speed back up
  r_qlow = a5.update_step(**base_kw(
    v_ego=15.0 * MPH_TO_MS, v_target_mph=45, v_cluster_mph=26,
    lead_present=True, lead_drel=20.0, lead_vlead=14.0 * MPH_TO_MS,
    lead_vrel=-1.0 * MPH_TO_MS, lead_yrel=0.1, lead_prob=0.85, a_ego=-0.5,
  ))
  assert r_qlow.reason == "queue_slow" and r_qlow.cluster_speed_cap_mph == 20, f"Expected hold <=20 mph, got {r_qlow}"
  # Queue speeds back up to 30 mph -> releases cleanly
  r_qrel = a5.update_step(**base_kw(
    v_ego=35.0 * MPH_TO_MS, v_target_mph=45, v_cluster_mph=26,
    lead_present=True, lead_drel=60.0, lead_vlead=30.0 * MPH_TO_MS,
    lead_vrel=-5.0 * MPH_TO_MS, lead_yrel=0.1, lead_prob=0.85, a_ego=0.0,
  ))
  assert r_qrel.reason != "queue_slow" and r_qrel.cluster_speed_cap_mph is None, f"Expected clean release, got {r_qrel}"

  # Lead pulling away in slow city traffic (lead_vlead ~22 mph < 29 mph, lead_vrel >= 2.0 m/s) -> releases cleanly
  a5b = mod.PacificaAccAssist(dt=0.01)
  for _ in range(40):
    r_q2 = a5b.update_step(**base_kw(
      v_ego=45.0 * MPH_TO_MS, v_target_mph=45, v_cluster_mph=45,
      lead_present=True, lead_drel=90.0, lead_vlead=15.0 * MPH_TO_MS,
      lead_vrel=-30.0 * MPH_TO_MS, lead_yrel=0.1, lead_prob=0.80, a_ego=-0.03,
    ))
    if r_q2.reason == "queue_slow":
      break
  assert a5b._queue_slow_cap_mph is not None
  r_qpull = a5b.update_step(**base_kw(
    v_ego=17.0 * MPH_TO_MS, v_target_mph=45, v_cluster_mph=20,
    lead_present=True, lead_drel=35.0, lead_vlead=10.0,
    lead_vrel=2.5, lead_yrel=0.1, lead_prob=0.85, a_ego=0.1,
  ))
  assert r_qpull.reason != "queue_slow", f"Expected opening-gap release, got {r_qpull}"

  # Verify controlsd.py keeps clean upstream standstill shouldStop behavior (never pushes forward on red)
  ctrl_src = Path("openpilot/selfdrive/controls/controlsd.py").read_text(encoding="utf-8")
  assert "lead_departed" not in ctrl_src
  assert "CC.cruiseControl.resume = CC.enabled and CS.cruiseState.standstill and not self.sm['longitudinalPlan'].shouldStop" in ctrl_src

  # 4. Turn-Lane / Off-Ramp Blinker Auto-Coast (never fires on straight highway lane change or curved highway ramp)
  a4 = mod.PacificaAccAssist(dt=0.01)
  vx_hwy, px_hwy = mk_model(65.0 * MPH_TO_MS, 65.0 * MPH_TO_MS, 65.0 * MPH_TO_MS, 65.0 * MPH_TO_MS, 180.0)
  for _ in range(100):
    r_lc = a4.update_step(**base_kw(
      v_ego=65.0 * MPH_TO_MS, right_blinker=True, steer_angle_deg=-6.0, model_v_x=vx_hwy, model_x=px_hwy,
    ))
    assert not r_lc.cancel_acc, "Must NOT cancel on straight highway lane change"
  # Curved 55 mph highway interchange ramp with blinker (-24 deg) -> MUST NOT fire!
  for _ in range(100):
    r_ramp = a4.update_step(**base_kw(
      v_ego=55.0 * MPH_TO_MS, right_blinker=True, steer_angle_deg=-24.0, model_v_x=vx_hwy, model_x=px_hwy,
    ))
    assert not r_ramp.cancel_acc, "Must NOT cancel on curved 55 mph highway ramp lane change"
  # Turning into right blinker (-30 deg) on surface street (35 mph) -> silent cancel at 0.25 s
  fired_turn = False
  for i in range(35):
    r_tn = a4.update_step(**base_kw(
      v_ego=35.0 * MPH_TO_MS, right_blinker=True, steer_angle_deg=-30.0, model_v_x=vx_hwy, model_x=px_hwy,
    ))
    if r_tn.cancel_acc:
      assert i >= 24 and not r_tn.soft_chime and r_tn.reason == "blinker_turn_coast"
      fired_turn = True
      break
  assert fired_turn, "Blinker turn auto-coast did not fire"

  # Surface-street blinker + Scarab decelerating for turn -> silent cancel at 0.50 s
  a4b = mod.PacificaAccAssist(dt=0.01)
  vx_tdec, px_tdec = mk_model(16.0, 12.0, 9.0, 8.0, 80.0)
  fired_tdec = False
  for i in range(60):
    r_td = a4b.update_step(**base_kw(
      v_ego=42.0 * MPH_TO_MS, left_blinker=True, steer_angle_deg=2.0, model_v_x=vx_tdec, model_x=px_tdec,
    ))
    if r_td.cancel_acc:
      assert i >= 49 and not r_td.soft_chime and r_td.reason == "blinker_turn_coast"
      fired_tdec = True
      break
  assert fired_tdec, "Blinker decel auto-coast did not fire"

  # Semantic integration guards
  sd_src = (REPO_ROOT / "openpilot/selfdrive/selfdrived/selfdrived.py").read_text()
  icbm_src = (REPO_ROOT / "openpilot/sunnypilot/selfdrive/car/intelligent_cruise_button_management/controller.py").read_text()
  drv_src = (REPO_ROOT / "openpilot/selfdrive/ui/mici/layouts/settings/driving.py").read_text()
  sw_src = (REPO_ROOT / "openpilot/selfdrive/ui/mici/layouts/settings/software.py").read_text()
  assert "self.pacifica_acc_assist = PacificaAccAssist(" in sd_src
  assert "speed_cap_mph=speed_cap_mph" in sd_src
  assert "pacificaEvRamp/permanent" not in sd_src
  assert "Priority as AlertPriority" in sd_src
  assert "0 < CS.vCruise < 250" in sd_src
  assert "speed_cap_mph: int | None = None" in icbm_src
  assert 'BigMultiToggle' in drv_src and '"ev ramp mode"' in drv_src and '"hybrid hud"' in drv_src
  assert "set_override_interactive_timeout(300)" in sw_src and "self._auto_download_pending" in sw_src
  assert "HYBRID_HUD_SHM_PATH" in sd_src and "0x28D" in sd_src
  hud_src = (REPO_ROOT / "openpilot/selfdrive/ui/sunnypilot/mici/onroad/hud_renderer.py").read_text(encoding="utf-8")
  assert hud_src.isascii(), "mici hud_renderer.py must stay pure ASCII (mici font lacks Unicode glyphs like middle dot)"
  assert "_draw_hybrid_hud_pill" in hud_src and '"PAD"' in hud_src and "V6 " not in hud_src and "REGEN" not in hud_src
  with tempfile.TemporaryDirectory() as td_hud:
    hp = Path(td_hud) / "hud_mode"
    assert mod.read_hybrid_hud_mode(hp) == mod.HYBRID_HUD_MODE_ON
    mod.write_hybrid_hud_mode(mod.HYBRID_HUD_MODE_OFF, path=hp)
    assert mod.read_hybrid_hud_mode(hp) == mod.HYBRID_HUD_MODE_OFF


def test_pacifica_companion_and_personal_signs():
  import json
  import tempfile
  import threading
  import urllib.request
  from http.server import ThreadingHTTPServer

  vdot = _load_module(
    "vdot_overrides_tier0_test",
    REPO_ROOT / "openpilot/sunnypilot/selfdrive/controls/lib/speed_limit/vdot_overrides.py",
  )
  # Ensure pacifica_acc_assist is importable by absolute package path for pacifica_companion
  assist_mod = _load_module(
    "openpilot.sunnypilot.selfdrive.controls.lib.pacifica_acc_assist",
    REPO_ROOT / "openpilot/sunnypilot/selfdrive/controls/lib/pacifica_acc_assist.py",
  )
  sys.modules["openpilot.sunnypilot.selfdrive.controls.lib.pacifica_acc_assist"] = assist_mod
  auto_dist_mod = _load_module(
    "openpilot.sunnypilot.selfdrive.controls.lib.pacifica_auto_distance",
    REPO_ROOT / "openpilot/sunnypilot/selfdrive/controls/lib/pacifica_auto_distance.py",
  )
  sys.modules["openpilot.sunnypilot.selfdrive.controls.lib.pacifica_auto_distance"] = auto_dist_mod
  comp = _load_module(
    "pacifica_companion_test",
    REPO_ROOT / "openpilot/sunnypilot/selfdrive/controls/lib/pacifica_companion.py",
  )

  with tempfile.TemporaryDirectory() as td:
    td_p = Path(td)
    smap = td_p / "sign_map.json"
    ev_p = td_p / "ev_mode"
    hud_p = td_p / "hud_mode"

    # 1. Tier-0 personal sign override tests (corridor & road-name locked)
    smap.write_text(json.dumps([
      {"id": "s1", "speed_mph": 45, "lat": 36.8500, "lon": -76.1900, "heading_deg": 90.0, "road_name": "Virginia Beach Blvd"},
    ]), encoding="utf-8")
    # Downstream along heading 90 deg (same corridor) -> overrides wrong OSM 35 mph
    out_ok = vdot.apply_vdot_speed_limit_override(
      36.8500, -76.1894, "Virginia Beach Blvd", 35.0 * MPH_TO_MS,
      heading_deg=95.0, personal_map_path=smap,
    )
    assert abs(out_ok * MS_TO_MPH - 45.0) < 0.2, f"Expected 45 mph, got {out_ok * MS_TO_MPH}"
    # Normalized street name ("Virginia Beach Boulevard") -> MATCHES
    out_norm = vdot.apply_vdot_speed_limit_override(
      36.8500, -76.1894, "Virginia Beach Boulevard", 35.0 * MPH_TO_MS,
      heading_deg=90.0, personal_map_path=smap,
    )
    assert abs(out_norm * MS_TO_MPH - 45.0) < 0.2
    # Parallel street 44 m laterally north -> MUST NOT bleed over!
    out_lat = vdot.apply_vdot_speed_limit_override(
      36.8504, -76.1900, "Virginia Beach Blvd", 35.0 * MPH_TO_MS,
      heading_deg=90.0, personal_map_path=smap,
    )
    assert abs(out_lat * MS_TO_MPH - 35.0) < 0.2, f"Parallel street must not match, got {out_lat * MS_TO_MPH}"
    # Different road_name at exact same GPS -> MUST NOT match!
    out_road = vdot.apply_vdot_speed_limit_override(
      36.8500, -76.1898, "Shore Dr", 35.0 * MPH_TO_MS,
      heading_deg=90.0, personal_map_path=smap,
    )
    assert abs(out_road * MS_TO_MPH - 35.0) < 0.2
    # Opposite heading (270 deg) -> MUST NOT match
    out_opp = vdot.apply_vdot_speed_limit_override(
      36.8500, -76.1894, "Virginia Beach Blvd", 35.0 * MPH_TO_MS,
      heading_deg=270.0, personal_map_path=smap,
    )
    assert abs(out_opp * MS_TO_MPH - 35.0) < 0.2
    # Untagged local road (osm=0) in same corridor -> fills 45 mph!
    out_zero = vdot.apply_vdot_speed_limit_override(
      36.8500, -76.1897, "Virginia Beach Blvd", 0.0,
      heading_deg=90.0, personal_map_path=smap,
    )
    assert abs(out_zero * MS_TO_MPH - 45.0) < 0.2
    # Blinker safety: if blinking and personal (45) > osm (35), keep osm (35)
    out_blink = vdot.apply_vdot_speed_limit_override(
      36.8500, -76.1897, "Virginia Beach Blvd", 35.0 * MPH_TO_MS,
      heading_deg=90.0, blinker_on=True, personal_map_path=smap,
    )
    assert abs(out_blink * MS_TO_MPH - 35.0) < 0.2

    # 2. Live HTTP companion server smoke test on ephemeral localhost port
    state = comp.CompanionState(
      sign_map_path=smap,
      ev_ramp_path=ev_p,
      hybrid_hud_path=hud_p,
      telemetry_fn=lambda: {
        "v_ego_mph": 38.4, "v_cruise_mph": 45, "engaged": True,
        "gps_ok": True, "lat": 36.8600, "lon": -76.1800, "heading_deg": 180.0,
        "road_name": "Shore Dr", "speed_limit_mph": 35,
        "hv_kw": 28.0, "ev_soc_pct": 64, "engine_rpm": 0, "brake_pad": False,
      },
      webrtc_start_fn=lambda sdp, cam: {"type": "answer", "sdp": f"ans:{cam}:{len(sdp)}"},
      webrtc_stop_fn=lambda: None,
    )
    srv = ThreadingHTTPServer(("127.0.0.1", 0), comp.make_handler(state))
    port = srv.server_address[1]
    t = threading.Thread(target=srv.serve_forever, daemon=True)
    t.start()
    try:
      base = f"http://127.0.0.1:{port}"
      html = urllib.request.urlopen(base + "/").read().decode("utf-8")
      assert "apple-mobile-web-app-capable" in html and "Pacifica Hybrid" in html and "webrtcd" in html

      live = json.loads(urllib.request.urlopen(base + "/api/live").read().decode("utf-8"))
      assert live["hv_kw"] == 28.0 and live["ev_soc_pct"] == 64 and live["signs_count"] == 1

      req_sign = urllib.request.Request(
        base + "/api/signs",
        data=json.dumps({"speed_mph": 50, "lat": 36.8600, "lon": -76.1800, "heading_deg": 180.0, "road_name": "Shore Dr"}).encode(),
        headers={"Content-Type": "application/json"},
        method="POST",
      )
      created = json.loads(urllib.request.urlopen(req_sign).read().decode("utf-8"))
      assert created["speed_mph"] == 50 and created["road_name"] == "Shore Dr"

      rows = json.loads(urllib.request.urlopen(base + "/api/signs").read().decode("utf-8"))
      assert len(rows) == 2

      req_del = urllib.request.Request(f"{base}/api/signs/{created['id']}", method="DELETE")
      assert json.loads(urllib.request.urlopen(req_del).read().decode("utf-8"))["ok"] is True

      req_tog = urllib.request.Request(
        base + "/api/toggles",
        data=json.dumps({"ev_ramp": "off", "hybrid_hud": "off"}).encode(),
        headers={"Content-Type": "application/json"},
        method="POST",
      )
      togs = json.loads(urllib.request.urlopen(req_tog).read().decode("utf-8"))
      assert togs["ev_ramp"] == "off" and togs["hybrid_hud"] == "off" and togs["auto_distance"] == "on"
      assert "sla_mode" in togs and "sla_offset_mph" in togs

      req_rtc = urllib.request.Request(
        base + "/api/webrtc/start",
        data=json.dumps({"sdp": "v=0", "camera": "wideRoad"}).encode(),
        headers={"Content-Type": "application/json"},
        method="POST",
      )
      ans = json.loads(urllib.request.urlopen(req_rtc).read().decode("utf-8"))
      assert ans["type"] == "answer" and ans["sdp"] == "ans:wideRoad:3"
    finally:
      srv.shutdown()
      srv.server_close()

  pc_src = (REPO_ROOT / "openpilot/system/manager/process_config.py").read_text(encoding="utf-8")
  assert 'PythonProcess("pacifica_companion"' in pc_src

  # 3. Companion edge-case regression checks
  comp_src = (REPO_ROOT / "openpilot/sunnypilot/selfdrive/controls/lib/pacifica_companion.py").read_text(encoding="utf-8")
  assert "roadName" in comp_src and "currentRoadName" not in comp_src
  assert "iceGatheringState" in comp.INDEX_HTML and "sendBeacon" in comp.INDEX_HTML

  with tempfile.TemporaryDirectory() as td_edge:
    td_e = Path(td_edge)
    smap_e = td_e / "sign_map.json"
    ev_e = td_e / "ev_ramp"
    hud_e = td_e / "hybrid_hud"
    stop_calls: list[int] = []

    def _boom(_sdp: str, _cam: str):
      raise RuntimeError("webrtcd startup failed")

    st_e = comp.CompanionState(
      sign_map_path=smap_e,
      ev_ramp_path=ev_e,
      hybrid_hud_path=hud_e,
      telemetry_fn=lambda: {
        "gps_ok": True, "lat": 36.8600, "lon": -76.1800, "heading_deg": 180.0,
        "osm_speed_limit_mph": 35,
      },
      webrtc_start_fn=_boom,
      webrtc_stop_fn=lambda: stop_calls.append(1),
    )
    live_before = st_e.get_live()
    assert live_before["speed_limit_mph"] == 0 and live_before["speed_limit_source"] == "" and live_before["personal_sign_id"] == ""
    created_e = comp.upsert_sign(speed_mph=45, lat=36.8600, lon=-76.1800, heading_deg=180.0, road_name="Shore Dr", path=smap_e)
    live_after = st_e.get_live()
    assert live_after["speed_limit_mph"] == 45 and live_after["speed_limit_source"] == "personal" and live_after["personal_sign_id"] == created_e["id"]
    # Resolved speed limit (TomTom/VDOT from longitudinalPlanSP) takes priority over raw OSM when no personal override matches
    st_res = comp.CompanionState(
      sign_map_path=td_e / "empty_signs.json",
      ev_ramp_path=ev_e,
      hybrid_hud_path=hud_e,
      telemetry_fn=lambda: {
        "gps_ok": True, "lat": 36.8600, "lon": -76.1800, "heading_deg": 180.0,
        "osm_speed_limit_mph": 35, "resolved_speed_limit_mph": 45,
      },
    )
    live_res = st_res.get_live()
    assert live_res["speed_limit_mph"] == 45 and live_res["speed_limit_source"] == "map"
    # Companion UX tokens + comma four mici speed-limit sign check
    for ux_tok in ('onclick="toggleTagSheet(true)"', "resetCurrentSignOverride", "rvResetOverrideBtn", "resolved_speed_limit_mph"):
      assert ux_tok in comp_src, f"pacifica_companion.py missing {ux_tok}"
    mici_hud = (REPO_ROOT / "openpilot/selfdrive/ui/sunnypilot/mici/onroad/hud_renderer.py").read_text(encoding="utf-8")
    assert mici_hud.isascii(), "mici hud_renderer.py must remain pure ASCII"
    assert "_draw_speed_limit_sign" in mici_hud and "SL_SIGN_WIDTH" in mici_hud
    assert mici_hud.isascii(), "mici hud_renderer.py must remain pure ASCII"
    assert "SpeedLimitMode.off" not in mici_hud, "Speed limit sign should always show (-- placeholder when unknown)"
    assert "SL_CHANGE_FLASH_S" in mici_hud and "_sl_change_t" in mici_hud and "SL_SIGN_NUM_SIZE = 44" in mici_hud
    assert "render_left_center" in mici_hud
    aug_src = (REPO_ROOT / "openpilot/selfdrive/ui/mici/onroad/augmented_road_view.py").read_text(encoding="utf-8")
    assert "render_left_center" in aug_src
    tbar_src = (REPO_ROOT / "openpilot/selfdrive/ui/mici/onroad/torque_bar.py").read_text(encoding="utf-8")
    assert "TORQUE_SHOW_THRESHOLD = 0.95" in tbar_src and "TORQUE_HIDE_THRESHOLD = 0.80" in tbar_src and "_saturated" in tbar_src

    try:
      st_e.start_webrtc("v=0", "road")
      raise AssertionError("expected RuntimeError")
    except RuntimeError:
      pass
    assert st_e._webrtc_active is False and len(stop_calls) == 1

    # 4. Reality View static assets, /api/scene, coordinate normalization & view toggle checks
    assert comp._normalize_radar_point(25.0, 3.5) == (25.0, -3.5)
    assert comp._normalize_radar_point(25.0, -3.5) == (25.0, 3.5)
    assert "Dashboard" in comp.INDEX_HTML and "Reality" in comp.INDEX_HTML
    assert comp.THREE_JS_GZ_PATH.is_file() and comp.REALITY_JS_PATH.is_file()

    st_rv = comp.CompanionState(
      sign_map_path=smap_e,
      ev_ramp_path=ev_e,
      hybrid_hud_path=hud_e,
    )
    st_rv.update_snapshot(
      {"v_ego_mph": 54.0, "v_cruise_mph": 55, "engaged": True, "gear": "D", "hv_kw": 28.0, "ev_soc_pct": 74},
      {
        "path": [[0, 0], [30, 0.5]],
        "lane_lines": [{"prob": 0.95, "pts": [[0, -1.8], [30, -1.3]]}],
        "road_edges": [{"std": 0.2, "pts": [[0, -5.5], [30, -5.0]]}],
        "leads": [{"id": "lead1", "x": 24.0, "y": 0.0, "v_mph": 52.0, "a": 0.0, "primary": True}],
        "tracks": [{"id": 7, "x": 18.0, "y": -3.6, "v_rel": 2.0}],
      },
    )
    srv_rv = ThreadingHTTPServer(("127.0.0.1", 0), comp.make_handler(st_rv))
    port_rv = srv_rv.server_address[1]
    t_rv = threading.Thread(target=srv_rv.serve_forever, daemon=True)
    t_rv.start()
    try:
      base_rv = f"http://127.0.0.1:{port_rv}"
      # Uncompressed Three.js
      js_three = urllib.request.urlopen(base_rv + "/static/three.module.min.js").read().decode("utf-8")
      assert "Three.js" in js_three and len(js_three) > 400_000
      # Gzipped Three.js
      req_gz = urllib.request.Request(base_rv + "/static/three.module.min.js", headers={"Accept-Encoding": "gzip"})
      with urllib.request.urlopen(req_gz) as resp_gz:
        assert resp_gz.headers.get("Content-Encoding") == "gzip"
        assert len(resp_gz.read()) > 100_000
      # Reality View v2 JS + Three.js addons + real GLB models + traversal guard
      js_rv = urllib.request.urlopen(base_rv + "/static/reality_view.js").read().decode("utf-8")
      for token in ("GLTFLoader", "MeshoptDecoder", "RoomEnvironment", "PCFSoftShadowMap"):
        assert token in js_rv, f"Missing {token} in reality_view.js"
      for asset_path in (
        "/static/addons/loaders/GLTFLoader.js",
        "/static/addons/utils/BufferGeometryUtils.js",
        "/static/addons/libs/meshopt_decoder.module.js",
        "/static/addons/environments/RoomEnvironment.js",
        "/static/models/ego_minivan.glb",
        "/static/models/traffic_suv.glb",
        "/static/models/traffic_sedan.glb",
      ):
        with urllib.request.urlopen(base_rv + asset_path) as resp_a:
          assert resp_a.status == 200 and len(resp_a.read()) > 500, f"Bad asset {asset_path}"
      try:
        urllib.request.urlopen(base_rv + "/static/../pacifica_companion.py")
        raise AssertionError("Path traversal must return 404")
      except urllib.error.HTTPError as e:
        assert e.code == 404
      # /api/scene JSON
      sc = json.loads(urllib.request.urlopen(base_rv + "/api/scene").read().decode("utf-8"))
      assert sc["gear"] == "D" and sc["hv_kw"] == 28.0 and len(sc["leads"]) == 1 and len(sc["tracks"]) == 1

      # 5. Performance & enhancement regression checks: lazy polling, mtime cache, SSE, bookmark, UI tokens
      clips_e = td_e / "clips.json"
      bm_calls: list[dict] = []
      st_perf = comp.CompanionState(
        sign_map_path=smap_e,
        clips_path=clips_e,
        ev_ramp_path=ev_e,
        hybrid_hud_path=hud_e,
        bookmark_fn=lambda e: bm_calls.append(e),
      )
      assert st_perf.desired_poll_mode()[0] == "idle"
      st_perf.get_live()
      assert st_perf.desired_poll_mode()[0] == "live"
      st_perf.get_scene()
      assert st_perf.desired_poll_mode()[0] == "scene"

      # Cache invalidation on toggle & bookmark persistence
      srv_p = ThreadingHTTPServer(("127.0.0.1", 0), comp.make_handler(st_perf))
      port_p = srv_p.server_address[1]
      t_p = threading.Thread(target=srv_p.serve_forever, daemon=True)
      t_p.start()
      try:
        base_p = f"http://127.0.0.1:{port_p}"
        req_bm = urllib.request.Request(
          base_p + "/api/bookmark",
          data=json.dumps({"note": "test_clip"}).encode(),
          headers={"Content-Type": "application/json"},
          method="POST",
        )
        bm = json.loads(urllib.request.urlopen(req_bm).read().decode("utf-8"))
        assert bm["note"] == "test_clip" and len(bm_calls) == 1 and clips_e.is_file()

        with urllib.request.urlopen(base_p + "/api/stream?mode=scene&max_events=1") as resp_sse:
          ctype_sse = resp_sse.headers.get("Content-Type", "")
          body_sse = resp_sse.read().decode("utf-8")
          assert "text/event-stream" in ctype_sse and body_sse.startswith("data: ")
          sse_json = json.loads(body_sse.splitlines()[0].removeprefix("data: "))
          assert "path" in sse_json and "lane_lines" in sse_json

        req_t2 = urllib.request.Request(
          base_p + "/api/toggles",
          data=json.dumps({"ev_ramp": "off"}).encode(),
          headers={"Content-Type": "application/json"},
          method="POST",
        )
        assert json.loads(urllib.request.urlopen(req_t2).read().decode("utf-8"))["ev_ramp"] == "off"
        live_p = json.loads(urllib.request.urlopen(base_p + "/api/live").read().decode("utf-8"))
        assert live_p["ev_ramp_mode"] == "off"
      finally:
        srv_p.shutdown()
        srv_p.server_close()

      assert "os.nice(10)" in comp_src
      assert "resolveTheme" in comp.INDEX_HTML and "rvPip" in comp.INDEX_HTML and "Clip" in comp.INDEX_HTML

      # 6. AR Reality Mode exact camera projection math + static asset + 3-tab switcher
      m_uv = comp._compute_camera_uv_matrix([0.0, 0.0, 0.0], 2648.0, 1928, 1208)
      def _proj(pt):
        px = sum(m_uv[0][j] * pt[j] for j in range(3))
        py = sum(m_uv[1][j] * pt[j] for j in range(3))
        pz = sum(m_uv[2][j] * pt[j] for j in range(3))
        return (px / pz, py / pz)
      u_c, v_c = _proj([20.0, 0.0, 0.0])
      assert abs(u_c - 0.5) < 1e-4 and abs(v_c - 0.5) < 1e-4, f"Center mismatch: {u_c}, {v_c}"
      u_r, _ = _proj([20.0, 2.0, 0.0])
      assert u_r > 0.5, f"Right point must project u > 0.5, got {u_r}"
      _, v_g = _proj([20.0, 0.0, 1.22])
      assert v_g > 0.5, f"Ground point must project v > 0.5, got {v_g}"

      with urllib.request.urlopen(base_rv + "/static/ar_view.js") as resp_ar:
        assert "no-store" in resp_ar.headers.get("Cache-Control", ""), "ar_view.js must be served no-store"
        js_ar = resp_ar.read().decode("utf-8")
      assert "ARView" in js_ar
      assert "proj(x, ly, lz)" in js_ar and "proj(x, ly, lz + hM)" not in js_ar, "AR lane lines must not add hM"
      assert "calib" in sc and len(sc["calib"]["road_uv"]) == 3 and len(sc["calib"]["wide_uv"]) == 3
      assert "setView('ar')" in comp.INDEX_HTML and "arCanvas" in comp.INDEX_HTML

      # 7. Edge-case regression checks: tag sheet placement, rot_from_euler parity, lifecycle, pinch guard, SSE stop_event
      assert comp.INDEX_HTML.index('id="rvTagSheet"') > comp.INDEX_HTML.index('id="arView"'), (
        "rvTagSheet must live outside #realityView so Tag works in AR mode"
      )
      assert "pauseLiveUpdates" in comp.INDEX_HTML and "resumeLiveUpdates" in comp.INDEX_HTML
      assert "_pinching" in js_rv, "reality_view.js must guard pointer drag with _pinching"

      import math
      test_rpy = [0.03, -0.05, 0.04]
      r_comp = comp._rot_from_euler(*test_rpy)
      try:
        tx_mod = _load_module(
          "pacifica_test_openpilot_transformations",
          REPO_ROOT / "openpilot/common/transformations/transformations.py",
        )
        r_op = tx_mod.euler2rot_single(test_rpy)
        for i in range(3):
          for j in range(3):
            assert abs(r_comp[i][j] - float(r_op[i, j])) < 1e-6, f"rot mismatch at ({i},{j})"
      except ModuleNotFoundError:
        phi, theta, psi = test_rpy
        cx, sx = math.cos(phi), math.sin(phi)
        cy, sy = math.cos(theta), math.sin(theta)
        cz, sz = math.cos(psi), math.sin(psi)
        rx = [[1, 0, 0], [0, cx, -sx], [0, sx, cx]]
        ry = [[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]]
        rz = [[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]]
        r_op = comp._mat3_mul(comp._mat3_mul(rz, ry), rx)
        for i in range(3):
          for j in range(3):
            assert abs(r_comp[i][j] - r_op[i][j]) < 1e-6, f"rot mismatch at ({i},{j})"

      import time
      stop_sse = threading.Event()
      st_sse = comp.CompanionState(
        sign_map_path=smap_e,
        ev_ramp_path=ev_e,
        hybrid_hud_path=hud_e,
        stop_event=stop_sse,
      )
      srv_sse = ThreadingHTTPServer(("127.0.0.1", 0), comp.make_handler(st_sse))
      port_sse = srv_sse.server_address[1]
      t_sse = threading.Thread(target=srv_sse.serve_forever, daemon=True)
      t_sse.start()
      try:
        sse_connected = threading.Event()
        sse_done = threading.Event()
        def _consume_sse():
          with urllib.request.urlopen(f"http://127.0.0.1:{port_sse}/api/stream?mode=scene", timeout=3.0) as resp:
            resp.readline()
            sse_connected.set()
            resp.read()
          sse_done.set()
        ct = threading.Thread(target=_consume_sse, daemon=True)
        ct.start()
        assert sse_connected.wait(1.0), "SSE stream did not connect"
        t0_stop = time.monotonic()
        stop_sse.set()
        assert sse_done.wait(1.0), "SSE stream did not exit promptly on stop_event.set()"
        assert (time.monotonic() - t0_stop) < 1.0
      finally:
        srv_sse.shutdown()
        srv_sse.server_close()

      # 8. Tier 1/2/3 upgrades: manifest, icon, chimes, vision AI, selfdrived SHM fields, Reality & AR enhancements
      with urllib.request.urlopen(base_rv + "/manifest.json") as resp_mf:
        assert "manifest+json" in resp_mf.headers.get("Content-Type", "")
        mf = json.loads(resp_mf.read().decode("utf-8"))
        assert mf.get("display") == "fullscreen" and mf.get("name") == "Pacifica Companion"
      with urllib.request.urlopen(base_rv + "/icon.svg") as resp_ic:
        assert "image/svg+xml" in resp_ic.headers.get("Content-Type", "")
        assert "<svg" in resp_ic.read().decode("utf-8")

      for asset_name, token in (("audio_chimes.js", "AudioChimes"), ("vision_ai.js", "VisionAI")):
        with urllib.request.urlopen(base_rv + f"/static/{asset_name}") as resp_js:
          assert "no-store" in resp_js.headers.get("Cache-Control", ""), f"{asset_name} must be no-store"
          txt_js = resp_js.read().decode("utf-8")
          assert token in txt_js, f"Missing {token} in {asset_name}"

      sd_src = (REPO_ROOT / "openpilot/selfdrive/selfdrived/selfdrived.py").read_text(encoding="utf-8")
      assert '"ev_ramp": bool(acc_assist.popup_target_mph is not None)' in sd_src
      assert '"assist_reason": hud_reason' in sd_src

      for tok in ("longitudinalPlan", "selfdriveStateSP"):
        assert f'"{tok}"' in comp_src, f"pacifica_companion.py missing {tok}"
      for key in ("mads_active", "a_target", "should_stop", "green_light_alert", "lead_depart_alert", "ev_ramp_active"):
        assert key in sc, f"/api/scene missing {key}"
      for ui_tok in ("navigator.wakeLock", "maybeAutoSwitchArCam", "applyWheelState", "rv-wheel.mads"):
        assert ui_tok in comp.INDEX_HTML, f"INDEX_HTML missing {ui_tok}"
      for rv_tok in ("samplePolylineYZ", "stopBarMesh", "speedSignGroup", "setVisionDetections"):
        assert rv_tok in js_rv, f"reality_view.js missing {rv_tok}"
      for ar_tok in ("setVisionDetections", "isStopping", "evAccel"):
        assert ar_tok in js_ar, f"ar_view.js missing {ar_tok}"

      # 9. v5 upgrades: sculpted Sprinter truck GLB, TripTracker math + V6 auto-log, /api/trip, /api/shortcut, Split view, Sign OCR
      with urllib.request.urlopen(base_rv + "/static/models/traffic_truck.glb") as resp_trk:
        trk_bytes = resp_trk.read()
        assert resp_trk.status == 200 and len(trk_bytes) > 50_000, f"Bad traffic_truck.glb: {len(trk_bytes)}"
      credits_txt = (REPO_ROOT / "openpilot/sunnypilot/selfdrive/controls/lib/static/models/CREDITS.md").read_text(encoding="utf-8")
      assert "Mercedes-Benz Sprinter" in credits_txt and "Savelliy 07" in credits_txt

      tr_t = comp.TripTracker()
      assert tr_t.update({"v_ego_mph": 36.0, "gear": "D", "engine_rpm": 0, "hv_kw": 20.0, "ev_soc_pct": 80, "brake_pad": False}, now_t=0.0) is None
      assert tr_t.update({"v_ego_mph": 36.0, "gear": "D", "engine_rpm": 0, "hv_kw": 20.0, "ev_soc_pct": 80, "brake_pad": False}, now_t=1.0) is None
      # 1 s of regen braking at -18 kW -> 5.0 Wh
      assert tr_t.update({"v_ego_mph": 36.0, "gear": "D", "engine_rpm": 0, "hv_kw": -18.0, "ev_soc_pct": 80, "brake_pad": False}, now_t=2.0) is None
      # Rising edge V6 start at high power (71 kW)
      v6_ev = tr_t.update({"v_ego_mph": 36.0, "gear": "D", "engine_rpm": 1400, "hv_kw": 71.0, "ev_soc_pct": 78, "brake_pad": False}, now_t=3.0)
      assert v6_ev is not None and "High Power" in v6_ev["cause"]
      tsum = tr_t.summary()
      assert abs(tsum["trip_miles"] - 0.03) < 0.005
      assert abs(tsum["regen_wh"] - 5.0) < 0.2 and tsum["regen_brake_pct"] == 100
      assert tsum["v6_count"] == 1 and tsum["peak_hv_kw"] == 71.0

      trip_api = json.loads(urllib.request.urlopen(base_rv + "/api/trip").read().decode("utf-8"))
      assert "ev_pct" in trip_api and "regen_brake_pct" in trip_api
      sc_api = json.loads(urllib.request.urlopen(base_rv + "/api/shortcut").read().decode("utf-8"))
      assert "spoken" in sc_api and "Pacifica ready" in sc_api["spoken"]
      req_tr_reset = urllib.request.Request(base_rv + "/api/trip/reset", data=b"{}", headers={"Content-Type": "application/json"}, method="POST")
      assert json.loads(urllib.request.urlopen(req_tr_reset).read().decode("utf-8"))["trip_miles"] == 0.0

      for tok in ("setView('split')", "view-split", "tripDrawer", "signPrompt"):
        assert tok in comp.INDEX_HTML, f"INDEX_HTML missing {tok}"
      vis_src = (REPO_ROOT / "openpilot/sunnypilot/selfdrive/controls/lib/static/vision_ai.js").read_text(encoding="utf-8")
      assert "detectSpeedLimitSign" in vis_src
      for rv_tok in ("traffic_truck.glb", "makePedestrianGroup", "makeBrakeGlowTexture"):
        assert rv_tok in js_rv, f"reality_view.js missing {rv_tok}"

      # 10. v6 upgrades: Apple/Google Maps URL parser, /api/nav lifecycle, nav_engine.js, curve preview, AR Cal, visible video fix
      d_apple = comp.parse_maps_destination({"url": "https://maps.apple.com/?ll=36.8508,-76.2859&q=Work"})
      assert d_apple["lat"] == 36.8508 and d_apple["lon"] == -76.2859 and d_apple["name"] == "Work"
      d_g1 = comp.parse_maps_destination({"url": "https://www.google.com/maps/@36.9050,-76.0900,15z"})
      assert d_g1["lat"] == 36.905 and d_g1["lon"] == -76.09
      d_g2 = comp.parse_maps_destination({"url": "https://www.google.com/maps/place/Test/!3d36.8512!4d-76.2855"})
      assert d_g2["lat"] == 36.8512 and d_g2["lon"] == -76.2855
      d_txt = comp.parse_maps_destination({"query": "Town Center Virginia Beach"})
      assert d_txt["lat"] is None and d_txt["query"] == "Town Center Virginia Beach"

      nav0 = json.loads(urllib.request.urlopen(base_rv + "/api/nav").read().decode("utf-8"))
      assert nav0.get("active") is False
      req_nav = urllib.request.Request(
        base_rv + "/api/nav/destination",
        data=json.dumps({"url": "https://maps.apple.com/?ll=36.8508,-76.2859&q=Office"}).encode(),
        headers={"Content-Type": "application/json"},
        method="POST",
      )
      nav1 = json.loads(urllib.request.urlopen(req_nav).read().decode("utf-8"))
      assert nav1["active"] is True and nav1["name"] == "Office"
      nav2 = json.loads(urllib.request.urlopen(base_rv + "/api/nav").read().decode("utf-8"))
      assert nav2["active"] is True and nav2["lat"] == 36.8508
      req_nd = urllib.request.Request(base_rv + "/api/nav", method="DELETE")
      urllib.request.urlopen(req_nd).read()
      nav3 = json.loads(urllib.request.urlopen(base_rv + "/api/nav").read().decode("utf-8"))
      assert nav3.get("active") is False

      with urllib.request.urlopen(base_rv + "/static/nav_engine.js") as resp_ne:
        assert "no-store" in resp_ne.headers.get("Cache-Control", "")
        js_ne = resp_ne.read().decode("utf-8")
        assert "NavEngine" in js_ne and "est_arrival_soc" in js_ne

      assert "getVideoEl" in vis_src, "vision_ai.js must support dynamic getVideoEl"
      assert "setCalOffset" in js_ar, "ar_view.js must support setCalOffset"
      assert "applyTheme" in js_ar, "ar_view.js must support applyTheme"
      assert "Meshescarnivalkcvl05411Mtl.003" in js_rv, "reality_view.js must paint ego body material Meshescarnivalkcvl05411Mtl.003"
      for v6_tok in ("curve_active", "curve_speed_mph", "arCalSheet", "navDrawer", "rvNavCard"):
        assert v6_tok in comp_src, f"pacifica_companion.py missing {v6_tok}"
      for sp_tok in ("SIGN_PROMPT_TTL_MS", "signPromptMeta", "formatSignAgo", "haversineMiles"):
        assert sp_tok in comp.INDEX_HTML, f"INDEX_HTML missing {sp_tok}"
      assert "pendingSignMph" not in comp.INDEX_HTML, "stale pendingSignMph reference must be removed"
      for res_tok in ("scheduleStreamReconnect", "onconnectionstatechange", "signs-only", "dash-grid", "dashThemeBtn", "ctrl-grid", "pacifica_ar_cam_mode_v2", "keepServerAlive"):
        assert res_tok in comp.INDEX_HTML, f"INDEX_HTML missing {res_tok}"
      assert "aiSign" in js_rv, "reality_view.js must gate 3D speed sign on demoMode or aiSign"
      assert "elevBlend" in js_rv, "reality_view.js must blend elevation smoothly by speed"
      assert "pathEndX" in js_ar, "ar_view.js must clamp AR path ribbon to actual model path end"
      assert "signs-only" in vis_src and "_nextRetryAt" in vis_src, "vision_ai.js must keep local sign OCR active offline"

      # 11. Zero-touch nav bridge: parse_nav_notification, /api/nav/maneuver, TTL expiry, BLE ANCS packet codec
      m_apple = comp.parse_nav_notification(message="In 500 ft, turn right onto Shore Dr", app_id="com.apple.Maps")
      assert m_apple and m_apple["maneuver_arrow"] == "↱" and m_apple["next_dist_txt"] == "500 ft" and "Shore Dr" in m_apple["next_street"]
      m_gmap = comp.parse_nav_notification(title="0.3 mi", message="Turn left onto N Military Hwy", app_id="com.google.Maps")
      assert m_gmap and m_gmap["maneuver_arrow"] == "↰" and m_gmap["next_dist_txt"] == "0.3 mi"
      m_merge = comp.parse_nav_notification(message="Keep right to merge onto I-264 W", app_id="com.apple.Maps")
      assert m_merge and m_merge["maneuver_arrow"] == "↗"
      m_uturn = comp.parse_nav_notification(message="Make a U-turn", app_id="com.apple.Maps")
      assert m_uturn and m_uturn["maneuver_arrow"] == "↷"
      m_arr = comp.parse_nav_notification(message="Arrive at Home", app_id="com.apple.Maps")
      assert m_arr and m_arr["maneuver_arrow"] == "⚑"
      assert comp.parse_nav_notification(message="Hey what's up", app_id="com.apple.MobileSMS") is None

      # /api/nav/maneuver lifecycle + 90s TTL + DELETE /api/nav clear
      req_ig = urllib.request.Request(
        base_rv + "/api/nav/maneuver",
        data=json.dumps({"message": "Ping", "app_id": "com.apple.MobileSMS"}).encode(),
        headers={"Content-Type": "application/json"},
        method="POST",
      )
      assert json.loads(urllib.request.urlopen(req_ig).read().decode("utf-8")).get("ignored") is True
      req_mv = urllib.request.Request(
        base_rv + "/api/nav/maneuver",
        data=json.dumps({"message": "In 500 ft, turn right onto Shore Dr", "app_id": "com.apple.Maps"}).encode(),
        headers={"Content-Type": "application/json"},
        method="POST",
      )
      mv_res = json.loads(urllib.request.urlopen(req_mv).read().decode("utf-8"))
      assert mv_res["active"] is True and mv_res["maneuver_arrow"] == "↱"
      sc_mv = json.loads(urllib.request.urlopen(base_rv + "/api/scene").read().decode("utf-8"))
      assert sc_mv["live_maneuver"]["next_street"] == "Shore Dr"
      assert st_rv.get_live_maneuver(now_t=st_rv._live_maneuver_t + 95.0) is None
      st_rv.set_live_maneuver(mv_res)
      urllib.request.urlopen(urllib.request.Request(base_rv + "/api/nav", method="DELETE")).read()
      assert st_rv.get_live_maneuver() is None

      # BLE ANCS command builder & TLV data-source parser
      import struct
      ancs = _load_module(
        "pacifica_ancs_bridge_mod",
        REPO_ROOT / "openpilot/sunnypilot/selfdrive/controls/lib/pacifica_ancs_bridge.py",
      )
      cmd = ancs.build_get_notification_attrs_cmd(42)
      assert cmd[0] == 0 and struct.unpack_from("<I", cmd, 1)[0] == 42
      def _tlv(aid: int, val: str) -> bytes:
        b = val.encode("utf-8")
        return struct.pack("<BH", aid, len(b)) + b
      pkt = struct.pack("<BI", 0, 42) + _tlv(0, "com.apple.Maps") + _tlv(1, "Maps") + _tlv(3, "In 0.2 mi, turn right onto Shore Dr")
      dec = ancs.parse_ancs_data_source_packet(pkt)
      assert dec and dec["uid"] == 42 and dec["app_id"] == "com.apple.Maps" and "Shore Dr" in dec["message"]

      # 12. Production hardening: SIGTERM, _FILE_IO_LOCK, socket timeout, lsGet/lsSet, 64KB POST cap, WebGL context recovery
      for h_tok in ("signal.SIGTERM", "_FILE_IO_LOCK", "settimeout(15.0)", "lsGet", "lsSet", "MAX_JSON_BODY_BYTES"):
        assert h_tok in comp_src, f"pacifica_companion.py missing hardening token {h_tok}"
      assert "webglcontextlost" in js_rv and "webglcontextrestored" in js_rv
      try:
        req_big = urllib.request.Request(
          base_rv + "/api/signs",
          data=b'{"x":"' + (b"a" * 70000) + b'"}',
          headers={"Content-Type": "application/json"},
          method="POST",
        )
        urllib.request.urlopen(req_big)
        raise AssertionError("Oversized POST (>64KB) must return HTTP 400")
      except urllib.error.HTTPError as e:
        assert e.code == 400, f"Expected 400 for oversized POST, got {e.code}"

      # 13. Security & SSE cap: CSRF Origin/Sec-Fetch-Site block, JSON Content-Type guard, SSE eviction, minimal Speed + Timeline manifest
      man = json.loads(urllib.request.urlopen(base_rv + "/manifest.json").read().decode("utf-8"))
      assert man["start_url"] == "/" and man["background_color"] == "#f2f2f7", f"Unexpected manifest: {man}"

      # 14. SpeedTimeline grouping, retroactive override, reset to base, GET /api/timeline & minimal UI tokens
      tl_st = comp.CompanionState(
        sign_map_path=td_e / "tl_signs.json",
        ev_ramp_path=ev_e,
        hybrid_hud_path=hud_e,
      )
      tl_st.timeline.update(
        {"gps_ok": True, "lat": 36.8500, "lon": -76.1900, "heading_deg": 90.0, "road_name": "Shore Dr", "v_ego_mph": 34.0, "v_cruise_mph": 35, "speed_limit_mph": 35, "speed_limit_source": "map", "resolved_speed_limit_mph": 35},
        trip_miles=0.1, now_epoch=1000.0,
      )
      # Same road, same limit, < 400 m -> grouped into 1 row keeping entry anchor
      tl_st.timeline.update(
        {"gps_ok": True, "lat": 36.8500, "lon": -76.1890, "heading_deg": 92.0, "road_name": "Shore Dr", "v_ego_mph": 36.0, "v_cruise_mph": 35, "speed_limit_mph": 35, "speed_limit_source": "map", "resolved_speed_limit_mph": 35},
        trip_miles=0.16, now_epoch=1020.0,
      )
      # Road change -> new row
      tl_st.timeline.update(
        {"gps_ok": True, "lat": 36.8510, "lon": -76.1850, "heading_deg": 90.0, "road_name": "Great Neck Rd", "v_ego_mph": 44.0, "v_cruise_mph": 45, "speed_limit_mph": 45, "speed_limit_source": "map", "resolved_speed_limit_mph": 45},
        trip_miles=0.5, now_epoch=1080.0,
      )
      # Same road, >= 400 m -> checkpoint split row
      tl_st.timeline.update(
        {"gps_ok": True, "lat": 36.8510, "lon": -76.1800, "heading_deg": 90.0, "road_name": "Great Neck Rd", "v_ego_mph": 45.0, "v_cruise_mph": 45, "speed_limit_mph": 45, "speed_limit_source": "map", "resolved_speed_limit_mph": 45},
        trip_miles=0.8, now_epoch=1120.0,
      )
      rows_before = tl_st.get_timeline(now_epoch=1180.0)
      assert len(rows_before) == 3, f"Expected 3 timeline rows, got {len(rows_before)}"
      assert rows_before[0]["road_name"] == "Great Neck Rd" and rows_before[2]["road_name"] == "Shore Dr"
      assert rows_before[2]["lat"] == 36.8500 and rows_before[2]["lon"] == -76.1900, "Anchor must stay at segment start"
      # Retroactively override past Shore Dr row -> flips to personal with sign ID
      ov = comp.upsert_sign(speed_mph=45, lat=rows_before[2]["lat"], lon=rows_before[2]["lon"], heading_deg=rows_before[2]["heading_deg"], road_name="Shore Dr", path=tl_st.sign_map_path)
      rows_ov = tl_st.get_timeline(now_epoch=1180.0)
      assert rows_ov[2]["speed_limit_source"] == "personal" and rows_ov[2]["speed_limit_mph"] == 45 and rows_ov[2]["personal_sign_id"] == ov["id"]
      # Delete override -> reverts cleanly back to base map limit (35)
      assert comp.delete_sign(ov["id"], path=tl_st.sign_map_path) is True
      rows_rev = tl_st.get_timeline(now_epoch=1180.0)
      assert rows_rev[2]["speed_limit_source"] == "map" and rows_rev[2]["speed_limit_mph"] == 35 and rows_rev[2]["personal_sign_id"] == ""
      # Live HTTP GET /api/timeline
      tl_api = json.loads(urllib.request.urlopen(base_rv + "/api/timeline").read().decode("utf-8"))
      assert isinstance(tl_api, list)
      for tl_tok in ('id="tlList"', "openTagForRow", "renderTimeline", "toggleDashMore", "view-dashboard"):
        assert tl_tok in comp.INDEX_HTML, f"INDEX_HTML missing {tl_tok}"

      try:
        req_csrf = urllib.request.Request(
          base_rv + "/api/toggles",
          data=b'{"ev_ramp":"off"}',
          headers={"Content-Type": "application/json", "Origin": "https://evil.example"},
          method="POST",
        )
        urllib.request.urlopen(req_csrf)
        raise AssertionError("Cross-site POST with foreign Origin must return 403")
      except urllib.error.HTTPError as e:
        assert e.code == 403, f"Expected 403 for foreign Origin POST, got {e.code}"

      try:
        req_sfs = urllib.request.Request(
          base_rv + "/api/toggles",
          data=b'{"ev_ramp":"off"}',
          headers={"Content-Type": "application/json", "Sec-Fetch-Site": "cross-site"},
          method="POST",
        )
        urllib.request.urlopen(req_sfs)
        raise AssertionError("Cross-site POST with Sec-Fetch-Site: cross-site must return 403")
      except urllib.error.HTTPError as e:
        assert e.code == 403, f"Expected 403 for Sec-Fetch-Site cross-site POST, got {e.code}"

      try:
        req_ct = urllib.request.Request(
          base_rv + "/api/toggles",
          data=b'ev_ramp=off',
          headers={"Content-Type": "text/plain"},
          method="POST",
        )
        urllib.request.urlopen(req_ct)
        raise AssertionError("Non-JSON POST must return 415")
      except urllib.error.HTTPError as e:
        assert e.code == 415, f"Expected 415 for text/plain POST, got {e.code}"

      req_ok_origin = urllib.request.Request(
        base_rv + "/api/toggles",
        data=b'{"ev_ramp":"on"}',
        headers={"Content-Type": "application/json", "Origin": base_rv},
        method="POST",
      )
      assert urllib.request.urlopen(req_ok_origin).status == 200

      try:
        req_del_csrf = urllib.request.Request(
          base_rv + "/api/nav",
          headers={"Origin": "https://evil.example"},
          method="DELETE",
        )
        urllib.request.urlopen(req_del_csrf)
        raise AssertionError("Cross-site DELETE must return 403")
      except urllib.error.HTTPError as e:
        assert e.code == 403, f"Expected 403 for cross-site DELETE, got {e.code}"

      req_stop_beacon = urllib.request.Request(
        base_rv + "/api/webrtc/stop",
        data=b"{}",
        method="POST",
      )
      assert urllib.request.urlopen(req_stop_beacon).status == 200

      evs = [st_rv.register_sse_client() for _ in range(comp.MAX_SSE_CLIENTS + 2)]
      assert evs[0].is_set() and evs[1].is_set(), "Oldest SSE clients must be evicted past MAX_SSE_CLIENTS"
      assert not evs[-1].is_set(), "Newest SSE client must remain active"
      for ev in evs:
        st_rv.unregister_sse_client(ev)
    finally:
      srv_rv.shutdown()
      srv_rv.server_close()


def test_ondevice_chassis_health_fft():
  import math
  ch = _load_module("pacifica_chassis_health_mod", REPO_ROOT / "tools/pacifica_chassis_health.py")
  fs = 100.0
  v_65 = 65.0 * MPH_TO_MS
  sig = [9.80665 + 0.045 * 9.80665 * math.sin(2.0 * math.pi * 12.55 * (i / fs)) for i in range(1024)]
  w = ch.analyze_imu_window(sig, fs, v_65)
  assert 12.2 <= w.peak_1x_hz <= 12.9
  assert 36.0 <= w.peak_1x_mg <= 47.0
  assert w.snr_1x_db >= 20.0


def test_standstill_auto_resume():
  mod = _load_module(
    "openpilot.sunnypilot.selfdrive.controls.lib.pacifica_acc_assist",
    REPO_ROOT / "openpilot/sunnypilot/selfdrive/controls/lib/pacifica_acc_assist.py",
  )

  def kw(**over):
    d = dict(
      enabled=True, cruise_standstill=True, v_ego=0.0, should_stop=False,
      brake_pressed=False, gas_pressed=False, door_open=False, seatbelt_unlatched=False,
      left_blinker=False, right_blinker=False, steer_angle_deg=0.0,
      lead_present=True, lead_drel=5.5, lead_yrel=0.1, lead_vlead=0.0, lead_prob=0.92,
    )
    d.update(over)
    return d

  def arm_stopped(r, n=20):
    for _ in range(n):
      assert r.update(**kw(should_stop=True, lead_drel=5.0, lead_vlead=0.0)) is False

  # 1. Valid departure after stopped lead -> 0.15 s pulse (15 ticks @ 100 Hz), then 2.0 s cooldown
  r = mod.StandstillAutoResume(dt=0.01)
  arm_stopped(r)
  outs = [r.update(**kw(should_stop=False, lead_drel=7.2, lead_vlead=2.4)) for _ in range(100)]
  # Clear confirm is 0.60 s (tick index 59) -> pulse ticks 59..73 (15 ticks)
  assert not any(outs[:59]), f"Fired too early: {outs.index(True) if True in outs else -1}"
  assert sum(outs) == 15 and all(outs[59:74]) and not any(outs[74:]), f"Unexpected pulse shape: count={sum(outs)}"

  # 2. Max 2 attempts per standstill stop; resets only after rolling v_ego > 1.0 m/s
  outs_cd = [r.update(**kw(should_stop=False, lead_drel=8.5, lead_vlead=3.0)) for _ in range(250)]
  assert sum(outs_cd) == 15, f"Expected 2nd attempt pulse after cooldown, got {sum(outs_cd)}"
  outs_cap = [r.update(**kw(should_stop=False, lead_drel=10.0, lead_vlead=3.5)) for _ in range(400)]
  assert not any(outs_cap), "Must cap at 2 attempts per standstill stop"
  # Roll forward > 1.0 m/s and stop again -> attempts reset cleanly
  r.update(**kw(cruise_standstill=False, v_ego=2.0))
  arm_stopped(r)
  outs_new = [r.update(**kw(should_stop=False, lead_drel=7.5, lead_vlead=2.6)) for _ in range(85)]
  assert sum(outs_new) == 15, "Must re-arm after rolling > 1.0 m/s"

  # 3. First car at red light (no stopped lead ever seen) -> NEVER resumes
  r3 = mod.StandstillAutoResume(dt=0.01)
  assert not any(r3.update(**kw(should_stop=False, lead_present=False, lead_drel=999.0, lead_vlead=0.0)) for _ in range(200))

  # 4. Lead turns right-on-red (disappears or moves to yRel=1.6 m) -> NEVER resumes
  r4 = mod.StandstillAutoResume(dt=0.01)
  arm_stopped(r4)
  assert not any(r4.update(**kw(should_stop=False, lead_present=False, lead_drel=999.0, lead_vlead=0.0)) for _ in range(150))
  assert not any(r4.update(**kw(should_stop=False, lead_present=True, lead_drel=9.0, lead_yrel=1.6, lead_vlead=3.0)) for _ in range(150))

  # 5. Short 0.25 s should_stop=False flicker -> NEVER resumes
  r5 = mod.StandstillAutoResume(dt=0.01)
  arm_stopped(r5)
  assert not any(r5.update(**kw(should_stop=False, lead_drel=7.5, lead_vlead=2.6)) for _ in range(25))
  assert r5.update(**kw(should_stop=True, lead_drel=7.5, lead_vlead=2.6)) is False
  assert not any(r5.update(**kw(should_stop=False, lead_drel=7.5, lead_vlead=2.6)) for _ in range(50))

  # 6-8. Suppressors: blinkers, steering angle > 25 deg, brake, gas, door open, seatbelt unlatched
  for bad in (
    dict(left_blinker=True), dict(right_blinker=True), dict(steer_angle_deg=28.0),
    dict(brake_pressed=True), dict(gas_pressed=True), dict(door_open=True), dict(seatbelt_unlatched=True),
  ):
    rx = mod.StandstillAutoResume(dt=0.01)
    arm_stopped(rx)
    assert not any(rx.update(**kw(should_stop=False, lead_drel=7.5, lead_vlead=2.6, **bad)) for _ in range(120)), f"Failed suppressor {bad}"

  # 9. Mid-pulse abort when should_stop flips True
  r9 = mod.StandstillAutoResume(dt=0.01)
  arm_stopped(r9)
  assert not any(r9.update(**kw(should_stop=False, lead_drel=7.5, lead_vlead=2.6)) for _ in range(59))
  assert r9.update(**kw(should_stop=False, lead_drel=7.5, lead_vlead=2.6)) is True
  assert r9.update(**kw(should_stop=True, lead_drel=7.5, lead_vlead=2.6)) is False
  assert r9.update(**kw(should_stop=False, lead_drel=7.5, lead_vlead=2.6)) is False

  # 10. Semantic integration check on controlsd.py
  ctrl_src = (REPO_ROOT / "openpilot/selfdrive/controls/controlsd.py").read_text(encoding="utf-8")
  assert "from openpilot.sunnypilot.selfdrive.controls.lib.pacifica_acc_assist import StandstillAutoResume" in ctrl_src
  assert "self.standstill_auto_resume = StandstillAutoResume(dt=DT_CTRL)" in ctrl_src
  assert "self.standstill_auto_resume.update(" in ctrl_src


def test_software_updater():
  import json
  import subprocess
  import tempfile
  import threading
  import urllib.error
  import urllib.request

  comp = _load_module(
    "openpilot.sunnypilot.selfdrive.controls.lib.pacifica_companion",
    REPO_ROOT / "openpilot/sunnypilot/selfdrive/controls/lib/pacifica_companion.py",
  )

  OLD_SHA = "1" * 40
  NEW_SHA = "2" * 40

  def mk_res(rc=0, out="", err=""):
    return subprocess.CompletedProcess([], rc, out, err)

  with tempfile.TemporaryDirectory() as td:
    repo = Path(td)
    (repo / "prebuilt").write_text("ok")
    (repo / "a.py").write_text("x = 1\n")

    # 1. Refuses update when NOT parked (zero git/reboot calls)
    calls_1 = []
    reboots_1 = []
    u1 = comp.SoftwareUpdateManager(
      repo_dir=repo, is_parked_fn=lambda: False,
      run_cmd=lambda cmd, timeout=15: (calls_1.append(cmd), mk_res())[1],
      reboot_fn=lambda: reboots_1.append(1),
    )
    st1 = u1.check_and_update(manual=True)
    assert st1["error"] == "Shift to PARK first" and not calls_1 and not reboots_1

    # 2. Up-to-date skips fetch/merge/reboot
    calls_2 = []
    reboots_2 = []
    def run_uptodate(cmd, timeout=15):
      calls_2.append(cmd)
      if "rev-parse" in cmd: return mk_res(0, OLD_SHA + "\n")
      if "ls-remote" in cmd: return mk_res(0, f"{OLD_SHA}\trefs/heads/pacifica-mici\n")
      return mk_res(0, "")
    u2 = comp.SoftwareUpdateManager(
      repo_dir=repo, is_parked_fn=lambda: True, run_cmd=run_uptodate, reboot_fn=lambda: reboots_2.append(1),
    )
    st2 = u2.check_and_update(manual=True)
    assert st2["state"] == "up_to_date" and not reboots_2
    assert not any("fetch" in c or "merge" in c for c in calls_2)

    # 3. New commit while parked -> fetch -> merge -> prebuilt + py_compile -> reboot
    calls_3 = []
    reboots_3 = []
    def run_new(cmd, timeout=15):
      calls_3.append(cmd)
      if "rev-parse" in cmd: return mk_res(0, OLD_SHA + "\n")
      if "ls-remote" in cmd: return mk_res(0, f"{NEW_SHA}\trefs/heads/pacifica-mici\n")
      if "diff" in cmd: return mk_res(0, "a.py\n")
      return mk_res(0, "")
    u3 = comp.SoftwareUpdateManager(
      repo_dir=repo, is_parked_fn=lambda: True, run_cmd=run_new, reboot_fn=lambda: reboots_3.append(1),
    )
    st3 = u3.check_and_update(manual=True)
    assert st3["state"] == "rebooting" and st3["commit"] == NEW_SHA[:7] and len(reboots_3) == 1
    assert any("fetch" in c for c in calls_3) and any("merge" in c for c in calls_3) and any("py_compile" in c for c in calls_3)

    # 4. Failed py_compile -> rollback with git reset --hard old_sha, NO reboot
    calls_4 = []
    reboots_4 = []
    def run_bad_compile(cmd, timeout=15):
      calls_4.append(cmd)
      if "rev-parse" in cmd: return mk_res(0, OLD_SHA + "\n")
      if "ls-remote" in cmd: return mk_res(0, f"{NEW_SHA}\trefs/heads/pacifica-mici\n")
      if "diff" in cmd: return mk_res(0, "a.py\n")
      if "py_compile" in cmd: return mk_res(1, "", "SyntaxError")
      return mk_res(0, "")
    u4 = comp.SoftwareUpdateManager(
      repo_dir=repo, is_parked_fn=lambda: True, run_cmd=run_bad_compile, reboot_fn=lambda: reboots_4.append(1),
    )
    st4 = u4.check_and_update(manual=True)
    assert st4["state"] == "error" and "rolled back" in st4["message"] and not reboots_4
    assert any("reset" in c and "--hard" in c and OLD_SHA in c for c in calls_4)

    # 4b. Missing prebuilt -> rollback, NO reboot
    repo_nopb = Path(td) / "nopb"
    repo_nopb.mkdir()
    calls_4b = []
    reboots_4b = []
    def run_nopb(cmd, timeout=15):
      calls_4b.append(cmd)
      if "rev-parse" in cmd: return mk_res(0, OLD_SHA + "\n")
      if "ls-remote" in cmd: return mk_res(0, f"{NEW_SHA}\trefs/heads/pacifica-mici\n")
      return mk_res(0, "")
    u4b = comp.SoftwareUpdateManager(
      repo_dir=repo_nopb, is_parked_fn=lambda: True, run_cmd=run_nopb, reboot_fn=lambda: reboots_4b.append(1),
    )
    st4b = u4b.check_and_update(manual=True)
    assert st4b["state"] == "error" and "prebuilt missing" in st4b["message"] and not reboots_4b
    assert any("reset" in c and OLD_SHA in c for c in calls_4b)

    # 4c. Compiled/build file changed -> rollback with git reset --hard old_sha, NO reboot
    calls_4c = []
    reboots_4c = []
    def run_compiled_diff(cmd, timeout=15):
      calls_4c.append(cmd)
      if "rev-parse" in cmd: return mk_res(0, OLD_SHA + "\n")
      if "ls-remote" in cmd: return mk_res(0, f"{NEW_SHA}\trefs/heads/pacifica-mici\n")
      if "diff" in cmd: return mk_res(0, "openpilot/selfdrive/car/chrysler.h\n")
      return mk_res(0, "")
    u4c = comp.SoftwareUpdateManager(
      repo_dir=repo, is_parked_fn=lambda: True, run_cmd=run_compiled_diff, reboot_fn=lambda: reboots_4c.append(1),
    )
    st4c = u4c.check_and_update(manual=True)
    assert st4c["state"] == "error" and not reboots_4c
    assert any("reset" in c and "--hard" in c and OLD_SHA in c for c in calls_4c)

    assert comp.SoftwareUpdateManager().park_hold_s == 45.0
    orig_params_mod = sys.modules.get("openpilot.common.params")
    class _OnroadParams:
      def get_bool(self, k): return k == "IsOnroad"
      def get(self, k, return_default=False): return None
      def put_bool(self, k, v): pass
    sys.modules["openpilot.common.params"] = types.SimpleNamespace(Params=_OnroadParams)
    try:
      st_park = comp.CompanionState(
        sign_map_path=repo / "signs_p.json",
        ev_ramp_path=repo / "ev_ramp_p",
        hybrid_hud_path=repo / "hud_p",
      )
      st_park.update_snapshot({"gear": "P", "v_ego_mph": 0.0, "engaged": False})
      assert st_park.is_safely_parked() is True
      st_park.update_snapshot({"gear": "P", "v_ego_mph": 0.0, "engaged": True})
      assert st_park.is_safely_parked() is False
    finally:
      if orig_params_mod is not None:
        sys.modules["openpilot.common.params"] = orig_params_mod

    # 5a. Shift out of PARK mid-fetch -> aborts BEFORE git merge --ff-only (never mutates /data/openpilot while driving!)
    parked_flag = [True]
    reboots_5 = []
    cmds_5a = []
    def run_shift_drive_fetch(cmd, timeout=15):
      cmds_5a.append(list(cmd))
      if "rev-parse" in cmd: return mk_res(0, OLD_SHA + "\n")
      if "ls-remote" in cmd: return mk_res(0, f"{NEW_SHA}\trefs/heads/pacifica-mici\n")
      if "fetch" in cmd:
        parked_flag[0] = False
        return mk_res(0, "")
      if "diff" in cmd: return mk_res(0, "a.py\n")
      return mk_res(0, "")
    u5 = comp.SoftwareUpdateManager(
      repo_dir=repo, is_parked_fn=lambda: parked_flag[0], run_cmd=run_shift_drive_fetch, reboot_fn=lambda: reboots_5.append(1),
    )
    st5 = u5.check_and_update(manual=True)
    assert st5["state"] == "idle" and "PARK" in st5["error"] and not reboots_5
    assert not any("merge" in c for c in cmds_5a), "Must not merge after shifting out of Park"

    # 5b. Shift out of PARK after merge (during diff) -> rolls back cleanly instead of mutating live daemons, NO reboot
    parked_flag_b = [True]
    reboots_5b = []
    cmds_5b = []
    def run_shift_drive_post_merge(cmd, timeout=15):
      cmds_5b.append(" ".join(cmd))
      if "rev-parse" in cmd: return mk_res(0, OLD_SHA + "\n")
      if "ls-remote" in cmd: return mk_res(0, f"{NEW_SHA}\trefs/heads/pacifica-mici\n")
      if "diff" in cmd:
        parked_flag_b[0] = False
        return mk_res(0, "a.py\n")
      return mk_res(0, "")
    u5b = comp.SoftwareUpdateManager(
      repo_dir=repo, is_parked_fn=lambda: parked_flag_b[0], run_cmd=run_shift_drive_post_merge, reboot_fn=lambda: reboots_5b.append(1),
    )
    st5b = u5b.check_and_update(manual=True)
    assert st5b["state"] == "idle" and "PARK" in st5b["error"] and not reboots_5b
    assert any(f"reset --hard {OLD_SHA}" in c for c in cmds_5b), "Must roll back if shifted out of Park before reboot"

    # 6. HTTP guard tests: 409 when not parked, 403 on cross-site Origin, 415 on non-JSON
    stop_ev = threading.Event()
    state = comp.CompanionState(
      sign_map_path=repo / "signs.json",
      ev_ramp_path=repo / "ev_ramp",
      hybrid_hud_path=repo / "hud",
      updater=u1,
      stop_event=stop_ev,
    )
    srv = comp.CompanionHTTPServer(("127.0.0.1", 0), comp.make_handler(state))
    port = srv.server_address[1]
    th = threading.Thread(target=srv.serve_forever, daemon=True)
    th.start()
    try:
      got_get = json.loads(urllib.request.urlopen(f"http://127.0.0.1:{port}/api/update").read().decode("utf-8"))
      assert got_get["parked"] is False

      def post(headers, data=b"{}"):
        req = urllib.request.Request(f"http://127.0.0.1:{port}/api/update", method="POST", headers=headers, data=data)
        try:
          with urllib.request.urlopen(req) as resp:
            return resp.status
        except urllib.error.HTTPError as e:
          return e.code

      assert post({"Content-Type": "application/json"}) == 409
      assert post({"Content-Type": "application/json", "Origin": "https://evil.example"}) == 403
      assert post({"Content-Type": "text/plain"}, b"x=1") == 415
    finally:
      stop_ev.set()
      srv.shutdown()
      srv.server_close()

  # Verify UI button & endpoint wiring
  comp_src = (REPO_ROOT / "openpilot/sunnypilot/selfdrive/controls/lib/pacifica_companion.py").read_text(encoding="utf-8")
  assert "triggerSwUpdate()" in comp_src and "/api/update" in comp_src and "start_background_loop" in comp_src


def test_roadtrip_bridge():
  import json
  import tempfile
  import threading
  import urllib.error
  import urllib.request
  from http.server import BaseHTTPRequestHandler, HTTPServer

  comp = _load_module(
    "openpilot.sunnypilot.selfdrive.controls.lib.pacifica_companion",
    REPO_ROOT / "openpilot/sunnypilot/selfdrive/controls/lib/pacifica_companion.py",
  )

  with tempfile.TemporaryDirectory() as td:
    td_p = Path(td)
    # 1. Unconfigured bridge returns configured=False and never leaks secrets
    unconf = comp.RoadTripBridge(config_path=td_p / "missing.json")
    assert unconf.is_configured() is False
    st0 = unconf.status()
    assert st0["configured"] is False and "token" not in st0 and "hub_url" not in st0

    # 2. Configured bridge posts JSON + Bearer token to stub hub and parses landmark
    got = []
    class _HubHandler(BaseHTTPRequestHandler):
      def log_message(self, *args): pass
      def do_POST(self):
        n = int(self.headers.get("Content-Length", "0"))
        got.append((self.path, self.headers.get("Authorization"), json.loads(self.rfile.read(n).decode("utf-8"))))
        body = json.dumps({"ok": True, "alerted": True, "landmark": {"title": "Maple Hall", "dist_mi": 2.6, "side": "ahead"}}).encode("utf-8")
        self.send_response(200)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    hub = HTTPServer(("127.0.0.1", 0), _HubHandler)
    hub_port = hub.server_address[1]
    th_h = threading.Thread(target=hub.serve_forever, daemon=True)
    th_h.start()
    try:
      cfg_p = td_p / "hub.json"
      secret_tok = "tok_test_123"
      cfg_p.write_text(json.dumps({
        "hub_url": f"http://127.0.0.1:{hub_port}",
        "token": secret_tok,
        "mode": "roadtrip",
      }), encoding="utf-8")
      rt = comp.RoadTripBridge(config_path=cfg_p)
      assert rt.is_configured() is True
      st1 = rt.send_ping({
        "gps_ok": True, "lat": 37.82, "lon": -79.40, "heading_deg": 45.0,
        "v_ego_mph": 68.0, "road_name": "I-81 N", "gear": "D", "ev_soc_pct": 12,
      })
      assert len(got) == 1
      assert got[0][0] == "/api/car/ping"
      assert got[0][1] == f"Bearer {secret_tok}"
      assert got[0][2]["road_name"] == "I-81 N"
      assert st1["last_landmark"]["title"] == "Maple Hall"
      assert "token" not in st1 and secret_tok not in json.dumps(st1)

      # 3. HTTP guards on /api/roadtrip
      stop_ev = threading.Event()
      cstate = comp.CompanionState(
        sign_map_path=td_p / "signs.json",
        ev_ramp_path=td_p / "ev_ramp",
        hybrid_hud_path=td_p / "hud",
        roadtrip=rt,
        stop_event=stop_ev,
      )
      srv = comp.CompanionHTTPServer(("127.0.0.1", 0), comp.make_handler(cstate))
      cport = srv.server_address[1]
      th_c = threading.Thread(target=srv.serve_forever, daemon=True)
      th_c.start()
      try:
        def post(headers, data=b'{"mode":"always"}'):
          req = urllib.request.Request(f"http://127.0.0.1:{cport}/api/roadtrip", method="POST", headers=headers, data=data)
          try:
            with urllib.request.urlopen(req) as resp:
              return resp.status, json.loads(resp.read().decode("utf-8"))
          except urllib.error.HTTPError as e:
            return e.code, {}

        assert post({"Content-Type": "application/json", "Origin": "https://evil.example"})[0] == 403
        assert post({"Content-Type": "text/plain"}, b"mode=always")[0] == 415
        code, body = post({"Content-Type": "application/json"}, b'{"mode":"always"}')
        assert code == 200 and body["mode"] == "always"

        # 4. CarPlay OCR parsing via POST /api/nav/destination
        ocr_sample = "45\n1.2 mi\nLaskin Rd\n14 min\n2.8 mi\n12:42 PM\nEnd"
        parsed_ocr = comp.parse_carplay_ocr(ocr_sample)
        assert parsed_ocr is not None and parsed_ocr["name"] == "Laskin Rd"
        assert parsed_ocr["ocr_speed_limit_mph"] == 45 and "14 min" in parsed_ocr["eta_txt"]
        req_ocr = urllib.request.Request(
          f"http://127.0.0.1:{cport}/api/nav/destination",
          method="POST",
          headers={"Content-Type": "application/json"},
          data=json.dumps({"ocr_text": ocr_sample}).encode("utf-8"),
        )
        with urllib.request.urlopen(req_ocr) as resp_ocr:
          ocr_res = json.loads(resp_ocr.read().decode("utf-8"))
          assert resp_ocr.status == 201 and ocr_res["name"] == "Laskin Rd"
      finally:
        stop_ev.set()
        srv.shutdown()
        srv.server_close()

      # 5. Remote hub nav_dest pull-through on send_ping()
      applied = []
      class _HubNavHandler(BaseHTTPRequestHandler):
        def log_message(self, *args): pass
        def do_POST(self):
          n = int(self.headers.get("Content-Length", "0"))
          self.rfile.read(n)
          b = json.dumps({
            "ok": True, "alerted": False, "reason": "cooldown",
            "nav_dest": {"id": "nav-999", "name": "Shenandoah NP", "lat": 38.529, "lon": -78.435},
          }).encode("utf-8")
          self.send_response(200)
          self.send_header("Content-Type", "application/json")
          self.send_header("Content-Length", str(len(b)))
          self.end_headers()
          self.wfile.write(b)
      hub2 = HTTPServer(("127.0.0.1", 0), _HubNavHandler)
      th_h2 = threading.Thread(target=hub2.serve_forever, daemon=True)
      th_h2.start()
      try:
        cfg2 = td_p / "hub2.json"
        cfg2.write_text(json.dumps({"hub_url": f"http://127.0.0.1:{hub2.server_address[1]}", "token": secret_tok, "mode": "roadtrip"}), encoding="utf-8")
        rt2 = comp.RoadTripBridge(config_path=cfg2, on_nav_fn=lambda d: applied.append(d))
        rt2.send_ping({"gps_ok": True, "lat": 37.82, "lon": -79.40, "heading_deg": 45.0, "v_ego_mph": 68.0, "gear": "D"})
        assert len(applied) == 1 and applied[0]["name"] == "Shenandoah NP"
        # Same nav id does not re-trigger
        rt2.send_ping({"gps_ok": True, "lat": 37.83, "lon": -79.39, "heading_deg": 45.0, "v_ego_mph": 68.0, "gear": "D"})
        assert len(applied) == 1
      finally:
        hub2.shutdown()
        hub2.server_close()
    finally:
      hub.shutdown()
      hub.server_close()

  comp_src = (REPO_ROOT / "openpilot/sunnypilot/selfdrive/controls/lib/pacifica_companion.py").read_text(encoding="utf-8")
  assert "setRoadtripMode(" in comp_src and "/api/roadtrip" in comp_src and "Muse Road Trip" in comp_src


def test_tomtom_route_speed_limits():
  import json
  import tempfile
  import time
  tt = sys.modules["openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.tomtom_speed_limit"]
  comp = sys.modules["openpilot.sunnypilot.selfdrive.controls.lib.pacifica_companion"]

  # 1. Exact US posted mph snaps
  for kmh, expected in (
    (40, 25.0), (48, 30.0), (56, 35.0), (64, 40.0), (72, 45.0),
    (80, 50.0), (89, 55.0), (97, 60.0), (105, 65.0), (113, 70.0), (121, 75.0),
  ):
    assert tt._kmh_to_us_mph(kmh) == expected, f"kmh={kmh} got {tt._kmh_to_us_mph(kmh)}"
  assert tt._kmh_to_us_mph(10) is None
  assert tt._kmh_to_us_mph(160) is None

  # 2. Route polyline: north from 37.00 -> 37.04 at lon -78.00 (~4.4 km)
  #    points 0..2 (37.00..37.02) = 105 km/h (65 mph)
  #    points 2..4 (37.02..37.04) = 72 km/h (45 mph)
  sample_route = {
    "routes": [{
      "legs": [{
        "points": [
          {"latitude": 37.00, "longitude": -78.00},
          {"latitude": 37.01, "longitude": -78.00},
          {"latitude": 37.02, "longitude": -78.00},
          {"latitude": 37.03, "longitude": -78.00},
          {"latitude": 37.04, "longitude": -78.00},
        ]
      }],
      "sections": [
        {"startPointIndex": 0, "endPointIndex": 2, "sectionType": "SPEED_LIMIT", "maxSpeedLimitInKmh": 105},
        {"startPointIndex": 2, "endPointIndex": 4, "sectionType": "SPEED_LIMIT", "maxSpeedLimitInKmh": 72},
      ],
    }]
  }

  rmap = tt.parse_tomtom_route_speed_limits(sample_route, 37.04, -78.00)
  assert rmap is not None
  assert rmap.lookup(37.005, -78.00, 0.0)[0] == 65.0
  assert rmap.lookup(37.025, -78.00, 0.0)[0] == 45.0
  # Perpendicular overpass (heading 90 deg off) rejected
  assert rmap.lookup(37.005, -78.00, 90.0)[0] is None
  # Opposite direction (heading 180 deg off) rejected
  assert rmap.lookup(37.005, -78.00, 180.0)[0] is None
  # Parallel road > 45 m east rejected (~90 m east)
  mph_far, dist_far = rmap.lookup(37.005, -78.00 + 0.001, 0.0)
  assert mph_far is None and dist_far > 45.0

  # 3. End-to-end TomTomSpeedLimitClient lifecycle (fake clock + mocked HTTP)
  dest_holder = [(37.04, -78.00)]
  route_calls = [0]
  revgeo_calls = [0]
  fake_now = [1000.0]
  orig_monotonic = tt.time.monotonic
  tt.time.monotonic = lambda: fake_now[0]
  with tempfile.TemporaryDirectory() as td:
    key_file = Path(td) / "tt_key"
    key_file.write_text("test-key", encoding="utf-8")
    try:
      client = tt.TomTomSpeedLimitClient(
        key_path=key_file,
        enabled=True,
        nav_dest_fn=lambda: dest_holder[0],
      )

      def fake_route(olat, olon, dlat, dlon):
        route_calls[0] += 1
        return sample_route

      def fake_revgeo(lat, lon, hdg):
        revgeo_calls[0] += 1
        return {
          "addresses": [{
            "position": f"{lat:.5f},{lon:.5f}",
            "roadUse": ["LOCAL"],
            "address": {"streetName": "Side Rd", "speedLimit": "35.00MPH"},
          }]
        }

      client._fetch_route_once = fake_route
      client._fetch_once = fake_revgeo

      # Trigger initial route fetch
      client.lookup_mph(lat=37.005, lon=-78.00, heading_deg=0.0, road_name="US 29", osm_mph=55.0, v_ego_ms=25.0)
      deadline = orig_monotonic() + 1.5
      while client._route_map is None and orig_monotonic() < deadline:
        time.sleep(0.01)
      assert client._route_map is not None and route_calls[0] == 1

      # On-route lookups return exact 65 -> 45 with ZERO reverse-geocode calls
      revgeo_before = revgeo_calls[0]
      assert client.lookup_mph(lat=37.005, lon=-78.00, heading_deg=0.0, road_name="US 29", osm_mph=55.0, v_ego_ms=25.0) == 65.0
      assert client.lookup_mph(lat=37.025, lon=-78.00, heading_deg=0.0, road_name="US 29", osm_mph=45.0, v_ego_ms=20.0) == 45.0
      assert revgeo_calls[0] == revgeo_before

      # Ramp road name rejected even while on-route
      assert client.lookup_mph(lat=37.005, lon=-78.00, heading_deg=0.0, road_name="I 64 Exit Ramp", osm_mph=55.0, v_ego_ms=20.0) is None

      # Blinker upward guard respected on-route
      assert client.lookup_mph(lat=37.005, lon=-78.00, heading_deg=0.0, road_name="US 29", osm_mph=55.0, blinker_on=True, v_ego_ms=25.0) is None

      # Slow frontage-road guard respected on-route (65 - 35 = 30 > 20 while going < 45 mph)
      assert client.lookup_mph(lat=37.005, lon=-78.00, heading_deg=0.0, road_name="US 29", osm_mph=35.0, v_ego_ms=10.0) is None

      # Off-route (> 65 m east) falls back to reverseGeocode and replans after hold + cooldown
      client.lookup_mph(lat=37.015, lon=-77.998, heading_deg=0.0, road_name="Side Rd", osm_mph=35.0, v_ego_ms=15.0)
      assert client._off_route_since_mono == fake_now[0]
      fake_now[0] += 35.0
      client.lookup_mph(lat=37.015, lon=-77.998, heading_deg=0.0, road_name="Side Rd", osm_mph=35.0, v_ego_ms=15.0)
      deadline = orig_monotonic() + 1.5
      while route_calls[0] < 2 and orig_monotonic() < deadline:
        time.sleep(0.01)
      assert route_calls[0] == 2
      assert revgeo_calls[0] > revgeo_before

      # Arriving within 150 m clears route map
      fake_now[0] += 5.0
      client.lookup_mph(lat=37.0395, lon=-78.00, heading_deg=0.0, road_name="US 29", osm_mph=35.0, v_ego_ms=10.0)
      assert client._route_map is None

      # Clearing NavDestination clears route map even far from destination
      fake_now[0] += 35.0
      client.lookup_mph(lat=37.005, lon=-78.00, heading_deg=0.0, road_name="US 29", osm_mph=55.0, v_ego_ms=25.0)
      deadline = orig_monotonic() + 1.5
      while client._route_map is None and orig_monotonic() < deadline:
        time.sleep(0.01)
      assert client._route_map is not None
      dest_holder[0] = None
      fake_now[0] += 5.0
      client.lookup_mph(lat=37.005, lon=-78.00, heading_deg=0.0, road_name="US 29", osm_mph=55.0, v_ego_ms=25.0)
      deadline = orig_monotonic() + 1.5
      while client._route_map is not None and orig_monotonic() < deadline:
        time.sleep(0.01)
      assert client._route_map is None
    finally:
      tt.time.monotonic = orig_monotonic

  # 4. Companion set_nav_dest / clear_nav_dest sync NavDestination param
  import openpilot.common.params as op_params
  saved_params = {}
  orig_params_cls = op_params.Params

  class _FakeParams:
    def put(self, k, v):
      saved_params[k] = v

    def remove(self, k):
      saved_params.pop(k, None)

    def get(self, k, return_default=False):
      return saved_params.get(k)

    def get_bool(self, k):
      return False

  op_params.Params = _FakeParams
  try:
    with tempfile.TemporaryDirectory() as td:
      state = comp.CompanionState(
        clips_path=Path(td) / "clips.json",
        sign_map_path=Path(td) / "signs.json",
        ev_ramp_path=Path(td) / "ev.txt",
        hybrid_hud_path=Path(td) / "hud.txt",
      )
      state.set_nav_dest({"name": "Test Dest", "lat": 37.5, "lon": -78.2})
      assert "NavDestination" in saved_params
      parsed = json.loads(saved_params["NavDestination"])
      assert parsed["latitude"] == 37.5 and parsed["longitude"] == -78.2 and parsed["place_name"] == "Test Dest"
      state.clear_nav_dest()
      assert "NavDestination" not in saved_params
  finally:
    op_params.Params = orig_params_cls


  # 5. Predictive speed-drop glide (lookup_upcoming_drop + client + SpeedLimitResolver)
  # Straight north segment spacing: 0.001 deg lat ~= 110.5 m
  # Points 0..10 (0..~1105 m) = 105 km/h (65 mph)
  # Points 10..14 (1105..~1547 m) = 72 km/h (45 mph, ~442 m persistent)
  drop_route = {
    "routes": [{
      "legs": [{
        "points": [{"latitude": 37.00 + i * 0.001, "longitude": -78.00} for i in range(15)]
      }],
      "sections": [
        {"startPointIndex": 0, "endPointIndex": 10, "sectionType": "SPEED_LIMIT", "maxSpeedLimitInKmh": 105},
        {"startPointIndex": 10, "endPointIndex": 14, "sectionType": "SPEED_LIMIT", "maxSpeedLimitInKmh": 72},
      ],
    }]
  }
  drop_map = tt.parse_tomtom_route_speed_limits(drop_route, 37.014, -78.00)
  assert drop_map is not None
  # At ~855 m (37.00774), drop to 45 mph is ~250 m ahead
  d_250 = drop_map.lookup_upcoming_drop(37.00774, -78.00, 0.0)
  assert d_250 is not None and d_250[0] == 45.0 and 220.0 <= d_250[1] <= 280.0, f"got {d_250}"

  # Small 5 mph drop (65 -> 60) ignored
  small_drop_route = {
    "routes": [{
      "legs": [{
        "points": [{"latitude": 37.00 + i * 0.001, "longitude": -78.00} for i in range(15)]
      }],
      "sections": [
        {"startPointIndex": 0, "endPointIndex": 10, "sectionType": "SPEED_LIMIT", "maxSpeedLimitInKmh": 105},
        {"startPointIndex": 10, "endPointIndex": 14, "sectionType": "SPEED_LIMIT", "maxSpeedLimitInKmh": 97},
      ],
    }]
  }
  small_map = tt.parse_tomtom_route_speed_limits(small_drop_route, 37.014, -78.00)
  assert small_map is not None and small_map.lookup_upcoming_drop(37.00774, -78.00, 0.0) is None

  # Short < 120 m glitch dip (65 -> 45 for ~60 m -> 65) ignored
  glitch_route = {
    "routes": [{
      "legs": [{
        "points": [
          {"latitude": 37.0000, "longitude": -78.00},
          {"latitude": 37.0090, "longitude": -78.00},
          {"latitude": 37.00954, "longitude": -78.00},  # ~60 m dip
          {"latitude": 37.0140, "longitude": -78.00},
        ]
      }],
      "sections": [
        {"startPointIndex": 0, "endPointIndex": 1, "sectionType": "SPEED_LIMIT", "maxSpeedLimitInKmh": 105},
        {"startPointIndex": 1, "endPointIndex": 2, "sectionType": "SPEED_LIMIT", "maxSpeedLimitInKmh": 72},
        {"startPointIndex": 2, "endPointIndex": 3, "sectionType": "SPEED_LIMIT", "maxSpeedLimitInKmh": 105},
      ],
    }]
  }
  glitch_map = tt.parse_tomtom_route_speed_limits(glitch_route, 37.014, -78.00)
  assert glitch_map is not None and glitch_map.lookup_upcoming_drop(37.0070, -78.00, 0.0) is None

  # Client guard checks (ramp + blinker suppressed)
  with tempfile.TemporaryDirectory() as td:
    kf = Path(td) / "tt_key"
    kf.write_text("test-key", encoding="utf-8")
    gclient = tt.TomTomSpeedLimitClient(
      key_path=kf,
      enabled=False,
      nav_dest_fn=lambda: (37.014, -78.00),
    )
    gclient.api_key = "test-key"
    gclient._route_map = drop_map
    gclient._route_dest = (37.014, -78.00)
    assert gclient.lookup_ahead_drop_mph(lat=37.00774, lon=-78.00, heading_deg=0.0, road_name="US 29", blinker_on=False)[0] == 45.0
    assert gclient.lookup_ahead_drop_mph(lat=37.00774, lon=-78.00, heading_deg=0.0, road_name="I 64 Exit Ramp", blinker_on=False) is None
    assert gclient.lookup_ahead_drop_mph(lat=37.00774, lon=-78.00, heading_deg=0.0, road_name="US 29", blinker_on=True) is None

    # SpeedLimitResolver._process_map_data end-to-end (450 m -> stays 65; 250 m -> glides to 45)
    slr_mod = sys.modules["speed_limit_resolver_mod"]
    slr = slr_mod.SpeedLimitResolver()
    slr._tomtom_client = gclient
    slr._vdot_index = None
    slr.v_ego = 65.0 * MPH_TO_MS
    sl_src_map = slr_mod.SpeedLimitSource.map

    class _FakeSubMaster:
      def __init__(self, lat):
        self._lat = lat

      def __getitem__(self, k):
        if k == slr._gps_location_service:
          return types.SimpleNamespace(
            latitude=self._lat, longitude=-78.00, bearingDeg=0.0,
            unixTimestampMillis=int(time.monotonic() * 1000.0),
          )
        if k == "liveMapDataSP":
          return types.SimpleNamespace(
            speedLimit=65.0 * MPH_TO_MS, speedLimitValid=True,
            speedLimitAhead=0.0, speedLimitAheadValid=False,
            speedLimitAheadDistance=0.0, roadName="US 29",
          )
        if k == "carState":
          return types.SimpleNamespace(leftBlinker=False, rightBlinker=False)
        raise KeyError(k)

    # ~450 m before drop (37.00593): outside -0.75 m/s^2 glide distance (~293 m) -> stays 65 mph
    slr._process_map_data(_FakeSubMaster(37.00593))
    assert round(slr.limit_solutions[sl_src_map] * MS_TO_MPH) == 65
    # ~250 m before drop (37.00774): inside glide distance -> smoothly previews 45 mph
    slr._process_map_data(_FakeSubMaster(37.00774))
    assert round(slr.limit_solutions[sl_src_map] * MS_TO_MPH) == 45
    assert 220.0 <= slr.distance_solutions[sl_src_map] <= 280.0

  # 6. Multi-stop waypoints end-to-end (companion -> NavDestination -> TomTom URL -> waypoint update)
  parsed_ms = comp.parse_maps_destination({
    "name": "Summit Park",
    "lat": 37.30,
    "lon": -78.00,
    "waypoints": [
      {"name": "Midway Stop", "lat": 37.15, "lon": -78.00},
      {"name": "Bad", "lat": 999.0, "lon": -78.00},
    ],
  })
  assert len(parsed_ms.get("waypoints") or []) == 1
  assert parsed_ms["waypoints"][0]["name"] == "Midway Stop"

  import openpilot.common.params as op_params
  ms_params = {}
  orig_params_cls2 = op_params.Params

  class _FakeParamsMS:
    def put(self, k, v):
      ms_params[k] = v

    def remove(self, k):
      ms_params.pop(k, None)

    def get(self, k, return_default=False):
      return ms_params.get(k)

    def get_bool(self, k):
      return False

  op_params.Params = _FakeParamsMS
  try:
    with tempfile.TemporaryDirectory() as td:
      st2 = comp.CompanionState(
        clips_path=Path(td) / "clips.json",
        sign_map_path=Path(td) / "signs.json",
        ev_ramp_path=Path(td) / "ev.txt",
        hybrid_hud_path=Path(td) / "hud.txt",
      )
      st2.set_nav_dest(parsed_ms)
      nav_json = json.loads(ms_params["NavDestination"])
      assert len(nav_json["waypoints"]) == 1
      assert nav_json["waypoints"][0]["latitude"] == 37.15
      read_back = tt._read_nav_destination_param()
      assert read_back is not None and read_back[0] == 37.30 and read_back[2] == ((37.15, -78.00),)
  finally:
    op_params.Params = orig_params_cls2

  # Verify multi-stop TomTom URL formatting + replan when waypoint is completed
  with tempfile.TemporaryDirectory() as td:
    kf2 = Path(td) / "tt_key"
    kf2.write_text("test-key", encoding="utf-8")
    ms_dest = [(37.30, -78.00, ((37.15, -78.00),))]
    seen_via = []
    ms_now = [5000.0]
    orig_mono2 = tt.time.monotonic
    tt.time.monotonic = lambda: ms_now[0]
    try:
      ms_client = tt.TomTomSpeedLimitClient(key_path=kf2, enabled=True, nav_dest_fn=lambda: ms_dest[0])
      fmt_url = ms_client._format_route_url(37.00, -78.00, 37.30, -78.00, ((37.15, -78.00),))
      assert "37.00000,-78.00000:37.15000,-78.00000:37.30000,-78.00000" in fmt_url

      def fake_ms_route(olat, olon, dlat, dlon, via_pts=()):
        seen_via.append(tuple(via_pts))
        return drop_route

      ms_client._fetch_route_once = fake_ms_route
      ms_client.lookup_mph(lat=37.00, lon=-78.00, heading_deg=0.0, road_name="US 29", osm_mph=55.0, v_ego_ms=25.0)
      dl = orig_mono2() + 1.5
      while len(seen_via) < 1 and orig_mono2() < dl:
        time.sleep(0.01)
      assert seen_via == [((37.15, -78.00),)]

      # Complete stop 1 -> raw_via clears -> triggers route refresh after cooldown
      ms_dest[0] = (37.30, -78.00, ())
      ms_now[0] += 35.0
      ms_client.lookup_mph(lat=37.15, lon=-78.00, heading_deg=0.0, road_name="US 29", osm_mph=55.0, v_ego_ms=25.0)
      dl = orig_mono2() + 1.5
      while len(seen_via) < 2 and orig_mono2() < dl:
        time.sleep(0.01)
      assert seen_via[1] == ()
    finally:
      tt.time.monotonic = orig_mono2

  # 7. Route-Locked Curve ACC Pre-Slowdown (continuous mountain curve vs 2-tier exit ramp confirmation)
  import math as _math
  lat0, lon0 = 37.00000, -78.00000
  cos_lat0 = _math.cos(_math.radians(lat0))

  def _xy_to_ll(east_m, north_m):
    return (lat0 + north_m / 110540.0, lon0 + east_m / (111320.0 * cos_lat0))

  curve_pts = []
  # Straight north 400 m (indices 0..20)
  for i in range(21):
    la, lo = _xy_to_ll(0.0, i * 20.0)
    curve_pts.append({"latitude": la, "longitude": lo})
  # Smooth 90-deg clockwise arc, R = 55 m (indices 21..30)
  r_curve = 55.0
  for k in range(1, 11):
    th = _math.radians(k * 9.0)
    la, lo = _xy_to_ll(r_curve * (1.0 - _math.cos(th)), 400.0 + r_curve * _math.sin(th))
    curve_pts.append({"latitude": la, "longitude": lo})
  # Straight east 200 m (indices 31..40)
  for k in range(1, 11):
    la, lo = _xy_to_ll(r_curve + k * 20.0, 400.0 + r_curve)
    curve_pts.append({"latitude": la, "longitude": lo})

  # 7a. Continuous mountain curve (no exit maneuver) -> slows automatically without blinker
  mountain_json = {
    "routes": [{
      "legs": [{"points": curve_pts}],
      "sections": [
        {"startPointIndex": 0, "endPointIndex": len(curve_pts) - 1, "sectionType": "SPEED_LIMIT", "maxSpeedLimitInKmh": 89},
      ],
    }]
  }
  m_map = tt.parse_tomtom_route_speed_limits(mountain_json, curve_pts[-1]["latitude"], curve_pts[-1]["longitude"])
  assert m_map is not None
  p_far = _xy_to_ll(0.0, 40.0)     # 360 m before curve start -> outside lookahead
  p_180 = _xy_to_ll(0.0, 220.0)    # 180 m before curve start -> inside glide window
  p_after = _xy_to_ll(140.0, 455.0)  # straight east past apex -> clean restore
  v_55 = 55.0 * MPH_TO_MS
  assert m_map.lookup_upcoming_curve(p_far[0], p_far[1], 0.0, v_55) is None
  c_mtn = m_map.lookup_upcoming_curve(p_180[0], p_180[1], 0.0, v_55, v_cruise_ms=v_55)
  assert c_mtn is not None, "expected mountain curve slowdown"
  assert 20.0 <= c_mtn[0] * MS_TO_MPH <= 27.0, f"unexpected curve mph: {c_mtn[0] * MS_TO_MPH}"
  # Mid-curve hysteresis: slowing early 45 m BEFORE curve entry AND inside curve stays latched (zero yo-yo!)
  p_pre_45 = _xy_to_ll(0.0, 355.0)
  c_pre = m_map.lookup_upcoming_curve(p_pre_45[0], p_pre_45[1], 0.0, c_mtn[0], v_cruise_ms=v_55)
  assert c_pre is not None and abs(c_pre[0] - c_mtn[0]) < 1.0
  p_in_curve = _xy_to_ll(10.0, 415.0)
  c_mid = m_map.lookup_upcoming_curve(p_in_curve[0], p_in_curve[1], 30.0, c_mtn[0], v_cruise_ms=v_55)
  assert c_mid is not None and abs(c_mid[0] - c_mtn[0]) < 1.0
  assert m_map.lookup_upcoming_curve(p_after[0], p_after[1], 90.0, v_55, v_cruise_ms=v_55) is None

  # 7b. Highway exit ramp (MOTORWAY_EXIT_RIGHT at point 20) -> 2-tier confirmation required
  exit_json = {
    "routes": [{
      "legs": [{"points": curve_pts}],
      "sections": [
        {"startPointIndex": 0, "endPointIndex": len(curve_pts) - 1, "sectionType": "SPEED_LIMIT", "maxSpeedLimitInKmh": 113},
        {"startPointIndex": 0, "endPointIndex": 20, "sectionType": "MOTORWAY"},
      ],
      "guidance": {
        "instructions": [
          {"pointIndex": 20, "maneuver": "MOTORWAY_EXIT_RIGHT"},
        ]
      },
    }]
  }
  e_map = tt.parse_tomtom_route_speed_limits(exit_json, curve_pts[-1]["latitude"], curve_pts[-1]["longitude"])
  assert e_map is not None and len(e_map.exit_zones) == 1
  p_pre = _xy_to_ll(0.0, 280.0)    # 120 m before exit split
  th_on = _math.radians(36.0)      # ~35 m past split, physically committed to exit ramp
  p_on_ramp = _xy_to_ll(r_curve * (1.0 - _math.cos(th_on)), 400.0 + r_curve * _math.sin(th_on))
  v_70 = 70.0 * MPH_TO_MS
  # No blinker in main lane -> MUST NOT slow!
  assert e_map.lookup_upcoming_curve(p_pre[0], p_pre[1], 0.0, v_70, left_blinker=False, right_blinker=False) is None
  # Wrong blinker (left) -> MUST NOT slow!
  assert e_map.lookup_upcoming_curve(p_pre[0], p_pre[1], 0.0, v_70, left_blinker=True, right_blinker=False) is None
  # Matching blinker (right) -> CONFIRMED, slows smoothly!
  c_exit_blink = e_map.lookup_upcoming_curve(p_pre[0], p_pre[1], 0.0, v_70, left_blinker=False, right_blinker=True)
  assert c_exit_blink is not None and 20.0 <= c_exit_blink[0] * MS_TO_MPH <= 27.0
  # Physically committed past split (even with blinker off) -> keeps slowing smoothly!
  c_exit_on = e_map.lookup_upcoming_curve(p_on_ramp[0], p_on_ramp[1], 36.0, v_70, left_blinker=False, right_blinker=False)
  assert c_exit_on is not None and 20.0 <= c_exit_on[0] * MS_TO_MPH <= 27.0

  # 7c. URL includes motorway section + coded guidance instructions in the same 1 call
  with tempfile.TemporaryDirectory() as td:
    kf3 = Path(td) / "tt_key"
    kf3.write_text("test-key", encoding="utf-8")
    c3 = tt.TomTomSpeedLimitClient(key_path=kf3, enabled=False)
    c3.api_key = "test-key"
    url3 = c3._format_route_url(37.0, -78.0, 37.1, -78.0)
    assert "sectionType=speedLimit" in url3 and "sectionType=motorway" in url3 and "instructionsType=coded" in url3


def test_highway_sla_countdown():
  import json
  import tempfile
  cd_mod = _load_module(
    "pacifica_sla_countdown_mod",
    REPO_ROOT / "openpilot/sunnypilot/selfdrive/controls/lib/speed_limit/pacifica_sla_countdown.py",
  )

  # 1. Pure-ASCII check on mici HUD renderer
  hud_path = REPO_ROOT / "openpilot/selfdrive/ui/sunnypilot/mici/onroad/hud_renderer.py"
  hud_src = hud_path.read_text(encoding="utf-8")
  assert all(ord(c) < 128 for c in hud_src), "hud_renderer.py must remain pure ASCII"
  assert "try_cancel_sla_countdown" in hud_src and "SPEED LIMIT ADJUST" in hud_src

  arv_src = (REPO_ROOT / "openpilot/selfdrive/ui/mici/onroad/augmented_road_view.py").read_text(encoding="utf-8")
  assert "try_cancel_sla_countdown" in arv_src

  with tempfile.TemporaryDirectory() as td:
    td_p = Path(td)
    shm_cd = td_p / "cd.json"
    shm_cancel = td_p / "cancel"
    now = [100.0]
    cd_imm = cd_mod.HighwaySpeedCountdown(countdown_path=shm_cd, cancel_path=shm_cancel, clock_fn=lambda: now[0])
    assert cd_imm.countdown_duration_s == 0.0

    # Option B default: immediate auto-adjust (no 3-2-1 popup, no chime) after 0.5 s settle for both UP & DOWN
    out = cd_imm.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=45, raw_limit_mph=45.0, target_mph=50)
    assert out.state == "idle"
    now[0] += 0.6
    out = cd_imm.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=45, raw_limit_mph=45.0, target_mph=50)
    assert out.state == "applying" and out.chime is False and round(out.target_v_ms * MS_TO_MPH) == 50 and not shm_cd.is_file()
    out = cd_imm.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=50, raw_limit_mph=45.0, target_mph=50)
    assert out.state == "idle"

    # Manual trim in SAME zone (50 -> 45) suppresses 50 indefinitely (never fights driver!), then NEW zone re-arms immediately
    now[0] += 2.0
    out = cd_imm.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=45, raw_limit_mph=45.0, target_mph=50)
    assert out.state == "idle" and cd_imm.suppressed_target_mph == 50
    now[0] += 120.0
    out = cd_imm.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=45, raw_limit_mph=45.0, target_mph=50)
    assert out.state == "idle" and out.suppress_sla is True
    # Enter brand-new 35 mph zone (target 39) -> re-arms and applies immediately after 0.5 s settle
    out = cd_imm.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=45, raw_limit_mph=35.0, target_mph=39)
    assert out.state == "idle"
    now[0] += 0.6
    out = cd_imm.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=45, raw_limit_mph=35.0, target_mph=39)
    assert out.state == "applying" and round(out.target_v_ms * MS_TO_MPH) == 39

    # Legacy optional 3-2-1 countdown mode (countdown_duration_s=3.0)
    cd = cd_mod.HighwaySpeedCountdown(countdown_path=shm_cd, cancel_path=shm_cancel, clock_fn=lambda: now[0], countdown_duration_s=3.0)

    # Neighborhood / bad OSM < 25 mph (e.g., 15.5 mph) NEVER triggers 3-2-1 countdown
    out = cd.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=35, raw_limit_mph=15.5, target_mph=17)
    assert out.state == "idle" and not out.chime

    # Local 45 -> 35 mph drop (50 -> 39 mph) DOES trigger 3-2-1 countdown after 0.5 s debounce
    cd_loc = cd_mod.HighwaySpeedCountdown(countdown_path=shm_cd, cancel_path=shm_cancel, clock_fn=lambda: now[0], countdown_duration_s=3.0)
    out = cd_loc.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=50, raw_limit_mph=35.0, target_mph=39)
    assert out.state == "idle" and out.suppress_sla is True
    now[0] += 0.6
    out = cd_loc.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=50, raw_limit_mph=35.0, target_mph=39)
    assert out.state == "counting" and out.chime is True and out.from_mph == 50 and out.to_mph == 39
    now[0] += 3.1
    out = cd_loc.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=50, raw_limit_mph=35.0, target_mph=39)
    assert out.state == "applying" and round(out.target_v_ms * MS_TO_MPH) == 39

    # Fresh highway session at 70 mph -> drop 70 -> 60 starts after 0.5 s stability debounce with single chime
    cd = cd_mod.HighwaySpeedCountdown(countdown_path=shm_cd, cancel_path=shm_cancel, clock_fn=lambda: now[0], countdown_duration_s=3.0)
    out = cd.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=70, raw_limit_mph=55.0, target_mph=60)
    assert out.state == "idle" and out.suppress_sla is True
    now[0] += 0.6
    out = cd.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=70, raw_limit_mph=55.0, target_mph=60)
    assert out.state == "counting" and out.chime is True and out.suppress_sla is True
    assert out.from_mph == 70 and out.to_mph == 60
    assert shm_cd.is_file()
    saved = json.loads(shm_cd.read_text(encoding="utf-8"))
    assert saved["from_mph"] == 70 and saved["to_mph"] == 60

    # Mid-countdown holds speed without re-chiming
    now[0] += 1.5
    out = cd.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=70, raw_limit_mph=55.0, target_mph=60)
    assert out.state == "counting" and out.chime is False and out.suppress_sla is True

    # At 0 s -> transitions to applying exact 60 mph target, clears SHM
    now[0] += 1.6
    out = cd.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=70, raw_limit_mph=55.0, target_mph=60)
    assert out.state == "applying" and round(out.target_v_ms * MS_TO_MPH) == 60
    assert not shm_cd.is_file()

    # Cluster reaches 60 mph -> idle cleanly
    out = cd.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=60, raw_limit_mph=55.0, target_mph=60)
    assert out.state == "idle"

    # Cancel via SET+ button suppresses same zone indefinitely
    now[0] += 6.0
    cd.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=60, raw_limit_mph=65.0, target_mph=70)
    now[0] += 0.6
    out = cd.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=60, raw_limit_mph=65.0, target_mph=70)
    assert out.state == "counting"
    out = cd.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=60, raw_limit_mph=65.0, target_mph=70, cancel_btn_pressed=True)
    assert out.state == "idle" and out.suppress_sla is True and not shm_cd.is_file()

    # Even 10 minutes later, same 70 zone stays silent!
    now[0] += 600.0
    out = cd.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=60, raw_limit_mph=65.0, target_mph=70)
    assert out.state == "idle" and out.suppress_sla is True

    # New different highway zone (75 mph) requires >= 3 s steady (1 s flicker ignored!)
    out = cd.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=60, raw_limit_mph=70.0, target_mph=75)
    assert out.state == "idle"
    now[0] += 1.0
    out = cd.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=60, raw_limit_mph=70.0, target_mph=75)
    assert out.state == "idle"
    now[0] += 2.2
    out = cd.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=60, raw_limit_mph=70.0, target_mph=75)
    assert out.state == "counting" and out.to_mph == 75

    # Gas pedal cancels slowdown immediately
    cd.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=70, raw_limit_mph=55.0, target_mph=60)
    cd_gas = cd_mod.HighwaySpeedCountdown(countdown_path=shm_cd, cancel_path=shm_cancel, clock_fn=lambda: now[0], countdown_duration_s=3.0)
    cd_gas.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=70, raw_limit_mph=55.0, target_mph=60)
    now[0] += 0.6
    assert cd_gas.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=70, raw_limit_mph=55.0, target_mph=60).state == "counting"
    out = cd_gas.update(enabled=True, long_enabled=True, long_override=True, v_cruise_cluster_mph=70, raw_limit_mph=55.0, target_mph=60)
    assert out.state == "idle" and out.suppress_sla is True

    # Screen-tap cancel via SLA_CANCEL_SHM_PATH + 2nd cancel within 5 min -> 10 min quiet mode
    now[0] += 20.0
    cd_gas.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=70, raw_limit_mph=60.0, target_mph=65)
    now[0] += 3.2
    assert cd_gas.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=70, raw_limit_mph=60.0, target_mph=65).state == "counting"
    import os
    shm_cancel.write_text(f"{now[0]}\n", encoding="utf-8")
    os.utime(shm_cancel, (now[0] + 10.0, now[0] + 10.0))
    out = cd_gas.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=70, raw_limit_mph=60.0, target_mph=65)
    assert out.state == "idle" and cd_gas.quiet_until_t > now[0] + 500.0

    # Quiet mode blocks a brand-new zone until disengaged & re-engaged
    now[0] += 30.0
    cd_gas.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=70, raw_limit_mph=50.0, target_mph=55)
    now[0] += 4.0
    assert cd_gas.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=70, raw_limit_mph=50.0, target_mph=55).state == "idle"

    # Disengage resets cancel memory + quiet mode cleanly
    cd_gas.update(enabled=True, long_enabled=False, long_override=False, v_cruise_cluster_mph=70, raw_limit_mph=50.0, target_mph=55)
    assert cd_gas.suppressed_target_mph is None and cd_gas.quiet_until_t == 0.0
    cd_gas.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=70, raw_limit_mph=50.0, target_mph=55)
    now[0] += 0.6
    assert cd_gas.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=70, raw_limit_mph=50.0, target_mph=55).state == "counting"


def test_audit_fixes_regressions(env):
  import tempfile
  import time
  import types

  cd_mod = _load_module(
    "pacifica_sla_countdown_audit",
    REPO_ROOT / "openpilot/sunnypilot/selfdrive/controls/lib/speed_limit/pacifica_sla_countdown.py",
  )
  slr_mod = _load_module(
    "speed_limit_resolver_audit",
    REPO_ROOT / "openpilot/sunnypilot/selfdrive/controls/lib/speed_limit/speed_limit_resolver.py",
  )
  tt_mod = _load_module(
    "tomtom_speed_limit_audit",
    REPO_ROOT / "openpilot/sunnypilot/selfdrive/controls/lib/speed_limit/tomtom_speed_limit.py",
  )

  # 8. HUD uses rl.draw_ring (not draw_circle_lines), converts metric units, stays pure ASCII
  hud_src = (REPO_ROOT / "openpilot/selfdrive/ui/sunnypilot/mici/onroad/hud_renderer.py").read_text(encoding="utf-8")
  assert all(ord(c) < 128 for c in hud_src)
  assert "rl.draw_ring(" in hud_src and "draw_circle_lines" not in hud_src
  assert "CV.MPH_TO_KPH" in hud_src

  # 5. longitudinal_planner.py strips speedLimitPreActive, uses e2eChime, resets stock SLA, checks hasFix & recv_time
  lp_src = (REPO_ROOT / "openpilot/sunnypilot/selfdrive/controls/lib/longitudinal_planner.py").read_text(encoding="utf-8")
  assert "self.events_sp.remove(EventNameSP.speedLimitPreActive)" in lp_src
  assert "EventNameSP.e2eChime" in lp_src
  assert "SpeedLimitAssistState.inactive" in lp_src
  assert "hasFix" in lp_src and "recv_time" in lp_src
  plannerd_src = (REPO_ROOT / "openpilot/selfdrive/controls/plannerd.py").read_text(encoding="utf-8")
  assert "sla_countdown.update_buttons(" in plannerd_src

  with tempfile.TemporaryDirectory() as td:
    td_p = Path(td)
    shm_cd = td_p / "cd.json"
    shm_cancel = td_p / "cancel"
    now = [200.0]

    # 1. update_buttons catches 100 Hz RES / SET+ / SET- even when cancel_btn_pressed=False
    cd = cd_mod.HighwaySpeedCountdown(countdown_path=shm_cd, cancel_path=shm_cancel, clock_fn=lambda: now[0], countdown_duration_s=3.0)
    # Ensure cancel mask works with stubbed ButtonType
    cd._cancel_btn_mask = (1 << 1) | (1 << 2) | (1 << 3)
    cd.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=70, raw_limit_mph=55.0, target_mph=60)
    now[0] += 0.6
    assert cd.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=70, raw_limit_mph=55.0, target_mph=60).state == "counting"
    cd.update_buttons(buttons_pressed=1 << 3, release_toggle=0)  # rising press
    cd.update_buttons(buttons_pressed=0, release_toggle=1 << 3)  # release edge
    out = cd.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=70, raw_limit_mph=55.0, target_mph=60)
    assert out.state == "idle" and out.suppress_sla is True

    # 2. Upward EV Smooth Ramp 55 -> 70 taking 14 s with steady progress stays in "applying"
    cd2 = cd_mod.HighwaySpeedCountdown(countdown_path=shm_cd, cancel_path=shm_cancel, clock_fn=lambda: now[0], countdown_duration_s=3.0)
    cd2.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=55, raw_limit_mph=65.0, target_mph=70)
    now[0] += 0.6
    assert cd2.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=55, raw_limit_mph=65.0, target_mph=70).state == "counting"
    now[0] += 3.1
    assert cd2.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=55, raw_limit_mph=65.0, target_mph=70).state == "applying"
    for spd in range(56, 70):
      now[0] += 1.0
      o = cd2.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=spd, raw_limit_mph=65.0, target_mph=70)
      assert o.state == "applying", f"dropped out early at {spd} mph"
    now[0] += 1.0
    assert cd2.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=70, raw_limit_mph=65.0, target_mph=70).state == "idle"

    # 2b. Real Pacifica split: v_cruise_cluster syncs to 72 via sync_sla_active while physical dash climbs 60 -> 72
    cd_split = cd_mod.HighwaySpeedCountdown(countdown_path=shm_cd, cancel_path=shm_cancel, clock_fn=lambda: now[0], countdown_duration_s=3.0)
    cd_split.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=60, physical_cluster_mph=60, raw_limit_mph=65.0, target_mph=72)
    now[0] += 0.6
    assert cd_split.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=60, physical_cluster_mph=60, raw_limit_mph=65.0, target_mph=72).state == "counting"
    now[0] += 3.1
    o_start = cd_split.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=60, physical_cluster_mph=60, raw_limit_mph=65.0, target_mph=72)
    assert o_start.state == "applying" and o_start.sync_sla_active is True
    # 50 ms later card.py synced v_cruise_cluster to 72, physical dash is at 62 -> sync pulse ends, stays applying
    now[0] += 0.1
    o_mid = cd_split.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=72, physical_cluster_mph=62, raw_limit_mph=65.0, target_mph=72)
    assert o_mid.state == "applying" and o_mid.sync_sla_active is False and o_mid.suppress_sla is True
    # Physical dash reaches 72 -> exits cleanly to idle without snapping back!
    now[0] += 2.0
    o_done = cd_split.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=72, physical_cluster_mph=72, raw_limit_mph=65.0, target_mph=72)
    assert o_done.state == "idle"
    assert "sync_sla_active" in lp_src and "physical_cluster_mph" in lp_src

    # 2c. +/-1 mph rounding (+10% on 55 mph -> target 60, VCruiseHelper rounds 97.4 kph -> 61) settles cleanly!
    cd_rnd = cd_mod.HighwaySpeedCountdown(countdown_path=shm_cd, cancel_path=shm_cancel, clock_fn=lambda: now[0], countdown_duration_s=3.0)
    cd_rnd.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=70, physical_cluster_mph=70, raw_limit_mph=55.0, target_mph=60)
    now[0] += 0.6
    assert cd_rnd.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=70, physical_cluster_mph=70, raw_limit_mph=55.0, target_mph=60).state == "counting"
    now[0] += 3.1
    assert cd_rnd.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=70, physical_cluster_mph=70, raw_limit_mph=55.0, target_mph=60).state == "applying"
    now[0] += 0.1
    o_r1 = cd_rnd.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=61, physical_cluster_mph=61, raw_limit_mph=55.0, target_mph=60)
    assert o_r1.state == "applying" and o_r1.sync_sla_active is False
    now[0] += 0.6
    o_r2 = cd_rnd.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=61, physical_cluster_mph=61, raw_limit_mph=55.0, target_mph=60)
    assert o_r2.state == "idle" and cd_rnd.suppressed_target_mph is None

    # 2d. Lower speed limit arriving mid-apply immediately aborts stale upward dial without suppressing new limit
    cd_drop = cd_mod.HighwaySpeedCountdown(countdown_path=shm_cd, cancel_path=shm_cancel, clock_fn=lambda: now[0], countdown_duration_s=3.0)
    cd_drop.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=55, physical_cluster_mph=55, raw_limit_mph=65.0, target_mph=70)
    now[0] += 0.6
    assert cd_drop.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=55, physical_cluster_mph=55, raw_limit_mph=65.0, target_mph=70).state == "counting"
    now[0] += 3.1
    assert cd_drop.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=55, physical_cluster_mph=55, raw_limit_mph=65.0, target_mph=70).state == "applying"
    now[0] += 0.5
    o_abort = cd_drop.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=70, physical_cluster_mph=62, raw_limit_mph=55.0, target_mph=60)
    assert o_abort.state == "idle" and cd_drop.suppressed_target_mph is None

    # 2e. Unsynced vCruise with physical dash at target suppresses target (never loops back to 3-2-1!)
    cd_unsync = cd_mod.HighwaySpeedCountdown(countdown_path=shm_cd, cancel_path=shm_cancel, clock_fn=lambda: now[0], countdown_duration_s=3.0)
    cd_unsync.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=70, physical_cluster_mph=70, raw_limit_mph=55.0, target_mph=60)
    now[0] += 0.6
    assert cd_unsync.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=70, physical_cluster_mph=70, raw_limit_mph=55.0, target_mph=60).state == "counting"
    now[0] += 3.1
    assert cd_unsync.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=70, physical_cluster_mph=70, raw_limit_mph=55.0, target_mph=60).state == "applying"
    now[0] += 1.2
    assert cd_unsync.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=70, physical_cluster_mph=60, raw_limit_mph=55.0, target_mph=60).state == "applying"
    now[0] += 0.6
    o_uns = cd_unsync.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=70, physical_cluster_mph=60, raw_limit_mph=55.0, target_mph=60)
    assert o_uns.state == "idle" and cd_unsync.suppressed_target_mph == 60
    assert lp_src.count("SpeedLimitResolver()") == 1

    # True stall during applying exits cleanly & suppresses same target without double countdown or quiet-mode strike
    cd3 = cd_mod.HighwaySpeedCountdown(countdown_path=shm_cd, cancel_path=shm_cancel, clock_fn=lambda: now[0], countdown_duration_s=3.0)
    cd3.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=55, raw_limit_mph=65.0, target_mph=70)
    now[0] += 0.6
    cd3.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=55, raw_limit_mph=65.0, target_mph=70)
    now[0] += 3.1
    assert cd3.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=55, raw_limit_mph=65.0, target_mph=70).state == "applying"
    now[0] += 1.0
    assert cd3.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=60, raw_limit_mph=65.0, target_mph=70).state == "applying"
    now[0] += 5.1
    out_stall = cd3.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=60, raw_limit_mph=65.0, target_mph=70)
    assert out_stall.state == "idle" and out_stall.suppress_sla is True and len(cd3.cancel_timestamps) == 0
    now[0] += 2.0
    assert cd3.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=60, raw_limit_mph=65.0, target_mph=70).state == "idle"

    # 3. curve_active=True blocks upward countdown; cluster 0 or 90 never starts a countdown
    cd4 = cd_mod.HighwaySpeedCountdown(countdown_path=shm_cd, cancel_path=shm_cancel, clock_fn=lambda: now[0], countdown_duration_s=3.0)
    cd4.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=55, raw_limit_mph=65.0, target_mph=70, curve_active=True)
    now[0] += 1.0
    assert cd4.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=55, raw_limit_mph=65.0, target_mph=70, curve_active=True).state == "idle"
    assert cd4.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=55, raw_limit_mph=65.0, target_mph=70, curve_active=False).state == "counting"

    cd5 = cd_mod.HighwaySpeedCountdown(countdown_path=shm_cd, cancel_path=shm_cancel, clock_fn=lambda: now[0], countdown_duration_s=3.0)
    for bad_spd in (0, 15, 90):
      cd5.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=bad_spd, raw_limit_mph=65.0, target_mph=70)
      now[0] += 1.0
      assert cd5.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=bad_spd, raw_limit_mph=65.0, target_mph=70).state == "idle"

    # 4. Screen-tap cancel with identical mtime second but different token string still cancels
    import os
    fixed_mtime = int(now[0])
    shm_cancel.write_text("100.001\n", encoding="utf-8")
    os.utime(shm_cancel, (fixed_mtime, fixed_mtime))
    cd6 = cd_mod.HighwaySpeedCountdown(countdown_path=shm_cd, cancel_path=shm_cancel, clock_fn=lambda: now[0], countdown_duration_s=3.0)
    cd6.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=70, raw_limit_mph=55.0, target_mph=60)
    now[0] += 0.6
    assert cd6.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=70, raw_limit_mph=55.0, target_mph=60).state == "counting"
    shm_cancel.write_text("100.002\n", encoding="utf-8")
    os.utime(shm_cancel, (fixed_mtime, fixed_mtime))
    assert cd6.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=70, raw_limit_mph=55.0, target_mph=60).state == "idle"

    # 6. SpeedLimitResolver predictive glide stays latched when v_ego dips 1 mph below route_ahead_limit
    resolver = slr_mod.SpeedLimitResolver()
    resolver.v_ego = 65.0 * MPH_TO_MS
    gps_mock = types.SimpleNamespace(unixTimestampMillis=int(time.time() * 1000), latitude=37.0, longitude=-78.0, hasFix=True)
    map_mock = types.SimpleNamespace(speedLimitAheadDistance=0.0)
    sm_mock = {resolver._gps_location_service: gps_mock, "liveMapDataSP": map_mock}
    resolver._calculate_map_data_limits(
      sm_mock, 70.0 * MPH_TO_MS, 0.0,
      route_ahead_limit=55.0 * MPH_TO_MS, route_ahead_distance=140.0,
    )
    assert abs(resolver.limit_solutions[slr_mod.SpeedLimitSource.map] - 55.0 * MPH_TO_MS) < 0.1
    # Now v_ego dips slightly below 55 mph before crossing the sign -> stays latched on 55!
    resolver.v_ego = 54.0 * MPH_TO_MS
    resolver._calculate_map_data_limits(
      sm_mock, 70.0 * MPH_TO_MS, 0.0,
      route_ahead_limit=55.0 * MPH_TO_MS, route_ahead_distance=60.0,
    )
    assert abs(resolver.limit_solutions[slr_mod.SpeedLimitSource.map] - 55.0 * MPH_TO_MS) < 0.1
    # Once v_ego slows well below target (> 3 m/s), latch releases
    resolver.v_ego = 45.0 * MPH_TO_MS
    resolver._calculate_map_data_limits(
      sm_mock, 70.0 * MPH_TO_MS, 0.0,
      route_ahead_limit=55.0 * MPH_TO_MS, route_ahead_distance=30.0,
    )
    assert abs(resolver.limit_solutions[slr_mod.SpeedLimitSource.map] - 70.0 * MPH_TO_MS) < 0.1

    # Stale GPS via unixTimestampMillis (epoch) is rejected properly when hasFix=True
    stale_gps = types.SimpleNamespace(unixTimestampMillis=int((time.time() - 60.0) * 1000), latitude=37.0, longitude=-78.0, hasFix=True)
    assert resolver._gps_fix_age_s(sm_mock, stale_gps) > 50.0

    # 7. TomTomSpeedLimitClient multi-stop approach within 250 m does NOT wipe _route_map or thrash replans
    kf = td_p / "tt_key"
    kf.write_text("test-key", encoding="utf-8")
    wp1 = (37.01, -78.00)
    dest = (37.10, -78.00, (wp1,))
    c_tt = tt_mod.TomTomSpeedLimitClient(key_path=kf, enabled=False, nav_dest_fn=lambda: dest)
    c_tt.api_key = "test-key"
    # First update queues initial route request
    c_tt._maybe_update_route_state(10.0, 37.00, -78.00)
    assert c_tt._pending_route_req is not None
    c_tt._pending_route_req = None
    sentinel_map = object()
    c_tt._route_map = sentinel_map
    # Drive within 150 m of wp1 -> records wp1 as passed, does NOT wipe _route_map or replan
    rm, _rd, _rv = c_tt._maybe_update_route_state(14.0, 37.0108, -78.00)
    assert rm is sentinel_map and c_tt._pending_route_req is None and wp1 in c_tt._passed_via
    # Jitter back to 260 m away -> still no wipe or replan
    rm2, _rd2, _rv2 = c_tt._maybe_update_route_state(18.0, 37.0124, -78.00)
    assert rm2 is sentinel_map and c_tt._pending_route_req is None

    # 9. HUD narrow-card responsive layout check
    assert "card.width * 0.14" in hud_src and "max_spd_w" in hud_src and "ftr_font" in hud_src

    # 10. TomTomSpeedLimitClient auto-drops abandoned route after 3 off-route replans driving further away
    ab_dest = [(37.10, -78.00, ())]
    ab_now = [1000.0]
    orig_mono_ab = tt_mod.time.monotonic
    tt_mod.time.monotonic = lambda: ab_now[0]
    try:
      c_ab = tt_mod.TomTomSpeedLimitClient(key_path=kf, enabled=False, nav_dest_fn=lambda: ab_dest[0])
      c_ab.api_key = "test-key"
      c_ab._route_dest = (37.10, -78.00)
      c_ab._cached_nav_dest = (37.10, -78.00, ())
      c_ab._last_nav_poll_mono = ab_now[0]
      c_ab._last_route_req_mono = ab_now[0] - 60.0
      c_ab._route_map = tt_mod.TomTomRouteSpeedMap(
        [(37.00, -78.00, 37.10, -78.00, 0.0, 55.0, 0.0, 11054.0)],
        37.10, -78.00,
      )
      # Off-route moving further away from 37.10: 3 consecutive replan cycles -> abandoned!
      for step_i, lat_away in enumerate((37.05, 37.03, 37.01)):
        ab_now[0] += 40.0
        c_ab.lookup_mph(lat=lat_away, lon=-78.02, heading_deg=180.0, road_name="Local Rd", osm_mph=45.0, v_ego_ms=18.0)
        ab_now[0] += 10.0
        c_ab.lookup_mph(lat=lat_away - 0.002, lon=-78.02, heading_deg=180.0, road_name="Local Rd", osm_mph=45.0, v_ego_ms=18.0)
        if step_i < 2:
          assert c_ab._abandoned_dest is None and c_ab._pending_route_req is not None
          c_ab._pending_route_req = None
        else:
          assert c_ab._abandoned_dest == (37.10, -78.00)
          assert c_ab._route_map is None and c_ab._pending_route_req is None

      # Same abandoned dest stays ignored on subsequent polls
      ab_now[0] += 60.0
      rm_ab, _rd_ab, _rv_ab = c_ab._maybe_update_route_state(ab_now[0], 36.99, -78.02)
      assert rm_ab is None and c_ab._pending_route_req is None

      # Starting a brand-new destination cleanly re-arms routing!
      ab_dest[0] = (37.25, -78.00, ())
      ab_now[0] += 10.0
      c_ab._maybe_update_route_state(ab_now[0], 36.99, -78.02)
      assert c_ab._abandoned_dest is None and c_ab._pending_route_req is not None
    finally:
      tt_mod.time.monotonic = orig_mono_ab


def test_pacifica_auto_distance():
  import base64
  import hashlib
  import struct
  import tempfile
  import zlib

  ad_mod = _load_module(
    "pacifica_auto_distance_mod",
    REPO_ROOT / "openpilot/sunnypilot/selfdrive/controls/lib/pacifica_auto_distance.py",
  )

  # 1. jvePilot speed bands (15 / 30 / 65 mph) + +/-1.5 mph hysteresis
  assert ad_mod.desired_bar_for_speed(10.0) == 0
  assert ad_mod.desired_bar_for_speed(22.0) == 1
  assert ad_mod.desired_bar_for_speed(45.0) == 2
  assert ad_mod.desired_bar_for_speed(70.0) == 3
  # Hovering inside 28.5..31.5 deadband never flickers between 1 and 2
  assert ad_mod.desired_bar_for_speed(31.0, prev_bar=1) == 1
  assert ad_mod.desired_bar_for_speed(31.0, prev_bar=2) == 2
  assert ad_mod.desired_bar_for_speed(32.0, prev_bar=1) == 2
  assert ad_mod.desired_bar_for_speed(28.0, prev_bar=2) == 1

  with tempfile.TemporaryDirectory() as td:
    mp = Path(td) / "ad_mode"
    ad_mod.write_auto_distance_mode("on", mp)
    ctrl = ad_mod.PacificaAutoDistance(dt=0.01, mode_path=mp)

    def step_n(n, **kw):
      last = None
      for _ in range(n):
        last = ctrl.update(**kw)
      return last

    # 2. 2.0 s ACC engage settle delay, then closed-loop multi-step: 0 -> 2 at 45 mph (bar 0 -> 1 -> 2)
    out = step_n(199, acc_enabled=True, v_ego_ms=45.0 * MPH_TO_MS, current_bars=0)
    assert out.dist_inc is False and out.dist_dec is False and out.target_bars == 2
    out = step_n(1, acc_enabled=True, v_ego_ms=45.0 * MPH_TO_MS, current_bars=0)
    assert out.dist_inc is True and out.dist_dec is False and out.target_bars == 2
    # Finish 150 ms pulse, enter cooldown while DAS_4 updates to 1
    out = step_n(14, acc_enabled=True, v_ego_ms=45.0 * MPH_TO_MS, current_bars=0)
    assert out.dist_inc is True
    out = step_n(75, acc_enabled=True, v_ego_ms=45.0 * MPH_TO_MS, current_bars=1)
    assert out.dist_inc is False and out.dist_dec is False
    # Next step 1 -> 2 fires cleanly
    out = step_n(1, acc_enabled=True, v_ego_ms=45.0 * MPH_TO_MS, current_bars=1)
    assert out.dist_inc is True and out.target_bars == 2
    step_n(14, acc_enabled=True, v_ego_ms=45.0 * MPH_TO_MS, current_bars=1)
    out = step_n(80, acc_enabled=True, v_ego_ms=45.0 * MPH_TO_MS, current_bars=2)
    assert out.dist_inc is False and out.dist_dec is False and not ctrl.feedback_locked

    # 3. 3.0 s dwell before stepping on band change (45 -> 70 mph)
    out = step_n(150, acc_enabled=True, v_ego_ms=70.0 * MPH_TO_MS, current_bars=2)
    assert out.dist_inc is False and out.target_bars == 2
    out = step_n(155, acc_enabled=True, v_ego_ms=70.0 * MPH_TO_MS, current_bars=2)
    assert out.dist_inc is True and out.target_bars == 3

    # 4. Busy deferral: never fires while ICBM / cancel / resume active; busy mid-pulse refunds step budget!
    ctrl.reset()
    out = step_n(250, acc_enabled=True, v_ego_ms=45.0 * MPH_TO_MS, current_bars=0, busy=True)
    assert out.dist_inc is False and out.dist_dec is False
    # Interrupt 4 consecutive pulses mid-flight -> step budget must NOT exhaust
    for _ in range(4):
      o_start = ctrl.update(acc_enabled=True, v_ego_ms=45.0 * MPH_TO_MS, current_bars=0, busy=False)
      assert o_start.dist_inc is True
      o_int = ctrl.update(acc_enabled=True, v_ego_ms=45.0 * MPH_TO_MS, current_bars=0, busy=True)
      assert o_int.dist_inc is False
    assert ctrl.update(acc_enabled=True, v_ego_ms=45.0 * MPH_TO_MS, current_bars=0, busy=False).dist_inc is True

    # 5. Tap-to-Pause (< 0.5 s) and Hold-to-Resume (>= 0.5 s), plus ACC disengage reset
    ctrl.reset()
    # Short tap (10 frames = 0.1 s) then release -> pauses Auto-Follow (even during settle)
    step_n(10, acc_enabled=True, v_ego_ms=45.0 * MPH_TO_MS, current_bars=0, manual_distance_pressed=True)
    out = ctrl.update(acc_enabled=True, v_ego_ms=45.0 * MPH_TO_MS, current_bars=0, manual_distance_pressed=False)
    assert out.manual_override is True and out.dist_inc is False
    out = step_n(220, acc_enabled=True, v_ego_ms=45.0 * MPH_TO_MS, current_bars=0)
    assert out.manual_override is True and out.dist_inc is False
    # Hold >= 0.5 s (52 frames) while paused -> re-enables immediately without disengaging ACC
    out = step_n(52, acc_enabled=True, v_ego_ms=45.0 * MPH_TO_MS, current_bars=0, manual_distance_pressed=True)
    assert out.manual_override is False
    out = ctrl.update(acc_enabled=True, v_ego_ms=45.0 * MPH_TO_MS, current_bars=0, manual_distance_pressed=False)
    assert out.manual_override is False and out.dist_inc is True
    # Short tap pauses again, ACC disengage resets cleanly (including 2.0 s settle timer)
    step_n(5, acc_enabled=True, v_ego_ms=45.0 * MPH_TO_MS, current_bars=0, manual_distance_pressed=True)
    ctrl.update(acc_enabled=True, v_ego_ms=45.0 * MPH_TO_MS, current_bars=0, manual_distance_pressed=False)
    assert ctrl.manual_override is True
    ctrl.update(acc_enabled=False, v_ego_ms=45.0 * MPH_TO_MS, current_bars=0)
    assert ctrl.manual_override is False
    assert step_n(199, acc_enabled=True, v_ego_ms=45.0 * MPH_TO_MS, current_bars=0).dist_inc is False
    assert ctrl.update(acc_enabled=True, v_ego_ms=45.0 * MPH_TO_MS, current_bars=0).dist_inc is True

    # 6. Feedback sanity lock: 2 unconfirmed pulses lock out session (zero spam!)
    ctrl.reset()
    step_n(200, acc_enabled=True, v_ego_ms=45.0 * MPH_TO_MS, current_bars=0)  # settle + pulse 1 frame 1
    step_n(89, acc_enabled=True, v_ego_ms=45.0 * MPH_TO_MS, current_bars=0)  # rest of pulse 1 + cooldown unconfirmed
    assert not ctrl.feedback_locked
    step_n(1, acc_enabled=True, v_ego_ms=45.0 * MPH_TO_MS, current_bars=0)
    step_n(89, acc_enabled=True, v_ego_ms=45.0 * MPH_TO_MS, current_bars=0)  # pulse 2 + cooldown unconfirmed
    assert ctrl.feedback_locked
    out = step_n(100, acc_enabled=True, v_ego_ms=45.0 * MPH_TO_MS, current_bars=0)
    assert out.dist_inc is False and out.dist_dec is False

    # 7. Mode toggle off disables controller completely
    ad_mod.write_auto_distance_mode("off", mp)
    ctrl_off = ad_mod.PacificaAutoDistance(dt=0.01, mode_path=mp)
    assert step_n(250, acc_enabled=True, v_ego_ms=45.0 * MPH_TO_MS, current_bars=0) is not None
    assert ctrl_off.update(acc_enabled=True, v_ego_ms=45.0 * MPH_TO_MS, current_bars=0).dist_inc is False

  # 8. Static checks on chrysler.h, chryslercan.py, carstate.py, carcontroller.py
  ch_src = (REPO_ROOT / "opendbc_repo/opendbc/safety/modes/chrysler.h").read_text(encoding="utf-8")
  assert "is_dist_dec" in ch_src and "is_dist_inc" in ch_src and "CHRYSLER_PACIFICA" in ch_src and "safety.controls_allowed" in ch_src
  can_src = (REPO_ROOT / "opendbc_repo/opendbc/car/chrysler/chryslercan.py").read_text(encoding="utf-8")
  assert "ACC_Distance_Inc" in can_src and "ACC_Distance_Dec" in can_src
  cs_src = (REPO_ROOT / "opendbc_repo/opendbc/car/chrysler/carstate.py").read_text(encoding="utf-8")
  assert "ACC_DISTANCE_CONFIG_2" in cs_src and "manual_distance_pressed" in cs_src
  cc_src = (REPO_ROOT / "opendbc_repo/opendbc/car/chrysler/carcontroller.py").read_text(encoding="utf-8")
  assert "PacificaAutoDistance" in cc_src and "dist_inc=ad.dist_inc" in cc_src and "[1, 1, 0, None]" in cc_src
  # Fix #1: ICBM full-cycle busy check, shared TX counter guard, pulse-start reset, and never touching self.last_button_frame
  ad_block = cc_src.split("# Dynamic Auto-Follow Distance", 1)[1]
  assert "sendButton != SendButtonState.none" in ad_block and "icbm_active" in ad_block
  assert "self.last_button_frame =" not in ad_block
  assert "_last_tx_btn_counter" in cc_src and "_ad_pulse_active" in cc_src
  # Auto-Distance updates _last_tx_btn_counter BEFORE checking btn_offset is not None; resume respects it too
  assert ad_block.index("self._last_tx_btn_counter = CS.button_counter") < ad_block.index("if btn_offset is not None:")
  assert "CC.cruiseControl.resume and CS.button_counter != self._last_tx_btn_counter" in cc_src
  # BLE ANCS fragmented packet waits for all 4 requested attributes
  ancs_mod = _load_module(
    "pacifica_ancs_r2_test",
    REPO_ROOT / "openpilot/sunnypilot/selfdrive/controls/lib/pacifica_ancs_bridge.py",
  )
  partial_pkt = struct.pack("<BI", 0, 99) + struct.pack("<BH", 0, 14) + b"com.apple.Maps" + struct.pack("<BH", 1, 4) + b"Turn"
  assert ancs_mod.parse_ancs_data_source_packet(partial_pkt) is None
  full_pkt = partial_pkt + struct.pack("<BH", 2, 5) + b"0.2mi" + struct.pack("<BH", 3, 7) + b"Main St"
  parsed_ancs = ancs_mod.parse_ancs_data_source_packet(full_pkt)
  assert parsed_ancs is not None and parsed_ancs["message"] == "Main St"
  # Queue Pre-Slow releases cleanly when traffic pulls away (no 20 mph ratchet trap)
  acc_mod = _load_module(
    "pacifica_acc_r2_test",
    REPO_ROOT / "openpilot/sunnypilot/selfdrive/controls/lib/pacifica_acc_assist.py",
  )
  acc_q = acc_mod.PacificaAccAssist(dt=0.01, poll_disk=False)
  acc_q.ev_ramp_mode = "off"
  for _ in range(45):
    o_q = acc_q.update_step(
      enabled=True, is_metric=False, v_ego=45.0 * MPH_TO_MS, v_target_mph=45, v_cluster_mph=45,
      gas_pressed=False, brake_pressed=False, standstill=False, left_blinker=False, right_blinker=False,
      steer_angle_deg=0.0, lead_present=True, lead_drel=60.0, model_v_x=None, model_x=None,
      lead_vlead=0.0, lead_vrel=-20.0, lead_yrel=0.1, lead_prob=0.95,
    )
  assert o_q.reason == "queue_slow" and o_q.cluster_speed_cap_mph is not None
  # Lead accelerates smoothly to 25 mph (11.2 m/s), closing stopped (lead_vrel = 0.0) -> releases immediately!
  o_rel = acc_q.update_step(
    enabled=True, is_metric=False, v_ego=20.0 * MPH_TO_MS, v_target_mph=45, v_cluster_mph=20,
    gas_pressed=False, brake_pressed=False, standstill=False, left_blinker=False, right_blinker=False,
    steer_angle_deg=0.0, lead_present=True, lead_drel=35.0, model_v_x=None, model_x=None,
    lead_vlead=11.2, lead_vrel=0.0, lead_yrel=0.1, lead_prob=0.95,
  )
  assert o_rel.reason != "queue_slow" and o_rel.cluster_speed_cap_mph is None
  icbm_src = (REPO_ROOT / "opendbc_repo/opendbc/sunnypilot/car/chrysler/icbm.py").read_text(encoding="utf-8")
  assert "_icbm_last_btn_counter" in icbm_src and "self.last_button_frame = last_button_frame" not in icbm_src
  # Zero synchronous /data reads on 100 Hz loops
  sd_src = (REPO_ROOT / "openpilot/selfdrive/selfdrived/selfdrived.py").read_text(encoding="utf-8")
  assert "PacificaAccAssist(poll_disk=False)" in sd_src and "read_ev_ramp_mode()" in sd_src
  ad_src = (REPO_ROOT / "openpilot/sunnypilot/selfdrive/controls/lib/pacifica_auto_distance.py").read_text(encoding="utf-8")
  assert "read_auto_distance_mode" not in ad_src.split("def update(", 1)[1]
  cruise_src = (REPO_ROOT / "openpilot/selfdrive/car/cruise.py").read_text(encoding="utf-8")
  assert "_last_engage_button_t" in cruise_src

  # 8b. Companion Auto Gap toggle tile & API endpoint check
  comp_src = (REPO_ROOT / "openpilot/sunnypilot/selfdrive/controls/lib/pacifica_companion.py").read_text(encoding="utf-8")
  assert "togAutoDist" in comp_src and "auto_distance_mode" in comp_src and "write_auto_distance_mode" in comp_src
  comp_mod = _load_module(
    "pacifica_companion_autodist_test",
    REPO_ROOT / "openpilot/sunnypilot/selfdrive/controls/lib/pacifica_companion.py",
  )
  with tempfile.TemporaryDirectory() as td_c:
    td_cp = Path(td_c)
    ad_p = td_cp / "auto_distance_mode"
    st = comp_mod.CompanionState(
      sign_map_path=td_cp / "signs.json",
      clips_path=td_cp / "clips.json",
      ev_ramp_path=td_cp / "ev_mode",
      hybrid_hud_path=td_cp / "hud_mode",
      hybrid_shm_path=td_cp / "hud.json",
      auto_distance_path=ad_p,
    )
    assert st.get_live()["auto_distance_mode"] == "on"
    ad_mod.write_auto_distance_mode("off", ad_p)
    st.invalidate_cache("auto_distance")
    assert st.get_live()["auto_distance_mode"] == "off"

  # 8c. SLA Mode / Offset helpers + Garage bridge + drawer UI checks
  assert "togSlaMode" in comp_src and "togSlaOff" in comp_src and "togGarage" in comp_src
  assert "Tap to Open" in comp_src and "Tap to Close" in comp_src

  class _FakeParams:
    def __init__(self):
      self.data = {"SpeedLimitMode": 3, "SpeedLimitOffsetType": 1, "SpeedLimitValueOffset": 5}

    def get(self, k, return_default=False):
      return self.data.get(k)

    def put(self, k, v):
      self.data[k] = v

  fp = _FakeParams()
  assert comp_mod.read_sla_settings(params=fp) == ("assist", 5)
  assert comp_mod.read_sla_settings_full(params=fp) == ("assist", 5, "mph")
  # Fix #4: percentage offset type (2) reports unit == "pct" instead of mislabeling as mph
  fp.data["SpeedLimitOffsetType"] = 2
  fp.data["SpeedLimitValueOffset"] = 10
  assert comp_mod.read_sla_settings_full(params=fp) == ("assist", 10, "pct")
  assert comp_mod.write_sla_settings(mode="warn", offset_mph=0, params=fp) == ("warn", 0)
  assert comp_mod.read_sla_settings_full(params=fp) == ("warn", 0, "mph")
  assert fp.data["SpeedLimitMode"] == 2 and fp.data["SpeedLimitOffsetType"] == 0 and fp.data["SpeedLimitValueOffset"] == 0
  assert comp_mod.write_sla_settings(mode="info", offset_mph=10, params=fp) == ("info", 10)
  assert comp_mod.read_sla_settings_full(params=fp) == ("info", 10, "mph")
  assert fp.data["SpeedLimitMode"] == 1 and fp.data["SpeedLimitOffsetType"] == 1 and fp.data["SpeedLimitValueOffset"] == 10
  # Fix #4 (round 2): Companion can write +10% percentage offset directly too
  assert comp_mod.write_sla_settings(offset_mph=10, offset_unit="pct", params=fp) == ("info", 10)
  assert comp_mod.read_sla_settings_full(params=fp) == ("info", 10, "pct")
  assert fp.data["SpeedLimitOffsetType"] == 2 and fp.data["SpeedLimitValueOffset"] == 10
  assert "sla_offset_unit" in comp_src and "Offset: +${ov}%" in comp_src and '"/api/garage"' in comp_src

  import json as _json
  import threading as _threading
  from http.server import BaseHTTPRequestHandler as _BRH, ThreadingHTTPServer as _THS

  garage_calls = []

  class _GarageMock(_BRH):
    def log_message(self, *_args):
      pass

    def _send(self, obj):
      raw = _json.dumps(obj).encode("utf-8")
      self.send_response(200)
      self.send_header("Content-Type", "application/json")
      self.send_header("Content-Length", str(len(raw)))
      self.end_headers()
      self.wfile.write(raw)

    def do_GET(self):
      garage_calls.append(("GET", self.path, self.headers.get("Authorization")))
      if self.path == "/api/car/nav":
        self._send({"ok": True, "nav_dest": {"id": "nav-42", "lat": 36.85, "lon": -76.28, "name": "Downtown"}})
        return
      self._send({"ok": True, "state": "closed", "detail": ""})

    def do_POST(self):
      ln = int(self.headers.get("Content-Length", "0"))
      body = _json.loads(self.rfile.read(ln).decode("utf-8")) if ln else {}
      garage_calls.append(("POST", self.path, body.get("action")))
      self._send({"ok": True, "action": "garage.open", "state": "open", "detail": ""})

  srv = _THS(("127.0.0.1", 0), _GarageMock)
  port = srv.server_address[1]
  th = _threading.Thread(target=srv.serve_forever, daemon=True)
  th.start()
  try:
    with tempfile.TemporaryDirectory() as td_g:
      cfg_p = Path(td_g) / "rio.json"
      cfg_p.write_text(_json.dumps({"hub_url": f"http://127.0.0.1:{port}", "token": "tok123", "proxy": "", "mode": "off"}))
      received_nav = []
      rt = comp_mod.RoadTripBridge(config_path=cfg_p, on_nav_fn=lambda d: received_nav.append(d))
      assert rt.garage_status() == {"ok": True, "state": "closed", "detail": ""}
      assert rt.garage_action("open")["state"] == "open"
      # Fix #2: poll_nav works even when mode == "off" and in Park, deduplicates by id, and persists across reboots!
      assert rt.poll_nav() is True
      assert rt.poll_nav() is False
      assert len(received_nav) == 1 and received_nav[0]["id"] == "nav-42"
      # Simulate comma four reboot (fresh RoadTripBridge instance) -> stale nav-42 must NOT be re-applied!
      received_after_reboot = []
      rt_reboot = comp_mod.RoadTripBridge(config_path=cfg_p, on_nav_fn=lambda d: received_after_reboot.append(d))
      assert rt_reboot.poll_nav() is False
      assert received_after_reboot == []
      # Deleting config file clears cached credentials in memory
      cfg_p.unlink()
      assert rt_reboot.is_configured() is False
      assert garage_calls == [
        ("GET", "/api/car/garage", "Bearer tok123"),
        ("POST", "/api/car/garage", "open"),
        ("GET", "/api/car/nav", "Bearer tok123"),
        ("GET", "/api/car/nav", "Bearer tok123"),
        ("GET", "/api/car/nav", "Bearer tok123"),
      ]
      loop_src = comp_src.split("def start_background_loop(", 2)[2]
      assert loop_src.index("self._load_config()") < loop_src.index("self.poll_nav()")
      assert loop_src.index("self.poll_nav()") < loop_src.index('if mode == "off":')
      # Idle poller reads hybrid_shm_path, TripTracker does not shave 2s idle dt, get_live doesn't extend WebRTC watchdog
      assert "idle_patch.update(_read_hybrid_shm_patch())" in comp_src
      assert "dt = min(3.5," in comp_src
      live_block = comp_src.split("def get_live(", 1)[1].split("def get_timeline(", 1)[0]
      assert "_webrtc_last_ping" not in live_block
      # Blinker mid-glide preserves already-latched predictive speed-limit drop
      slr_src_r3 = (REPO_ROOT / "openpilot/sunnypilot/selfdrive/controls/lib/speed_limit/speed_limit_resolver.py").read_text(encoding="utf-8")
      assert "blinker_on=(blinker_on and not glide_latched)" in slr_src_r3
  finally:
    srv.shutdown()
    srv.server_close()

  # 9. Verify RSA-1024 signature, CRC32, and version tag of rebuilt panda_h7.bin.signed
  fw = (REPO_ROOT / "panda/board/obj/panda_h7.bin.signed").read_bytes()
  sig = int.from_bytes(fw[-128:], "big")
  body = fw[:-128]
  assert struct.unpack_from("<I", body, 0)[0] == len(body)
  assert struct.unpack_from("<I", body, len(body) - 12)[0] == (zlib.crc32(body[:-12]) & 0xFFFFFFFF)
  assert body[-8:] == b"VERS\x02\x00\x00\x00"

  def _read_der(dat):
    ln = dat[1]
    off = 2
    if ln & 0x80:
      lb = ln & 0x7F
      ln = int.from_bytes(dat[off:off + lb], "big")
      off += lb
    return dat[off:off + ln], dat[off + ln:]

  pem = b"".join((REPO_ROOT / "panda/board/crypto/certs/debug").read_bytes().splitlines()[1:-1])
  der, _ = _read_der(base64.b64decode(pem))
  vals = []
  while der:
    v, der = _read_der(der)
    vals.append(int.from_bytes(v, "big"))
  _, rsa_n, rsa_e, _ = vals[:4]
  digest = hashlib.sha1(body[4:]).digest()
  assert pow(sig, rsa_e, rsa_n).to_bytes(128, "big") == (b"\x00\x01" + b"\xff" * 0x69 + b"\x00" + digest)


def test_round4_audit_regressions(env):
  import io
  import time
  import types

  # 1. controlsd.py gates StandstillAutoResume on sm.valid['radarState'] and sm.valid['longitudinalPlan']
  ctrl_src = (REPO_ROOT / "openpilot/selfdrive/controls/controlsd.py").read_text(encoding="utf-8")
  assert "radar_valid = bool(self.sm.valid['radarState'])" in ctrl_src
  assert "long_valid = bool(self.sm.valid['longitudinalPlan'])" in ctrl_src
  assert "should_stop=(not long_valid) or bool(self.sm['longitudinalPlan'].shouldStop)" in ctrl_src
  assert "lead_present=bool(radar_valid and lead.present)" in ctrl_src

  # 2. cruise.py & cruise_ext.py convert v_cruise_min (20 mph -> 32.2 kph) in imperial mode & keep long-held RES alive
  cruise_mod = _load_module(
    "openpilot.selfdrive.car.cruise",
    REPO_ROOT / "openpilot/selfdrive/car/cruise.py",
  )
  cp = types.SimpleNamespace(pcmCruise=True)
  cp_sp = types.SimpleNamespace(pcmCruiseSpeed=False)
  vh = cruise_mod.VCruiseHelper(cp, cp_sp)
  vh.custom_acc_enabled = False
  vh.get_minimum_set_speed(is_metric=False)
  assert vh.v_cruise_min == 20 and abs(vh._min_v_cruise_kph(False) - 32.2) < 0.05

  # Non-5-mph decrement below 20 mph must floor at 32.2 kph (20 mph), NOT 20.0 kph (12.4 mph)
  Btn = cruise_mod.ButtonType
  def _cs(v_ego=9.0, avail=True, btns=()):
    return types.SimpleNamespace(
      vEgo=v_ego,
      gasPressed=False,
      cruiseState=types.SimpleNamespace(available=avail, speed=v_ego, speedCluster=v_ego, standstill=False),
      buttonEvents=[types.SimpleNamespace(pressed=p, type=types.SimpleNamespace(raw=t)) for t, p in btns],
    )

  # Engage via SET at 20 mph (8.94 m/s) -> v_cruise_kph = 32.2
  vh.update_v_cruise(_cs(8.94, btns=[(Btn.setCruise, True)]), enabled=False, is_metric=False)
  vh.update_v_cruise(_cs(8.94, btns=[(Btn.setCruise, False)]), enabled=True, is_metric=False)
  vh.update_v_cruise(_cs(8.94), enabled=True, is_metric=False)
  assert abs(vh.v_cruise_kph - 32.2) < 0.2, f"Expected ~32.2 kph, got {vh.v_cruise_kph}"
  # Press DECEL -> must stay floored at 32.2 kph
  vh.update_v_cruise(_cs(8.94, btns=[(Btn.decelCruise, True)]), enabled=True, is_metric=False)
  vh.update_v_cruise(_cs(8.94, btns=[(Btn.decelCruise, False)]), enabled=True, is_metric=False)
  assert abs(vh.v_cruise_kph - 32.2) < 0.05, f"Imperial non-5mph floor dropped below 20 mph: {vh.v_cruise_kph}"

  # SLA applying 15 mph (24.1 kph) in imperial mode must floor at 32.2 kph (20 mph)
  sla_enum = sys.modules["openpilot.cereal"].custom.LongitudinalPlanSP.SpeedLimit.AssistState
  vh.sla_state = sla_enum.active
  vh.prev_sla_state = sla_enum.disabled
  vh.has_speed_limit = True
  vh.speed_limit_final_last_kph = 24.1
  vh.update_speed_limit_assist_v_cruise_non_pcm()
  assert abs(vh.v_cruise_kph - 32.2) < 0.05, f"SLA imperial floor dropped below 20 mph: {vh.v_cruise_kph}"

  # Long-held RES (> 1.5 s) before release must restore last non-PCM cruise speed instead of snapping up
  vh2 = cruise_mod.VCruiseHelper(cp, cp_sp)
  vh2.custom_acc_enabled = True
  vh2.short_increment = 5
  vh2._last_non_pcm_v_cruise_kph = 67.6  # 42 mph
  vh2.v_cruise_kph = 51.5  # 32 mph
  vh2.update_v_cruise(_cs(14.0, btns=[(Btn.resumeCruise, True)]), enabled=False, is_metric=False)
  # Simulate RES held for 2.0 s before release
  vh2._last_engage_button_t = time.monotonic() - 2.5
  vh2.update_v_cruise(_cs(14.0), enabled=False, is_metric=False)  # timer > 0 refreshes timestamp!
  vh2.update_v_cruise(_cs(14.0, btns=[(Btn.resumeCruise, False)]), enabled=True, is_metric=False)
  vh2.update_v_cruise(_cs(14.0), enabled=True, is_metric=False)
  assert abs(vh2.v_cruise_kph - 67.6) < 0.05, f"Long-held RES failed to restore 67.6 kph: {vh2.v_cruise_kph}"

  # 3. _AgnosProgressTee delegates stdout attributes (__getattr__) and handles \r progress updates
  upd_src = (REPO_ROOT / "openpilot/system/updated/updated.py").read_text(encoding="utf-8")
  assert "def __getattr__(self, name: str):" in upd_src
  assert '_SPLIT_RE = re.compile(r"[\\r\\n]")' in upd_src
  class _FakeStdout(io.StringIO):
    encoding = "utf-8"
    def isatty(self): return False
  class _FakeP:
    def __init__(self): self.vals = []
    def put(self, k, v): self.vals.append((k, v))
  # Extract and test _AgnosProgressTee directly without importing full updated.py daemon deps
  tee_src = upd_src.split("class _AgnosProgressTee:", 1)[1].split("\n\ndef set_consistent_flag", 1)[0]
  ns = {"re": __import__("re"), "time": __import__("time"), "Params": object}
  exec("class _AgnosProgressTee:" + tee_src, ns)
  fp_upd = _FakeP()
  fs = _FakeStdout()
  tee = ns["_AgnosProgressTee"](fs, fp_upd)
  assert tee.encoding == "utf-8" and tee.isatty() is False
  tee.write("Installing system_a: 42%\rInstalling system_a: 85%\rInstalling system_a: 100%\r")
  assert ("UpdaterState", "agnos system_a 42%") in fp_upd.vals
  assert ("UpdaterState", "agnos system_a 85%") not in fp_upd.vals  # 0.4 s throttle suppresses rapid intermediate writes
  assert ("UpdaterState", "agnos system_a 100%") in fp_upd.vals  # 100% always flushes immediately

  # 4. _read_hybrid_shm_patch clears engine_rpm and brake_pad on stale SHM
  comp_src = (REPO_ROOT / "openpilot/sunnypilot/selfdrive/controls/lib/pacifica_companion.py").read_text(encoding="utf-8")
  shm_block = comp_src.split("def _read_hybrid_shm_patch(", 1)[1].split("calib_seen_once", 1)[0]
  stale_tail = shm_block.split("except Exception:", 1)[1]
  assert '"engine_rpm": 0' in stale_tail and '"brake_pad": False' in stale_tail

  # 5. vision_ai.js re-checks this.enabled after awaits; nav_engine.js has lookahead recovery + fetch timeout
  vis_js = (REPO_ROOT / "openpilot/sunnypilot/selfdrive/controls/lib/static/vision_ai.js").read_text(encoding="utf-8")
  assert vis_js.count("if (!this.enabled) return;") >= 4
  nav_js = (REPO_ROOT / "openpilot/sunnypilot/selfdrive/controls/lib/static/nav_engine.js").read_text(encoding="utf-8")
  assert "AbortSignal.timeout" in nav_js and "_minDistToStepM" in nav_js and "maxScan" in nav_js


def test_round5_audit_regressions(env):
  import subprocess
  import tempfile
  import time

  # 1. TomTom route corridor retries after transient calculateRoute failure once backoff expires
  tt_mod = _load_module(
    "tomtom_r5_mod",
    REPO_ROOT / "openpilot/sunnypilot/selfdrive/controls/lib/speed_limit/tomtom_speed_limit.py",
  )
  dest_pt = (36.8600, -76.1800)
  cl = tt_mod.TomTomSpeedLimitClient(enabled=False, nav_dest_fn=lambda: dest_pt)
  cl.api_key = "test-key"
  cl._maybe_update_route_state(100.0, 36.8500, -76.2000)
  assert cl._pending_route_req is not None
  # Simulate worker popping request and failing with 30 s backoff
  cl._pending_route_req = None
  cl._route_fetch_in_flight = False
  cl._route_backoff_until_mono = 130.0
  assert cl._route_map is None
  # During backoff: must NOT re-queue
  cl._maybe_update_route_state(115.0, 36.8510, -76.1980)
  assert cl._pending_route_req is None
  # After backoff + cooldown: MUST re-queue even though destination didn't change!
  cl._maybe_update_route_state(131.0, 36.8520, -76.1950)
  assert cl._pending_route_req is not None, "TomTom route fetch must retry after transient failure"

  # 2. SoftwareUpdateManager resets state to "idle" when shifted out of Park after start_async_update()
  comp_mod = _load_module(
    "openpilot.sunnypilot.selfdrive.controls.lib.pacifica_companion",
    REPO_ROOT / "openpilot/sunnypilot/selfdrive/controls/lib/pacifica_companion.py",
  )
  with tempfile.TemporaryDirectory() as td:
    repo = Path(td)
    (repo / "prebuilt").write_text("ok")
    parked = [True]
    u = comp_mod.SoftwareUpdateManager(
      repo_dir=repo, is_parked_fn=lambda: parked[0],
      run_cmd=lambda cmd, timeout=15: subprocess.CompletedProcess([], 0, "", ""),
      reboot_fn=lambda: None,
    )
    u._set_status(state="checking", message="Checking GitHub...")
    parked[0] = False
    st = u.check_and_update(manual=True)
    assert st["state"] == "idle" and st["error"] == "Shift to PARK first", f"Wedged state: {st}"

    # 3. _COMPILED_EXTS rejects .pyx/.rs/Cargo.toml changes
    OLD_SHA = "1" * 40
    NEW_SHA = "2" * 40
    for bad_file in ("openpilot/foo/bar.pyx", "tools/baz/lib.rs", "tools/baz/Cargo.toml"):
      def _run_bad(cmd, timeout=15, bf=bad_file):
        if "rev-parse" in cmd: return subprocess.CompletedProcess([], 0, OLD_SHA + "\n", "")
        if "ls-remote" in cmd: return subprocess.CompletedProcess([], 0, f"{NEW_SHA}\trefs/heads/pacifica-mici\n", "")
        if "diff" in cmd: return subprocess.CompletedProcess([], 0, bf + "\n", "")
        return subprocess.CompletedProcess([], 0, "", "")
      ub = comp_mod.SoftwareUpdateManager(repo_dir=repo, is_parked_fn=lambda: True, run_cmd=_run_bad, reboot_fn=lambda: None)
      stb = ub.check_and_update(manual=True)
      assert stb["state"] == "error" and "compiled file changed" in stb["error"], f"Did not block {bad_file}: {stb}"

  # 4. TripTracker ignores Level 2 charging (kw < -0.5 in Park with v_mph == 0)
  tt = comp_mod.TripTracker()
  tt.update({"gear": "P", "v_ego_mph": 0.0, "engine_rpm": 0, "hv_kw": -6.6, "brake_pad": False}, now_t=100.0)
  tt.update({"gear": "P", "v_ego_mph": 0.0, "engine_rpm": 0, "hv_kw": -6.6, "brake_pad": False}, now_t=102.0)
  assert tt.regen_s == 0.0 and tt.regen_wh == 0.0, f"Charging in Park counted as regen: {tt.regen_wh}"
  tt.update({"gear": "D", "v_ego_mph": 30.0, "engine_rpm": 0, "hv_kw": -15.0, "brake_pad": False}, now_t=104.0)
  assert tt.regen_s > 0.0 and tt.regen_wh > 0.0

  # 5. _telemetry_poller preserves v_ego_ms across non-updated carState ticks; syncNavDestination & startStream race guards
  comp_src = (REPO_ROOT / "openpilot/sunnypilot/selfdrive/controls/lib/pacifica_companion.py").read_text(encoding="utf-8")
  assert 'v_ego_ms = float(sm["carState"].vEgo) if sm.recv_frame["carState"] > 0 else 0.0' in comp_src
  assert "let navFetchingKey = '';" in comp_src and "const isStale = () => (pc !== conn || document.hidden || streamUserStopped);" in comp_src

  # 6. PacificaAutoDistance clears mid-pulse state when mode toggles to "off"
  ad_mod = _load_module(
    "pacifica_auto_distance_r5",
    REPO_ROOT / "openpilot/sunnypilot/selfdrive/controls/lib/pacifica_auto_distance.py",
  )
  ad = ad_mod.PacificaAutoDistance(dt=0.01, bg_poll=False)
  ad.mode = "on"
  ad._engaged_s = 5.0
  ad._band_bar = 2
  ad._pulse_rem_s = 0.12
  ad._pulse_dir = 1
  ad._awaiting_feedback = True
  ad._bars_before_pulse = 1
  ad.mode = "off"
  out = ad.update(acc_enabled=True, v_ego_ms=30.0, current_bars=1)
  assert out.dist_inc is False and out.dist_dec is False
  assert ad._pulse_rem_s == 0.0 and ad._pulse_dir == 0 and ad._awaiting_feedback is False and ad._bars_before_pulse is None


def test_round6_audit_regressions(env):
  import os
  import subprocess
  import tempfile

  # 1. selfdrived drains can_sock via drain_sock_raw during init/passive, filters 0x108 FCA SNA (0xFFFF), and latches assist_reason
  sd_src = (REPO_ROOT / "openpilot/selfdrive/selfdrived/selfdrived.py").read_text(encoding="utf-8")
  assert "messaging.drain_sock_raw(self.can_sock)" in sd_src
  assert sd_src.index("messaging.drain_sock_raw(self.can_sock)") < sd_src.index("if not self.initialized:")
  assert "if raw_rpm < 0xFFFE and raw_rpm <= 9000:" in sd_src
  assert 'if cur_reason in ("red_light_coast", "lead_vanished_stop"):' in sd_src
  assert "self._assist_reason_latch_until = now_t + 1.8" in sd_src

  # 2. SoftwareUpdateManager invalidates /data/safe_staging/finalized/.overlay_consistent on fast-forward
  comp_mod = _load_module(
    "openpilot.sunnypilot.selfdrive.controls.lib.pacifica_companion",
    REPO_ROOT / "openpilot/sunnypilot/selfdrive/controls/lib/pacifica_companion.py",
  )
  OLD_SHA = "1" * 40
  NEW_SHA = "2" * 40
  with tempfile.TemporaryDirectory() as td:
    td_p = Path(td)
    repo = td_p / "repo"
    repo.mkdir()
    (repo / "prebuilt").write_text("ok")
    (repo / "a.py").write_text("x = 1\n")
    staging = td_p / "staging"
    fin = staging / "finalized"
    fin.mkdir(parents=True)
    cons_flag = fin / ".overlay_consistent"
    cons_flag.write_text("")
    old_env = os.environ.get("UPDATER_STAGING_ROOT")
    os.environ["UPDATER_STAGING_ROOT"] = str(staging)
    try:
      def _run_ok(cmd, timeout=15):
        if "rev-parse" in cmd: return subprocess.CompletedProcess([], 0, OLD_SHA + "\n", "")
        if "ls-remote" in cmd: return subprocess.CompletedProcess([], 0, f"{NEW_SHA}\trefs/heads/pacifica-mici\n", "")
        if "diff" in cmd: return subprocess.CompletedProcess([], 0, "a.py\n", "")
        return subprocess.CompletedProcess([], 0, "", "")
      reboots = []
      u = comp_mod.SoftwareUpdateManager(repo_dir=repo, is_parked_fn=lambda: True, run_cmd=_run_ok, reboot_fn=lambda: reboots.append(1))
      st = u.check_and_update(manual=True)
      assert st["state"] == "rebooting" and len(reboots) == 1
      assert not cons_flag.exists(), "Stale finalized .overlay_consistent must be invalidated after Companion merge"
    finally:
      if old_env is None:
        os.environ.pop("UPDATER_STAGING_ROOT", None)
      else:
        os.environ["UPDATER_STAGING_ROOT"] = old_env

  # 3. Feature interference chaos: HighwaySpeedCountdown upward transition hands off cleanly to EV Smooth Ramp once vCruise syncs
  cd_mod = _load_module(
    "pacifica_sla_cd_r6",
    REPO_ROOT / "openpilot/sunnypilot/selfdrive/controls/lib/speed_limit/pacifica_sla_countdown.py",
  )
  with tempfile.TemporaryDirectory() as td:
    now = [200.0]
    cd = cd_mod.HighwaySpeedCountdown(
      countdown_path=Path(td) / "cd.json",
      cancel_path=Path(td) / "cancel",
      clock_fn=lambda: now[0],
      countdown_duration_s=3.0,
    )
    # 55 -> 70 mph highway increase
    cd.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=55, physical_cluster_mph=55, raw_limit_mph=65.0, target_mph=70)
    now[0] += 0.6
    out = cd.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=55, physical_cluster_mph=55, raw_limit_mph=65.0, target_mph=70)
    assert out.state == "counting"
    now[0] += 3.1
    out = cd.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=55, physical_cluster_mph=55, raw_limit_mph=65.0, target_mph=70)
    assert out.state == "applying" and out.sync_sla_active is True
    # VCruiseHelper latches 70 mph while EV Smooth Ramp deliberately holds physical dash at 60 mph in Zone 2 for 8 s (> APPLY_STALL_S)!
    now[0] += 0.2
    out = cd.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=70, physical_cluster_mph=60, raw_limit_mph=65.0, target_mph=70)
    assert out.state == "applying" and out.sync_sla_active is False
    now[0] += 8.0
    out = cd.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=70, physical_cluster_mph=60, raw_limit_mph=65.0, target_mph=70)
    assert out.state == "applying" and cd.suppressed_target_mph is None, f"EV Ramp Zone 2 hold falsely stalled/suppressed: {out}, sup={cd.suppressed_target_mph}"
    # Even if held past APPLY_MAX_UP_S (25 s), exits cleanly to idle WITHOUT suppressing 70 mph or re-triggering countdown
    now[0] += 20.0
    out = cd.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=70, physical_cluster_mph=60, raw_limit_mph=65.0, target_mph=70)
    assert out.state == "idle" and cd.suppressed_target_mph is None and out.suppress_sla is False
    now[0] += 5.0
    out = cd.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=70, physical_cluster_mph=60, raw_limit_mph=65.0, target_mph=70)
    assert out.state == "idle" and cd.suppressed_target_mph is None

  # 4. Pre-NTP clock-jump safety in vdot_statewide.py
  vdot_mod = _load_module(
    "vdot_statewide_r6",
    REPO_ROOT / "openpilot/sunnypilot/selfdrive/controls/lib/speed_limit/vdot_statewide.py",
  )
  with tempfile.TemporaryDirectory() as td:
    idx = vdot_mod.StatewideVDOTIndex(cache_path=Path(td) / "missing.json.gz", auto_refresh=False)
    sample_seg = [55, "I-64", "64", 1, [[3685000, -7620000], [3686000, -7620000]]]
    idx.load_segments([sample_seg], updated_at=1_750_000_000)
    orig_time = vdot_mod.time.time
    try:
      # Boot before NTP (epoch 1970) -> loaded cache must NOT look stale
      vdot_mod.time.time = lambda: 1000.0
      assert idx.is_stale() is False
      # Once NTP syncs to 2027, a cache previously stamped with bogus 1970 epoch MUST look stale
      idx._updated_at = 500
      vdot_mod.time.time = lambda: 1_800_000_000.0
      assert idx.is_stale() is True
    finally:
      vdot_mod.time.time = orig_time

  # 5. 3D/AR stop-bar assist_reason strings, NaN guards, and primaryIdx lead-tag anchor
  rv_js = (REPO_ROOT / "openpilot/sunnypilot/selfdrive/controls/lib/static/reality_view.js").read_text(encoding="utf-8")
  ar_js = (REPO_ROOT / "openpilot/sunnypilot/selfdrive/controls/lib/static/ar_view.js").read_text(encoding="utf-8")
  for js_txt in (rv_js, ar_js):
    assert "assistReason === 'red_light_coast'" in js_txt
    assert "assistReason === 'lead_vanished_stop'" in js_txt
    assert "Number.isFinite(rawV)" in js_txt
  assert "this.leadPool[primaryIdx]" in rv_js


def test_round7_audit_regressions(env):
  import math
  import tempfile

  # 1. NaN/Inf fuzzing on PacificaAccAssist EV-ramp EMA never poisons _ev_power_kw_filt
  acc_mod = _load_module(
    "pacifica_acc_assist_r7",
    REPO_ROOT / "openpilot/sunnypilot/selfdrive/controls/lib/pacifica_acc_assist.py",
  )
  a = acc_mod.PacificaAccAssist(dt=0.05)
  a.ev_ramp_mode = "on"
  for bad_kw in (float("inf"), float("-inf"), float("nan"), 1e9):
    a.update_step(
      enabled=True, is_metric=False, v_ego=15.0, v_target_mph=55, v_cluster_mph=35,
      gas_pressed=False, brake_pressed=False, standstill=False,
      left_blinker=False, right_blinker=False, steer_angle_deg=0.0,
      lead_present=False, lead_drel=999.0, model_v_x=None, model_x=None,
      hv_power_kw=bad_kw, engine_rpm=0, ev_soc_pct=50,
    )
    assert math.isfinite(a._ev_power_kw_filt), f"EMA poisoned by {bad_kw}: {a._ev_power_kw_filt}"
  assert a._ev_power_kw_filt <= 250.0

  # 2. NaN/±Inf GPS and speed limit fuzzing on vdot_overrides never raises ValueError or returns NaN
  vdot_ov = _load_module(
    "vdot_overrides_r7",
    REPO_ROOT / "openpilot/sunnypilot/selfdrive/controls/lib/speed_limit/vdot_overrides.py",
  )
  with tempfile.TemporaryDirectory() as td:
    p_empty = Path(td) / "none.json"
    for bad_lat, bad_lon, bad_osm in (
      (float("inf"), -76.2, 20.0),
      (float("-inf"), -76.2, 20.0),
      (float("nan"), -76.2, 20.0),
      (36.85, float("inf"), 20.0),
      (36.85, -76.2, float("nan")),
      (36.85, -76.2, float("inf")),
    ):
      assert vdot_ov.lookup_personal_sign_entry(bad_lat, bad_lon, path=p_empty) is None
      res = vdot_ov.apply_vdot_speed_limit_override(bad_lat, bad_lon, "I-64", bad_osm, personal_map_path=p_empty)
      assert math.isfinite(res), f"Non-finite speed limit returned: {res}"

  # 3. assist_reason stop strings + AudioChimes unlock/parked guard + VisionAI retry backoff + monotonic SpeedTimeline
  comp_src = (REPO_ROOT / "openpilot/sunnypilot/selfdrive/controls/lib/pacifica_companion.py").read_text(encoding="utf-8")
  chimes_js = (REPO_ROOT / "openpilot/sunnypilot/selfdrive/controls/lib/static/audio_chimes.js").read_text(encoding="utf-8")
  vis_js = (REPO_ROOT / "openpilot/sunnypilot/selfdrive/controls/lib/static/vision_ai.js").read_text(encoding="utf-8")
  for txt in (comp_src, chimes_js, vis_js):
    assert "red_light_coast" in txt and "lead_vanished_stop" in txt
  assert "unlockOnGesture" in comp_src and "const isParked =" in chimes_js
  assert "_nextRetryAt" in vis_js and "_detectorFailed" not in vis_js
  assert "t_now = time.monotonic() if now_epoch is None else float(now_epoch)" in comp_src


def test_local_sla_and_engage_speed_limit_adoption(env):
  import types

  cruise_mod = _load_module(
    "openpilot.selfdrive.car.cruise",
    REPO_ROOT / "openpilot/selfdrive/car/cruise.py",
  )
  CP = types.SimpleNamespace(pcmCruise=True)
  CP_SP = types.SimpleNamespace(pcmCruiseSpeed=False)
  BT = env.ButtonType
  AssistState = env.AssistState

  def make_cs(v_ego_mph, set_mph=None, events=(), steer_deg=0.0, blink_l=False, blink_r=False):
    v_set = (v_ego_mph if set_mph is None else set_mph) * MPH_TO_MS
    return types.SimpleNamespace(
      cruiseState=types.SimpleNamespace(available=True, speed=v_set, speedCluster=v_set, standstill=False),
      buttonEvents=[types.SimpleNamespace(type=t, pressed=p) for t, p in events],
      gasPressed=False,
      vEgo=v_ego_mph * MPH_TO_MS,
      steeringAngleDeg=steer_deg,
      leftBlinker=blink_l,
      rightBlinker=blink_r,
    )

  def make_lpsp(raw_mph, final_mph=None, valid=True):
    fin = raw_mph if final_mph is None else final_mph
    return types.SimpleNamespace(
      speedLimit=types.SimpleNamespace(
        resolver=types.SimpleNamespace(
          speedLimitValid=valid,
          speedLimitLastValid=valid,
          speedLimit=raw_mph * MPH_TO_MS if valid else 0.0,
          speedLimitFinal=fin * MPH_TO_MS if valid else 0.0,
          speedLimitFinalLast=fin * MPH_TO_MS if valid else 0.0,
        ),
        assist=types.SimpleNamespace(state=AssistState.inactive),
      )
    )

  def to_mph(h):
    return round(h.v_cruise_kph * KPH_TO_MS * MS_TO_MPH)

  # 1. Turning onto a 45 mph road (target 50 mph w/ +10%) at 22 mph and tapping SET -> jumps straight to 50 mph!
  h = cruise_mod.VCruiseHelper(CP, CP_SP)
  h.sla_assist_mode = True
  h.update_speed_limit_assist(False, make_lpsp(45.0, 50.0, valid=True))
  h.update_v_cruise(make_cs(22), enabled=False, is_metric=False)
  h.update_v_cruise(make_cs(22, events=[(BT.decelCruise, True)]), enabled=True, is_metric=False)
  h.update_v_cruise(make_cs(22, events=[(BT.decelCruise, False)]), enabled=True, is_metric=False)
  h.update_v_cruise(make_cs(22), enabled=True, is_metric=False)
  assert to_mph(h) == 50, f"Expected 1-tap SET on 45 mph road to adopt 50 mph, got {to_mph(h)}"

  # 2. First-engage RES on 45 mph road at 20 mph -> ALSO adopts 50 mph!
  h_res1 = cruise_mod.VCruiseHelper(CP, CP_SP)
  h_res1.sla_assist_mode = True
  h_res1.update_speed_limit_assist(False, make_lpsp(45.0, 50.0, valid=True))
  h_res1.update_v_cruise(make_cs(20), enabled=False, is_metric=False)
  h_res1.update_v_cruise(make_cs(20, events=[(BT.resumeCruise, True)]), enabled=True, is_metric=False)
  h_res1.update_v_cruise(make_cs(20, events=[(BT.resumeCruise, False)]), enabled=True, is_metric=False)
  h_res1.update_v_cruise(make_cs(20), enabled=True, is_metric=False)
  assert to_mph(h_res1) == 50, f"Expected first-engage RES on 45 mph road to adopt 50 mph, got {to_mph(h_res1)}"

  # 3. Same road RES preserves manual trim (42 mph), while entering a NEW road (35 mph -> 39) adopts new limit
  h_res1.v_cruise_kph = 42.0 * MPH_TO_MS * MS_TO_KPH
  h_res1._last_non_pcm_v_cruise_kph = 42.0 * MPH_TO_MS * MS_TO_KPH
  h_res1.update_v_cruise(make_cs(15), enabled=False, is_metric=False)
  h_res1.update_v_cruise(make_cs(15, events=[(BT.resumeCruise, True)]), enabled=True, is_metric=False)
  h_res1.update_v_cruise(make_cs(15, events=[(BT.resumeCruise, False)]), enabled=True, is_metric=False)
  h_res1.update_v_cruise(make_cs(15), enabled=True, is_metric=False)
  assert to_mph(h_res1) == 42, f"Same-road RES must preserve manual 42 mph trim, got {to_mph(h_res1)}"
  # Now disengage and turn onto a 35 mph road (target 39 mph) -> RES adopts 39 mph!
  h_res1.update_speed_limit_assist(False, make_lpsp(35.0, 39.0, valid=True))
  h_res1.update_v_cruise(make_cs(20), enabled=False, is_metric=False)
  h_res1.update_v_cruise(make_cs(20, events=[(BT.resumeCruise, True)]), enabled=True, is_metric=False)
  h_res1.update_v_cruise(make_cs(20, events=[(BT.resumeCruise, False)]), enabled=True, is_metric=False)
  h_res1.update_v_cruise(make_cs(20), enabled=True, is_metric=False)
  assert to_mph(h_res1) == 39, f"New-road RES must adopt 39 mph, got {to_mph(h_res1)}"

  # 4. Mid-turn (steer > 35 deg), blinker ON, <25 mph road (15.5 mph OSM glitch), or Assist OFF -> safe fallback to 25 mph
  for case_name, kw, raw_lim, fin_lim, assist_on in [
    ("mid_turn", {"steer_deg": 45.0}, 45.0, 50.0, True),
    ("blinker", {"blink_l": True}, 45.0, 50.0, True),
    ("sub25_osm", {}, 15.5, 17.0, True),
    ("assist_off", {}, 45.0, 50.0, False),
  ]:
    hx = cruise_mod.VCruiseHelper(CP, CP_SP)
    hx.sla_assist_mode = assist_on
    hx.update_speed_limit_assist(False, make_lpsp(raw_lim, fin_lim, valid=True))
    hx.update_v_cruise(make_cs(22, **kw), enabled=False, is_metric=False)
    hx.update_v_cruise(make_cs(22, events=[(BT.decelCruise, True)], **kw), enabled=True, is_metric=False)
    hx.update_v_cruise(make_cs(22, events=[(BT.decelCruise, False)], **kw), enabled=True, is_metric=False)
    hx.update_v_cruise(make_cs(22, **kw), enabled=True, is_metric=False)
    assert to_mph(hx) == 25, f"{case_name} should fall back to 25 mph, got {to_mph(hx)}"

  # 5. SpeedLimitResolver never uses raw OSM speedLimit or speedLimitAhead (only roadName -> Personal/TomTom/VDOT)
  slr_src = (REPO_ROOT / "openpilot/sunnypilot/selfdrive/controls/lib/speed_limit/speed_limit_resolver.py").read_text(encoding="utf-8")
  assert "self.limit_solutions[SpeedLimitSource.map] = next_speed_limit" not in slr_src
  assert "map_data.speedLimit if map_data.speedLimitValid" not in slr_src
  assert "map_data.speedLimitAhead if map_data.speedLimitAheadValid" not in slr_src
  import time
  slr_mod = _load_module(
    "slr_no_osm_test",
    REPO_ROOT / "openpilot/sunnypilot/selfdrive/controls/lib/speed_limit/speed_limit_resolver.py",
  )
  res_no_osm = slr_mod.SpeedLimitResolver()
  res_no_osm.v_ego = 20.0
  res_no_osm._tomtom_client = None
  res_no_osm._vdot_index = None
  sm_osm_only = {
    "carState": types.SimpleNamespace(leftBlinker=False, rightBlinker=False, vEgo=20.0),
    "carStateSP": types.SimpleNamespace(speedLimit=0.0),
    res_no_osm._gps_location_service: types.SimpleNamespace(
      hasFix=True, unixTimestampMillis=int(time.time() * 1000),
      latitude=36.8400, longitude=-76.1500, bearingDeg=90.0,
    ),
    "liveMapDataSP": types.SimpleNamespace(
      speedLimit=15.5 * MPH_TO_MS, speedLimitValid=True,
      speedLimitAhead=15.5 * MPH_TO_MS, speedLimitAheadValid=True, speedLimitAheadDistance=20.0,
      roadName="South Plaza Trail",
    ),
  }
  res_no_osm._get_from_map_data(sm_osm_only)
  assert res_no_osm.limit_solutions[slr_mod.SpeedLimitSource.map] == 0.0, "Raw OSM speed limit must never leak into SpeedLimitResolver!"


def test_v6_bookmark_forcedecel_and_cancel_burst_safety(env):
  import types

  # 1. Companion auto V6-start bookmark does NOT publish cereal userBookmark, and manual bookmark sets valid=True
  comp_src = (REPO_ROOT / "openpilot/sunnypilot/selfdrive/controls/lib/pacifica_companion.py").read_text(encoding="utf-8")
  assert 'msg = messaging.new_message("userBookmark", valid=True)' in comp_src
  assert 'self.add_bookmark(note=f"v6_start:{v6_ev[\'cause\']}", publish_cereal=False)' in comp_src

  # 2. selfdrived ignores userBookmark validity so a bookmark can never trigger a permanent commIssue
  sd_src = (REPO_ROOT / "openpilot/selfdrive/selfdrived/selfdrived.py").read_text(encoding="utf-8")
  assert "ignore_valid=ignore + ['userBookmark']" in sd_src

  # 3. LongitudinalPlannerSP holds v_cruise_cluster on stock-ACC forceDecel (never passes v_cruise=0.0 into ICBM)
  lp_src = (REPO_ROOT / "openpilot/sunnypilot/selfdrive/controls/lib/longitudinal_planner.py").read_text(encoding="utf-8")
  assert "if not self.openpilot_longitudinal and v_cruise <= 0.0 and v_cruise_cluster > 0.0:" in lp_src

  # 4. ICBM refuses to command decrease when LP_SP.vTarget == 0.0 (e.g. forceDecel / uninitialized)
  icbm_ctrl_src = (
    REPO_ROOT / "openpilot/sunnypilot/selfdrive/car/intelligent_cruise_button_management/controller.py"
  ).read_text(encoding="utf-8")
  assert "if LP_SP.vTarget < (self.v_cruise_min * ms_conv * 0.5):" in icbm_ctrl_src

  # 5. Chrysler CarController gates cancel on CAN counter guard and caps continuous cancel bursts
  cc_src = (REPO_ROOT / "opendbc_repo/opendbc/car/chrysler/carcontroller.py").read_text(encoding="utf-8")
  assert "self._cancel_burst_count >= 8" in cc_src
  assert "self.frame >= self._cancel_backoff_until_frame" in cc_src
  assert "and CS.button_counter != self._last_tx_btn_counter" in cc_src

  # 6. mici HUD wakes screen from OnroadScreenOff when 3-2-1 countdown is active (and stays pure ASCII)
  hud_src = (REPO_ROOT / "openpilot/selfdrive/ui/sunnypilot/mici/onroad/hud_renderer.py").read_text(encoding="utf-8")
  assert all(ord(c) < 128 for c in hud_src), "hud_renderer.py must remain pure ASCII"
  assert "ui_state.reset_onroad_sleep_timer()" in hud_src

  # 7. Expressway merge (25 -> 61 mph while accelerating on gas / vEgo > vCruise+3) applies IMMEDIATELY (no 3.5 s lag)
  import tempfile
  cd_mod = _load_module(
    "pacifica_sla_cd_merge",
    REPO_ROOT / "openpilot/sunnypilot/selfdrive/controls/lib/speed_limit/pacifica_sla_countdown.py",
  )
  with tempfile.TemporaryDirectory() as td:
    now = [300.0]
    cd = cd_mod.HighwaySpeedCountdown(
      countdown_path=Path(td) / "cd.json",
      cancel_path=Path(td) / "cancel",
      clock_fn=lambda: now[0],
      countdown_duration_s=3.0,
    )
    out = cd.update(
      enabled=True, long_enabled=True, long_override=True,
      v_cruise_cluster_mph=25, physical_cluster_mph=25, v_ego_mph=47.6,
      raw_limit_mph=55.0, target_mph=61, blinking=True,
    )
    assert out.state == "applying" and out.sync_sla_active is True and round(out.target_v_ms * MS_TO_MPH) == 61
    # Curve active still blocks upward merge jump
    cd_c = cd_mod.HighwaySpeedCountdown(
      countdown_path=Path(td) / "cd2.json",
      cancel_path=Path(td) / "cancel2",
      clock_fn=lambda: now[0],
    )
    out_c = cd_c.update(
      enabled=True, long_enabled=True, long_override=True,
      v_cruise_cluster_mph=25, physical_cluster_mph=25, v_ego_mph=40.0,
      raw_limit_mph=55.0, target_mph=61, curve_active=True,
    )
    assert out_c.state == "idle"

  # 8. TomTom route-corridor pre-rise lookahead triggers ~3.5 s before entering faster speed zone
  tt_mod = _load_module(
    "tomtom_rise_mod",
    REPO_ROOT / "openpilot/sunnypilot/selfdrive/controls/lib/speed_limit/tomtom_speed_limit.py",
  )
  # Build a straight north route: 100 m @ 35 mph followed by 250 m @ 55 mph
  pts = [{"latitude": 36.8500 + i * 0.00045, "longitude": -76.2000} for i in range(8)]
  fake_route = {
    "routes": [{
      "legs": [{"points": pts}],
      "sections": [
        {"sectionType": "SPEED_LIMIT", "startPointIndex": 0, "endPointIndex": 2, "maxSpeedLimitInKmh": 56},
        {"sectionType": "SPEED_LIMIT", "startPointIndex": 2, "endPointIndex": 7, "maxSpeedLimitInKmh": 89},
      ],
    }]
  }
  rmap = tt_mod.parse_tomtom_route_speed_limits(fake_route, pts[-1]["latitude"], pts[-1]["longitude"])
  assert rmap is not None
  rise = rmap.lookup_upcoming_rise(pts[0]["latitude"], pts[0]["longitude"], 0.0)
  assert rise is not None and rise[0] == 55.0 and 50.0 <= rise[1] <= 120.0, f"Unexpected pre-rise: {rise}"


def test_auto_arm_acc_main(env):
  import sys
  import types

  # 1. Verify Panda H7 C safety rule gates ACC_OnOff on CHRYSLER_PACIFICA, 0x80, and !safety.acc_main_on
  ch_h = (REPO_ROOT / "opendbc_repo/opendbc/safety/modes/chrysler.h").read_text(encoding="utf-8")
  assert (
    "const bool is_acc_on = (safety_setup.chrysler_platform == CHRYSLER_PACIFICA) && "
    "(msg->data[0] == 0x80U) && ((msg->data[1] & 0x0FU) == 0U) && !safety.acc_main_on;"
  ) in ch_h
  assert "const bool allowed = is_cancel || is_acc_on ||" in ch_h

  # 2. Verify chryslercan.create_cruise_buttons sets ACC_OnOff only when acc_on=True
  class _FakePacker:
    def __init__(self, _dbc=None):
      self.calls = []
    def make_can_msg(self, name, bus, values):
      msg = (name, bus, dict(values))
      self.calls.append(msg)
      return msg

  # Build minimal opendbc stubs so chryslercan + carcontroller load cleanly in unit tests
  saved_mods = {}
  def _set_mod(name, mod):
    if name not in saved_mods:
      saved_mods[name] = sys.modules.get(name)
    sys.modules[name] = mod

  try:
    gear_ns = types.SimpleNamespace(park="park", reverse="reverse", neutral="neutral", drive="drive")
    send_btn_ns = types.SimpleNamespace(none=0, increase=1, decrease=2)
    structs_ns = types.SimpleNamespace(
      CarControl=types.SimpleNamespace(HUDControl=types.SimpleNamespace(VisualAlert=types.SimpleNamespace(ldw=1, steerRequired=2))),
      CarState=types.SimpleNamespace(GearShifter=gear_ns, ButtonEvent=types.SimpleNamespace(Type=env.ButtonType)),
      IntelligentCruiseButtonManagement=types.SimpleNamespace(SendButtonState=send_btn_ns),
    )
    od_can = types.ModuleType("opendbc.can")
    od_can.CANPacker = _FakePacker
    od_car = types.ModuleType("opendbc.car")
    od_car.Bus = types.SimpleNamespace(pt=0, cam=2)
    od_car.DT_CTRL = 0.01
    od_car.structs = structs_ns
    od_crc = types.ModuleType("opendbc.car.crc")
    od_crc.CRC8J1850 = [0] * 256
    od_lat = types.ModuleType("opendbc.car.lateral")
    od_lat.apply_meas_steer_torque_limits = lambda new, last, meas, params: new
    od_val = types.ModuleType("opendbc.car.chrysler.values")
    od_val.CUSW_CARS = {"CUSW_TEST"}
    od_val.RAM_CARS = {"RAM_TEST"}
    od_val.RAM_DT = {"RAM_TEST"}
    od_val.ChryslerFlags = types.SimpleNamespace(HIGHER_MIN_STEERING_SPEED=1)
    class _CCParams:
      STEER_STEP = 2
      STEER_MAX = 261
      def __init__(self, _cp): pass
    od_val.CarControllerParams = _CCParams
    od_if = types.ModuleType("opendbc.car.interfaces")
    class _CCBase:
      def __init__(self, dbc_names, CP, CP_SP):
        self.CP = CP
        self.CP_SP = CP_SP
        self.frame = 0
    od_if.CarControllerBase = _CCBase
    od_sp_ext = types.ModuleType("opendbc.sunnypilot.car.chrysler.carcontroller_ext")
    class _CCExt:
      def __init__(self, CP, CP_SP): pass
      @staticmethod
      def get_lkas_control_bit(self, CS, CC, cur): return cur
    od_sp_ext.CarControllerExt = _CCExt
    od_sp_icbm = types.ModuleType("opendbc.sunnypilot.car.chrysler.icbm")
    class _ICBMIf:
      def __init__(self, CP, CP_SP): pass
      @staticmethod
      def update_icbm(self, CS, CC_SP, packer, frame, last_btn): return []
    od_sp_icbm.IntelligentCruiseButtonManagementInterface = _ICBMIf
    od_sp_mads = types.ModuleType("opendbc.sunnypilot.car.chrysler.mads")
    class _MadsCC:
      def __init__(self): self.mads = types.SimpleNamespace(enable_mads=False, paused=False)
      @staticmethod
      def update_mads(self, CC, CC_SP, CS): pass
      @staticmethod
      def create_lkas_heartbit(packer, hb, mads): return ("LKAS_HEARTBIT", 0, {})
    od_sp_mads.MadsCarController = _MadsCC
    od_sp_val = types.ModuleType("opendbc.sunnypilot.car.chrysler.values_ext")
    od_sp_val.ChryslerFlagsSP = types.SimpleNamespace(NO_MIN_STEERING_SPEED=1)

    for nm, m in [
      ("opendbc", types.ModuleType("opendbc")),
      ("opendbc.can", od_can),
      ("opendbc.car", od_car),
      ("opendbc.car.crc", od_crc),
      ("opendbc.car.lateral", od_lat),
      ("opendbc.car.chrysler", types.ModuleType("opendbc.car.chrysler")),
      ("opendbc.car.chrysler.values", od_val),
      ("opendbc.car.interfaces", od_if),
      ("opendbc.sunnypilot", types.ModuleType("opendbc.sunnypilot")),
      ("opendbc.sunnypilot.car", types.ModuleType("opendbc.sunnypilot.car")),
      ("opendbc.sunnypilot.car.chrysler", types.ModuleType("opendbc.sunnypilot.car.chrysler")),
      ("opendbc.sunnypilot.car.chrysler.carcontroller_ext", od_sp_ext),
      ("opendbc.sunnypilot.car.chrysler.icbm", od_sp_icbm),
      ("opendbc.sunnypilot.car.chrysler.mads", od_sp_mads),
      ("opendbc.sunnypilot.car.chrysler.values_ext", od_sp_val),
    ]:
      _set_mod(nm, m)

    ccan_mod = _load_module("opendbc.car.chrysler.chryslercan", REPO_ROOT / "opendbc_repo/opendbc/car/chrysler/chryslercan.py")
    _set_mod("opendbc.car.chrysler.chryslercan", ccan_mod)
    sys.modules["opendbc.car.chrysler"].chryslercan = ccan_mod

    fp = _FakePacker()
    m_off = ccan_mod.create_cruise_buttons(fp, "CRUISE_BUTTONS", 3, 0)
    assert "ACC_OnOff" not in m_off[2]
    m_on = ccan_mod.create_cruise_buttons(fp, "CRUISE_BUTTONS", 3, 0, acc_on=True)
    assert m_on[2].get("ACC_OnOff") is True and m_on[2]["COUNTER"] == 3

    cc_mod = _load_module("pacifica_cc_auto_arm_test", REPO_ROOT / "opendbc_repo/opendbc/car/chrysler/carcontroller.py")

    def _make_cc_cs(gear="drive", available=False, enabled=False, faulted=False, non_adaptive=False, btn_ctr=0):
      class _Act:
        torque = 0.0
        torqueOutputCan = 0.0
        def as_builder(self): return self
      CC = types.SimpleNamespace(
        enabled=enabled, latActive=False,
        cruiseControl=types.SimpleNamespace(cancel=False, resume=False, override=False),
        hudControl=types.SimpleNamespace(visualAlert=0),
        actuators=_Act(),
      )
      CC_SP = types.SimpleNamespace(
        intelligentCruiseButtonManagement=types.SimpleNamespace(sendButton=send_btn_ns.none),
      )
      CS = types.SimpleNamespace(
        out=types.SimpleNamespace(
          gearShifter=gear,
          cruiseState=types.SimpleNamespace(available=available, enabled=enabled, nonAdaptive=non_adaptive),
          accFaulted=faulted,
          vEgo=5.0,
          steeringTorqueEps=0.0,
          buttonEvents=[],
        ),
        button_counter=btn_ctr,
        cruise_btns="CRUISE_BUTTONS",
        lkas_car_model=-1,
        auto_high_beam=0,
        lkas_heartbit=0,
        acc_distance_bars=1,
        manual_distance_pressed=False,
      )
      return CC, CC_SP, CS

    CP = types.SimpleNamespace(carFingerprint="CHRYSLER_PACIFICA_2020_HYBRID", flags=0, minSteerSpeed=0.0)
    CP_SP = types.SimpleNamespace(flags=0)
    ctrl = cc_mod.CarController({0: "chrysler_pacifica"}, CP, CP_SP)
    ctrl._auto_distance = None  # isolate Auto-Arm test

    # Park & Reverse never fire ACC_OnOff
    for i in range(250):
      CC, CC_SP, CS = _make_cc_cs(gear="park" if i < 125 else "reverse", btn_ctr=(i // 2) % 16)
      _, sends = ctrl.update(CC, CC_SP, CS, i * 10_000_000)
      assert not any(s[0] == "CRUISE_BUTTONS" and s[2].get("ACC_OnOff") for s in sends)

    # First 199 frames in Drive: still waiting for 2.0 s settle
    for i in range(199):
      CC, CC_SP, CS = _make_cc_cs(gear="drive", btn_ctr=(i // 2) % 16)
      _, sends = ctrl.update(CC, CC_SP, CS, 0)
      assert not any(s[0] == "CRUISE_BUTTONS" and s[2].get("ACC_OnOff") for s in sends)

    # Next 16 frames: attempt 1 fires ACC_OnOff pulses cleanly
    acc_on_sends = []
    for i in range(16):
      CC, CC_SP, CS = _make_cc_cs(gear="drive", btn_ctr=((200 + i) // 2) % 16)
      _, sends = ctrl.update(CC, CC_SP, CS, 0)
      acc_on_sends.extend([s for s in sends if s[0] == "CRUISE_BUTTONS" and s[2].get("ACC_OnOff")])
    assert len(acc_on_sends) == 2, f"Expected exact 2-frame ACC_OnOff pulse after 2.0 s in Drive, got {acc_on_sends}"

    # Once Chrysler acknowledges cruiseState.available=True, stop permanently — even if driver later turns ACC OFF!
    CC, CC_SP, CS = _make_cc_cs(gear="drive", available=True, btn_ctr=1)
    ctrl.update(CC, CC_SP, CS, 0)
    assert ctrl._acc_auto_arm_done is True
    for i in range(300):
      CC, CC_SP, CS = _make_cc_cs(gear="drive", available=False, btn_ctr=(i // 2) % 16)
      _, sends = ctrl.update(CC, CC_SP, CS, 0)
      assert not any(s[0] == "CRUISE_BUTTONS" and s[2].get("ACC_OnOff") for s in sends), "Must never fight manual ACC off!"

    # Max 2 attempts cap when ACC never responds (and never fires when accFaulted)
    ctrl2 = cc_mod.CarController({0: "chrysler_pacifica"}, CP, CP_SP)
    ctrl2._auto_distance = None
    for i in range(250):
      CC, CC_SP, CS = _make_cc_cs(gear="drive", faulted=True, btn_ctr=(i // 2) % 16)
      _, sends = ctrl2.update(CC, CC_SP, CS, 0)
      assert not any(s[0] == "CRUISE_BUTTONS" and s[2].get("ACC_OnOff") for s in sends)
    for i in range(600):
      CC, CC_SP, CS = _make_cc_cs(gear="drive", faulted=False, btn_ctr=(i // 2) % 16)
      ctrl2.update(CC, CC_SP, CS, 0)
    assert ctrl2._acc_arm_attempts == 2 and ctrl2._acc_auto_arm_done is True

    # RAM platform disables Auto-Arm
    CP_ram = types.SimpleNamespace(carFingerprint="RAM_TEST", flags=0, minSteerSpeed=0.0)
    ctrl_ram = cc_mod.CarController({0: "ram"}, CP_ram, CP_SP)
    assert ctrl_ram._acc_auto_arm_enabled is False and ctrl_ram._acc_auto_arm_done is True
  finally:
    for nm, old in saved_mods.items():
      if old is None:
        sys.modules.pop(nm, None)
      else:
        sys.modules[nm] = old


def main():
  env = _install_stubs()
  tests = [
    test_stale_speed_limit_expiration,
    test_chrysler_min_steer_hysteresis,
    test_highway_only_sla,
    lambda _env: test_curve_pre_saturation_logic(),
    lambda _env: test_exceptional_only_alerts(),
    lambda _env: test_vision_stopped_car_guard(),
    test_vdot_speed_limit_overrides,
    test_acc_five_mph_snap_and_increments,
    test_pacifica_acc_assist,
    lambda _env: test_standstill_auto_resume(),
    lambda _env: test_pacifica_companion_and_personal_signs(),
    lambda _env: test_software_updater(),
    lambda _env: test_roadtrip_bridge(),
    lambda _env: test_tomtom_route_speed_limits(),
    lambda _env: test_highway_sla_countdown(),
    test_audit_fixes_regressions,
    lambda _env: test_pacifica_auto_distance(),
    lambda _env: test_ondevice_chassis_health_fft(),
    test_round4_audit_regressions,
    test_round5_audit_regressions,
    test_round6_audit_regressions,
    test_round7_audit_regressions,
    test_local_sla_and_engage_speed_limit_adoption,
    test_v6_bookmark_forcedecel_and_cancel_burst_safety,
    test_auto_arm_acc_main,
  ]
  for fn in tests:
    fn(env)
    name = fn.__name__ if fn.__name__ != "<lambda>" else "inline_test"
    print(f"PASS: {name}")
  print("ALL PACIFICA-MICI REGRESSION TESTS PASSED!")


if __name__ == "__main__":
  main()
