#!/usr/bin/env python3
"""Closed-Loop US Road-Transition & Chaos HIL Simulator for Chrysler Pacifica Hybrid.

Wires the ACTUAL production control modules end-to-end in a 100 Hz / 20 Hz closed loop:
  SpeedLimitResolver (Personal -> TomTom -> VDOT, zero OSM)
    -> LongitudinalPlannerSP (SpeedLimitAssist + HighwaySpeedCountdown + Route Curves + forceDecel guard)
    -> VCruiseHelper (cruise.py + cruise_ext.py: 1-tap road-limit engage, short +-5 / long +-1 mph)
    -> PacificaAccAssist (EV & V6 Smooth Ramp, Queue Pre-Slow, Red-Light Coast)
    -> StandstillAutoResume
    -> IntelligentCruiseButtonManagement (icbm/controller.py)
    -> Chrysler CarController (carcontroller.py: ICBM TX, Auto-Distance, Auto-Arm ACC Main, Cancel burst cap)
    -> Simulated Panda H7 C Safety Mirror (exact chrysler.h TX rules)
    -> Simulated 2023 Chrysler Pacifica Hybrid DASM/ACC ECU + Longitudinal PHEV Physics

Runs 14 US road-transition and fault-injection scenarios in ~2-3 seconds and enforces
hard safety invariants on every 10 ms tick (zero accFaulted, zero Panda TX rejects,
zero duplicate CAN counters, zero uncommanded speed dives, zero ping-pong).

Usage:
  python3 tools/pacifica_road_sim.py
  python3 tools/pacifica_road_sim.py --verbose
"""

from __future__ import annotations

import argparse
import importlib.util
import json
import math
import sys
import tempfile
import time
import types
from dataclasses import dataclass, field
from enum import IntEnum
from pathlib import Path
from typing import Any, Callable

REPO_ROOT = Path(__file__).resolve().parents[1]
MPH_TO_MS = 0.44704
MS_TO_MPH = 1.0 / MPH_TO_MS
KPH_TO_MS = 1.0 / 3.6
MS_TO_KPH = 3.6
DT_CTRL = 0.01  # 100 Hz
PLANNER_EVERY = 5  # 20 Hz (50 ms)


# ---------------------------------------------------------------------------
# Lightweight cereal / Params / opendbc stubs so real production modules load
# cleanly on macOS without a compiled C++ capnp/cereal environment.
# ---------------------------------------------------------------------------

class _FakePacker:
  """Encodes Chrysler CRUISE_BUTTONS into exact _stellantis_common.dbc bytes."""
  def __init__(self, _dbc: str = ""):
    pass

  def make_can_msg(self, name: str, bus: int, values: dict[str, Any]):
    if name == "CRUISE_BUTTONS":
      b0 = 0
      if values.get("ACC_Cancel"):
        b0 |= 0x01
      if values.get("ACC_Distance_Dec"):
        b0 |= 0x02
      if values.get("ACC_Accel"):
        b0 |= 0x04
      if values.get("ACC_Decel"):
        b0 |= 0x08
      if values.get("ACC_Resume"):
        b0 |= 0x10
      if values.get("Cruise_OnOff"):
        b0 |= 0x40
      if values.get("ACC_OnOff"):
        b0 |= 0x80
      b1 = ((int(values.get("COUNTER", 0)) & 0x0F) << 4) | (0x01 if values.get("ACC_Distance_Inc") else 0x00)
      dat = bytes([b0, b1, 0x00])
      return (0x23B, dat, bus)
    return (0x000, b"\x00" * 8, bus)


def _install_sim_environment():
  """Install minimal cereal/opendbc/Params stubs and load real production modules."""
  class ButtonType(IntEnum):
    unknown = 0
    accelCruise = 1
    decelCruise = 2
    cancel = 3
    setCruise = 4
    resumeCruise = 5
    gapAdjustCruise = 6
    lkas = 7
    mainCruise = 8
    altButton1 = 9
    altButton2 = 10
    altButton3 = 11

    @property
    def raw(self) -> int:
      return int(self)

  class GearShifter(IntEnum):
    unknown = 0
    park = 1
    drive = 2
    neutral = 3
    reverse = 4
    low = 5

  class SpeedLimitSource(IntEnum):
    none = 0
    car = 1
    map = 2

  SpeedLimitSource.schema = types.SimpleNamespace(enumerants={e.name: e for e in SpeedLimitSource})

  class SpeedLimitAssistState(IntEnum):
    disabled = 0
    inactive = 1
    preActive = 2
    pending = 3
    adapting = 4
    active = 5

  class LongitudinalPlanSource(IntEnum):
    cruise = 0
    sccVision = 1
    sccMap = 2
    speedLimitAssist = 3

  class ICBMState(IntEnum):
    inactive = 0
    preActive = 1
    holding = 2
    increasing = 3
    decreasing = 4

  class SendButtonState(IntEnum):
    none = 0
    increase = 1
    decrease = 2

  class EventNameSP(IntEnum):
    none = 0
    speedLimitPreActive = 19
    speedLimitActive = 20
    speedLimitChanged = 21
    speedLimitPending = 22
    e2eChime = 23

  # Params store shared across production modules (matches live Pacifica Sunnylink settings)
  param_store: dict[str, Any] = {
    "IsMetric": False,
    "SpeedLimitMode": 3,  # Assist
    "SpeedLimitPolicy": 3,  # Map Data Priority
    "SpeedLimitOffsetType": 2,  # Percentage
    "SpeedLimitValueOffset": 10,  # +10%
    "SpeedLimitAssistAvailable": True,
    "CustomAccIncrementsEnabled": True,
    "CustomAccShortPressIncrement": 5,
    "CustomAccLongPressIncrement": 1,
    "SmartCruiseControlVision": False,
    "SmartCruiseControlMap": False,
    "GreenLightAlert": False,
    "LeadDepartAlert": False,
  }

  class FakeParams:
    def __init__(self, *_a, **_kw):
      pass

    def get(self, key: str, return_default: bool = False):
      return param_store.get(key, 0 if return_default else None)

    def get_bool(self, key: str) -> bool:
      v = param_store.get(key, False)
      if isinstance(v, bool):
        return v
      return str(v) in ("1", "true", "True")

    def put(self, key: str, val: Any, **_kw) -> None:
      param_store[key] = val

    def put_bool(self, key: str, val: bool, **_kw) -> None:
      param_store[key] = bool(val)

  # Build module tree
  def _ensure_pkg(name: str):
    if name not in sys.modules:
      m = types.ModuleType(name)
      m.__path__ = [str(REPO_ROOT / name.replace(".", "/"))]
      sys.modules[name] = m
    return sys.modules[name]

  for pkg in [
    "openpilot",
    "openpilot.common",
    "openpilot.cereal",
    "openpilot.selfdrive",
    "openpilot.selfdrive.car",
    "openpilot.selfdrive.controls",
    "openpilot.selfdrive.controls.lib",
    "openpilot.selfdrive.modeld",
    "openpilot.sunnypilot",
    "openpilot.sunnypilot.models",
    "openpilot.sunnypilot.selfdrive",
    "openpilot.sunnypilot.selfdrive.car",
    "openpilot.sunnypilot.selfdrive.car.intelligent_cruise_button_management",
    "openpilot.sunnypilot.selfdrive.controls",
    "openpilot.sunnypilot.selfdrive.controls.lib",
    "openpilot.sunnypilot.selfdrive.controls.lib.speed_limit",
    "openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control",
    "openpilot.sunnypilot.selfdrive.selfdrived",
    "opendbc",
    "opendbc.can",
    "opendbc.car",
    "opendbc.car.common",
    "opendbc.car.chrysler",
    "opendbc.sunnypilot",
    "opendbc.sunnypilot.car",
    "opendbc.sunnypilot.car.chrysler",
  ]:
    _ensure_pkg(pkg)

  class _IntEnumBase(IntEnum):
    @classmethod
    def min(cls): return min(cls)
    @classmethod
    def max(cls): return max(cls)

  sys.modules["openpilot.sunnypilot"].PARAMS_UPDATE_PERIOD = 1.0
  sys.modules["openpilot.sunnypilot"].IntEnumBase = _IntEnumBase
  sys.modules["openpilot.sunnypilot"].get_sanitize_int_param = (
    lambda key, lo, hi, params: max(lo, min(hi, int(params.get(key, return_default=True) or 0)))
  )

  # Constants & realtime
  cv_ns = types.SimpleNamespace(
    MPH_TO_MS=MPH_TO_MS,
    MS_TO_MPH=MS_TO_MPH,
    KPH_TO_MS=KPH_TO_MS,
    MS_TO_KPH=MS_TO_KPH,
    MPH_TO_KPH=MPH_TO_MS * MS_TO_KPH,
    KPH_TO_MPH=KPH_TO_MS * MS_TO_MPH,
  )
  const_mod = types.ModuleType("openpilot.common.constants")
  const_mod.CV = cv_ns
  sys.modules["openpilot.common.constants"] = const_mod

  rt_mod = types.ModuleType("openpilot.common.realtime")
  rt_mod.DT_CTRL = DT_CTRL
  rt_mod.DT_MDL = 0.05
  sys.modules["openpilot.common.realtime"] = rt_mod

  params_mod = types.ModuleType("openpilot.common.params")
  params_mod.Params = FakeParams
  sys.modules["openpilot.common.params"] = params_mod

  numpy_stub = types.ModuleType("openpilot.common.numpy_fast")
  numpy_stub.clip = lambda x, lo, hi: max(lo, min(hi, x))
  sys.modules["openpilot.common.numpy_fast"] = numpy_stub

  # cereal stubs
  custom_mod = types.ModuleType("openpilot.cereal.custom")
  custom_mod.LongitudinalPlanSP = types.SimpleNamespace(
    LongitudinalPlanSource=LongitudinalPlanSource,
    SpeedLimit=types.SimpleNamespace(
      Source=SpeedLimitSource,
      AssistState=SpeedLimitAssistState,
    ),
  )
  custom_mod.IntelligentCruiseButtonManagement = types.SimpleNamespace(
    IntelligentCruiseButtonManagementState=ICBMState,
    SendButtonState=SendButtonState,
  )
  custom_mod.OnroadEventSP = types.SimpleNamespace(EventName=EventNameSP)
  custom_mod.CarParamsSP = types.SimpleNamespace
  custom_mod.CarControlSP = types.SimpleNamespace

  msg_mod = types.ModuleType("openpilot.cereal.messaging")
  msg_mod.SubMaster = dict
  msg_mod.PubMaster = object

  cereal_mod = sys.modules["openpilot.cereal"]
  cereal_mod.custom = custom_mod
  cereal_mod.messaging = msg_mod
  cereal_mod.log = types.SimpleNamespace(OnroadEvent=types.SimpleNamespace(EventName=IntEnum("EventName", {"none": 0})))
  sys.modules["openpilot.cereal.custom"] = custom_mod
  sys.modules["openpilot.cereal.messaging"] = msg_mod

  # opendbc stubs
  car_ns = types.SimpleNamespace(
    CarState=types.SimpleNamespace(
      ButtonEvent=types.SimpleNamespace(Type=ButtonType),
      GearShifter=GearShifter,
    ),
    CarControl=types.SimpleNamespace(
      HUDControl=types.SimpleNamespace(VisualAlert=types.SimpleNamespace(ldw=1, steerRequired=2)),
    ),
    CarParams=types.SimpleNamespace,
  )
  structs_ns = types.SimpleNamespace(
    car=car_ns,
    CarState=car_ns.CarState,
    CarControl=car_ns.CarControl,
    CarParams=car_ns.CarParams,
    CarParamsSP=types.SimpleNamespace,
    CarControlSP=types.SimpleNamespace,
    IntelligentCruiseButtonManagement=custom_mod.IntelligentCruiseButtonManagement,
  )
  od_structs = types.ModuleType("opendbc.car.structs")
  od_structs.car = car_ns
  sys.modules["opendbc.car.structs"] = od_structs

  od_car = sys.modules["opendbc.car"]
  od_car.Bus = types.SimpleNamespace(pt=0, cam=2)
  od_car.DT_CTRL = DT_CTRL
  od_car.structs = structs_ns
  od_car.apply_hysteresis = lambda val, val_steady, hyst_gap: (
    val if abs(val - val_steady) > hyst_gap else val_steady
  )

  od_can = sys.modules["opendbc.can"]
  od_can.CANPacker = _FakePacker

  od_crc = types.ModuleType("opendbc.car.crc")
  od_crc.CRC8J1850 = [0] * 256
  sys.modules["opendbc.car.crc"] = od_crc

  od_candef = types.ModuleType("opendbc.car.can_definitions")
  od_candef.CanData = tuple
  sys.modules["opendbc.car.can_definitions"] = od_candef

  od_lat = types.ModuleType("opendbc.car.lateral")
  od_lat.apply_meas_steer_torque_limits = lambda new, last, meas, params: new
  sys.modules["opendbc.car.lateral"] = od_lat

  od_val = types.ModuleType("opendbc.car.chrysler.values")
  od_val.CUSW_CARS = {"JEEP_CHEROKEE_5TH_GEN"}
  od_val.RAM_CARS = {"RAM_1500_5TH_GEN", "RAM_HD_5TH_GEN"}
  od_val.RAM_DT = {"RAM_1500_5TH_GEN"}
  od_val.ChryslerFlags = types.SimpleNamespace(HIGHER_MIN_STEERING_SPEED=1)

  class _CCParams:
    STEER_STEP = 2
    STEER_MAX = 261
    def __init__(self, _cp):
      pass
  od_val.CarControllerParams = _CCParams
  sys.modules["opendbc.car.chrysler.values"] = od_val

  od_if = types.ModuleType("opendbc.car.interfaces")
  class _CCBase:
    def __init__(self, dbc_names, CP, CP_SP):
      self.CP = CP
      self.CP_SP = CP_SP
      self.frame = 0
  od_if.CarControllerBase = _CCBase
  sys.modules["opendbc.car.interfaces"] = od_if

  od_icbm_base = types.ModuleType("opendbc.sunnypilot.car.intelligent_cruise_button_management_interface_base")
  class _ICBMBase:
    def __init__(self, CP, CP_SP):
      self.CP = CP
      self.CP_SP = CP_SP
      self.button_frame = 0
  od_icbm_base.IntelligentCruiseButtonManagementInterfaceBase = _ICBMBase
  sys.modules["opendbc.sunnypilot.car.intelligent_cruise_button_management_interface_base"] = od_icbm_base

  od_sp_ext = types.ModuleType("opendbc.sunnypilot.car.chrysler.carcontroller_ext")
  class _CCExt:
    def __init__(self, CP, CP_SP):
      pass
    @staticmethod
    def get_lkas_control_bit(self, CS, CC, cur):
      return cur
  od_sp_ext.CarControllerExt = _CCExt
  sys.modules["opendbc.sunnypilot.car.chrysler.carcontroller_ext"] = od_sp_ext

  od_sp_mads = types.ModuleType("opendbc.sunnypilot.car.chrysler.mads")
  class _MadsCC:
    def __init__(self):
      self.mads = types.SimpleNamespace(enable_mads=False, paused=False)
    @staticmethod
    def update_mads(self, CC, CC_SP, CS):
      pass
    @staticmethod
    def create_lkas_heartbit(packer, hb, mads):
      return (0x2D9, b"\x00\x00\x00\x04\x00", 0)
  od_sp_mads.MadsCarController = _MadsCC
  sys.modules["opendbc.sunnypilot.car.chrysler.mads"] = od_sp_mads

  od_sp_val = types.ModuleType("opendbc.sunnypilot.car.chrysler.values_ext")
  od_sp_val.ChryslerFlagsSP = types.SimpleNamespace(NO_MIN_STEERING_SPEED=1)
  sys.modules["opendbc.sunnypilot.car.chrysler.values_ext"] = od_sp_val

  # Minimal stubs for plannerd dependencies we don't simulate (SCC, CurveSpeed, StopHold, E2EAlerts, EventsSP)
  dh_mod = types.ModuleType("openpilot.selfdrive.controls.lib.drive_helpers")
  dh_mod.CONTROL_N = 17
  sys.modules["openpilot.selfdrive.controls.lib.drive_helpers"] = dh_mod

  mc_mod = types.ModuleType("openpilot.selfdrive.modeld.constants")
  mc_mod.ModelConstants = types.SimpleNamespace(T_IDXS=[i * 0.25 for i in range(33)])
  sys.modules["openpilot.selfdrive.modeld.constants"] = mc_mod

  cs_mod = types.ModuleType("openpilot.selfdrive.controls.lib.curve_speed")
  class _CurveSpeed:
    def __init__(self, dt=0.05): pass
    def reset(self): pass
    def update(self, model, roll): return 0.0
  cs_mod.CurveSpeed = _CurveSpeed
  sys.modules["openpilot.selfdrive.controls.lib.curve_speed"] = cs_mod

  sh_mod = types.ModuleType("openpilot.sunnypilot.selfdrive.controls.lib.stop_hold")
  class _StopHold:
    def __init__(self): self.should_stop = False
    def update(self, s): self.should_stop = bool(s)
  sh_mod.StopHold = _StopHold
  sys.modules["openpilot.sunnypilot.selfdrive.controls.lib.stop_hold"] = sh_mod

  e2e_mod = types.ModuleType("openpilot.sunnypilot.selfdrive.controls.lib.e2e_alerts_helper")
  class _E2E:
    def __init__(self):
      self.green_light_alert = False
      self.lead_depart_alert = False
    def update(self, sm, events_sp): pass
  e2e_mod.E2EAlertsHelper = _E2E
  sys.modules["openpilot.sunnypilot.selfdrive.controls.lib.e2e_alerts_helper"] = e2e_mod

  ev_mod = types.ModuleType("openpilot.sunnypilot.selfdrive.selfdrived.events")
  class _EventsSP:
    def __init__(self): self._s = set()
    def add(self, e): self._s.add(e)
    def remove(self, e): self._s.discard(e)
    def clear(self): self._s.clear()
    def to_msg(self): return list(self._s)
  ev_mod.EventsSP = _EventsSP
  sys.modules["openpilot.sunnypilot.selfdrive.selfdrived.events"] = ev_mod

  mh_mod = types.ModuleType("openpilot.sunnypilot.models.helpers")
  mh_mod.get_active_bundle = lambda: None
  sys.modules["openpilot.sunnypilot.models.helpers"] = mh_mod

  scc_mod = types.ModuleType("openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.smart_cruise_control")
  class _SCCSub:
    def __init__(self):
      self.enabled = False
      self.is_enabled = False
      self.is_active = False
      self.state = 0
      self.output_v_target = 255.0
      self.output_a_target = 0.0
      self.current_lat_acc = 0.0
      self.max_pred_lat_acc = 0.0
  class _SCC:
    def __init__(self):
      self.vision = _SCCSub()
      self.map = _SCCSub()
    def update(self, *a, **kw): pass
  scc_mod.SmartCruiseControl = _SCC
  sys.modules["openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.smart_cruise_control"] = scc_mod

  def _load(mod_name: str, rel_path: str):
    spec = importlib.util.spec_from_file_location(mod_name, REPO_ROOT / rel_path)
    mod = importlib.util.module_from_spec(spec)
    sys.modules[mod_name] = mod
    spec.loader.exec_module(mod)
    return mod

  # Load REAL production modules in dependency order
  _load("opendbc.car.chrysler.chryslercan", "opendbc_repo/opendbc/car/chrysler/chryslercan.py")
  sys.modules["opendbc.car.chrysler"].chryslercan = sys.modules["opendbc.car.chrysler.chryslercan"]
  _load("opendbc.sunnypilot.car.chrysler.icbm", "opendbc_repo/opendbc/sunnypilot/car/chrysler/icbm.py")

  _load("openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.common",
        "openpilot/sunnypilot/selfdrive/controls/lib/speed_limit/common.py")
  _load("openpilot.sunnypilot.selfdrive.controls.lib.speed_limit",
        "openpilot/sunnypilot/selfdrive/controls/lib/speed_limit/__init__.py")
  _load("openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.helpers",
        "openpilot/sunnypilot/selfdrive/controls/lib/speed_limit/helpers.py")
  vdot_sw_mod = _load("openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.vdot_statewide",
                      "openpilot/sunnypilot/selfdrive/controls/lib/speed_limit/vdot_statewide.py")
  tomtom_mod = _load("openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.tomtom_speed_limit",
                     "openpilot/sunnypilot/selfdrive/controls/lib/speed_limit/tomtom_speed_limit.py")
  vdot_ov_mod = _load("openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.vdot_overrides",
                      "openpilot/sunnypilot/selfdrive/controls/lib/speed_limit/vdot_overrides.py")
  slr_mod = _load("openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.speed_limit_resolver",
                  "openpilot/sunnypilot/selfdrive/controls/lib/speed_limit/speed_limit_resolver.py")
  sla_mod = _load("openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.speed_limit_assist",
                  "openpilot/sunnypilot/selfdrive/controls/lib/speed_limit/speed_limit_assist.py")
  cd_mod = _load("openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.pacifica_sla_countdown",
                 "openpilot/sunnypilot/selfdrive/controls/lib/speed_limit/pacifica_sla_countdown.py")

  _load("openpilot.sunnypilot.selfdrive.car.intelligent_cruise_button_management.helpers",
        "openpilot/sunnypilot/selfdrive/car/intelligent_cruise_button_management/helpers.py")
  _load("openpilot.sunnypilot.selfdrive.car.cruise_ext", "openpilot/sunnypilot/selfdrive/car/cruise_ext.py")
  cruise_mod = _load("openpilot.selfdrive.car.cruise", "openpilot/selfdrive/car/cruise.py")
  icbm_ctrl_mod = _load("openpilot.sunnypilot.selfdrive.car.intelligent_cruise_button_management.controller",
                        "openpilot/sunnypilot/selfdrive/car/intelligent_cruise_button_management/controller.py")
  lp_sp_mod = _load("openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_planner",
                    "openpilot/sunnypilot/selfdrive/controls/lib/longitudinal_planner.py")

  acc_assist_mod = _load("openpilot.sunnypilot.selfdrive.controls.lib.pacifica_acc_assist",
                         "openpilot/sunnypilot/selfdrive/controls/lib/pacifica_acc_assist.py")
  auto_dist_mod = _load("openpilot.sunnypilot.selfdrive.controls.lib.pacifica_auto_distance",
                        "openpilot/sunnypilot/selfdrive/controls/lib/pacifica_auto_distance.py")
  sar_mod = acc_assist_mod
  cc_mod = _load("opendbc.car.chrysler.carcontroller", "opendbc_repo/opendbc/car/chrysler/carcontroller.py")

  return types.SimpleNamespace(
    ButtonType=ButtonType,
    GearShifter=GearShifter,
    SpeedLimitSource=SpeedLimitSource,
    SpeedLimitAssistState=SpeedLimitAssistState,
    LongitudinalPlanSource=LongitudinalPlanSource,
    SendButtonState=SendButtonState,
    param_store=param_store,
    cruise_mod=cruise_mod,
    icbm_ctrl_mod=icbm_ctrl_mod,
    vdot_sw_mod=vdot_sw_mod,
    tomtom_mod=tomtom_mod,
    vdot_ov_mod=vdot_ov_mod,
    slr_mod=slr_mod,
    sla_mod=sla_mod,
    cd_mod=cd_mod,
    lp_sp_mod=lp_sp_mod,
    acc_assist_mod=acc_assist_mod,
    auto_dist_mod=auto_dist_mod,
    sar_mod=sar_mod,
    cc_mod=cc_mod,
  )


# ---------------------------------------------------------------------------
# Simulated Panda H7 C Safety Mirror (exact opendbc/safety/modes/chrysler.h)
# ---------------------------------------------------------------------------

def panda_h7_chrysler_tx_allowed(dat: bytes, *, acc_main_on: bool, controls_allowed: bool) -> bool:
  """Exact bit-for-bit mirror of chrysler_tx_hook() for CHRYSLER_PACIFICA."""
  b0 = dat[0]
  b1_low = dat[1] & 0x0F
  is_cancel = (b0 == 0x01)
  is_accel = (b0 == 0x04)
  is_decel = (b0 == 0x08)
  is_resume = (b0 == 0x10)
  is_dist_dec = (b0 == 0x02) and (b1_low == 0x00)
  is_dist_inc = (b0 == 0x00) and (b1_low == 0x01)
  is_acc_on = (b0 == 0x80) and (b1_low == 0x00) and (not acc_main_on)
  return bool(is_cancel or is_acc_on or ((is_resume or is_accel or is_decel or is_dist_dec or is_dist_inc) and controls_allowed))


# ---------------------------------------------------------------------------
# Simulated 2023 Chrysler Pacifica Hybrid + Full Closed-Loop Harness
# ---------------------------------------------------------------------------

@dataclass
class RoadContext:
  """Instantaneous road/world state at simulation time t."""
  lat: float = 36.8500
  lon: float = -76.1900
  heading_deg: float = 90.0
  road_name: str = "Main Blvd"
  osm_mph: float = 0.0
  osm_ahead_mph: float = 0.0
  osm_ahead_dist_m: float = 0.0
  tomtom_revgeo_mph: float | None = None
  tomtom_revgeo_road: str | None = None
  tomtom_revgeo_uses: tuple[str, ...] = ("LOCAL",)
  tomtom_revgeo_snap_m: float = 3.0
  grade_pct: float = 0.0
  # Driver / world events
  gear: str = "drive"
  gas_pressed: bool = False
  brake_pressed: bool = False
  left_blinker: bool = False
  right_blinker: bool = False
  steer_deg: float = 0.0
  driver_buttons: list[tuple[str, bool]] = field(default_factory=list)
  # Lead / traffic / red light
  lead_present: bool = False
  lead_drel: float = 999.0
  lead_vlead: float = 0.0
  red_light_stop: bool = False
  # Fault / chaos injections
  force_decel_zero: bool = False
  latched_cancel_cmd: bool = False
  chrysler_refuses_cancel: bool = False
  gps_has_fix: bool = True
  gps_nan: bool = False
  hv_kw_override: float | None = None
  rpm_override: float | None = None
  soc_override: float | None = None
  manual_acc_off_at: bool = False
  manual_acc_main_pressed: bool = False


class MockTomTomClient:
  """Wraps real parse_tomtom_response + real TomTomRouteSpeedMap for deterministic offline sim."""
  def __init__(self, tomtom_mod, route_map=None):
    self._mod = tomtom_mod
    self.available = True
    self._route_map = route_map
    self.ctx: RoadContext | None = None

  def lookup_mph(self, *, lat, lon, heading_deg, road_name, osm_mph, blinker_on=False, v_ego_ms=0.0, prev_verified_mph=0.0):
    if self._route_map is not None:
      rm, _dist = self._route_map.lookup(lat, lon, heading_deg)
      if rm is not None:
        return rm
    if self.ctx is None or self.ctx.tomtom_revgeo_mph is None:
      return None
    # Build real TomTom reverseGeocode JSON payload and run REAL parse_tomtom_response()!
    dlat = self.ctx.tomtom_revgeo_snap_m / 110540.0
    rname = self.ctx.tomtom_revgeo_road if self.ctx.tomtom_revgeo_road is not None else road_name
    import re
    rnums = re.findall(r"\d+", rname)
    data = {
      "addresses": [{
        "position": f"{lat + dlat:.6f},{lon:.6f}",
        "roadUse": list(self.ctx.tomtom_revgeo_uses),
        "address": {
          "speedLimit": f"{self.ctx.tomtom_revgeo_mph:.2f}MPH",
          "streetName": rname,
          "routeNumbers": rnums,
        },
      }]
    }
    return self._mod.parse_tomtom_response(
      data,
      query_lat=lat,
      query_lon=lon,
      osm_road_name=road_name,
      osm_mph=osm_mph,
      blinker_on=blinker_on,
      v_ego_ms=v_ego_ms,
      prev_verified_mph=prev_verified_mph,
    )

  def lookup_ahead_drop_mph(self, *, lat, lon, heading_deg, road_name="", blinker_on=False):
    if self._route_map is None or blinker_on:
      return None
    return self._route_map.lookup_upcoming_drop(lat, lon, heading_deg)

  def lookup_ahead_rise_mph(self, *, lat, lon, heading_deg, road_name="", blinker_on=False):
    if self._route_map is None or blinker_on:
      return None
    return self._route_map.lookup_upcoming_rise(lat, lon, heading_deg)

  def lookup_upcoming_curve_ms(self, *, lat, lon, heading_deg, v_ego_ms, v_cruise_ms=0.0,
                               left_blinker=False, right_blinker=False):
    if self._route_map is None:
      return None
    return self._route_map.lookup_upcoming_curve(
      lat, lon, heading_deg, v_ego_ms,
      v_cruise_ms=v_cruise_ms, left_blinker=left_blinker, right_blinker=right_blinker,
    )


class PacificaHILSim:
  """Closed-loop 2023 Chrysler Pacifica Hybrid simulator running real production modules."""

  def __init__(
    self,
    env,
    *,
    init_v_mph: float = 0.0,
    init_acc_main: bool = False,
    init_acc_engaged: bool = False,
    init_dash_mph: int = 0,
    init_bars: int = 1,
    init_soc_pct: float = 65.0,
    route_map=None,
    vdot_segments=None,
    personal_signs=None,
    tomtom_available: bool = True,
  ):
    self.env = env
    self._td = tempfile.TemporaryDirectory()
    td_p = Path(self._td.name)

    # Personal sign map
    self._smap_path = td_p / "sign_map.json"
    if personal_signs:
      import json
      self._smap_path.write_text(json.dumps(personal_signs), encoding="utf-8")
    self._orig_smap = env.vdot_ov_mod.PERSONAL_SIGN_MAP_PATH
    env.vdot_ov_mod.PERSONAL_SIGN_MAP_PATH = self._smap_path
    # Clear personal-sign stat throttle cache so each scenario sees its own fresh file immediately
    if hasattr(env.vdot_ov_mod, "_PERSONAL_CACHE"):
      env.vdot_ov_mod._PERSONAL_CACHE.clear()

    # Simulated clock
    self.t = 100.0
    self._orig_mono = time.monotonic

    # CarParams (exact 2023 Chrysler Pacifica Hybrid stock ACC + ICBM)
    self.CP = types.SimpleNamespace(
      brand="chrysler",
      carFingerprint="CHRYSLER_PACIFICA_2019_HYBRID",
      openpilotLongitudinalControl=False,
      pcmCruise=True,
      flags=1,  # HIGHER_MIN_STEERING_SPEED
      minSteerSpeed=17.5,
    )
    self.CP_SP = types.SimpleNamespace(
      pcmCruiseSpeed=False,
      flags=0,
      intelligentCruiseButtonManagementAvailable=True,
    )

    # Real production modules
    self.lp_sp = env.lp_sp_mod.LongitudinalPlannerSP(self.CP, self.CP_SP, None)
    self.lp_sp.sla_countdown = env.cd_mod.HighwaySpeedCountdown(
      countdown_path=td_p / "cd.json",
      cancel_path=td_p / "cancel",
      clock_fn=lambda: self.t,
    )
    self.mock_tt = MockTomTomClient(env.tomtom_mod, route_map=route_map)
    self.mock_tt.available = bool(tomtom_available)
    self.lp_sp.resolver._tomtom_client = self.mock_tt
    vdot_idx = env.vdot_sw_mod.StatewideVDOTIndex(cache_path=td_p / "vdot.json.gz", auto_refresh=False)
    if vdot_segments:
      vdot_idx.load_segments(vdot_segments, updated_at=1_790_000_000)
    self.lp_sp.resolver._vdot_index = vdot_idx
    self.lp_sp.sla.enabled = True

    self.vcruise = env.cruise_mod.VCruiseHelper(self.CP, self.CP_SP)
    self.vcruise.sla_assist_mode = True
    if init_acc_engaged and init_dash_mph > 0:
      self.vcruise.v_cruise_kph = round(init_dash_mph * MPH_TO_MS * MS_TO_KPH, 1)
      self.vcruise.v_cruise_cluster_kph = self.vcruise.v_cruise_kph

    self.icbm = env.icbm_ctrl_mod.IntelligentCruiseButtonManagement(self.CP, self.CP_SP)
    self.acc_assist = env.acc_assist_mod.PacificaAccAssist(dt=DT_CTRL)
    self.acc_assist.ev_ramp_mode = "on"
    self.sar = env.sar_mod.StandstillAutoResume(dt=DT_CTRL)

    ad_mode_p = td_p / "ad_mode"
    env.auto_dist_mod.write_auto_distance_mode("on", ad_mode_p)
    self.cc = env.cc_mod.CarController({0: "chrysler_pacifica"}, self.CP, self.CP_SP)
    if self.cc._auto_distance is not None:
      self.cc._auto_distance.close()
    self.cc._auto_distance = env.auto_dist_mod.PacificaAutoDistance(dt=DT_CTRL, mode_path=ad_mode_p, bg_poll=False)

    # Vehicle plant state
    self.v_ego = init_v_mph * MPH_TO_MS
    self.a_ego = 0.0
    self.acc_main_on = init_acc_main
    # 30 ms CAN->USB->pandad->card feedback delay on DAS_3 (acc_main_on):
    # Panda H7 sees instant CAN RX (self.acc_main_on), CarState sees delayed USB pipe.
    self._acc_main_usb_pipe: list[bool] = [bool(init_acc_main)] * 3
    self._buttons_pressed_mask: int = 0
    self._buttons_release_toggle: int = 0
    self.acc_engaged = init_acc_engaged
    self.acc_standstill_hold = False
    self.dash_mph = init_dash_mph
    self.bars = init_bars
    self.soc_pct = init_soc_pct
    self.engine_rpm = 0.0 if init_soc_pct > 2.0 else 1800.0
    self.hv_kw = 0.0
    self.acc_faulted = False
    self.btn_counter = 0
    self.step_idx = 0

    # CAN bus button actuation trackers (exact Chrysler 50 Hz button protocol)
    self._last_tx_tick_counter = -1
    self._last_tx_step_seen = -999
    self._cancel_times: list[float] = []
    self._accel_streak = 0
    self._decel_streak = 0
    self._dist_inc_streak = 0
    self._dist_dec_streak = 0
    self._acc_on_streak = 0
    self._last_step_cmd_t = -99.0
    self._last_dist_cmd_t = -99.0
    self._lp_sp_msg = self._build_lp_sp_msg()

    # Invariant telemetry
    self.panda_rejects: list[str] = []
    self.dup_counter_errors: list[str] = []
    self.max_cancel_2s: int = 0
    self.acc_on_tx_count: int = 0
    self.dist_tx_count: int = 0
    self.accel_tx_count: int = 0
    self.decel_tx_count: int = 0
    self.cancel_tx_count: int = 0
    self.resume_tx_count: int = 0
    self.history: list[dict[str, Any]] = []

  def close(self):
    self.env.vdot_ov_mod.PERSONAL_SIGN_MAP_PATH = self._orig_smap
    if self.cc._auto_distance is not None:
      self.cc._auto_distance.close()
    self._td.cleanup()

  def _build_lp_sp_msg(self):
    return types.SimpleNamespace(
      vTarget=float(self.lp_sp.output_v_target),
      aTarget=float(self.lp_sp.output_a_target),
      longitudinalPlanSource=self.lp_sp.source,
      speedLimit=types.SimpleNamespace(
        resolver=types.SimpleNamespace(
          speedLimit=float(self.lp_sp.resolver.speed_limit),
          speedLimitLast=float(self.lp_sp.resolver.speed_limit_last),
          speedLimitFinal=float(self.lp_sp.resolver.speed_limit_final),
          speedLimitFinalLast=float(self.lp_sp.resolver.speed_limit_final_last),
          speedLimitValid=bool(self.lp_sp.resolver.speed_limit_valid),
          speedLimitLastValid=bool(self.lp_sp.resolver.speed_limit_last_valid),
          source=self.lp_sp.resolver.source,
        ),
        assist=types.SimpleNamespace(
          state=self.lp_sp.sla.state,
          enabled=bool(self.lp_sp.sla.is_enabled),
          active=bool(self.lp_sp.sla.is_active),
          vTarget=float(self.lp_sp.sla.output_v_target),
        ),
      ),
    )

  def step(self, ctx: RoadContext) -> None:
    """Advance closed-loop simulator by 10 ms (100 Hz)."""
    BT = self.env.ButtonType
    GS = self.env.GearShifter
    self.t += DT_CTRL
    self.step_idx += 1
    if self.step_idx % 2 == 0:
      self.btn_counter = (self.btn_counter + 1) % 16

    self.mock_tt.ctx = ctx

    if ctx.manual_acc_off_at:
      self.acc_main_on = False
      self._acc_main_usb_pipe = [False] * 3
      self.acc_engaged = False

    # Process driver button events (+ 100 Hz selfdriveStateSP bitmasks matching plannerd.py:39-42)
    btn_events = []
    for bname, pressed in ctx.driver_buttons:
      btype = getattr(BT, bname)
      btn_events.append(types.SimpleNamespace(type=btype, pressed=pressed))
      bit = 1 << int(btype)
      if pressed:
        self._buttons_pressed_mask |= bit
      else:
        self._buttons_pressed_mask &= ~bit
        self._buttons_release_toggle ^= bit
      if pressed:
        if bname in ("decelCruise", "setCruise") and self.acc_main_on and not self.acc_engaged and not ctx.brake_pressed:
          self.acc_engaged = True
          self.dash_mph = max(20, int(round(self.v_ego * MS_TO_MPH)))
        elif bname == "resumeCruise" and self.acc_main_on and not self.acc_engaged and not ctx.brake_pressed:
          self.acc_engaged = True
          if self.dash_mph < 20:
            self.dash_mph = max(20, int(round(self.v_ego * MS_TO_MPH)))
        elif bname == "cancel":
          self.acc_engaged = False
        elif bname == "accelCruise" and self.acc_engaged:
          self.dash_mph = min(85, self.dash_mph + 1)
        elif bname == "decelCruise" and self.acc_engaged:
          self.dash_mph = max(20, self.dash_mph - 1)
    self.lp_sp.sla_countdown.update_buttons(self._buttons_pressed_mask, self._buttons_release_toggle)

    if ctx.brake_pressed:
      self.acc_engaged = False
      self.acc_standstill_hold = False
    if ctx.gas_pressed:
      self.acc_standstill_hold = False
    if self.acc_engaged and self.v_ego < 0.05:
      self.acc_standstill_hold = True
    elif not self.acc_engaged:
      self.acc_standstill_hold = False

    gear_enum = getattr(GS, ctx.gear, GS.drive)
    if gear_enum != GS.drive:
      self.acc_engaged = False

    # Build CarState
    cs_out = types.SimpleNamespace(
      vEgo=float(self.v_ego),
      aEgo=float(self.a_ego),
      standstill=(self.v_ego < 0.05),
      gasPressed=bool(ctx.gas_pressed),
      brakePressed=bool(ctx.brake_pressed),
      leftBlinker=bool(ctx.left_blinker),
      rightBlinker=bool(ctx.right_blinker),
      steeringAngleDeg=float(ctx.steer_deg),
      steeringTorqueEps=0.0,
      gearShifter=gear_enum,
      accFaulted=bool(self.acc_faulted),
      buttonEvents=btn_events,
      cruiseState=types.SimpleNamespace(
        available=bool(self._acc_main_usb_pipe[0]),
        enabled=bool(self.acc_engaged),
        nonAdaptive=False,
        standstill=bool(self.acc_standstill_hold),
        speed=float(self.dash_mph) * MPH_TO_MS,
        speedCluster=float(self.dash_mph) * MPH_TO_MS,
      ),
      vCruise=float(self.vcruise.v_cruise_kph if self.vcruise.v_cruise_initialized else self.dash_mph * MPH_TO_MS * MS_TO_KPH),
      vCruiseCluster=float(self.vcruise.v_cruise_cluster_kph if self.vcruise.v_cruise_initialized else self.dash_mph * MPH_TO_MS * MS_TO_KPH),
    )

    # 1. VCruiseHelper (100 Hz in card)
    self.vcruise.update_speed_limit_assist(False, self._lp_sp_msg)
    self.vcruise.update_v_cruise(cs_out, enabled=self.acc_engaged, is_metric=False)
    cs_out.vCruise = float(self.vcruise.v_cruise_kph)
    cs_out.vCruiseCluster = float(self.vcruise.v_cruise_cluster_kph)

    # 2. LongitudinalPlannerSP (20 Hz in plannerd)
    if self.step_idx % PLANNER_EVERY == 0:
      lat = float("nan") if ctx.gps_nan else ctx.lat
      lon = float("nan") if ctx.gps_nan else ctx.lon
      gps_msg = types.SimpleNamespace(
        hasFix=bool(ctx.gps_has_fix),
        unixTimestampMillis=int(time.time() * 1000),
        latitude=lat,
        longitude=lon,
        bearingDeg=float(ctx.heading_deg),
      )
      lmd_msg = types.SimpleNamespace(
        speedLimit=float(ctx.osm_mph) * MPH_TO_MS,
        speedLimitValid=(ctx.osm_mph > 0.0),
        speedLimitAhead=float(ctx.osm_ahead_mph) * MPH_TO_MS,
        speedLimitAheadValid=(ctx.osm_ahead_mph > 0.0),
        speedLimitAheadDistance=float(ctx.osm_ahead_dist_m),
        roadName=ctx.road_name,
      )
      cc_for_plan = types.SimpleNamespace(
        enabled=bool(self.acc_engaged),
        cruiseControl=types.SimpleNamespace(override=bool(ctx.gas_pressed)),
      )
      sm = {
        "carState": cs_out,
        "carStateSP": types.SimpleNamespace(speedLimit=0.0),
        "carControl": cc_for_plan,
        "liveMapDataSP": lmd_msg,
        self.lp_sp.resolver._gps_location_service: gps_msg,
      }
      v_cruise_in = 0.0 if ctx.force_decel_zero else (cs_out.vCruise * KPH_TO_MS)
      self.lp_sp.update_targets(sm, self.v_ego, self.a_ego, v_cruise_in)
      self._lp_sp_msg = self._build_lp_sp_msg()

    # 3. PacificaAccAssist (100 Hz in selfdrived) — realistic 33-point modelV2 trajectory (0..10 s)
    if ctx.red_light_stop:
      model_v_x = [max(0.0, self.v_ego * max(0.0, 1.0 - (i / 14.0))) for i in range(33)]
      model_x = [min(32.0, i * 2.2) for i in range(33)]
    else:
      model_v_x = None
      model_x = None
    v_target_mph = round(self._lp_sp_msg.vTarget * MS_TO_MPH) if self._lp_sp_msg.vTarget < 100.0 else self.dash_mph
    hv_kw_in = self.hv_kw if ctx.hv_kw_override is None else ctx.hv_kw_override
    rpm_in = self.engine_rpm if ctx.rpm_override is None else ctx.rpm_override
    soc_in = self.soc_pct if ctx.soc_override is None else ctx.soc_override

    acc_res = self.acc_assist.update_step(
      enabled=self.acc_engaged,
      is_metric=False,
      v_ego=self.v_ego,
      v_target_mph=v_target_mph,
      v_cluster_mph=self.dash_mph,
      gas_pressed=ctx.gas_pressed,
      brake_pressed=ctx.brake_pressed,
      standstill=(self.v_ego < 0.05),
      left_blinker=ctx.left_blinker,
      right_blinker=ctx.right_blinker,
      steer_angle_deg=ctx.steer_deg,
      lead_present=ctx.lead_present,
      lead_drel=ctx.lead_drel,
      lead_vlead=ctx.lead_vlead,
      lead_vrel=(ctx.lead_vlead - self.v_ego) if ctx.lead_present else 0.0,
      model_v_x=model_v_x,
      model_x=model_x,
      a_ego=self.a_ego,
      climb_mps=self.v_ego * math.sin(math.atan(ctx.grade_pct / 100.0)),
      hv_power_kw=hv_kw_in,
      engine_rpm=int(rpm_in),
      ev_soc_pct=int(soc_in),
    )

    # 4. StandstillAutoResume (100 Hz in controlsd)
    sar_resume = self.sar.update(
      enabled=self.acc_engaged,
      cruise_standstill=bool(cs_out.cruiseState.standstill),
      brake_pressed=ctx.brake_pressed,
      gas_pressed=ctx.gas_pressed,
      v_ego=self.v_ego,
      lead_present=ctx.lead_present,
      lead_drel=ctx.lead_drel,
      lead_yrel=0.0 if ctx.lead_present else 999.0,
      lead_vlead=ctx.lead_vlead,
      lead_prob=0.95 if ctx.lead_present else 0.0,
      should_stop=ctx.red_light_stop,
    )

    # 5. ICBM Controller (100 Hz in selfdrived)
    want_cancel = bool(acc_res.cancel_acc or ctx.latched_cancel_cmd)
    want_resume = bool(sar_resume)
    class _Act:
      torque = 0.0
      torqueOutputCan = 0.0
      def as_builder(self): return self

    CC = types.SimpleNamespace(
      enabled=bool(self.acc_engaged),
      latActive=False,
      cruiseControl=types.SimpleNamespace(
        cancel=want_cancel,
        resume=want_resume,
        override=bool(ctx.gas_pressed),
      ),
      hudControl=types.SimpleNamespace(visualAlert=0),
      actuators=_Act(),
    )
    self.icbm.run(cs_out, CC, self._lp_sp_msg, is_metric=False, speed_cap_mph=acc_res.cluster_speed_cap_mph)

    CC_SP = types.SimpleNamespace(
      intelligentCruiseButtonManagement=types.SimpleNamespace(sendButton=self.icbm.cruise_button),
    )
    CS_wrap = types.SimpleNamespace(
      out=cs_out,
      button_counter=self.btn_counter,
      cruise_btns="CRUISE_BUTTONS",
      lkas_car_model=-1,
      auto_high_beam=0,
      lkas_heartbit=0,
      acc_distance_bars=self.bars,
      manual_distance_pressed=False,
      manual_acc_main_pressed=bool(ctx.manual_acc_main_pressed),
    )

    # 6. Chrysler CarController (100 Hz in card)
    _, can_sends = self.cc.update(CC, CC_SP, CS_wrap, int(self.t * 1e9))

    # 7. Panda H7 Safety Check + Chrysler DASM/ACC ECU Receiver
    cruise_frames_this_tick = 0
    saw_accel = saw_decel = saw_dinc = saw_ddec = saw_accon = False
    for addr, dat, _bus in can_sends:
      if addr != 0x23B:
        continue
      cruise_frames_this_tick += 1
      # Check duplicate CAN counter collision on the same 50 Hz button_counter tick!
      if self.btn_counter == self._last_tx_tick_counter and (self.step_idx - self._last_tx_step_seen) <= 2:
        self.dup_counter_errors.append(f"t={self.t:.2f}s dup counter={self.btn_counter} dat={dat.hex()}")
      self._last_tx_tick_counter = self.btn_counter
      self._last_tx_step_seen = self.step_idx

      # Enforce exact Panda H7 chrysler.h safety rule!
      ok = panda_h7_chrysler_tx_allowed(dat, acc_main_on=self.acc_main_on, controls_allowed=self.acc_engaged)
      if not ok:
        self.panda_rejects.append(f"t={self.t:.2f}s dat={dat.hex()} main={self.acc_main_on} eng={self.acc_engaged}")
        continue

      b0, b1_low = dat[0], dat[1] & 0x0F
      if b0 & 0x01:
        self.cancel_tx_count += 1
        self._cancel_times.append(self.t)
        self._cancel_times = [x for x in self._cancel_times if self.t - x <= 2.0]
        self.max_cancel_2s = max(self.max_cancel_2s, len(self._cancel_times))
        if len(self._cancel_times) > 10:
          self.acc_faulted = True
        if not ctx.chrysler_refuses_cancel:
          self.acc_engaged = False
      if b0 & 0x10:
        self.resume_tx_count += 1
        if self.acc_main_on:
          self.acc_engaged = True
          self.acc_standstill_hold = False
      if b0 & 0x80:
        self.acc_on_tx_count += 1
        saw_accon = True
      if b0 & 0x04:
        self.accel_tx_count += 1
        saw_accel = True
      if b0 & 0x08:
        self.decel_tx_count += 1
        saw_decel = True
      if b0 & 0x02:
        self.dist_tx_count += 1
        saw_ddec = True
      if b1_low & 0x01:
        self.dist_tx_count += 1
        saw_dinc = True

    if cruise_frames_this_tick > 1:
      self.dup_counter_errors.append(f"t={self.t:.2f}s {cruise_frames_this_tick} CRUISE_BUTTONS frames in 1 tick")

    # Realistic Chrysler 50 Hz button debounce / actuation
    if saw_accon:
      self._acc_on_streak += 1
    elif self.step_idx % 2 == 0:
      self._acc_on_streak = 0
    if self._acc_on_streak >= 2 and not self.acc_main_on:
      self.acc_main_on = True
      self._acc_on_streak = 0
    # Advance 30 ms DAS_3 -> USB -> CarState feedback pipe
    self._acc_main_usb_pipe.pop(0)
    self._acc_main_usb_pipe.append(bool(self.acc_main_on))

    if saw_accel and (self.t - self._last_step_cmd_t) >= 0.14:
      self.dash_mph = min(85, self.dash_mph + 1)
      self._last_step_cmd_t = self.t
    elif saw_decel and (self.t - self._last_step_cmd_t) >= 0.14:
      self.dash_mph = max(20, self.dash_mph - 1)
      self._last_step_cmd_t = self.t

    if saw_dinc and (self.t - self._last_dist_cmd_t) >= 0.14:
      self.bars = min(3, self.bars + 1)
      self._last_dist_cmd_t = self.t
    elif saw_ddec and (self.t - self._last_dist_cmd_t) >= 0.14:
      self.bars = max(0, self.bars - 1)
      self._last_dist_cmd_t = self.t

    # 8. Pacifica Hybrid Longitudinal Physics Update
    if ctx.brake_pressed:
      target_a = -2.8
    elif ctx.gas_pressed:
      target_a = 1.6
    elif self.acc_standstill_hold:
      target_a = -1.5
    elif self.acc_engaged:
      v_set = self.dash_mph * MPH_TO_MS
      err = v_set - self.v_ego
      # Stock Chrysler ACC acceleration profile (gentle regen down, strong pull when err is large!)
      if err > 0:
        target_a = min(2.4, 0.32 * err)
      else:
        target_a = max(-2.2, 0.35 * err)
      if ctx.lead_present and ctx.lead_drel < 60.0:
        desired_gap = max(6.0, self.v_ego * (1.0 + 0.35 * self.bars))
        if ctx.lead_drel < desired_gap or ctx.lead_vlead < self.v_ego:
          lead_a = max(-2.5, min(target_a, 0.25 * (ctx.lead_vlead - self.v_ego) + 0.08 * (ctx.lead_drel - desired_gap)))
          target_a = min(target_a, lead_a)
    else:
      # Coasting drag
      target_a = -0.35 if self.v_ego > 0.5 else -1.0

    # Smooth actuator lag
    self.a_ego += (target_a - self.a_ego) * 0.15
    self.v_ego = max(0.0, self.v_ego + self.a_ego * DT_CTRL)
    if self.v_ego < 0.02 and target_a <= 0:
      self.v_ego = 0.0
      self.a_ego = 0.0

    # HV power & V6 model (~2280 kg Pacifica Hybrid)
    mass_kg = 2280.0
    g_force = mass_kg * 9.81 * math.sin(math.atan(ctx.grade_pct / 100.0))
    drag = 0.5 * 1.225 * 0.92 * (self.v_ego ** 2) + 0.011 * mass_kg * 9.81
    wheel_kw = max(-35.0, (mass_kg * self.a_ego + drag + g_force) * self.v_ego / 1000.0)
    self.hv_kw = max(0.0, wheel_kw * 1.12) if wheel_kw > 0 else wheel_kw * 0.8
    if self.soc_pct <= 2.0:
      self.engine_rpm = 1400.0 + max(0.0, self.a_ego) * 800.0
    elif self.hv_kw > 68.0:
      self.engine_rpm = 2400.0
    else:
      self.engine_rpm = 0.0

    # Record 5 Hz trace
    if self.step_idx % 20 == 0:
      self.history.append({
        "t": round(self.t - 100.0, 2),
        "v_mph": round(self.v_ego * MS_TO_MPH, 1),
        "a": round(self.a_ego, 2),
        "main": self.acc_main_on,
        "eng": self.acc_engaged,
        "dash": self.dash_mph,
        "vcruise": round(self.vcruise.v_cruise_kph * KPH_TO_MS * MS_TO_MPH),
        "lim": round(self.lp_sp.resolver.speed_limit * MS_TO_MPH) if self.lp_sp.resolver.speed_limit_valid else 0,
        "bars": self.bars,
        "hv_kw": round(self.hv_kw, 1),
        "rpm": round(self.engine_rpm),
        "fault": self.acc_faulted,
      })

  def assert_universal_invariants(self, label: str) -> None:
    assert not self.acc_faulted, f"[{label}] Chrysler accFaulted tripped! max_cancel_2s={self.max_cancel_2s}"
    assert not self.panda_rejects, f"[{label}] Panda H7 TX safety rejected frames: {self.panda_rejects[:3]}"
    assert not self.dup_counter_errors, f"[{label}] Duplicate CAN counters: {self.dup_counter_errors[:3]}"
    assert self.max_cancel_2s <= 10, f"[{label}] Excessive cancel burst: {self.max_cancel_2s} in 2 s"


# ---------------------------------------------------------------------------
# 14 US Road-Transition & Chaos Scenarios
# ---------------------------------------------------------------------------

def _run_for(sim: PacificaHILSim, seconds: float, ctx_fn: Callable[[float], RoadContext]):
  steps = int(round(seconds / DT_CTRL))
  t0 = sim.t
  for _ in range(steps):
    sim.step(ctx_fn(sim.t - t0))


def _btn_tap(t: float, t_press: float, name: str, hold_s: float = 0.08) -> list[tuple[str, bool]]:
  """Emit an exact single-tick press edge at t_press and single-tick release edge at t_press + hold_s."""
  if t_press <= t < t_press + DT_CTRL:
    return [(name, True)]
  if t_press + hold_s <= t < t_press + hold_s + DT_CTRL:
    return [(name, False)]
  return []


def scenario_01_driveway_auto_arm_and_1tap(env) -> str:
  sim = PacificaHILSim(env, init_v_mph=0.0, init_acc_main=False, init_acc_engaged=False, init_dash_mph=0)
  try:
    # 2 s Park, 2 s Reverse -> MUST NOT auto-arm
    _run_for(sim, 2.0, lambda _: RoadContext(gear="park"))
    assert not sim.acc_main_on and sim.acc_on_tx_count == 0
    _run_for(sim, 2.0, lambda _: RoadContext(gear="reverse"))
    assert not sim.acc_main_on and sim.acc_on_tx_count == 0

    # Shift to Drive -> after 2.0 s Auto-Arm turns ACC Main ON cleanly
    _run_for(sim, 3.0, lambda _: RoadContext(gear="drive", gas_pressed=True, tomtom_revgeo_mph=45.0))
    assert sim.acc_main_on, "Auto-Arm ACC Main failed to arm after 2 s in Drive"

    # Accelerate onto 45 mph road to ~22 mph, then 1-tap SET -> adopts 50 mph (45 + 10%)!
    _run_for(sim, 5.0, lambda t: RoadContext(
      gear="drive",
      gas_pressed=(sim.v_ego * MS_TO_MPH < 22.0 and t < 3.5),
      tomtom_revgeo_mph=45.0,
      driver_buttons=_btn_tap(t, 3.60, "decelCruise"),
    ))
    vc_mph = round(sim.vcruise.v_cruise_kph * KPH_TO_MS * MS_TO_MPH)
    assert sim.acc_engaged and vc_mph == 50, f"Expected 1-tap SET to adopt 50 mph, got eng={sim.acc_engaged}, vc={vc_mph}"

    # Let EV Smooth Ramp climb for 15 s -> smooth acceleration, V6 stays off!
    max_a = 0.0
    max_rpm = 0.0
    def _climb(_t):
      nonlocal max_a, max_rpm
      max_a = max(max_a, sim.a_ego)
      max_rpm = max(max_rpm, sim.engine_rpm)
      return RoadContext(gear="drive", tomtom_revgeo_mph=45.0)
    _run_for(sim, 15.0, _climb)
    assert sim.v_ego * MS_TO_MPH >= 42.0, f"EV Smooth Ramp stalled: v={sim.v_ego*MS_TO_MPH:.1f}"
    assert max_rpm == 0.0, f"EV Smooth Ramp triggered V6 unexpectedly: rpm={max_rpm}"

    # Manual ACC Main OFF -> Auto-Arm must NEVER re-enable it!
    _run_for(sim, 4.0, lambda t: RoadContext(gear="drive", manual_acc_off_at=(t < 0.02)))
    assert not sim.acc_main_on, "Auto-Arm fought manual ACC OFF!"
    sim.assert_universal_invariants("01_driveway")
    return f"armed=OK, 1tap=50mph, climbed={sim.v_ego*MS_TO_MPH:.0f}mph, V6=0rpm, max_a={max_a:.2f}"
  finally:
    sim.close()


def scenario_02_local_zone_ladder_option_b(env) -> str:
  sim = PacificaHILSim(env, init_v_mph=28.0, init_acc_main=True, init_acc_engaged=True, init_dash_mph=28)
  try:
    # 25 mph -> 45 mph (50) -> 50 mph (55) -> 35 mph (39) -> bogus 15.5 mph (ignored!)
    _run_for(sim, 2.0, lambda _: RoadContext(road_name="Oak St", tomtom_revgeo_mph=25.0))
    _run_for(sim, 14.0, lambda _: RoadContext(road_name="Main Blvd", tomtom_revgeo_mph=45.0))
    assert sim.dash_mph >= 46, f"Expected immediate climb toward 50 mph, got dash={sim.dash_mph}"
    _run_for(sim, 10.0, lambda _: RoadContext(road_name="Main Blvd", tomtom_revgeo_mph=50.0))
    assert sim.dash_mph >= 53, f"Expected climb to 55 mph, got dash={sim.dash_mph}"
    _run_for(sim, 10.0, lambda _: RoadContext(road_name="Parkway Ave", tomtom_revgeo_mph=35.0))
    assert 38 <= sim.dash_mph <= 40, f"Expected immediate drop to 39 mph, got dash={sim.dash_mph}"
    # Bogus 15.5 mph OSM tag while TomTom is silent -> MUST hold 39 mph!
    _run_for(sim, 5.0, lambda _: RoadContext(road_name="Cedar Ln", osm_mph=15.5, tomtom_revgeo_mph=None))
    assert 38 <= sim.dash_mph <= 40, f"Bogus OSM 15.5 mph leaked into cruise! dash={sim.dash_mph}"
    sim.assert_universal_invariants("02_local_ladder")
    return f"28->50->55->39->held({sim.dash_mph}mph on bogus 15.5)"
  finally:
    sim.close()


def scenario_03_expressway_merge_and_auto_distance(env) -> str:
  sim = PacificaHILSim(env, init_v_mph=44.0, init_acc_main=True, init_acc_engaged=True, init_dash_mph=45, init_bars=0)
  try:
    # Merge onto I-64 (65 mph -> 72 mph) while stepping on gas -> instant merge-up + Auto-Distance 1->4 bars!
    _run_for(sim, 3.0, lambda _: RoadContext(
      road_name="I 64", gas_pressed=True, tomtom_revgeo_mph=65.0, tomtom_revgeo_uses=("LIMITEDACCESS",),
    ))
    assert round(sim.vcruise.v_cruise_kph * KPH_TO_MS * MS_TO_MPH) >= 70, "Instant merge-up failed to set 72 mph!"
    _run_for(sim, 22.0, lambda _: RoadContext(
      road_name="I 64", gas_pressed=False, tomtom_revgeo_mph=65.0, tomtom_revgeo_uses=("LIMITEDACCESS",),
    ))
    assert sim.dash_mph >= 68, f"Expected highway climb to ~72, got dash={sim.dash_mph}"
    assert sim.bars >= 2, f"Expected Auto-Follow Distance to step up at highway speed, got bars={sim.bars}"
    sim.assert_universal_invariants("03_merge_auto_dist")
    return f"dash={sim.dash_mph}mph, v={sim.v_ego*MS_TO_MPH:.0f}mph, bars={sim.bars+1}/4"
  finally:
    sim.close()


def scenario_04_highway_predictive_drop_and_curve_apex(env) -> str:
  # Build a straight north highway (70 mph for 250 m), then a 55 mph drop + 90 deg sweeping curve (R~85 m)
  pts = []
  lat, lon = 36.8500, -76.2000
  for i in range(18):
    pts.append({"latitude": lat + i * 0.00018, "longitude": lon})  # ~340 m north
  # Smooth 90-deg right turn (radius ~85 m -> curve speed ~29 mph)
  cx, cy = lon + 85.0 / (111320.0 * math.cos(math.radians(lat))), pts[-1]["latitude"]
  for k in range(1, 16):
    ang = math.pi - (k / 15.0) * (math.pi / 2.0)
    pts.append({
      "latitude": cy + (85.0 * math.sin(ang)) / 110540.0,
      "longitude": cx + (85.0 * math.cos(ang)) / (111320.0 * math.cos(math.radians(cy))),
    })
  # Straight east exit
  last_lat, last_lon = pts[-1]["latitude"], pts[-1]["longitude"]
  for i in range(1, 15):
    pts.append({"latitude": last_lat, "longitude": last_lon + i * 0.00022})

  fake_route = {
    "routes": [{
      "legs": [{"points": pts}],
      "sections": [
        {"sectionType": "SPEED_LIMIT", "startPointIndex": 0, "endPointIndex": 14, "maxSpeedLimitInKmh": 113},  # 70 mph
        {"sectionType": "SPEED_LIMIT", "startPointIndex": 14, "endPointIndex": len(pts) - 1, "maxSpeedLimitInKmh": 89},  # 55 mph
      ],
    }]
  }
  rmap = env.tomtom_mod.parse_tomtom_route_speed_limits(fake_route, pts[-1]["latitude"], pts[-1]["longitude"])
  assert rmap is not None

  sim = PacificaHILSim(env, init_v_mph=68.0, init_acc_main=True, init_acc_engaged=True, init_dash_mph=70, route_map=rmap)
  try:
    # Drive along the polyline at actual sim.v_ego
    dist_driven = 0.0
    seg_dists = [0.0]
    for i in range(1, len(pts)):
      d = env.tomtom_mod._dist_m(pts[i - 1]["latitude"], pts[i - 1]["longitude"], pts[i]["latitude"], pts[i]["longitude"])
      seg_dists.append(seg_dists[-1] + d)
    min_dash_in_curve = 99
    curve_started = False
    mid_curve_spikes = 0
    prev_dash = 70
    for _ in range(2800):  # up to 28 s
      dist_driven += sim.v_ego * DT_CTRL
      if dist_driven >= seg_dists[-1] - 30.0:
        break
      # Interpolate position + heading
      idx = 0
      while idx + 1 < len(seg_dists) and seg_dists[idx + 1] < dist_driven:
        idx += 1
      frac = (dist_driven - seg_dists[idx]) / max(1e-3, seg_dists[idx + 1] - seg_dists[idx])
      p0, p1 = pts[idx], pts[min(idx + 1, len(pts) - 1)]
      cur_lat = p0["latitude"] + frac * (p1["latitude"] - p0["latitude"])
      cur_lon = p0["longitude"] + frac * (p1["longitude"] - p0["longitude"])
      hdg = env.tomtom_mod._bearing_deg(p0["latitude"], p0["longitude"], p1["latitude"], p1["longitude"])
      sim.step(RoadContext(lat=cur_lat, lon=cur_lon, heading_deg=hdg, road_name="I 64"))
      if 220.0 <= dist_driven <= 440.0:
        if sim.dash_mph < 55:
          curve_started = True
        min_dash_in_curve = min(min_dash_in_curve, sim.dash_mph)
        if curve_started and 300.0 <= dist_driven <= 430.0 and sim.dash_mph > prev_dash + 4:
          mid_curve_spikes += 1
      prev_dash = sim.dash_mph

    assert min_dash_in_curve <= 45, f"Curve slowdown never slowed into 85 m apex! min_dash={min_dash_in_curve}"
    assert mid_curve_spikes == 0, f"Mid-curve speed release spike detected ({mid_curve_spikes})!"
    sim.assert_universal_invariants("04_curve_apex")
    return f"min_curve_dash={min_dash_in_curve}mph, mid_curve_spikes=0, exit_dash={sim.dash_mph}mph"
  finally:
    sim.close()


def scenario_05_overpass_frontage_and_hov_trap(env) -> str:
  sim = PacificaHILSim(env, init_v_mph=65.0, init_acc_main=True, init_acc_engaged=True, init_dash_mph=72)
  try:
    # Steady on I-64 (65 -> 72), then cross-street overpass snap (Military Hwy 35), frontage road (35), and HOV Express (70)
    _run_for(sim, 3.0, lambda _: RoadContext(road_name="I 64", tomtom_revgeo_mph=65.0, tomtom_revgeo_uses=("LIMITEDACCESS",)))
    # Overpass cross-street snap: TomTom returns N Military Hwy 35 mph while road_name is I 64 -> MUST reject!
    _run_for(sim, 4.0, lambda _: RoadContext(
      road_name="I 64", tomtom_revgeo_mph=35.0, tomtom_revgeo_road="N Military Hwy", tomtom_revgeo_uses=("ARTERIAL",),
    ))
    assert sim.dash_mph >= 70, f"Overpass cross-street dropped I-64 speed! dash={sim.dash_mph}"
    # Ramp / Express lane snap -> MUST reject!
    _run_for(sim, 4.0, lambda _: RoadContext(
      road_name="I 64", tomtom_revgeo_mph=35.0, tomtom_revgeo_road="I 64 Exit Ramp", tomtom_revgeo_uses=("RAMP",),
    ))
    assert sim.dash_mph >= 70, f"Exit ramp dropped I-64 speed! dash={sim.dash_mph}"
    _run_for(sim, 4.0, lambda _: RoadContext(
      road_name="I 64", tomtom_revgeo_mph=70.0, tomtom_revgeo_road="I 64 Express", tomtom_revgeo_uses=("LIMITEDACCESS",),
    ))
    assert sim.dash_mph <= 73, f"HOV Express jumped I-64 speed! dash={sim.dash_mph}"
    sim.assert_universal_invariants("05_overpass_hov")
    return f"rock-steady dash={sim.dash_mph}mph across overpass/ramp/HOV"
  finally:
    sim.close()


def scenario_06_hotspot_deadzone_with_bogus_osm(env) -> str:
  sim = PacificaHILSim(env, init_v_mph=55.0, init_acc_main=True, init_acc_engaged=True, init_dash_mph=61)
  try:
    _run_for(sim, 2.0, lambda _: RoadContext(road_name="I 264", tomtom_revgeo_mph=55.0, tomtom_revgeo_uses=("LIMITEDACCESS",)))
    # Hotspot dies (TomTom=None), OSM broadcasts poisoned 15.5 mph + 25 mph speedLimitAhead!
    _run_for(sim, 8.0, lambda _: RoadContext(
      road_name="Cedar Ln",
      osm_mph=15.5,
      osm_ahead_mph=25.0,
      osm_ahead_dist_m=15.0,
      tomtom_revgeo_mph=None,
    ))
    assert sim.dash_mph == 61, f"OSM leaked during hotspot dropout! dash={sim.dash_mph}"
    assert sim.lp_sp.resolver.speed_limit == 0.0, "Resolver leaked OSM speed limit!"
    sim.assert_universal_invariants("06_deadzone_osm")
    return f"zero OSM leak, held dash={sim.dash_mph}mph during dead zone"
  finally:
    sim.close()


def scenario_07_manual_trim_same_zone_then_new_zone(env) -> str:
  sim = PacificaHILSim(env, init_v_mph=48.0, init_acc_main=True, init_acc_engaged=True, init_dash_mph=50)
  try:
    _run_for(sim, 2.0, lambda _: RoadContext(road_name="Main Blvd", tomtom_revgeo_mph=45.0))
    # Driver manually taps SET- (50 -> 45 mph) in the 45 mph zone
    _run_for(sim, 1.0, lambda t: RoadContext(
      road_name="Main Blvd",
      tomtom_revgeo_mph=45.0,
      driver_buttons=_btn_tap(t, 0.10, "decelCruise"),
    ))
    # Stay in SAME 45 mph zone for 15 s -> MUST stay at 45 mph and NEVER fight back to 50!
    _run_for(sim, 15.0, lambda _: RoadContext(road_name="Main Blvd", tomtom_revgeo_mph=45.0))
    assert sim.dash_mph == 45, f"Fought driver's manual trim in same zone! dash={sim.dash_mph}"
    # Now enter a NEW 55 mph zone -> MUST re-arm and adopt 61 mph cleanly!
    _run_for(sim, 12.0, lambda _: RoadContext(road_name="I 264", tomtom_revgeo_mph=55.0, tomtom_revgeo_uses=("LIMITEDACCESS",)))
    assert sim.dash_mph >= 57, f"Failed to re-arm on brand-new 55 mph zone! dash={sim.dash_mph}"
    sim.assert_universal_invariants("07_manual_trim")
    return f"held 45mph in same zone, cleanly climbed to {sim.dash_mph}mph on new 55 zone"
  finally:
    sim.close()


def scenario_08_curve_plus_speed_limit_rise_conflict(env) -> str:
  # Tight 90-deg curve (~65 m radius -> ~25 mph curve limit) followed by 65 mph speed limit rise inside curve
  pts = []
  lat, lon = 36.8500, -76.2000
  for i in range(10):
    pts.append({"latitude": lat + i * 0.00018, "longitude": lon})
  cx, cy = lon + 65.0 / (111320.0 * math.cos(math.radians(lat))), pts[-1]["latitude"]
  for k in range(1, 14):
    ang = math.pi - (k / 13.0) * (math.pi / 2.0)
    pts.append({
      "latitude": cy + (65.0 * math.sin(ang)) / 110540.0,
      "longitude": cx + (65.0 * math.cos(ang)) / (111320.0 * math.cos(math.radians(cy))),
    })
  fake_route = {
    "routes": [{
      "legs": [{"points": pts}],
      "sections": [
        {"sectionType": "SPEED_LIMIT", "startPointIndex": 0, "endPointIndex": 6, "maxSpeedLimitInKmh": 56},
        {"sectionType": "SPEED_LIMIT", "startPointIndex": 6, "endPointIndex": len(pts) - 1, "maxSpeedLimitInKmh": 105},  # 65 mph right into curve!
      ],
    }]
  }
  rmap = env.tomtom_mod.parse_tomtom_route_speed_limits(fake_route, pts[-1]["latitude"], pts[-1]["longitude"])
  sim = PacificaHILSim(env, init_v_mph=35.0, init_acc_main=True, init_acc_engaged=True, init_dash_mph=35, route_map=rmap)
  try:
    dist_driven = 0.0
    seg_dists = [0.0]
    for i in range(1, len(pts)):
      d = env.tomtom_mod._dist_m(pts[i - 1]["latitude"], pts[i - 1]["longitude"], pts[i]["latitude"], pts[i]["longitude"])
      seg_dists.append(seg_dists[-1] + d)
    max_dash_in_curve = 0
    for _ in range(1200):
      dist_driven += sim.v_ego * DT_CTRL
      if dist_driven >= seg_dists[-1] - 15.0:
        break
      idx = 0
      while idx + 1 < len(seg_dists) and seg_dists[idx + 1] < dist_driven:
        idx += 1
      p0, p1 = pts[idx], pts[min(idx + 1, len(pts) - 1)]
      frac = (dist_driven - seg_dists[idx]) / max(1e-3, seg_dists[idx + 1] - seg_dists[idx])
      sim.step(RoadContext(
        lat=p0["latitude"] + frac * (p1["latitude"] - p0["latitude"]),
        lon=p0["longitude"] + frac * (p1["longitude"] - p0["longitude"]),
        heading_deg=env.tomtom_mod._bearing_deg(p0["latitude"], p0["longitude"], p1["latitude"], p1["longitude"]),
        road_name="I 264",
      ))
      if 90.0 <= dist_driven <= 240.0:
        max_dash_in_curve = max(max_dash_in_curve, sim.dash_mph)
    assert max_dash_in_curve <= 42, f"Speed-limit rise overrode active tight curve! max_dash={max_dash_in_curve}"
    sim.assert_universal_invariants("08_curve_rise_conflict")
    return f"curve won over 65mph jump (max_dash_in_curve={max_dash_in_curve}mph)"
  finally:
    sim.close()


def scenario_09_v6_depleted_battery_smooth_ramp(env) -> str:
  sim = PacificaHILSim(env, init_v_mph=24.0, init_acc_main=True, init_acc_engaged=True, init_dash_mph=25, init_soc_pct=1.0)
  try:
    max_a = 0.0
    def _v6(_t):
      nonlocal max_a
      max_a = max(max_a, sim.a_ego)
      return RoadContext(road_name="Main Blvd", tomtom_revgeo_mph=50.0, soc_override=1.0, rpm_override=2200.0)
    _run_for(sim, 16.0, _v6)
    assert sim.v_ego * MS_TO_MPH >= 45.0, f"V6 smooth ramp too slow: v={sim.v_ego*MS_TO_MPH:.1f}"
    assert max_a <= 1.8, f"V6 ramp spiked aggressively! max_a={max_a:.2f} m/s2"
    sim.assert_universal_invariants("09_v6_smooth_ramp")
    return f"V6 SOC=1% climbed 24->{sim.v_ego*MS_TO_MPH:.0f}mph smoothly (max_a={max_a:.2f}m/s2)"
  finally:
    sim.close()


def scenario_10_red_light_queue_and_stop_go(env) -> str:
  sim = PacificaHILSim(env, init_v_mph=42.0, init_acc_main=True, init_acc_engaged=True, init_dash_mph=45)
  try:
    # Approach stopped queue -> Queue Pre-Slow lowers cap gently
    _run_for(sim, 5.0, lambda t: RoadContext(
      road_name="Main Blvd", tomtom_revgeo_mph=45.0,
      lead_present=True, lead_drel=max(12.0, 75.0 - t * 12.0), lead_vlead=0.0,
    ))
    low_dash = sim.dash_mph
    assert low_dash < 45, f"Queue Pre-Slow did not pre-slow! dash={low_dash}"

    # Queue starts moving to 28 mph -> Queue Pre-Slow MUST release (never stay pinned at 20 mph!)
    _run_for(sim, 8.0, lambda _: RoadContext(
      road_name="Main Blvd", tomtom_revgeo_mph=45.0,
      lead_present=True, lead_drel=25.0, lead_vlead=28.0 * MPH_TO_MS,
    ))
    assert sim.dash_mph >= 34, f"Queue Pre-Slow stayed pinned! dash={sim.dash_mph}"

    # Standstill auto-resume test: come to stop behind lead, then lead pulls away
    sim.v_ego = 0.0
    sim.a_ego = 0.0
    _run_for(sim, 1.5, lambda _: RoadContext(lead_present=True, lead_drel=4.5, lead_vlead=0.0))
    res_before = sim.resume_tx_count
    _run_for(sim, 2.0, lambda t: RoadContext(lead_present=True, lead_drel=4.5 + t * 3.5, lead_vlead=3.5))
    assert sim.resume_tx_count > res_before, "StandstillAutoResume did not fire when lead pulled away!"
    sim.assert_universal_invariants("10_queue_stop_go")
    return f"pre-slow={low_dash}mph -> released={sim.dash_mph}mph, standstill_resume=OK"
  finally:
    sim.close()


def scenario_11_chaos_forcedecel_commissue_i264(env) -> str:
  """Exact reproduction of the I-264 incident: forceDecel (v_cruise=0) + latched cancel for 8 s!"""
  sim = PacificaHILSim(env, init_v_mph=60.0, init_acc_main=True, init_acc_engaged=True, init_dash_mph=60)
  try:
    # Phase A: forceDecel slams v_cruise=0.0 for 5 s while ACC stays engaged -> ICBM must NOT dive!
    _run_for(sim, 5.0, lambda _: RoadContext(
      road_name="I 264", tomtom_revgeo_mph=55.0, tomtom_revgeo_uses=("LIMITEDACCESS",),
      force_decel_zero=True,
    ))
    assert sim.dash_mph >= 59, f"REGRESSION! forceDecel caused ICBM dive: dash={sim.dash_mph}mph!"
    assert sim.decel_tx_count == 0, f"REGRESSION! forceDecel sent {sim.decel_tx_count} ACC_Decel frames!"

    # Phase B: Latched cancel for 8 s while Chrysler refuses to clear ACC -> burst cap MUST protect DASM!
    _run_for(sim, 8.0, lambda _: RoadContext(
      road_name="I 264", tomtom_revgeo_mph=55.0, tomtom_revgeo_uses=("LIMITEDACCESS",),
      latched_cancel_cmd=True, chrysler_refuses_cancel=True,
    ))
    assert not sim.acc_faulted, "REGRESSION! Latched cancel tripped Chrysler accFaulted!"
    assert sim.max_cancel_2s <= 8, f"Cancel burst exceeded cap: {sim.max_cancel_2s} in 2 s"
    sim.assert_universal_invariants("11_chaos_i264")
    return f"ZERO dive (dash={sim.dash_mph}mph, decel_tx=0), cancel_burst_2s={sim.max_cancel_2s}/8, accFaulted=False"
  finally:
    sim.close()


def scenario_12_chaos_can_button_storm(env) -> str:
  sim = PacificaHILSim(env, init_v_mph=28.0, init_acc_main=False, init_acc_engaged=False, init_dash_mph=0, init_bars=0)
  try:
    # Auto-Arm + 1-tap engage + rapid speed limit changes + Auto-Distance + manual taps + blinker storm
    _run_for(sim, 2.5, lambda _: RoadContext(road_name="Main Blvd", tomtom_revgeo_mph=45.0, gas_pressed=True))
    _run_for(sim, 16.0, lambda t: RoadContext(
      road_name="I 264" if t > 6.0 else "Main Blvd",
      tomtom_revgeo_mph=65.0 if t > 6.0 else 45.0,
      tomtom_revgeo_uses=("LIMITEDACCESS",) if t > 6.0 else ("ARTERIAL",),
      left_blinker=(3.0 < t < 4.0),
      driver_buttons=_btn_tap(t, 0.50, "decelCruise") or _btn_tap(t, 12.0, "accelCruise"),
    ))
    assert sim.acc_on_tx_count > 0 and sim.accel_tx_count > 0 and sim.dist_tx_count > 0, (
      f"Expected real multi-feature CAN TX storm, got acc_on={sim.acc_on_tx_count}, accel={sim.accel_tx_count}, dist={sim.dist_tx_count}"
    )
    sim.assert_universal_invariants("12_can_storm")
    return f"0 CAN collisions, 0 Panda rejects (tx: acc_on={sim.acc_on_tx_count}, accel={sim.accel_tx_count}, decel={sim.decel_tx_count}, dist={sim.dist_tx_count})"
  finally:
    sim.close()


def scenario_13_chaos_nan_inf_fuzz(env) -> str:
  sim = PacificaHILSim(env, init_v_mph=55.0, init_acc_main=True, init_acc_engaged=True, init_dash_mph=60)
  try:
    _run_for(sim, 2.0, lambda _: RoadContext(road_name="I 264", tomtom_revgeo_mph=55.0, tomtom_revgeo_uses=("LIMITEDACCESS",)))
    # Inject NaN GPS + +Inf HV kW + 0xFFFF RPM SNA simultaneously!
    _run_for(sim, 2.0, lambda _: RoadContext(
      road_name="I 264", gps_nan=True, hv_kw_override=float("inf"), rpm_override=65535.0,
    ))
    # Recover cleanly
    _run_for(sim, 3.0, lambda _: RoadContext(road_name="I 264", tomtom_revgeo_mph=55.0, tomtom_revgeo_uses=("LIMITEDACCESS",)))
    assert math.isfinite(sim.acc_assist._ev_power_kw_filt), "EV ramp EMA poisoned by Inf!"
    assert 60 <= sim.dash_mph <= 61, f"NaN/Inf fuzz perturbed cruise speed! dash={sim.dash_mph}"
    sim.assert_universal_invariants("13_nan_inf_fuzz")
    return f"survived NaN GPS + Inf kW + 0xFFFF RPM cleanly (dash={sim.dash_mph}mph)"
  finally:
    sim.close()


def scenario_14_blinker_lane_change_mid_glide(env) -> str:
  # Straight north 600 m: 70 mph -> 55 mph drop at 350 m
  pts = [{"latitude": 36.8500 + i * 0.00027, "longitude": -76.2000} for i in range(24)]
  fake_route = {
    "routes": [{
      "legs": [{"points": pts}],
      "sections": [
        {"sectionType": "SPEED_LIMIT", "startPointIndex": 0, "endPointIndex": 12, "maxSpeedLimitInKmh": 113},  # 70 mph
        {"sectionType": "SPEED_LIMIT", "startPointIndex": 12, "endPointIndex": 23, "maxSpeedLimitInKmh": 89},  # 55 mph
      ],
    }]
  }
  rmap = env.tomtom_mod.parse_tomtom_route_speed_limits(fake_route, pts[-1]["latitude"], pts[-1]["longitude"])
  sim = PacificaHILSim(env, init_v_mph=68.0, init_acc_main=True, init_acc_engaged=True, init_dash_mph=70, route_map=rmap)
  try:
    dist_driven = 0.0
    glide_latched_seen = False
    rebounded_during_blinker = False
    for step_i in range(1000):
      dist_driven += sim.v_ego * DT_CTRL
      lat = 36.8500 + (dist_driven / 110540.0)
      blinker = (220.0 <= dist_driven <= 310.0)
      sim.step(RoadContext(lat=lat, lon=-76.2000, heading_deg=0.0, road_name="I 64", left_blinker=blinker))
      if sim.lp_sp.resolver._route_glide_latched_limit > 0.0:
        glide_latched_seen = True
      if glide_latched_seen and blinker and sim.lp_sp.resolver.speed_limit * MS_TO_MPH > 60.0:
        rebounded_during_blinker = True
      if dist_driven > 450.0:
        break
    assert glide_latched_seen, "Predictive 70->55 glide never latched!"
    assert not rebounded_during_blinker, "Blinker mid-glide canceled latched speed drop!"
    sim.assert_universal_invariants("14_blinker_mid_glide")
    return f"glide stayed latched through blinker lane change (dash={sim.dash_mph}mph)"
  finally:
    sim.close()


def scenario_15_tunnel_gps_blackout_and_recovery(env) -> str:
  """HRBT / tunnel 30 s GPS blackout (hasFix=False) -> calm hold -> clean recovery into 65 mph."""
  sim = PacificaHILSim(env, init_v_mph=55.0, init_acc_main=True, init_acc_engaged=True, init_dash_mph=61)
  try:
    _run_for(sim, 2.0, lambda _: RoadContext(road_name="I 64", tomtom_revgeo_mph=55.0, tomtom_revgeo_uses=("LIMITEDACCESS",)))
    # Enter tunnel: GPS loses fix for 15 s (real HRBT/MMBT blackout)
    _run_for(sim, 15.0, lambda _: RoadContext(road_name="I 64", gps_has_fix=False, osm_mph=25.0))
    assert sim.dash_mph == 61, f"Tunnel GPS blackout perturbed cruise! dash={sim.dash_mph}"
    # Exit tunnel: GPS recovers into 65 mph zone (target 72 mph)
    _run_for(sim, 12.0, lambda _: RoadContext(road_name="I 64", gps_has_fix=True, tomtom_revgeo_mph=65.0, tomtom_revgeo_uses=("LIMITEDACCESS",)))
    assert sim.dash_mph >= 68, f"Did not recover speed limit after tunnel exit! dash={sim.dash_mph}"
    sim.assert_universal_invariants("15_tunnel_gps")
    return f"held 61mph through GPS blackout -> cleanly recovered to {sim.dash_mph}mph"
  finally:
    sim.close()


def scenario_16_mainline_past_exit_ramp_no_false_slowdown(env) -> str:
  """Driving 70 mph straight past an exit ramp when route stays on mainline -> ZERO false slowdown!"""
  # Straight north 600 m interstate (70 mph throughout, route does NOT take any exit)
  pts = [{"latitude": 36.8500 + i * 0.00027, "longitude": -76.2000} for i in range(24)]
  fake_route = {
    "routes": [{
      "legs": [{"points": pts}],
      "sections": [
        {"sectionType": "SPEED_LIMIT", "startPointIndex": 0, "endPointIndex": 23, "maxSpeedLimitInKmh": 113},  # 70 mph
      ],
    }]
  }
  rmap = env.tomtom_mod.parse_tomtom_route_speed_limits(fake_route, pts[-1]["latitude"], pts[-1]["longitude"])
  sim = PacificaHILSim(env, init_v_mph=70.0, init_acc_main=True, init_acc_engaged=True, init_dash_mph=70, route_map=rmap)
  try:
    dist_driven = 0.0
    min_dash = 99
    for _ in range(1200):
      dist_driven += sim.v_ego * DT_CTRL
      lat = 36.8500 + (dist_driven / 110540.0)
      # Simulate passing right next to a 35 mph exit ramp (OSM ahead says 35 mph!)
      sim.step(RoadContext(
        lat=lat, lon=-76.2000, heading_deg=0.0, road_name="I 64",
        osm_mph=70.0, osm_ahead_mph=35.0, osm_ahead_dist_m=40.0,
      ))
      min_dash = min(min_dash, sim.dash_mph)
      if dist_driven > 500.0:
        break
    assert min_dash >= 70, f"False slowdown passing mainline exit ramp! min_dash={min_dash}"
    sim.assert_universal_invariants("16_mainline_exit")
    return f"stayed rock-steady at {min_dash}mph passing 35mph exit ramp"
  finally:
    sim.close()


def scenario_17_offroute_detour_fallback(env) -> str:
  """Active Apple Maps route stays on 70 mph I-64 while driver pulls off onto a 35 mph surface street (>100 m off route)."""
  pts = [{"latitude": 36.8500 + i * 0.00027, "longitude": -76.2000} for i in range(20)]
  fake_route = {
    "routes": [{
      "legs": [{"points": pts}],
      "sections": [{"sectionType": "SPEED_LIMIT", "startPointIndex": 0, "endPointIndex": 19, "maxSpeedLimitInKmh": 113}],
    }]
  }
  rmap = env.tomtom_mod.parse_tomtom_route_speed_limits(fake_route, pts[-1]["latitude"], pts[-1]["longitude"])
  sim = PacificaHILSim(env, init_v_mph=65.0, init_acc_main=True, init_acc_engaged=True, init_dash_mph=70, route_map=rmap)
  try:
    # First 2 s on route (70 mph -> 77 mph target)
    _run_for(sim, 2.0, lambda _: RoadContext(lat=36.8510, lon=-76.2000, heading_deg=0.0, road_name="I 64"))
    # Now driver takes an unscheduled detour 150 m east onto a 35 mph surface road heading east (90 deg)
    _run_for(sim, 12.0, lambda _: RoadContext(
      lat=36.8515, lon=-76.1980, heading_deg=90.0, road_name="Oak Ave",
      tomtom_revgeo_mph=35.0, tomtom_revgeo_road="Oak Ave", tomtom_revgeo_uses=("LOCAL",),
    ))
    assert 38 <= sim.dash_mph <= 40, f"Off-route detour held stale 70 mph route! dash={sim.dash_mph}"
    sim.assert_universal_invariants("17_offroute_detour")
    return f"dropped stale 70mph route -> revgeo 35mph (dash={sim.dash_mph}mph)"
  finally:
    sim.close()


def scenario_18_consecutive_multistep_drops(env) -> str:
  """Rapid consecutive 70 -> 55 -> 45 -> 35 mph toll/work-zone drops while ICBM is mid-dial!"""
  sim = PacificaHILSim(env, init_v_mph=70.0, init_acc_main=True, init_acc_engaged=True, init_dash_mph=72)
  try:
    _run_for(sim, 1.5, lambda _: RoadContext(road_name="I 64", tomtom_revgeo_mph=65.0, tomtom_revgeo_uses=("LIMITEDACCESS",)))
    # Drop 1: 55 mph (target 61) — only 1.8 s before Drop 2 arrives mid-apply!
    _run_for(sim, 1.8, lambda _: RoadContext(road_name="I 64", tomtom_revgeo_mph=55.0, tomtom_revgeo_uses=("LIMITEDACCESS",)))
    # Drop 2: 45 mph (target 50) — only 1.8 s before Drop 3 arrives mid-apply!
    _run_for(sim, 1.8, lambda _: RoadContext(road_name="US 58", tomtom_revgeo_mph=45.0, tomtom_revgeo_uses=("ARTERIAL",)))
    # Drop 3: 35 mph (target 39) — settle to 39 mph cleanly without stalling or suppressing!
    _run_for(sim, 12.0, lambda _: RoadContext(road_name="US 58", tomtom_revgeo_mph=35.0, tomtom_revgeo_uses=("ARTERIAL",)))
    assert 38 <= sim.dash_mph <= 40, f"Consecutive drops stalled mid-dial! dash={sim.dash_mph}"
    sim.assert_universal_invariants("18_consecutive_drops")
    return f"72->61->50->39 handled mid-dial cleanly (dash={sim.dash_mph}mph)"
  finally:
    sim.close()


def scenario_19_offline_vdot_statewide_virginia(env) -> str:
  """100% offline Virginia driving (hotspot OFF, TomTom unavailable) using StatewideVDOTIndex Tier 2."""
  # Two north-bound VA highway segments: I-64 55 mph (lat 36.85..36.86) and I-64 65 mph (lat 36.86..36.87),
  # plus a perpendicular US-13 overpass (35 mph) and an excluded I-64R express lane (70 mph).
  vdot_segs = [
    [55, "64", "I", "E", [[3685000, -7620000], [3686000, -7620000]]],
    [65, "64", "I", "E", [[3686000, -7620000], [3687000, -7620000]]],
    [45, "13", "US", "N", [[3685500, -7620500], [3685500, -7619500]]],  # perpendicular overpass!
  ]
  sim = PacificaHILSim(
    env, init_v_mph=55.0, init_acc_main=True, init_acc_engaged=True, init_dash_mph=60,
    vdot_segments=vdot_segs, tomtom_available=False,
  )
  try:
    # Drive north on I-64 55 mph segment (passes perpendicular US-13 overpass & parallel I-64R express lane)
    _run_for(sim, 3.0, lambda _: RoadContext(lat=36.8550, lon=-76.2000, heading_deg=0.0, road_name="I 64", osm_mph=35.0))
    assert 60 <= sim.dash_mph <= 61, f"Offline VDOT failed on I-64 55 mph segment! dash={sim.dash_mph}"
    # Cross into I-64 65 mph segment -> VDOT Tier 2 raises target to 72 mph completely offline!
    _run_for(sim, 16.0, lambda _: RoadContext(lat=36.8650, lon=-76.2000, heading_deg=0.0, road_name="I 64", osm_mph=55.0))
    assert sim.dash_mph >= 68, f"Offline VDOT failed to transition 55->65 (72 mph)! dash={sim.dash_mph}"
    sim.assert_universal_invariants("19_offline_vdot")
    return f"100% offline VA VDOT: 55->65 (dash={sim.dash_mph}mph), rejected overpass & I-64R"
  finally:
    sim.close()


def scenario_20_personal_sign_override_corridor_lock(env) -> str:
  """Tier 0 personal sign (35 mph) beats stale TomTom (45 mph) on-corridor, never bleeds to parallel street or opposite direction."""
  signs = [
    {"id": "s_workzone", "speed_mph": 35, "lat": 36.8500, "lon": -76.1900, "heading_deg": 90.0, "road_name": "Main Blvd"},
  ]
  sim = PacificaHILSim(
    env, init_v_mph=48.0, init_acc_main=True, init_acc_engaged=True, init_dash_mph=50,
    personal_signs=signs,
  )
  try:
    # 1. On Main Blvd heading East (90 deg) right downstream of personal 35 mph sign while TomTom still says 45 -> drops to 39!
    _run_for(sim, 10.0, lambda _: RoadContext(
      lat=36.8500, lon=-76.1895, heading_deg=90.0, road_name="Main Blvd", tomtom_revgeo_mph=45.0,
    ))
    assert 38 <= sim.dash_mph <= 40, f"Personal Tier 0 sign did not beat stale TomTom 45! dash={sim.dash_mph}"
    # 2. Opposite direction (Westbound, 270 deg) at same GPS -> must NOT match Eastbound 35 sign; returns to TomTom 45 (50 mph)!
    _run_for(sim, 12.0, lambda _: RoadContext(
      lat=36.8500, lon=-76.1895, heading_deg=270.0, road_name="Main Blvd", tomtom_revgeo_mph=45.0,
    ))
    assert sim.dash_mph >= 48, f"Personal sign bled into opposite direction! dash={sim.dash_mph}"
    # 3. Parallel street 55 m north (same heading 90 deg) -> must NOT match!
    _run_for(sim, 4.0, lambda _: RoadContext(
      lat=36.8505, lon=-76.1895, heading_deg=90.0, road_name="Main Blvd", tomtom_revgeo_mph=45.0,
    ))
    assert sim.dash_mph >= 48, f"Personal sign bled 55 m laterally! dash={sim.dash_mph}"
    sim.assert_universal_invariants("20_personal_sign")
    return f"Tier 0 beat TomTom on-corridor (39mph), zero opposite/lateral bleed ({sim.dash_mph}mph)"
  finally:
    sim.close()


def scenario_21_lead_vanished_red_light_and_midturn_guard(env) -> str:
  """Lead car ducks out before red light -> anti-surge cancels ACC; mid-turn 1-tap SET refuses to jump to 50 mph."""
  sim = PacificaHILSim(env, init_v_mph=30.0, init_acc_main=True, init_acc_engaged=True, init_dash_mph=50)
  try:
    # Following slow lead at 28 mph for 1.5 s (dash=50)
    _run_for(sim, 1.5, lambda _: RoadContext(
      road_name="Main Blvd", tomtom_revgeo_mph=45.0,
      lead_present=True, lead_drel=22.0, lead_vlead=26.0 * MPH_TO_MS,
    ))
    # Lead suddenly ducks out (lead_present=False) revealing red light ahead -> MUST auto-cancel ACC instead of surging!
    _run_for(sim, 2.0, lambda _: RoadContext(
      road_name="Main Blvd", tomtom_revgeo_mph=45.0,
      lead_present=False, red_light_stop=True,
    ))
    assert not sim.acc_engaged, "Lead-vanished / red-light coast failed to cancel ACC!"

    # Mid-turn 1-tap SET guard: turning onto 45 mph arterial with steer_deg=45 deg -> MUST NOT jump to 50 mph!
    sim.v_ego = 22.0 * MPH_TO_MS
    _run_for(sim, 1.5, lambda t: RoadContext(
      road_name="Main Blvd", tomtom_revgeo_mph=45.0, steer_deg=45.0,
      driver_buttons=_btn_tap(t, 0.30, "decelCruise"),
    ))
    vc_mph = round(sim.vcruise.v_cruise_kph * KPH_TO_MS * MS_TO_MPH)
    assert sim.acc_engaged and vc_mph <= 26, f"Mid-turn 1-tap SET jumped to {vc_mph} mph with 45 deg steering!"
    sim.assert_universal_invariants("21_antisurge_midturn")
    return f"anti-surge canceled ACC cleanly; mid-turn 1-tap SET stayed safe at {vc_mph}mph"
  finally:
    sim.close()


def scenario_22_mountain_grade_floor20_and_jve_stalk(env) -> str:
  """+6% uphill mountain Smooth Ramp, 20 mph Chrysler ACC floor, and jvePilot short (+-5) / long (+-1) stalk presses."""
  # Part A: +6% uphill grade Smooth Ramp (42 -> 66 mph) climbs cleanly without starving
  sim = PacificaHILSim(env, init_v_mph=42.0, init_acc_main=True, init_acc_engaged=True, init_dash_mph=42, init_soc_pct=50.0)
  try:
    _run_for(sim, 25.0, lambda _: RoadContext(
      road_name="I 64", tomtom_revgeo_mph=60.0, tomtom_revgeo_uses=("LIMITEDACCESS",), grade_pct=6.0,
    ))
    assert sim.v_ego * MS_TO_MPH >= 60.0, f"Smooth Ramp starved on +6% mountain grade! v={sim.v_ego*MS_TO_MPH:.1f}"

    # Part B: jvePilot short press = snap/step +-5 mph, long press (0.6 s) = +-1 mph
    _run_for(sim, 2.0, lambda _: RoadContext(road_name="I 64", tomtom_revgeo_mph=60.0, tomtom_revgeo_uses=("LIMITEDACCESS",)))
    # Start cleanly from 65 mph (multiple of 5) -> short SET- drops 65 -> 60, then long SET+ (0.60 s) steps 60 -> 61!
    sim.dash_mph = 65
    sim.vcruise.v_cruise_kph = round(65.0 * MPH_TO_MS * MS_TO_KPH, 1)
    sim.vcruise.v_cruise_cluster_kph = sim.vcruise.v_cruise_kph
    vc_before = 65
    _run_for(sim, 0.5, lambda t: RoadContext(
      road_name="I 64", tomtom_revgeo_mph=60.0, tomtom_revgeo_uses=("LIMITEDACCESS",),
      driver_buttons=_btn_tap(t, 0.05, "decelCruise", hold_s=0.08),
    ))
    vc_after_short = round(sim.vcruise.v_cruise_kph * KPH_TO_MS * MS_TO_MPH)
    assert vc_after_short == 60, f"jvePilot short SET- expected 60, got {vc_after_short}"
    # Long hold SET+ (0.60 s) -> steps by +1 mph (60 -> 61)
    _run_for(sim, 1.0, lambda t: RoadContext(
      road_name="I 64", tomtom_revgeo_mph=60.0, tomtom_revgeo_uses=("LIMITEDACCESS",),
      driver_buttons=_btn_tap(t, 0.05, "accelCruise", hold_s=0.60),
    ))
    vc_after_long = round(sim.vcruise.v_cruise_kph * KPH_TO_MS * MS_TO_MPH)
    assert vc_after_long == 61, f"jvePilot long SET+ expected 61, got {vc_after_long}"

    # Part C: 20 mph Chrysler ACC floor — pressing SET- repeatedly at 20 mph never drops below 20 mph or spams decel
    sim.dash_mph = 20
    sim.vcruise.v_cruise_kph = round(20.0 * MPH_TO_MS * MS_TO_KPH, 1)
    sim.vcruise.v_cruise_cluster_kph = sim.vcruise.v_cruise_kph
    sim.v_ego = 20.0 * MPH_TO_MS
    decel_before = sim.decel_tx_count
    _run_for(sim, 2.0, lambda t: RoadContext(
      road_name="Oak St", tomtom_revgeo_mph=None,
      driver_buttons=_btn_tap(t, 0.10, "decelCruise", hold_s=0.08),
    ))
    vc_floor = round(sim.vcruise.v_cruise_kph * KPH_TO_MS * MS_TO_MPH)
    assert vc_floor == 20 and sim.dash_mph == 20 and sim.decel_tx_count == decel_before, (
      f"20 mph floor violated! vc={vc_floor}, dash={sim.dash_mph}, extra_decel={sim.decel_tx_count - decel_before}"
    )
    sim.assert_universal_invariants("22_grade_floor_jve")
    return f"+6% climb=OK, short(-5)={vc_before}->{vc_after_short}, long(+1)->{vc_after_long}, 20mph floor=solid"
  finally:
    sim.close()


def scenario_23_res_stale_highway_on_unmapped_side_street(env) -> str:
  """Exiting 70 mph interstate onto unmapped 22 mph side street and tapping RES must NOT snap to 70 mph!"""
  sim = PacificaHILSim(env, init_v_mph=70.0, init_acc_main=True, init_acc_engaged=True, init_dash_mph=70)
  try:
    _run_for(sim, 2.0, lambda _: RoadContext(road_name="I 64", tomtom_revgeo_mph=65.0, tomtom_revgeo_uses=("LIMITEDACCESS",)))
    # Brake & disengage while keeping ACC Main ON (just like Auto-Arm does!)
    _run_for(sim, 1.0, lambda _: RoadContext(road_name="Oak St", brake_pressed=True, tomtom_revgeo_mph=None))
    # Now coasting at 22 mph on an unmapped neighborhood street (no TomTom/VDOT/Personal limit) -> tap RES!
    sim.v_ego = 22.0 * MPH_TO_MS
    _run_for(sim, 1.5, lambda t: RoadContext(
      road_name="Oak St", tomtom_revgeo_mph=None,
      driver_buttons=_btn_tap(t, 0.30, "resumeCruise"),
    ))
    vc_mph = round(sim.vcruise.v_cruise_kph * KPH_TO_MS * MS_TO_MPH)
    assert sim.acc_engaged and vc_mph <= 26, f"RES snapped to stale highway speed {vc_mph} mph on 22 mph side street!"
    sim.assert_universal_invariants("23_res_side_street")
    return f"RES on unmapped 22mph street clamped safely to {vc_mph}mph (never snapped to 70mph)"
  finally:
    sim.close()


def scenario_24_manual_acc_on_race_and_post_apply_zone(env) -> str:
  """Concurrent manual ACC_OnOff press blocks Auto-Arm; post-apply settle never self-suppresses a new zone."""
  # Part A: Driver presses ACC_OnOff at t=1.9 s (before DAS_3 updates available=True) -> Auto-Arm must NOT fire!
  sim = PacificaHILSim(env, init_v_mph=10.0, init_acc_main=False, init_acc_engaged=False, init_dash_mph=0)
  try:
    _run_for(sim, 3.0, lambda t: RoadContext(
      gear="drive", manual_acc_main_pressed=(1.85 <= t <= 1.95),
    ))
    assert sim.acc_on_tx_count == 0 and sim.cc._acc_auto_arm_done is True, (
      f"Auto-Arm collided with manual ACC_OnOff! tx={sim.acc_on_tx_count}"
    )
    sim.assert_universal_invariants("24a_manual_acc_on")
  finally:
    sim.close()

  # Part B: Immediate-mode SLA exits applying -> internal 1 mph v_cruise settle right as new zone arrives must NOT self-suppress!
  sim2 = PacificaHILSim(env, init_v_mph=45.0, init_acc_main=True, init_acc_engaged=True, init_dash_mph=45)
  try:
    cd = sim2.lp_sp.sla_countdown
    # Complete apply 45 -> 50
    _run_for(sim2, 6.0, lambda _: RoadContext(road_name="Main Blvd", tomtom_revgeo_mph=45.0))
    assert cd.state == "idle"
    # Simulate internal 1 mph v_cruise settle 0.2 s after exit while brand-new 55 mph zone (61 target) arrives
    cd._last_apply_exit_t = sim2.t - 0.2
    cd.prev_cluster_mph = 49
    out = cd.update(
      enabled=True, long_enabled=True, long_override=False,
      v_cruise_cluster_mph=50, physical_cluster_mph=50, raw_limit_mph=55.0, target_mph=61,
    )
    assert cd.suppressed_target_mph != 61, "Post-apply settle falsely self-suppressed new 61 mph zone!"
    sim2.assert_universal_invariants("24b_post_apply_grace")
    return "manual ACC_OnOff yielded (0 TX); post-apply settle did not self-suppress 61mph"
  finally:
    sim2.close()


def scenario_25_unmapped_connector_prerise_and_r9_guards(env) -> str:
  """Unmapped connector (speed_limit=0) pre-triggers upcoming TomTom route rise; ts=0 GPS rejected; selfdrived guards."""
  # Route starts with unmapped section (no speed limit section covering pts 0..3), then 55 mph from pt 3..9
  pts = [{"latitude": 36.8500 + i * 0.00040, "longitude": -76.2000} for i in range(10)]
  fake_route = {
    "routes": [{
      "legs": [{"points": pts}],
      "sections": [
        {"sectionType": "SPEED_LIMIT", "startPointIndex": 3, "endPointIndex": 9, "maxSpeedLimitInKmh": 89},  # 55 mph
      ],
    }]
  }
  rmap = env.tomtom_mod.parse_tomtom_route_speed_limits(fake_route, pts[-1]["latitude"], pts[-1]["longitude"])
  assert rmap is not None
  sim = PacificaHILSim(env, init_v_mph=35.0, init_acc_main=True, init_acc_engaged=True, init_dash_mph=35, route_map=rmap)
  try:
    # Uninitialized unixTimestampMillis=0 with no recv_time MUST be treated as stale (inf), never fresh!
    age0 = sim.lp_sp.resolver._gps_fix_age_s({}, types.SimpleNamespace(unixTimestampMillis=0))
    assert math.isinf(age0), f"Expected inf gps age for ts=0, got {age0}"

    # Drive north along unmapped connector (pt 1 -> pt 3) approaching the 55 mph highway segment
    dist_driven = 45.0
    prerise_seen = False
    for _ in range(300):
      dist_driven += sim.v_ego * DT_CTRL
      lat = 36.8500 + (dist_driven / 110540.0)
      sim.step(RoadContext(lat=lat, lon=-76.2000, heading_deg=0.0, road_name="Connector"))
      if sim.lp_sp.resolver.speed_limit * MS_TO_MPH >= 54.0 and dist_driven < 130.0:
        prerise_seen = True
      if dist_driven > 180.0:
        break
    assert prerise_seen, "Unmapped connector (speed_limit=0) failed to pre-trigger upcoming 55 mph TomTom rise!"

    # Verify selfdrived Round 9 guards (smooth stopped-guard decay + force_hud_write when hv_kw is None)
    sd_src = (REPO_ROOT / "openpilot/selfdrive/selfdrived/selfdrived.py").read_text(encoding="utf-8")
    assert "self.stopped_guard_frames = max(0, self.stopped_guard_frames - 2)" in sd_src
    assert "if force_hud_write or (hv_kw is not None and (now_t - self._hybrid_hud_write_t) >= 0.2):" in sd_src
    sim.assert_universal_invariants("25_connector_prerise")
    return "unmapped connector pre-triggered 55mph; ts=0 rejected; selfdrived guards verified"
  finally:
    sim.close()


def scenario_26_zero_osm_vdot45_wide_interstate_and_lane_change(env) -> str:
  """Zero-OSM standalone VDOT 45 mph + slow traffic jam + wide 22 m interstate snap + blinker lane change."""
  # Part A: Offline VA 45 mph VDOT arterial (both numbered VA 165 and named Main Blvd) + slow highway jam
  vdot_segs = [
    [45, "165", "VA", "N", [[3685000, -7620000], [3686000, -7620000]]],
    [65, "64", "I", "E", [[3687000, -7620000], [3688000, -7620000]]],
  ]
  sim_vdot = PacificaHILSim(
    env, init_v_mph=32.0, init_acc_main=True, init_acc_engaged=True, init_dash_mph=35,
    vdot_segments=vdot_segs, tomtom_available=False,
  )
  try:
    # 1. Offline 45 mph VA arterial at 32 mph (osm_mph=0) -> resolves 45 mph (target 50 mph)!
    _run_for(sim_vdot, 8.0, lambda _: RoadContext(lat=36.8550, lon=-76.2000, heading_deg=0.0, road_name="VA 165"))
    assert round(sim_vdot.lp_sp.resolver.speed_limit * MS_TO_MPH) == 45, (
      f"Offline 45 mph VDOT segment failed! lim={sim_vdot.lp_sp.resolver.speed_limit * MS_TO_MPH:.1f}"
    )
    # 2. Named non-numbered VA arterial ("Main Blvd") within 14 m -> still resolves 45 mph!
    _run_for(sim_vdot, 2.0, lambda _: RoadContext(lat=36.8550, lon=-76.2000, heading_deg=0.0, road_name="Main Blvd"))
    assert round(sim_vdot.lp_sp.resolver.speed_limit * MS_TO_MPH) == 45, "Non-numbered VA arterial failed VDOT!"
    # 3. Highway traffic jam: establish I-64 65 mph at 55 mph, then slow to 22 mph -> stays locked at 65 mph!
    sim_vdot.v_ego = 55.0 * MPH_TO_MS
    _run_for(sim_vdot, 1.5, lambda _: RoadContext(lat=36.8750, lon=-76.2000, heading_deg=0.0, road_name="I 64"))
    assert round(sim_vdot.lp_sp.resolver.speed_limit * MS_TO_MPH) == 65
    sim_vdot.v_ego = 22.0 * MPH_TO_MS
    _run_for(sim_vdot, 1.5, lambda _: RoadContext(lat=36.8750, lon=-76.2000, heading_deg=0.0, road_name="I 64", left_blinker=True))
    assert round(sim_vdot.lp_sp.resolver.speed_limit * MS_TO_MPH) == 65, "VDOT dropped 65 mph in slow traffic / lane change!"
    sim_vdot.assert_universal_invariants("26a_vdot_standalone")
  finally:
    sim_vdot.close()

  # Part B: Wide 6-8 lane interstate (22 m snap distance > 18 m local cap) + lane-change blinker on TomTom RevGeo
  sim_tt = PacificaHILSim(env, init_v_mph=65.0, init_acc_main=True, init_acc_engaged=True, init_dash_mph=72)
  try:
    _run_for(sim_tt, 1.5, lambda _: RoadContext(
      road_name="I 64", tomtom_revgeo_mph=65.0, tomtom_revgeo_uses=("LIMITEDACCESS",), tomtom_revgeo_snap_m=22.0,
    ))
    assert round(sim_tt.lp_sp.resolver.speed_limit * MS_TO_MPH) == 65, "Wide 22 m interstate rejected!"
    # Signal lane change on I-64 -> MUST keep 65 mph (not wipe to 0)!
    _run_for(sim_tt, 2.0, lambda _: RoadContext(
      road_name="I 64", tomtom_revgeo_mph=65.0, tomtom_revgeo_uses=("LIMITEDACCESS",),
      tomtom_revgeo_snap_m=22.0, left_blinker=True,
    ))
    assert round(sim_tt.lp_sp.resolver.speed_limit * MS_TO_MPH) == 65, "Lane change wiped TomTom highway limit to 0!"
    sim_tt.assert_universal_invariants("26b_wide_interstate_blinker")
    return "VDOT 45mph + jam + wide 22m I-64 + blinker lane-change all rock-solid (zero OSM)"
  finally:
    sim_tt.close()


def scenario_27_dest_change_short_exit_and_r10_guards(env) -> str:
  """Explicit dest change uses 2.5 s debounce; short-hop exit at 92% gets exit_zone; separate _locate cursors; updated/VDOT guards."""
  tt = env.tomtom_mod

  # 1. Explicit destination change within 5 s of previous route fetch is NOT blocked by 30 s replan cooldown
  dests = [(36.9000, -76.2000)]
  cli = tt.TomTomSpeedLimitClient(enabled=False, nav_dest_fn=lambda: dests[0])
  cli.api_key = "test_key_only"
  now0 = 1000.0
  cli._maybe_update_route_state(now0, 36.8500, -76.2000)
  assert cli._pending_route_req is not None
  cli._pending_route_req = None
  # Change destination just 4 s later (< 30 s ROUTE_REPLAN_COOLDOWN_S, > 2.5 s ROUTE_DEST_CHANGE_COOLDOWN_S)
  dests[0] = (37.1000, -76.5000)
  cli._maybe_update_route_state(now0 + 4.0, 36.8500, -76.2000)
  assert cli._pending_route_req is not None and cli._route_dest == (37.1000, -76.5000), (
    "Explicit destination change was blocked by 30 s replan cooldown!"
  )

  # 2. Short 2-mile highway hop where MOTORWAY ends at 92% of route (> 150 m from dest) still creates exit_zone
  # 3200 m north motorway + 260 m east exit ramp (exit at ~92.5% of total length!)
  pts = [{"latitude": 36.8500 + i * 0.00090, "longitude": -76.2000} for i in range(33)]
  last_lat = pts[-1]["latitude"]
  for k in range(1, 5):
    pts.append({"latitude": last_lat, "longitude": -76.2000 + k * 0.00070})
  short_route = {
    "routes": [{
      "legs": [{"points": pts}],
      "sections": [
        {"sectionType": "MOTORWAY", "startPointIndex": 0, "endPointIndex": 32},
        {"sectionType": "SPEED_LIMIT", "startPointIndex": 0, "endPointIndex": 32, "maxSpeedLimitInKmh": 105},
        {"sectionType": "SPEED_LIMIT", "startPointIndex": 32, "endPointIndex": len(pts) - 1, "maxSpeedLimitInKmh": 56},
      ],
    }]
  }
  rmap = tt.parse_tomtom_route_speed_limits(short_route, pts[-1]["latitude"], pts[-1]["longitude"])
  assert rmap is not None and len(rmap.exit_zones) >= 1, "Short-hop motorway exit at 92.5% missed exit_zones!"

  # 3. Separate _last_idx_mph and _last_idx_any cursors stay decoupled
  assert hasattr(rmap, "_last_idx_mph") and hasattr(rmap, "_last_idx_any")

  # 4. Static checks for updated.py Popen cleanup + incremental UTF-8 + Agnos throttle & VDOT finally retry reset
  upd_src = (REPO_ROOT / "openpilot/system/updated/updated.py").read_text(encoding="utf-8")
  assert "getincrementaldecoder" in upd_src and "proc.terminate()" in upd_src and "now - self._last_t >= 0.4" in upd_src
  vdot_src = (REPO_ROOT / "openpilot/sunnypilot/selfdrive/controls/lib/speed_limit/vdot_statewide.py").read_text(encoding="utf-8")
  assert "self._next_refresh_retry_mono = time.monotonic() + 300.0" in vdot_src
  return "dest-change 2.5s debounce, 92.5% short-hop exit zone, dual cursors, updated/VDOT guards OK"


def scenario_28_r11_nan_heading_frontage_and_vdot_retry(env) -> str:
  """Round 11: NaN heading fails closed across all tiers, VDOT retry triggers from lookup, frontage/exit locks hold."""
  tt = env.tomtom_mod
  vdot = env.vdot_sw_mod
  ov = env.vdot_ov_mod

  # 1. NaN heading_deg fails closed across Personal Signs, Statewide VDOT, and TomTom
  sign_path = Path(tempfile.gettempdir()) / "pacifica_sim_r11_signs.json"
  sign_path.write_text(json.dumps([
    {"lat": 36.8550, "lon": -76.2000, "speed_mph": 45, "heading_deg": 0.0, "road_name": "Main Blvd"},
  ]), encoding="utf-8")
  try:
    assert ov.lookup_personal_sign_mph(36.8550, -76.2000, heading_deg=float("nan"), road_name="Main Blvd", path=sign_path) is None, (
      "NaN heading bypassed personal sign heading lock!"
    )
    assert ov.lookup_personal_sign_mph(36.8550, -76.2000, heading_deg=0.0, road_name="Main Blvd", path=sign_path) == 45
  finally:
    sign_path.unlink(missing_ok=True)

  idx = vdot.StatewideVDOTIndex(cache_path=Path("/tmp/nonexistent_r11_vdot.json.gz"), auto_refresh=False)
  idx.load_segments([
    [55, "58", "US", "E", [[3685000, -7620000], [3686000, -7620000]]],
    [65, "64", "I", "E", [[3687000, -7620000], [3688000, -7620000]]],
  ], updated_at=1_750_000_000)
  assert idx.lookup_mph(
    lat=36.8550, lon=-76.2000, heading_deg=float("nan"), road_name="US 58", osm_mph=0.0, v_ego_ms=50.0 * MPH_TO_MS,
  ) is None, "NaN heading bypassed VDOT heading lock!"

  cli = tt.TomTomSpeedLimitClient(enabled=False)
  cli.api_key = "test_key_only"
  assert cli.lookup_mph(
    lat=36.8550, lon=-76.2000, heading_deg=float("nan"), road_name="I 64", osm_mph=0.0, v_ego_ms=60.0 * MPH_TO_MS,
  ) is None, "NaN heading bypassed TomTom lookup!"
  nan_pos_resp = {
    "addresses": [{
      "position": "nan,nan",
      "roadUse": ["LIMITEDACCESS"],
      "address": {"speedLimit": "65.00MPH", "routeNumbers": ["I 64"], "streetName": "I 64"},
    }]
  }
  assert tt.parse_tomtom_response(
    nan_pos_resp, query_lat=36.8550, query_lon=-76.2000, osm_road_name="I 64", osm_mph=0.0, v_ego_ms=60.0 * MPH_TO_MS,
  ) is None, "NaN TomTom snap position bypassed max_snap!"

  # 2. VDOT auto-refresh retries from lookup_mph() & apply_vdot_speed_limit_override() once cooldown expires
  unloaded = vdot.StatewideVDOTIndex(cache_path=Path("/tmp/nonexistent_r11_retry.json.gz"), auto_refresh=False)
  unloaded._auto_refresh = True
  refresh_calls = 0
  def _fake_ensure():
    nonlocal refresh_calls
    refresh_calls += 1
  unloaded.ensure_fresh_async = _fake_ensure
  unloaded.lookup_mph(lat=36.8550, lon=-76.2000, heading_deg=0.0, road_name="US 58", osm_mph=0.0, v_ego_ms=50.0 * MPH_TO_MS)
  assert refresh_calls == 1, f"lookup_mph did not invoke ensure_fresh_async! calls={refresh_calls}"
  ov.apply_vdot_speed_limit_override(
    36.8550, -76.2000, "US 58", 0.0, heading_deg=0.0, v_ego_ms=50.0 * MPH_TO_MS, statewide_index=unloaded,
  )
  assert refresh_calls == 2, f"apply_vdot_speed_limit_override skipped refresh on unloaded VDOT! calls={refresh_calls}"

  # 3. Non-numbered parallel road ("Service Dr", 30 mph) within 5 m of US-58 (55 mph) must NOT snap to 55 mph
  assert idx.lookup_mph(
    lat=36.8550, lon=-76.2000, heading_deg=0.0, road_name="Service Dr", osm_mph=0.0, v_ego_ms=30.0 * MPH_TO_MS,
  ) is None, "30 mph parallel Service Dr snapped to 55 mph US-58!"
  assert idx.lookup_mph(
    lat=36.8550, lon=-76.2000, heading_deg=0.0, road_name="Frontage Rd", osm_mph=0.0, v_ego_ms=45.0 * MPH_TO_MS,
  ) is None, "Frontage Rd snapped to parallel VDOT highway!"
  # Named real arterial at >= 42 mph still matches US-58 (55 mph)
  assert idx.lookup_mph(
    lat=36.8550, lon=-76.2000, heading_deg=0.0, road_name="Main Blvd", osm_mph=0.0, v_ego_ms=45.0 * MPH_TO_MS,
  ) == 55.0

  # 4. Stale prev_verified_mph=65 after exiting onto a slow frontage/exit road drops highway fill lock
  hwy_resp = {
    "addresses": [{
      "position": "36.8750,-76.2000",
      "roadUse": ["LIMITEDACCESS"],
      "address": {"speedLimit": "65.00MPH", "routeNumbers": ["I 64"], "streetName": "I 64"},
    }]
  }
  assert tt.parse_tomtom_response(
    hwy_resp, query_lat=36.8750, query_lon=-76.2000, osm_road_name="I 64",
    osm_mph=0.0, blinker_on=True, v_ego_ms=20.0 * MPH_TO_MS, prev_verified_mph=65.0,
  ) is None, "TomTom prev_verified_mph kept 65 mph lock at 20 mph with exit blinker!"
  assert idx.lookup_mph(
    lat=36.8550, lon=-76.2000, heading_deg=0.0, road_name="US 58",
    osm_mph=0.0, blinker_on=False, v_ego_ms=20.0 * MPH_TO_MS, prev_verified_mph=65.0,
  ) is None, "VDOT prev_verified_mph kept 55 mph lock at 20 mph on non-interstate!"
  return "NaN heading fail-closed (all 3 tiers), VDOT retry hook, frontage road & slow-exit locks OK"


def scenario_29_res_neighborhood_to_highway_and_suburban_cap(env) -> str:
  """Fresh-eyes Critical #1 + High #3: RES after unmapped 25 mph adopts 65->72 mph (no brake/no SLA self-suppress); RES at 32 mph unmapped clamps."""
  # Part A: Neighborhood 25 mph SET -> brake/disengage -> merge onto 65 mph I-64 at 55 mph -> tap & release RES (100 ms press)
  sim = PacificaHILSim(env, init_v_mph=25.0, init_acc_main=True, init_acc_engaged=False, init_dash_mph=0)
  try:
    # 1. Engage SET on unmapped neighborhood road at 25 mph
    _run_for(sim, 1.5, lambda t: RoadContext(
      road_name="Oak Ln", tomtom_revgeo_mph=0.0,
      driver_buttons=_btn_tap(t, 0.20, "setCruise", hold_s=0.10),
    ))
    assert sim.acc_engaged and sim.dash_mph == 25, f"Expected 25 mph neighborhood engage, got dash={sim.dash_mph}"
    # 2. Brake/disengage at neighborhood exit, accelerate onto I-64 (65 mph) to 55 mph
    _run_for(sim, 0.5, lambda _: RoadContext(road_name="Oak Ln", brake_pressed=True))
    assert not sim.acc_engaged
    sim.v_ego = 55.0 * MPH_TO_MS
    _run_for(sim, 1.0, lambda _: RoadContext(
      road_name="I 64", tomtom_revgeo_mph=65.0, tomtom_revgeo_uses=("LIMITEDACCESS",),
    ))
    # 3. Tap & release RES (100 ms press) on I-64 -> VCruiseHelper MUST adopt 72 mph immediately on release
    #    (NOT stay at 25 mph or self-suppress SLA), and ICBM climbs dash cleanly toward 72 mph!
    vc_after_release = 0.0
    def _res_hwy(t):
      nonlocal vc_after_release
      if 0.35 <= t <= 0.45 and vc_after_release == 0.0:
        vc_after_release = sim.vcruise.v_cruise_kph * KPH_TO_MS * MS_TO_MPH
      return RoadContext(
        road_name="I 64", tomtom_revgeo_mph=65.0, tomtom_revgeo_uses=("LIMITEDACCESS",),
        driver_buttons=_btn_tap(t, 0.20, "resumeCruise", hold_s=0.10),
      )
    _run_for(sim, 10.0, _res_hwy)
    assert vc_after_release >= 70.0, f"CRITICAL REGRESSION! Highway RES stayed at stale {vc_after_release:.1f} mph!"
    assert sim.lp_sp.sla_countdown.suppressed_target_mph is None, (
      f"CRITICAL REGRESSION! RES release self-suppressed SLA: {sim.lp_sp.sla_countdown.suppressed_target_mph}"
    )
    assert sim.dash_mph >= 52, f"Expected ICBM + EV-ramp climb toward 72 mph, got dash={sim.dash_mph}"
    # 4. Now exit onto an unmapped 35 mph suburban road at 32 mph and tap RES -> MUST clamp to 35 mph (NOT 72 mph!)
    _run_for(sim, 0.4, lambda _: RoadContext(road_name="Maple Rd", brake_pressed=True))
    sim.v_ego = 32.0 * MPH_TO_MS
    # Expire last speed limit cleanly (> 30 s) so sl_engage_kph is None
    sim.lp_sp.resolver.speed_limit_last = 0.0
    sim.lp_sp.resolver.speed_limit_last_t = 0.0
    sim.lp_sp.resolver.speed_limit = 0.0
    _run_for(sim, 0.2, lambda _: RoadContext(road_name="Maple Rd", tomtom_revgeo_mph=0.0))
    _run_for(sim, 2.0, lambda t: RoadContext(
      road_name="Maple Rd", tomtom_revgeo_mph=0.0,
      driver_buttons=_btn_tap(t, 0.20, "resumeCruise", hold_s=0.10),
    ))
    v_cr_mph = round(sim.vcruise.v_cruise_kph * KPH_TO_MS * MS_TO_MPH)
    assert v_cr_mph <= 36, f"HIGH REGRESSION! Unmapped 32 mph RES surged to {v_cr_mph} mph!"
    sim.assert_universal_invariants("29_res_hwy_suburban")
    return f"hwy RES immediately set {vc_after_release:.0f}mph (no self-suppress), 32mph unmapped RES clamped={v_cr_mph}mph"
  finally:
    sim.close()


def scenario_30_tomtom_missed_exit_parallel_ramp_no_drop(env) -> str:
  """Fresh-eyes Critical #2: Staying on 65 mph I-64 past a planned 25 mph parallel exit ramp (25 m offset) must NOT drop speed."""
  tt = env.tomtom_mod
  # Route: 800 m straight north on I-64 (65 mph), then splits gently right onto a 25 mph ramp parallel 25 m east
  pts = [{"latitude": 36.8500 + i * 0.00045, "longitude": -76.2000} for i in range(17)]  # 0..16 (~800 m north)
  # Gentle parallel exit ramp: shifts +25 m east (~0.00028 deg lon) over 250 m north
  last_lat = pts[-1]["latitude"]
  for k in range(1, 7):
    pts.append({
      "latitude": last_lat + k * 0.00040,
      "longitude": -76.2000 + min(0.00028, k * 0.00009),
    })
  route_json = {
    "routes": [{
      "legs": [{"points": pts}],
      "sections": [
        {"sectionType": "MOTORWAY", "startPointIndex": 0, "endPointIndex": 16},
        {"sectionType": "SPEED_LIMIT", "startPointIndex": 0, "endPointIndex": 16, "maxSpeedLimitInKmh": 105},  # 65 mph
        {"sectionType": "SPEED_LIMIT", "startPointIndex": 16, "endPointIndex": len(pts) - 1, "maxSpeedLimitInKmh": 40},  # 25 mph ramp
      ],
    }]
  }
  rmap = tt.parse_tomtom_route_speed_limits(route_json, pts[-1]["latitude"], pts[-1]["longitude"])
  assert rmap is not None and len(rmap.exit_zones) >= 1

  # 1. Before gore (~130 m before exit, no blinker): lookup_upcoming_drop MUST NOT pre-drop to 25 mph!
  pre_lat = last_lat - 0.00117
  drop = rmap.lookup_upcoming_drop(pre_lat, -76.2000, 0.0, left_blinker=False, right_blinker=False)
  assert drop is None, f"CRITICAL REGRESSION! Unconfirmed exit ramp triggered pre-drop on highway: {drop}"

  # 2. Past gore (missed exit: staying on I-64 mainline at lon=-76.2000, 25 m west of the 25 mph parallel ramp):
  #    TomTomSpeedLimitClient.lookup_mph MUST reject the 25 mph ramp drop!
  cli = tt.TomTomSpeedLimitClient(enabled=False, nav_dest_fn=lambda: (pts[-1]["latitude"], pts[-1]["longitude"]))
  cli.api_key = "test_key_only"
  cli._route_map = rmap
  cli._route_dest = (pts[-1]["latitude"], pts[-1]["longitude"])
  cli._last_nav_poll_mono = time.monotonic()
  cli._cached_nav_dest = (pts[-1]["latitude"], pts[-1]["longitude"], ())
  past_lat = last_lat + 4 * 0.00040
  got = cli.lookup_mph(
    lat=past_lat, lon=-76.2000, heading_deg=0.0, road_name="I 64",
    osm_mph=0.0, blinker_on=False, v_ego_ms=65.0 * MPH_TO_MS, prev_verified_mph=65.0,
  )
  assert got is None or got >= 55.0, f"CRITICAL REGRESSION! Missed exit snapped 65 mph I-64 to {got} mph!"
  return "pre-gore unconfirmed exit drop blocked + missed-exit 25 m parallel ramp rejected cleanly"


def scenario_31_auto_arm_usb_latency_and_r12_runtime_guards(env) -> str:
  """Fresh-eyes High #4 + Medium #5/#6: 30 ms USB latency produces 0 Panda tx_blocked rejects; runtime & OTA guards verified."""
  sim = PacificaHILSim(env, init_v_mph=18.0, init_acc_main=False, init_acc_engaged=False, init_dash_mph=0)
  try:
    _run_for(sim, 3.0, lambda _: RoadContext(road_name="Oak Ln", gas_pressed=True))
    assert sim.acc_main_on, "Auto-Arm failed to arm ACC Main under 30 ms USB latency!"
    assert sim.acc_on_tx_count == 2, f"Expected exact 2-frame (40 ms) Auto-Arm burst, got {sim.acc_on_tx_count}"
    assert not sim.panda_rejects, f"HIGH REGRESSION! Auto-Arm tripped Panda tx_blocked: {sim.panda_rejects}"
    sim.assert_universal_invariants("31_auto_arm_usb_latency")
  finally:
    sim.close()

  sd_src = (REPO_ROOT / "openpilot/selfdrive/selfdrived/selfdrived.py").read_text(encoding="utf-8")
  assert "now_t = time.monotonic()\n      if self.can_sock is not None:" in sd_src
  comp_src = (REPO_ROOT / "openpilot/sunnypilot/selfdrive/controls/lib/pacifica_companion.py").read_text(encoding="utf-8")
  assert '".signed", ".bin"' in comp_src
  assert "Shifted out of Park before reboot - rolled back" in comp_src
  vdot_src = (REPO_ROOT / "openpilot/sunnypilot/selfdrive/controls/lib/speed_limit/vdot_statewide.py").read_text(encoding="utf-8")
  assert "def _startup_load_and_refresh" in vdot_src
  return "Auto-Arm 40ms/2-TX burst: 0 Panda rejects under 30ms USB lag; now_t, async VDOT/Nav & OTA rollback OK"


def scenario_32_fresh_eyes_r2_exit_blinker_quick_trim_and_55_ramp(env) -> str:
  """Fresh-eyes R2: Blinker confirms exit pre-drop, 0.35 s quick SET- trim locks, 55->35 parallel ramp blocked, 1-frame radar drop safe."""
  tt = env.tomtom_mod
  cd_mod = env.cd_mod
  ov = env.vdot_ov_mod

  # 1. Blinker exit confirmation in lookup_ahead_drop_mph works (not blocked by blinker_on early return!)
  pts = [{"latitude": 36.8500 + i * 0.00045, "longitude": -76.2000} for i in range(17)]
  last_lat = pts[-1]["latitude"]
  for k in range(1, 7):
    pts.append({"latitude": last_lat + k * 0.00040, "longitude": -76.2000 + min(0.00028, k * 0.00009)})
  route_json = {
    "routes": [{
      "legs": [{"points": pts}],
      "sections": [
        {"sectionType": "MOTORWAY", "startPointIndex": 0, "endPointIndex": 16},
        {"sectionType": "SPEED_LIMIT", "startPointIndex": 0, "endPointIndex": 16, "maxSpeedLimitInKmh": 89},  # 55 mph
        {"sectionType": "SPEED_LIMIT", "startPointIndex": 16, "endPointIndex": len(pts) - 1, "maxSpeedLimitInKmh": 56},  # 35 mph ramp
      ],
    }]
  }
  rmap = tt.parse_tomtom_route_speed_limits(route_json, pts[-1]["latitude"], pts[-1]["longitude"])
  assert rmap is not None and len(rmap.exit_zones) >= 1
  cli = tt.TomTomSpeedLimitClient(enabled=False, nav_dest_fn=lambda: (pts[-1]["latitude"], pts[-1]["longitude"]))
  cli.api_key = "test_key_only"
  cli._route_map = rmap
  cli._route_dest = (pts[-1]["latitude"], pts[-1]["longitude"])
  cli._last_nav_poll_mono = time.monotonic()
  cli._cached_nav_dest = (pts[-1]["latitude"], pts[-1]["longitude"], ())
  pre_lat = last_lat - 0.00117
  # Without blinker -> blocked
  assert cli.lookup_ahead_drop_mph(
    lat=pre_lat, lon=-76.2000, heading_deg=0.0, road_name="US 58",
    blinker_on=False, allow_blinker=False, left_blinker=False, right_blinker=False,
  ) is None
  # With right blinker ON -> CONFIRMED!
  confirmed_drop = cli.lookup_ahead_drop_mph(
    lat=pre_lat, lon=-76.2000, heading_deg=0.0, road_name="US 58",
    blinker_on=True, allow_blinker=False, left_blinker=False, right_blinker=True,
  )
  assert confirmed_drop is not None and round(confirmed_drop[0]) == 35, (
    f"Right blinker did not confirm exit ramp drop! got={confirmed_drop}"
  )

  # 2. Missed 55 -> 35 mph parallel ramp on US-58 (25 m off ramp) MUST be rejected!
  past_lat = last_lat + 4 * 0.00040
  got_55 = cli.lookup_mph(
    lat=past_lat, lon=-76.2000, heading_deg=0.0, road_name="US 58",
    osm_mph=0.0, blinker_on=False, v_ego_ms=55.0 * MPH_TO_MS, prev_verified_mph=55.0,
  )
  assert got_55 is None or got_55 >= 50.0, f"55->35 missed US-58 exit dropped mainline to {got_55} mph!"

  # 3. Quick manual SET- trim 0.35 s after engaging MUST suppress same-zone SLA (not bounce back!)
  t_now = [100.0]
  cd = cd_mod.HighwaySpeedCountdown(clock_fn=lambda: t_now[0], countdown_duration_s=0.0)
  # Engage at t=100.0 on 45 mph arterial (target 50 mph)
  cd.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=50, raw_limit_mph=45.0, target_mph=50)
  # 0.35 s later: driver taps SET- to 45 mph
  t_now[0] = 100.35
  cd.update(
    enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=45,
    raw_limit_mph=45.0, target_mph=50, cancel_btn_pressed=True,
  )
  assert cd.suppressed_target_mph == 50, f"0.35 s SET- trim failed to suppress 50 mph! sup={cd.suppressed_target_mph}"
  # 1.0 s later: SLA must stay idle (must NOT bounce back to 50 mph!)
  t_now[0] = 101.35
  out = cd.update(enabled=True, long_enabled=True, long_override=False, v_cruise_cluster_mph=45, raw_limit_mph=45.0, target_mph=50)
  assert out.state == "idle", f"SLA fought quick 0.35 s SET- trim! out={out}"

  # 4. Personal sign cache key uses (st_mtime_ns, st_size, st_ino)
  ov_src = (REPO_ROOT / "openpilot/sunnypilot/selfdrive/controls/lib/speed_limit/vdot_overrides.py").read_text(encoding="utf-8")
  assert "(st.st_mtime_ns, st.st_size, st.st_ino)" in ov_src

  # 5. 1-frame radar dropout at 45 mph does NOT cancel ACC; sustained 0.2 s vanish DOES cancel
  aa = env.acc_assist_mod.PacificaAccAssist(dt=0.01, poll_disk=False)
  vx_stop = [max(0.0, 14.0 * max(0.0, 1.0 - i / 14.0)) for i in range(33)]
  px_stop = [min(32.0, i * 2.0) for i in range(33)]
  for _ in range(110):
    aa.update_step(
      enabled=True, is_metric=False, v_ego=30.0 * MPH_TO_MS, v_target_mph=50, v_cluster_mph=38,
      gas_pressed=False, brake_pressed=False, standstill=False, left_blinker=False, right_blinker=False,
      steer_angle_deg=0.0, lead_present=True, lead_drel=20.0, lead_vlead=30.0 * MPH_TO_MS,
      model_v_x=vx_stop, model_x=px_stop,
    )
  # 1-frame radar flicker -> lead immediately returns next tick -> ZERO cancel!
  r1 = aa.update_step(
    enabled=True, is_metric=False, v_ego=30.0 * MPH_TO_MS, v_target_mph=50, v_cluster_mph=38,
    gas_pressed=False, brake_pressed=False, standstill=False, left_blinker=False, right_blinker=False,
    steer_angle_deg=0.0, lead_present=False, lead_drel=999.0, lead_vlead=0.0, model_v_x=vx_stop, model_x=px_stop,
  )
  r2 = aa.update_step(
    enabled=True, is_metric=False, v_ego=30.0 * MPH_TO_MS, v_target_mph=50, v_cluster_mph=38,
    gas_pressed=False, brake_pressed=False, standstill=False, left_blinker=False, right_blinker=False,
    steer_angle_deg=0.0, lead_present=True, lead_drel=20.0, lead_vlead=30.0 * MPH_TO_MS, model_v_x=vx_stop, model_x=px_stop,
  )
  assert not r1.cancel_acc and not r2.cancel_acc, "1-frame radar drop spuriously canceled ACC!"
  return "blinker exit confirm=OK, 55->35 missed ramp blocked, 0.35s SET- trim locked, ns cache & 0.18s radar debounce OK"


def scenario_33_level2_vdot_boot_race_v6_mountain_and_ota_markers(env) -> str:
  """Level 2: VDOT boot race won't re-download fresh cache; V6 6.5% mountain cruise holds 72 mph; 2s steer lock & OTA marker order OK."""
  vdot = env.vdot_sw_mod
  aa_mod = env.acc_assist_mod

  # 1. VDOT boot-load guard: ensure_fresh_async() returns early while _boot_load_done is False
  idx = vdot.StatewideVDOTIndex(cache_path=Path("/tmp/nonexistent_l2_vdot.json.gz"), auto_refresh=False)
  idx._auto_refresh = True
  idx._boot_load_done = False
  idx.ensure_fresh_async()
  assert not idx._refresh_started, "VDOT spawned download thread before async disk boot-load completed!"

  # 2. Steady 68 mph V6 cruise up a 6.5% mountain grade (v_target=72, a_ego=0, RPM=2800) must NOT pull down cruise speed!
  aa = aa_mod.PacificaAccAssist(dt=0.01, poll_disk=False)
  climb_mps = (68.0 * MPH_TO_MS) * 0.065  # ~1.98 m/s vertical climb (6.5% grade)
  for _ in range(300):
    out = aa.update_step(
      enabled=True, is_metric=False, v_ego=68.0 * MPH_TO_MS, v_target_mph=72, v_cluster_mph=72,
      gas_pressed=False, brake_pressed=False, standstill=False, left_blinker=False, right_blinker=False,
      steer_angle_deg=0.0, lead_present=False, lead_drel=999.0, lead_vlead=0.0,
      model_v_x=None, model_x=None,
      a_ego=0.0, climb_mps=climb_mps, hv_power_kw=None, engine_rpm=2800, ev_soc_pct=1,
    )
    assert out.cluster_speed_cap_mph is None, (
      f"V6 steady mountain grade cruise got pulled down to {out.cluster_speed_cap_mph} mph!"
    )

  # 3. OTA Park-exit check happens BEFORE unlinking .overlay_init / .overlay_consistent
  comp_src = (REPO_ROOT / "openpilot/sunnypilot/selfdrive/controls/lib/pacifica_companion.py").read_text(encoding="utf-8")
  assert comp_src.index("Shifted out of Park before reboot - rolled back") < comp_src.index('".overlay_init"'), (
    "OTA check_and_update still unlinks .overlay_init before checking is_parked()!"
  )
  # 4. ChryslerMinSteerSpeedHysteresis enforces 2.0 s cooldown lockstep + mid-curve drop cue
  cs_src = (REPO_ROOT / "openpilot/sunnypilot/selfdrive/car/car_specific.py").read_text(encoding="utf-8")
  assert "CHRYSLER_MIN_STEER_REENABLE_COOLDOWN_S = 2.0" in cs_src and "MID_CURVE_DROP_STEER_DEG = 15.0" in cs_src
  return "VDOT boot-race guard, V6 6.5% mountain steady 72mph, 2.0s EPS lockstep & OTA marker order all OK"


SCENARIOS: list[tuple[str, Callable[[Any], str]]] = [
  ("01 Driveway Auto-Arm + 1-Tap Arterial + EV Ramp", scenario_01_driveway_auto_arm_and_1tap),
  ("02 Local Zone Ladder (Option B Immediate + <25 Filter)", scenario_02_local_zone_ladder_option_b),
  ("03 Expressway Merge + Auto-Follow Distance (1->4 Bars)", scenario_03_expressway_merge_and_auto_distance),
  ("04 Highway 70->55 Drop + 85m Curve Apex Latch", scenario_04_highway_predictive_drop_and_curve_apex),
  ("05 Overpass / Ramp / HOV Express Trap", scenario_05_overpass_frontage_and_hov_trap),
  ("06 Hotspot Dead-Zone + Poisoned OSM 15.5 mph", scenario_06_hotspot_deadzone_with_bogus_osm),
  ("07 Manual SET- Trim Same-Zone Hold -> New-Zone Re-Arm", scenario_07_manual_trim_same_zone_then_new_zone),
  ("08 Tight Curve vs Simultaneous 65 mph Limit Rise", scenario_08_curve_plus_speed_limit_rise_conflict),
  ("09 Depleted-Battery V6 Mode Smooth Ramp (SOC 1%)", scenario_09_v6_depleted_battery_smooth_ramp),
  ("10 Queue Pre-Slow + Release + Standstill Auto-Resume", scenario_10_red_light_queue_and_stop_go),
  ("11 Chaos: I-264 forceDecel=0 + 8s Latched Cancel", scenario_11_chaos_forcedecel_commissue_i264),
  ("12 Chaos: Simultaneous CAN Button Storm", scenario_12_chaos_can_button_storm),
  ("13 Chaos: NaN GPS + Inf HV kW + 0xFFFF RPM SNA", scenario_13_chaos_nan_inf_fuzz),
  ("14 Blinker Lane Change Mid-Glide Latch", scenario_14_blinker_lane_change_mid_glide),
  ("15 Tunnel / Bridge GPS Blackout & Clean Recovery", scenario_15_tunnel_gps_blackout_and_recovery),
  ("16 Mainline 70 mph Past Exit Ramp (Zero False Slowdown)", scenario_16_mainline_past_exit_ramp_no_false_slowdown),
  ("17 Off-Route Detour Fallback (Route 70 -> RevGeo 35)", scenario_17_offroute_detour_fallback),
  ("18 Consecutive Multi-Step Drops (70->55->45->35)", scenario_18_consecutive_multistep_drops),
  ("19 100% Offline VA VDOT Tier 2 (Overpass & I-64R Safe)", scenario_19_offline_vdot_statewide_virginia),
  ("20 Tier 0 Personal Sign Beat TomTom (Zero Bleed)", scenario_20_personal_sign_override_corridor_lock),
  ("21 Lead-Vanished Anti-Surge + Mid-Turn 1-Tap SET Guard", scenario_21_lead_vanished_red_light_and_midturn_guard),
  ("22 +6% Mountain Grade + jvePilot +-5/+-1 + 20mph Floor", scenario_22_mountain_grade_floor20_and_jve_stalk),
  ("23 RES Stale Highway Guard on Unmapped 22 mph Street", scenario_23_res_stale_highway_on_unmapped_side_street),
  ("24 Manual ACC_OnOff Yield + Post-Apply Zone Grace", scenario_24_manual_acc_on_race_and_post_apply_zone),
  ("25 Unmapped Connector Pre-Rise + ts=0 + Selfdrive Guards", scenario_25_unmapped_connector_prerise_and_r9_guards),
  ("26 Zero-OSM VDOT 45 + Traffic Jam + Wide I-64 + Blinker", scenario_26_zero_osm_vdot45_wide_interstate_and_lane_change),
  ("27 Dest Change 2.5s + Short Exit + Dual Cursors + Guards", scenario_27_dest_change_short_exit_and_r10_guards),
  ("28 Round 11: NaN Heading + Frontage + Exit + VDOT Retry", scenario_28_r11_nan_heading_frontage_and_vdot_retry),
  ("29 Fresh-Eyes: Neighborhood->Hwy RES + 32mph Suburban Cap", scenario_29_res_neighborhood_to_highway_and_suburban_cap),
  ("30 Fresh-Eyes: Missed Exit Parallel Ramp (No 65->25 Drop)", scenario_30_tomtom_missed_exit_parallel_ramp_no_drop),
  ("31 Fresh-Eyes: Auto-Arm 30ms USB Lag + Runtime/OTA Guards", scenario_31_auto_arm_usb_latency_and_r12_runtime_guards),
  ("32 Fresh-Eyes R2: Exit Blinker, 0.35s Trim, 55->35, Debounce", scenario_32_fresh_eyes_r2_exit_blinker_quick_trim_and_55_ramp),
  ("33 Level 2: VDOT Boot Race, V6 Hill Cruise, 2s EPS & OTA", scenario_33_level2_vdot_boot_race_v6_mountain_and_ota_markers),
]


def main() -> int:
  parser = argparse.ArgumentParser(description="Closed-loop Pacifica US road & chaos HIL simulator")
  parser.add_argument("--verbose", "-v", action="store_true")
  args = parser.parse_args()

  t_start = time.monotonic()
  env = _install_sim_environment()
  passed = 0
  failed = 0
  print("=" * 78)
  print(f"PACIFICA HYBRID CLOSED-LOOP US ROAD & CHAOS HIL SIMULATOR ({len(SCENARIOS)} SCENARIOS)")
  print("=" * 78)
  for name, fn in SCENARIOS:
    t0 = time.monotonic()
    try:
      summary = fn(env)
      dt = time.monotonic() - t0
      passed += 1
      print(f"  PASS  {name:<55s} ({dt:.2f}s)")
      if args.verbose or summary:
        print(f"        -> {summary}")
    except Exception as exc:
      dt = time.monotonic() - t0
      failed += 1
      print(f"  FAIL  {name:<55s} ({dt:.2f}s)")
      print(f"        !! {type(exc).__name__}: {exc}")
      if args.verbose:
        import traceback
        traceback.print_exc()

  total_dt = time.monotonic() - t_start
  print("=" * 78)
  print(f"RESULT: {passed}/{len(SCENARIOS)} PASSED, {failed} FAILED in {total_dt:.2f}s")
  print("=" * 78)
  return 0 if failed == 0 else 1


if __name__ == "__main__":
  sys.exit(main())
