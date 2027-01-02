from opendbc.can import CANPacker
from opendbc.car import Bus, DT_CTRL, structs
from opendbc.car.lateral import apply_meas_steer_torque_limits
from opendbc.car.chrysler import chryslercan
from opendbc.car.chrysler.values import CUSW_CARS, RAM_CARS, CarControllerParams, ChryslerFlags, RAM_DT
from opendbc.car.interfaces import CarControllerBase

from opendbc.sunnypilot.car.chrysler.carcontroller_ext import CarControllerExt
from opendbc.sunnypilot.car.chrysler.icbm import IntelligentCruiseButtonManagementInterface
from opendbc.sunnypilot.car.chrysler.mads import MadsCarController
from opendbc.sunnypilot.car.chrysler.values_ext import ChryslerFlagsSP

SendButtonState = structs.IntelligentCruiseButtonManagement.SendButtonState

try:
  from openpilot.sunnypilot.selfdrive.controls.lib.pacifica_auto_distance import PacificaAutoDistance
except ImportError:
  PacificaAutoDistance = None


class CarController(CarControllerBase, MadsCarController, CarControllerExt, IntelligentCruiseButtonManagementInterface):
  def __init__(self, dbc_names, CP, CP_SP):
    CarControllerBase.__init__(self, dbc_names, CP, CP_SP)
    MadsCarController.__init__(self)
    CarControllerExt.__init__(self, CP, CP_SP)
    IntelligentCruiseButtonManagementInterface.__init__(self, CP, CP_SP)
    self.apply_torque_last = 0

    self.hud_count = 0
    self.last_lkas_falling_edge = 0
    self.lkas_control_bit_prev = False
    self.last_button_frame = 0

    self.packer = CANPacker(dbc_names[Bus.pt])
    self.params = CarControllerParams(CP)
    self._auto_distance = (
      PacificaAutoDistance(dt=DT_CTRL)
      if (PacificaAutoDistance is not None and CP.carFingerprint not in (RAM_CARS | CUSW_CARS))
      else None
    )
    self._last_tx_btn_counter = -1
    self._ad_btn_frame = 0
    self._ad_pulse_active = False
    self._cancel_burst_count = 0
    self._cancel_backoff_until_frame = 0
    self._acc_auto_arm_enabled = CP.carFingerprint not in (RAM_CARS | CUSW_CARS)
    self._acc_auto_arm_done = not self._acc_auto_arm_enabled
    self._acc_arm_drive_frames = 0
    self._acc_arm_attempts = 0
    self._acc_arm_pulse_frames = 0
    self._acc_arm_pulse_tx_left = 0
    self._acc_arm_cooldown_frames = 0
    self._acc_arm_btn_frame = 0
    self._acc_arm_last_tx_frame = -100

  def update(self, CC, CC_SP, CS, now_nanos):
    MadsCarController.update_mads(self, CC, CC_SP, CS)
    can_sends = []
    btn_sent_this_frame = False

    lkas_active = CC.latActive and self.lkas_control_bit_prev

    if not CC.cruiseControl.cancel:
      self._cancel_burst_count = 0
      self._cancel_backoff_until_frame = 0

    # cruise buttons (cancel/resume always take priority and record TX counter)
    if (self.frame - self.last_button_frame) * DT_CTRL > 0.05:
      das_bus = 2 if self.CP.carFingerprint in RAM_CARS else 0

      # ACC cancellation (respect CAN counter guard & cap continuous burst so Chrysler ACC never faults)
      if (
        CC.cruiseControl.cancel
        and CS.button_counter != self._last_tx_btn_counter
        and self.frame >= self._cancel_backoff_until_frame
      ):
        self.last_button_frame = self.frame
        self._last_tx_btn_counter = CS.button_counter
        btn_sent_this_frame = True
        can_sends.append(chryslercan.create_cruise_buttons(self.packer, CS.cruise_btns, CS.button_counter + 1, das_bus, cancel=True))
        self._cancel_burst_count += 1
        if self._cancel_burst_count >= 8:
          self._cancel_burst_count = 0
          self._cancel_backoff_until_frame = self.frame + 200  # 2.0 s cooldown if Chrysler refuses cancel

      # ACC resume from standstill (respect shared CAN counter guard to avoid duplicate TX)
      elif CC.cruiseControl.resume and CS.button_counter != self._last_tx_btn_counter:
        self.last_button_frame = self.frame
        self._last_tx_btn_counter = CS.button_counter
        btn_sent_this_frame = True
        can_sends.append(chryslercan.create_cruise_buttons(self.packer, CS.cruise_btns, CS.button_counter + 1, das_bus, resume=True))

    # HUD alerts
    if self.frame % 25 == 0:
      if CS.lkas_car_model != -1:
        can_sends.append(chryslercan.create_lkas_hud(self.packer, self.CP, lkas_active, CC.hudControl.visualAlert,
                                                     self.hud_count, CS.lkas_car_model, CS.auto_high_beam, self.mads))
        self.hud_count += 1

    # steering
    if self.frame % self.params.STEER_STEP == 0:

      # TODO: can we make this more sane? why is it different for all the cars?
      lkas_control_bit = self.lkas_control_bit_prev
      if self.CP_SP.flags & ChryslerFlagsSP.NO_MIN_STEERING_SPEED or self.CP.carFingerprint in RAM_DT:
        lkas_control_bit = CarControllerExt.get_lkas_control_bit(self, CS, CC, lkas_control_bit)
      elif CS.out.vEgo > self.CP.minSteerSpeed:
        lkas_control_bit = True
      elif self.CP.flags & ChryslerFlags.HIGHER_MIN_STEERING_SPEED:
        if CS.out.vEgo < (self.CP.minSteerSpeed - 3.0):
          lkas_control_bit = False
      elif self.CP.carFingerprint in RAM_CARS:
        if CS.out.vEgo < (self.CP.minSteerSpeed - 0.5):
          lkas_control_bit = False
      elif self.CP.carFingerprint in CUSW_CARS:
        if CS.out.vEgo < (self.CP.minSteerSpeed - 2.0):
          lkas_control_bit = False

      # EPS faults if LKAS re-enables too quickly
      lkas_control_bit = lkas_control_bit and (self.frame - self.last_lkas_falling_edge > 200)

      if not lkas_control_bit and self.lkas_control_bit_prev:
        self.last_lkas_falling_edge = self.frame
      self.lkas_control_bit_prev = lkas_control_bit

      # steer torque
      new_torque = int(round(CC.actuators.torque * self.params.STEER_MAX))
      apply_torque = apply_meas_steer_torque_limits(new_torque, self.apply_torque_last, CS.out.steeringTorqueEps, self.params)
      if not lkas_active or not lkas_control_bit:
        apply_torque = 0
      self.apply_torque_last = apply_torque

      can_sends.append(chryslercan.create_lkas_command(self.packer, self.CP, int(apply_torque), lkas_control_bit))

    if self.frame % 10 == 0 and self.CP.carFingerprint not in (RAM_CARS | CUSW_CARS):
      can_sends.append(MadsCarController.create_lkas_heartbit(self.packer, CS.lkas_heartbit, self.mads))

    # Intelligent Cruise Button Management (never shares a CAN counter tick with cancel/resume/auto-distance)
    icbm_sends = []
    if not btn_sent_this_frame and CS.button_counter != self._last_tx_btn_counter:
      icbm_sends = IntelligentCruiseButtonManagementInterface.update_icbm(self, CS, CC_SP, self.packer, self.frame, self.last_button_frame)
      if icbm_sends:
        self._last_tx_btn_counter = CS.button_counter
        btn_sent_this_frame = True
        can_sends.extend(icbm_sends)

    # Dynamic Auto-Follow Distance (1-4 dash bars, Pacifica only)
    if self._auto_distance is not None:
      icbm_active = (CC_SP.intelligentCruiseButtonManagement.sendButton != SendButtonState.none)
      busy = bool(CC.cruiseControl.cancel or CC.cruiseControl.resume or CC.cruiseControl.override or icbm_active or icbm_sends)
      ad = self._auto_distance.update(
        acc_enabled=bool(CC.enabled and CS.out.cruiseState.enabled),
        v_ego_ms=float(CS.out.vEgo),
        current_bars=getattr(CS, "acc_distance_bars", None),
        manual_distance_pressed=bool(getattr(CS, "manual_distance_pressed", False)),
        busy=busy,
      )
      want_ad = bool((ad.dist_inc or ad.dist_dec) and not busy)
      if want_ad and not self._ad_pulse_active:
        self._ad_btn_frame = 0
      self._ad_pulse_active = want_ad
      if want_ad and not btn_sent_this_frame and CS.button_counter != self._last_tx_btn_counter:
        # Record counter unconditionally so the None slot actually consumes a full 20 ms CAN tick
        self._last_tx_btn_counter = CS.button_counter
        btn_offset = [1, 1, 0, None][self._ad_btn_frame % 4]
        self._ad_btn_frame += 1
        if btn_offset is not None:
          btn_sent_this_frame = True
          can_sends.append(chryslercan.create_cruise_buttons(
            self.packer, CS.cruise_btns, CS.button_counter + btn_offset, 0,
            dist_inc=ad.dist_inc, dist_dec=ad.dist_dec,
          ))

    # One-shot Auto-Arm ACC Main (Pacifica only):
    # After shifting into Drive continuously for >= 2.0 s with ACC Main off, send up to 2 short
    # ACC_OnOff pulses so ACC Main is armed and ready for 1-tap SET/RES. Once ACC Main is ever seen
    # active (or non-adaptive cruise is active, or max attempts reached), stop permanently for this
    # ignition cycle so we never fight the driver turning ACC Main off manually.
    if not self._acc_auto_arm_done:
      # Detect manual driver ACC_OnOff / Cruise_OnOff press (ignoring bus-0 echo of our own TX pulse)
      manual_main_btn = (
        bool(getattr(CS, "manual_acc_main_pressed", False))
        and self._acc_arm_pulse_frames == 0
        and (self.frame - self._acc_arm_last_tx_frame) > 15
      )
      if CS.out.cruiseState.available or CS.out.cruiseState.enabled or CS.out.cruiseState.nonAdaptive or manual_main_btn:
        self._acc_auto_arm_done = True
        self._acc_arm_pulse_frames = 0
        self._acc_arm_pulse_tx_left = 0
      elif CS.out.accFaulted or CS.out.gearShifter != structs.CarState.GearShifter.drive:
        self._acc_arm_drive_frames = 0
        self._acc_arm_pulse_frames = 0
        self._acc_arm_pulse_tx_left = 0
        if self._acc_arm_attempts >= 2:
          self._acc_auto_arm_done = True
      else:
        self._acc_arm_drive_frames += 1
        if self._acc_arm_cooldown_frames > 0:
          self._acc_arm_cooldown_frames -= 1
        driver_btn = bool(CS.out.buttonEvents) or bool(getattr(CS, "manual_distance_pressed", False))
        busy_arm = bool(btn_sent_this_frame or driver_btn or CC.cruiseControl.cancel or CC.cruiseControl.resume)
        if self._acc_arm_pulse_frames > 0:
          self._acc_arm_pulse_frames -= 1
          if not busy_arm and self._acc_arm_pulse_tx_left > 0 and CS.button_counter != self._last_tx_btn_counter:
            self._last_tx_btn_counter = CS.button_counter
            btn_offset = [1, 1, 0, None][self._acc_arm_btn_frame % 4]
            self._acc_arm_btn_frame += 1
            if btn_offset is not None:
              btn_sent_this_frame = True
              self._acc_arm_last_tx_frame = self.frame
              self._acc_arm_pulse_tx_left -= 1
              can_sends.append(chryslercan.create_cruise_buttons(
                self.packer, CS.cruise_btns, CS.button_counter + btn_offset, 0,
                acc_on=True,
              ))
              if self._acc_arm_pulse_tx_left <= 0:
                self._acc_arm_pulse_frames = 0
          if self._acc_arm_pulse_frames == 0:
            self._acc_arm_pulse_tx_left = 0
            if self._acc_arm_attempts >= 2:
              self._acc_auto_arm_done = True
            else:
              self._acc_arm_cooldown_frames = 150  # 1.5 s before retry attempt 2
        elif (
          self._acc_arm_drive_frames >= 200
          and self.frame >= 200
          and self._acc_arm_cooldown_frames == 0
          and not busy_arm
        ):
          self._acc_arm_attempts += 1
          # Emit exactly 2 consecutive 50 Hz 0x23B ACC_OnOff frames (phase-independent!) so DASM
          # latches cleanly with zero Panda H7 !acc_main_on tx_blocked rejects under 20-35 ms USB lag.
          self._acc_arm_pulse_frames = 8
          self._acc_arm_pulse_tx_left = 2
          self._acc_arm_btn_frame = 0

    self.frame += 1

    new_actuators = CC.actuators.as_builder()
    new_actuators.torque = self.apply_torque_last / self.params.STEER_MAX
    new_actuators.torqueOutputCan = self.apply_torque_last

    return new_actuators, can_sends
