from openpilot.cereal import log

from openpilot.system.ui.widgets.scroller import NavScroller
from openpilot.selfdrive.ui.mici.widgets.button import BigParamControl, BigMultiParamToggle, BigMultiToggle
from openpilot.system.ui.lib.application import gui_app
from openpilot.selfdrive.ui.layouts.settings.common import restart_needed_callback
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.selfdrive.ui.mici.layouts.settings.initial_cruise_speed import InitialCruiseSpeedButton
from openpilot.sunnypilot.selfdrive.controls.lib.pacifica_acc_assist import (
  EV_RAMP_MODES, read_ev_ramp_mode, write_ev_ramp_mode,
  HYBRID_HUD_MODES, read_hybrid_hud_mode, write_hybrid_hud_mode,
)

PERSONALITY_TO_INT = log.LongitudinalPersonality.schema.enumerants


class DrivingLayoutMici(NavScroller):
  def __init__(self):
    super().__init__()

    self._personality_toggle = BigMultiParamToggle("driving personality", "LongitudinalPersonality", ["aggressive", "standard", "relaxed"],
                                                   description="Standard is recommended.\n" +
                                                               "Aggressive follows closer, with firmer gas and braking.\n" +
                                                               "Relaxed follows at the same distance as Standard, with gentler acceleration.\n" +
                                                               "Use the steering wheel distance button on supported cars.")
    self._initial_cruise_speed = InitialCruiseSpeedButton()
    self._initial_cruise_speed.set_visible(lambda: ui_state.CP is not None and ui_state.has_longitudinal_control and not ui_state.CP.pcmCruise)
    ldw_toggle = BigParamControl("lane departure warnings", "IsLdwEnabled",
                                 description="Warn when you drift across a detected lane line.\n" +
                                             "Only above 31 mph (50 km/h), with no turn signal.")
    always_on_dm_toggle = BigParamControl("always-on driver monitor", "AlwaysOnDM", description="Monitor the driver even when sunnypilot is not engaged.")
    enable_openpilot = BigParamControl("enable sunnypilot", "OpenpilotEnabledToggle", toggle_callback=restart_needed_callback,
                                       description="Enable to use sunnypilot driver assistance.\n" +
                                                   "Disable to use your car's stock driver assistance.")


    self._ev_ramp_toggle = BigMultiToggle(
      "ev ramp mode",
      list(EV_RAMP_MODES),
      select_callback=write_ev_ramp_mode,
      description="On: Live CAN HV-power EV ramp (+12 mph brisk below 30 mph, easing smoothly above 50-60 kW HV to stay below V6 kick-on) with live kW popup.\n"
                  "Off: Disable EV ramp while keeping +5/-1, anti-surge, red-light, and blinker coast.",
    )
    self._ev_ramp_toggle.set_value(read_ev_ramp_mode())

    self._hybrid_hud_toggle = BigMultiToggle(
      "hybrid hud",
      list(HYBRID_HUD_MODES),
      select_callback=write_hybrid_hud_mode,
      description="On: Show live HV kW, EV SOC %, and pure-regen vs brake-pad pill on screen.\n"
                  "Off: Hide the hybrid HUD pill.",
    )
    self._hybrid_hud_toggle.set_value(read_hybrid_hud_mode())

    self._scroller.add_widgets([
      self._personality_toggle,
      self._initial_cruise_speed,
      self._ev_ramp_toggle,
      self._hybrid_hud_toggle,
      always_on_dm_toggle,
      ldw_toggle,
      enable_openpilot,
    ])

    # Toggle lists
    self._refresh_toggles = (
      ("IsLdwEnabled", ldw_toggle),
      ("AlwaysOnDM", always_on_dm_toggle),
      ("OpenpilotEnabledToggle", enable_openpilot),
    )

    enable_openpilot.set_enabled(lambda: not ui_state.engaged)
    always_on_dm_toggle.set_enabled(not ui_state.params.get_bool("AlwaysOnDMLock"))

    if ui_state.params.get_bool("ShowDebugInfo"):
      gui_app.set_show_touches(True)
      gui_app.set_show_fps(True)

    ui_state.add_engaged_transition_callback(self._update_toggles)

  def _update_state(self):
    super()._update_state()

    if ui_state.sm.updated["selfdriveState"]:
      personality = PERSONALITY_TO_INT[ui_state.sm["selfdriveState"].personality]
      if personality != ui_state.personality and ui_state.started:
        self._personality_toggle.set_value(self._personality_toggle._options[personality])
      ui_state.personality = personality

  def show_event(self):
    super().show_event()
    self._update_toggles()

  def _update_toggles(self):
    ui_state.update_params()
    self._initial_cruise_speed.refresh()
    self._ev_ramp_toggle.set_value(read_ev_ramp_mode())
    self._hybrid_hud_toggle.set_value(read_hybrid_hud_mode())

    if ui_state.CP is not None:
      self._personality_toggle.set_visible(ui_state.has_longitudinal_control)

    # Refresh toggles from params to mirror external changes
    for key, item in self._refresh_toggles:
      item.set_checked(ui_state.params.get_bool(key))
