"""
Travel Assist button as an engage button (MQB Evo).

With MADS switched off the Travel Assist button would do nothing. Here it engages the way the Set button does:
- stock ACC:  a short Set press is sent to the car right after the button press, the car's ACC engages at the
              current speed and openpilot follows (ACC + steering). The panda only lets this Set through for a short
              time after it has seen the real button press itself.
- openpilot longitudinal: the falling edge of the button counts as an enable button (CarState.update_button_enable),
              the panda does the same.
With MADS switched on nothing changes: the button toggles MADS.
"""

SET_HOLD_TIME = 0.12  # s, about 4 GRA_ACC_01 frames; the panda accepts the Set for 1 s after the real button press


class TravelAssistEngage:
  def __init__(self):
    self.button_prev = False
    self.send_until = -1.0

  def update(self, t: float, button: bool, allowed: bool, cruise_available: bool, cruise_enabled: bool) -> bool:
    """t: time in seconds.  Returns True while a Set press should be sent to the car."""
    pressed = button and not self.button_prev
    self.button_prev = button
    if pressed and allowed and cruise_available and not cruise_enabled:
      self.send_until = t + SET_HOLD_TIME
    if not allowed or cruise_enabled or not cruise_available:
      self.send_until = -1.0
    return t < self.send_until


def create_set_press(packer, bus, gra_stock_values):
  """GRA_ACC_01 with only the Set tip pressed. Self-contained like the ICBM tip message."""
  values = {s: gra_stock_values[s] for s in ("GRA_Hauptschalter", "GRA_Typ_Hauptschalter", "GRA_Codierung",
                                             "GRA_Tip_Stufe_2", "GRA_ButtonTypeInfo")}
  values.update({"COUNTER": (gra_stock_values["COUNTER"] + 1) % 16, "GRA_Abbrechen": False, "GRA_Tip_Wiederaufnahme": False,
                 "GRA_Tip_Setzen": True, "GRA_Tip_Hoch": False, "GRA_Tip_Runter": False})
  return packer.make_can_msg("GRA_ACC_01", bus, values)
