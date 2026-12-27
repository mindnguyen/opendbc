"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import math

from opendbc.car import DT_CTRL, structs
from opendbc.car.can_definitions import CanData
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.volkswagen import mebcan, pqcan
from opendbc.car.volkswagen.values import CAR, CarControllerParams, VolkswagenFlags
from opendbc.sunnypilot.car.intelligent_cruise_button_management_interface_base import IntelligentCruiseButtonManagementInterfaceBase
from opendbc.sunnypilot.car.volkswagen import mlbcan_ext, mqbcan_ext

ButtonType = structs.CarState.ButtonEvent.Type
SendButtonState = structs.IntelligentCruiseButtonManagement.SendButtonState

BURST_FRAMES = 3
COOLDOWN_TIME = 0.2

# Teramont X fork: on this car's steering-wheel buttons RES/SET do not step the set speed, the dedicated +/- tips do
# (logged 2026-10-30). The tip is held for ~90 ms (about 3 stock frames) so the car registers it, one tap every 250 ms.
TIP_HOLD_TIME = 0.09
TIP_PERIOD = 0.25

ACCEL_DECEL = {
  SendButtonState.increase: ButtonType.accelCruise,
  SendButtonState.decrease: ButtonType.decelCruise,
}
RESUME_SET = {
  SendButtonState.increase: ButtonType.resumeCruise,
  SendButtonState.decrease: ButtonType.setCruise,
}

# on these cars accel/decel jump the set speed to the next coarse step; resume/set move it by one unit
COARSE_STEP_CARS = (CAR.SEAT_ATECA_MK1, CAR.VOLKSWAGEN_GOLF_MK7, CAR.VOLKSWAGEN_ATLAS_MK1)
COARSE_STEP_METRIC = 10  # km/h
COARSE_STEP_IMPERIAL = 5  # mph


def create_tip_press(packer, bus, gra_stock_values, up, down):
  """GRA_ACC_01 with the dedicated +/- tips. Self-contained on purpose: it does not depend on the signature of
  the CAN helper modules, a mismatch there killed card on 2026-10-30."""
  values = {s: gra_stock_values[s] for s in ("GRA_Hauptschalter", "GRA_Typ_Hauptschalter", "GRA_Codierung",
                                             "GRA_Tip_Stufe_2", "GRA_ButtonTypeInfo")}
  values.update({"COUNTER": (gra_stock_values["COUNTER"] + 1) % 16, "GRA_Abbrechen": False, "GRA_Tip_Wiederaufnahme": False,
                 "GRA_Tip_Setzen": False, "GRA_Tip_Hoch": bool(up), "GRA_Tip_Runter": bool(down)})
  return packer.make_can_msg("GRA_ACC_01", bus, values)


def coarse_step_fits(v_cruise: int, v_target: float, increase: bool, step: int) -> bool:
  if increase:
    return (math.floor(v_cruise / step) + 1) * step <= v_target
  return (math.ceil(v_cruise / step) - 1) * step >= v_target


class IntelligentCruiseButtonManagementInterface(IntelligentCruiseButtonManagementInterfaceBase):
  def __init__(self, CP, CP_SP):
    super().__init__(CP, CP_SP)

    # The fork already supports these platforms with one SET/RES frame per fresh stock counter.
    # Preserve their established bus, button semantics and timing instead of using the upstream burst.
    self.legacy_can = None
    if CP.flags & VolkswagenFlags.PQ:
      self.legacy_can = pqcan
    elif CP.flags & (VolkswagenFlags.MEB | VolkswagenFlags.MQB_EVO):
      self.legacy_can = mebcan
    self.can_ext = mlbcan_ext if CP.flags & VolkswagenFlags.MLB else mqbcan_ext
    self.tip_buttons = CP.carFingerprint == CAR.VOLKSWAGEN_TERAMONT_X_MK1
    self.tip_start_frame = -1000

    self.button_signals = {b.event_type: b.can_msg for b in CarControllerParams(CP).BUTTONS}
    self.coarse_step_car = CP.carFingerprint in COARSE_STEP_CARS
    self.request = SendButtonState.none
    self.button = ButtonType.unknown
    self.counter = 0
    self.frames_left = 0

  def choose_button(self, CS, v_target: float) -> ButtonType:
    if not self.coarse_step_car:
      return ACCEL_DECEL[self.request]

    speed_conv, step = (CV.MS_TO_KPH, COARSE_STEP_METRIC) if CS.is_metric else (CV.MS_TO_MPH, COARSE_STEP_IMPERIAL)
    v_cruise = round(CS.out.cruiseState.speedCluster * speed_conv)
    if coarse_step_fits(v_cruise, v_target, self.request == SendButtonState.increase, step):
      return ACCEL_DECEL[self.request]
    return RESUME_SET[self.request]

  def update_icbm(self, CS, CC, CC_SP, packer, CAN, frame, gra_send_ready) -> list[CanData]:
    can_sends = []
    self.CC_SP = CC_SP
    self.ICBM = CC_SP.intelligentCruiseButtonManagement
    self.frame = frame

    stock_button = CC.cruiseControl.cancel or CC.cruiseControl.resume
    if stock_button or not CS.out.cruiseState.enabled:
      self.frames_left = 0
      return can_sends

    if self.tip_buttons:
      up = self.ICBM.sendButton == SendButtonState.increase
      down = self.ICBM.sendButton == SendButtonState.decrease
      if gra_send_ready and (up or down):
        t = (self.frame - self.tip_start_frame) * DT_CTRL
        if t > TIP_PERIOD:
          self.tip_start_frame = self.frame
          t = 0.0
        if t < TIP_HOLD_TIME:
          can_sends.append(create_tip_press(packer, CAN, CS.gra_stock_values, up, down))
          self.last_button_frame = self.frame
      return can_sends

    cooldown_done = (self.frame - self.last_button_frame) * DT_CTRL > COOLDOWN_TIME
    if self.legacy_can is not None:
      up = self.ICBM.sendButton == SendButtonState.increase
      down = self.ICBM.sendButton == SendButtonState.decrease
      if gra_send_ready and cooldown_done and (up or down):
        can_sends.append(self.legacy_can.create_acc_buttons_control(packer, CAN, CS.gra_stock_values, up=up, down=down))
        self.last_button_frame = self.frame
      return can_sends

    if gra_send_ready or self.ICBM.sendButton != self.request:
      self.frames_left = 0

    if self.frames_left == 0 and gra_send_ready and self.ICBM.sendButton != SendButtonState.none and cooldown_done:
      self.request = self.ICBM.sendButton
      self.button = self.choose_button(CS, self.ICBM.vTarget)
      self.counter = CS.gra_stock_values["COUNTER"]
      self.frames_left = BURST_FRAMES

    if self.frames_left > 0:
      gra_stock_values = CS.gra_stock_values.copy()
      gra_stock_values["COUNTER"] = self.counter
      can_sends.append(self.can_ext.create_acc_button_press(packer, CAN, gra_stock_values, self.button_signals[self.button]))
      self.counter += 1
      self.frames_left -= 1
      self.last_button_frame = self.frame

    return can_sends
