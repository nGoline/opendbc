import math

import numpy as np

from opendbc.car import ACCELERATION_DUE_TO_GRAVITY, DT_CTRL, CanBusBase
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.lateral import apply_steer_angle_limits_vm
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.structs import CarControl
from opendbc.car.gwm.gwmcan import create_acc_hud, create_lateral_state, create_longitudinal_command, create_steer_command
from opendbc.car.gwm.values import CarControllerParams
from opendbc.car.vehicle_model import VehicleModel


LongCtrlState = CarControl.Actuators.LongControlState


def get_safety_CP():
  # Build the vehicle model from the platform's static params so the limits here
  # are the same ones the panda computes.
  from opendbc.car.gwm.interface import CarInterface
  return CarInterface.get_non_essential_params("GWM_HAVAL_H6_PHEV19_MK4")

def coast_accel(v: float) -> float:
  """What zero gas delivers: drag and rolling resistance."""
  P = CarControllerParams
  return P.GAS_FIT_BASE + P.GAS_FIT_PER_SPEED * v + P.GAS_FIT_PER_SPEED2 * v * v


def brake_floor_accel(v: float) -> float:
  """What brake mode delivers with zero brake magnitude: the regen floor."""
  P = CarControllerParams
  return P.BRAKE_FIT_BASE + P.BRAKE_FIT_PER_SPEED * v


def gas_for_accel(demand: float, v: float) -> float:
  return (demand - coast_accel(v)) / CarControllerParams.GAS_FIT_PER_COUNT


def brake_for_accel(demand: float, v: float) -> float:
  return (demand - brake_floor_accel(v)) / CarControllerParams.BRAKE_FIT_PER_COUNT


STEER_CMD_ADDR = 0x12b
ACC_CMD_ADDR = 0x143
ACC_HUD_ADDR = 0x2ab
LAT_STATE_ADDR = 0x23d


class CarController(CarControllerBase):
  """Angle-based lateral control for the Haval H6 PHEV19 MK4.

  Longitudinal is not commanded - the stock ACC keeps running and openpilot only
  steers. The command is the camera's own STEER_CMD frame, patched with our angle,
  a stepped counter and two recomputed CRC-8s (see gwmcan.create_steer_command).
  """

  def __init__(self, dbc_names, CP):
    super().__init__(dbc_names, CP)
    # the EPS is on the main car bus; the camera's copy of STEER_CMD is blocked
    # from being forwarded there by the panda (CanMsg check_relay), so ours is the
    # only 0x12b the EPS sees while openpilot is running.
    self.main_bus = CanBusBase(CP, None).offset
    self.apply_angle_last = 0.0
    self.angle_filtered = 0.0  # low-passed request, see STEER_LPF_TAU_*
    self.steer_trim = 0.0      # deg, see TRIM_*
    self.angle_prev = 0.0
    self.angle_rate = 0.0      # deg/s, from the measured angle (STEERING_RATE reads ~60x low)
    self.VM = VehicleModel(get_safety_CP())
    self.override_active = False
    self.override_counter = 0
    self.override_hold = 0
    self.braking = False          # gas/brake latch, hysteretic
    self.grade_accel = 0.0        # low-passed g*sin(pitch)
    self.grade_seen = False
    self.hold_brake = 0.          # standstill hold ramp, brake magnitude
    self.start_frames = 0         # pid-from-standstill confirmation counter
    self.start_latch = 0          # frames left on the pull-away latch

  def update(self, CC, CS, now_nanos):
    can_sends = []

    # Driver override: STOP COMMANDING, the way Tesla does. Debounced so brief
    # spikes do not trigger it, and held for ~1 s afterwards - without the hold the
    # latch clears the instant torque dips, openpilot grabs the wheel straight back
    # and the two of you oscillate.
    tq = abs(CS.out.steeringTorque)
    if tq > CarControllerParams.OVERRIDE_TORQUE:
      self.override_counter = min(CarControllerParams.OVERRIDE_FRAMES, self.override_counter + 1)
    else:
      self.override_counter = max(0, self.override_counter - 1)

    if self.override_active:
      self.override_hold = max(0, self.override_hold - 1)
      if self.override_counter <= 0 and self.override_hold <= 0:
        self.override_active = False
    elif self.override_counter >= CarControllerParams.OVERRIDE_FRAMES:
      self.override_active = True
      self.override_hold = CarControllerParams.OVERRIDE_HOLD_FRAMES

    lat_active = CC.latActive and not self.override_active

    # Low-pass the request at low speed (STEER_LPF_TAU_*). Runs every 100 Hz loop,
    # not only on sends, and is reset to the measured wheel while inactive so the
    # first engaged command starts where the wheel is.
    if lat_active:
      tau = float(np.interp(CS.out.vEgo, CarControllerParams.STEER_LPF_TAU_BP, CarControllerParams.STEER_LPF_TAU_V))
      alpha = DT_CTRL / (tau + DT_CTRL)
      self.angle_filtered += alpha * (CC.actuators.steeringAngleDeg - self.angle_filtered)
    else:
      self.angle_filtered = CS.out.steeringAngleDeg

    # Steady-state tracking trim (CarControllerParams.TRIM_*), every loop.
    P = CarControllerParams
    rate = (CS.out.steeringAngleDeg - self.angle_prev) / DT_CTRL
    self.angle_prev = CS.out.steeringAngleDeg
    self.angle_rate += DT_CTRL / (0.2 + DT_CTRL) * (rate - self.angle_rate)
    err = self.angle_filtered - CS.out.steeringAngleDeg
    if lat_active and CS.out.vEgo > P.TRIM_MIN_SPEED:
      if (abs(self.angle_rate) < P.TRIM_MAX_RATE and abs(err) < P.TRIM_MAX_ERROR
          and abs(CS.out.steeringTorque) < P.TRIM_MAX_TORQUE):
        self.steer_trim = float(np.clip(self.steer_trim + err * DT_CTRL / P.TRIM_TAU, -P.TRIM_MAX, P.TRIM_MAX))
    elif CS.out.vEgo <= P.TRIM_MIN_SPEED:
      self.steer_trim -= self.steer_trim * DT_CTRL / P.TRIM_TAU

    # One STEER_CMD out per camera STEER_CMD in (see interface.update): the frame
    # carries the camera's SecOC freshness value and MAC, so it must never be
    # repeated or skipped. The camera's 50 Hz is the send rate; a loop that saw no
    # new camera frame sends nothing, and the rare loop that saw two sends two.
    if CS.new_steer_cmds:
      # Rate-limit through the vehicle model. When lat is not active this returns
      # the measured wheel angle, which is both what the panda requires of an
      # inactive command and what makes the hand-back bumpless: the command sits
      # exactly where the wheel already is.
      apply_angle = apply_steer_angle_limits_vm(
        self.angle_filtered + self.steer_trim, self.apply_angle_last, CS.out.vEgoRaw,
        CS.out.steeringAngleDeg, lat_active, CarControllerParams, self.VM,
      )

      # Clamp to the measured wheel LAST. Clamping the rate limiter's input bounds
      # nothing: when the driver moves the wheel faster than the command may slew,
      # the command cannot follow and the error runs away regardless of the input.
      # This has to be the final operation on the value that is transmitted.
      if lat_active:
        apply_angle = float(np.clip(apply_angle,
                                    CS.out.steeringAngleDeg - CarControllerParams.MAX_ANGLE_ERROR,
                                    CS.out.steeringAngleDeg + CarControllerParams.MAX_ANGLE_ERROR))

      for stock_frame in CS.new_steer_cmds:
        can_sends.append([STEER_CMD_ADDR, create_steer_command(stock_frame, apply_angle, lat_active), self.main_bus])

      self.apply_angle_last = apply_angle

    # --- longitudinal ------------------------------------------------------
    # Road grade from the calibrated pitch, low-passed every 100 Hz loop (see
    # CarControllerParams.GRADE_TAU). orientationNED[1] is pitch, nose up positive.
    if len(CC.orientationNED) == 3:
      grade = math.sin(CC.orientationNED[1]) * ACCELERATION_DUE_TO_GRAVITY
      if not self.grade_seen:
        self.grade_accel, self.grade_seen = grade, True
      self.grade_accel += DT_CTRL / (CarControllerParams.GRADE_TAU + DT_CTRL) * (grade - self.grade_accel)

    # The stock ACC is not running when openpilot owns cruise, so if we do not
    # command speed nothing does. Gas and brake are mutually exclusive here.
    # ACC_CMD carries the same SecOC trailer: one out per camera frame in.
    # The decision runs every 100 Hz loop (the counters and ramps below are in
    # control frames); frames go out only when the camera has sent new ones.
    if self.CP.openpilotLongitudinalControl:
      P = CarControllerParams
      accel = float(np.clip(CC.actuators.accel, P.ACCEL_MIN, P.ACCEL_MAX))
      v = max(CS.out.vEgo, 0.)

      # The fitted laws work in force-equivalent acceleration, grade included
      # (see CarControllerParams). Uphill needs more pedal for the same accel.
      demand = accel + self.grade_accel

      # Mode switch across the regen step: brake only once the demand is below
      # what brake mode delivers with zero brake (the regen floor), go back to gas
      # once coasting is enough. Both edges are where that mode's command is zero,
      # so neither switch steps the command.
      if self.braking and demand > coast_accel(v):
        self.braking = False
      elif not self.braking and demand < brake_floor_accel(v):
        self.braking = True

      # Pull-away latch (CarControllerParams.START_*).
      lcs = CC.actuators.longControlState
      wheels_still = CS.out.vEgoRaw < P.START_MOVING_SPEED
      if CC.longActive and lcs == LongCtrlState.pid and wheels_still and accel > P.START_MIN_ACCEL:
        self.start_frames += 1
        if self.start_frames >= P.START_CONFIRM_FRAMES and self.start_latch == 0:
          self.start_latch = P.START_LATCH_FRAMES
      else:
        self.start_frames = 0
      if self.start_latch > 0:
        if not CC.longActive or not wheels_still or accel < P.START_CANCEL_ACCEL or CS.out.brakePressed:
          self.start_latch = 0
        else:
          self.start_latch -= 1
      starting = self.start_latch > 0

      # Standstill hold (CarControllerParams.HOLD_*): openpilot has decided to stay
      # stopped and the car is at, or all but at, a standstill.
      hold = (CC.longActive and lcs == LongCtrlState.stopping and CS.out.vEgo < P.HOLD_SPEED
              and not starting)

      if not CC.longActive:
        gas_raw, brake_mag, self.braking = 0, 0, False
      elif hold:
        # ramp up from wherever braking already was, to the stock hold level
        if self.hold_brake <= 0.:
          self.hold_brake = max(1., brake_for_accel(demand, v) if self.braking else 0.)
        self.hold_brake = min(P.HOLD_BRAKE, self.hold_brake + P.HOLD_BRAKE_RATE * DT_CTRL)
        gas_raw, brake_mag, self.braking = 0, int(round(self.hold_brake)), True
      elif starting:
        self.braking = False
        brake_mag = 0
        gas_raw = int(np.clip(round(max(P.START_GAS, gas_for_accel(demand, v))), 0, P.GAS_MAX))
      elif self.braking:
        gas_raw = 0
        brake_mag = int(np.clip(round(brake_for_accel(demand, v)), 0, P.BRAKE_MAX))
      else:
        brake_mag = 0
        gas_raw = int(np.clip(round(gas_for_accel(demand, v)), 0, P.GAS_MAX))
      if not hold:
        self.hold_brake = 0.

      # openpilot's set speed (cluster units, as the stock ACC's selection is) as
      # the powertrain's target; see TARGET_SPEED_SCALE
      set_kph = round(CC.hudControl.setSpeed * CV.MS_TO_KPH)
      target_speed_raw = int(round(P.TARGET_SPEED_SCALE * set_kph + P.TARGET_SPEED_OFFSET))

      for stock_frame in CS.new_acc_cmds:
        can_sends.append([ACC_CMD_ADDR,
                          create_longitudinal_command(stock_frame, gas_raw,
                                                      brake_mag, self.braking,
                                                      CC.longActive, target_speed_raw, hold),
                          self.main_bus])

    # Cluster set speed (see gwmcan.create_acc_hud). The panda stops forwarding the
    # camera's 0x2ab once openpilot owns longitudinal, so every camera frame must go
    # back out - patched while engaged, verbatim otherwise - exactly once each, for
    # the same SecOC freshness reason as above.
    if self.CP.openpilotLongitudinalControl:
      hud_kph = None
      if CC.enabled and 0 < CC.hudControl.setSpeed < 70:  # 255 km/h = unset
        hud_kph = int(round(CC.hudControl.setSpeed * CV.MS_TO_KPH))
      for stock_frame in CS.new_acc_huds:
        can_sends.append([ACC_HUD_ADDR, create_acc_hud(stock_frame, hud_kph), self.main_bus])

    # Camera lane-keeping status (see gwmcan.create_lateral_state). The panda does
    # not forward the camera's 0x23d, so every frame goes back out exactly once,
    # with the camera's hands-off warning cleared while openpilot is engaged.
    for stock_frame in CS.new_lat_states:
      can_sends.append([LAT_STATE_ADDR, create_lateral_state(stock_frame, CC.enabled), self.main_bus])

    new_actuators = CC.actuators.as_builder()
    new_actuators.steeringAngleDeg = self.apply_angle_last

    self.frame += 1
    return new_actuators, can_sends
