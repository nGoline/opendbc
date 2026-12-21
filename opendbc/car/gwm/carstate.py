from opendbc.can.parser import CANParser
from opendbc.car import Bus, CanBusBase, create_button_events, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.interfaces import CarStateBase
from opendbc.car.gwm.gwmcan import LKAS_ENABLE_ACTIVE
from opendbc.car.gwm.values import DBC, CarControllerParams

ButtonType = structs.CarState.ButtonEvent.Type
GearShifter = structs.CarState.GearShifter

GEAR_MAP = {
  0: GearShifter.park,
  1: GearShifter.drive,
  2: GearShifter.neutral,
  3: GearShifter.reverse,
}

# Measured rates on this car, for reference (route_c0 seg 40, and unchanged across
# three stationary captures): STEER_ANGLE 100, GAS 100, WHEEL_SPEEDS 50, STEER_TORQUE
# 50, BRAKE 50, GEAR 50, LIGHTS 20, DOORS 20, SEATBELT 2 on the main bus;
# LATERAL_STATE 20, ACC 10 on the camera bus.
#
# They are deliberately NOT declared to the parser. Declaring a frequency asserts it,
# and an assertion that holds in one driving state can fail in another - the failure
# mode is a permanent canError ("Unknown Vehicle Variant") with every message
# physically present. Left unspecified, the parser learns each message's real rate
# from the data and sets its own timeout from that, so it still catches a message
# that stops, and bus_timeout still catches a dead bus. The panda rx checks in
# safety/modes/gwm.h assert the rates that actually matter for safety.

class CarState(CarStateBase):
  def __init__(self, CP):
    super().__init__(CP)
    # the camera's last raw STEER_CMD (0x12b) frame, stashed by the interface so
    # the controller can patch it. None until the camera is first heard.
    self.stock_steer_cmd = None
    self.stock_acc_cmd = None
    # every camera STEER_CMD / ACC_CMD received since the previous update, in
    # order. The controller patches each exactly once (see interface.update).
    self.new_steer_cmds: list[bytes] = []
    self.new_acc_cmds: list[bytes] = []
    self.new_acc_huds: list[bytes] = []
    self.new_lat_states: list[bytes] = []
    # whether the STEER_CMD we last transmitted asked the EPS to steer, read back
    # from pandad's echo of our own frame, and how long ago that echo arrived
    self.steer_cmd_active = False
    self.frames_since_steer_echo = 0
    # EPS release tracking (STEER_TORQUE.EPS_STEER_REQUESTED)
    self.frames_since_driver_torque = 0
    self.eps_release_frames = 0
    self.eps_lka_active = False
    self.eps_fault_frames = 0
    self.disengage_frames = 0
    # openpilot-owned engagement (pcmCruise=False) from the stalk
    self.engage_request = False
    self.prev_cancel = 0
    self.prev_cruise_button = 0
    self.prev_soft_down = False
    self.prev_gear_d = False
    self.engage_latch = False

  def update_steer_cmd_echo(self, dat: bytes) -> None:
    self.steer_cmd_active = len(dat) > 21 and dat[21] == LKAS_ENABLE_ACTIVE
    self.frames_since_steer_echo = 0

  def update_button_enable(self, buttonEvents: list[structs.CarState.ButtonEvent]) -> bool:
    # CarInterfaceBase.update() calls this after update() and assigns the result to
    # ret.buttonEnable, so this - not an assignment inside update() - is what
    # actually reaches openpilot. Engagement here is a stalk gesture rather than a
    # button event, so the decision is made in update() and simply returned.
    return self.engage_request

  def update(self, can_parsers) -> structs.CarState:
    cp = can_parsers[Bus.pt]
    cp_cam = can_parsers[Bus.cam]
    ret = structs.CarState()

    # speed
    self.parse_wheel_speeds(ret,
      cp.vl['WHEEL_SPEEDS']['WHEEL_SPEED_FL'],
      cp.vl['WHEEL_SPEEDS']['WHEEL_SPEED_FR'],
      cp.vl['WHEEL_SPEEDS']['WHEEL_SPEED_RL'],
      cp.vl['WHEEL_SPEEDS']['WHEEL_SPEED_RR'],
    )
    ret.standstill = ret.vEgoRaw < 0.01

    # steering. Angle and rate are magnitudes with separate direction bits
    # (1 = right/CW). openpilot's convention is positive-left, so left is positive.
    angle = cp.vl['STEER_ANGLE']['STEERING_ANGLE']
    ret.steeringAngleDeg = angle * (-1.0 if cp.vl['STEER_ANGLE']['STEERING_DIRECTION'] else 1.0)
    rate = cp.vl['STEER_ANGLE']['STEERING_RATE']
    ret.steeringRateDeg = rate * (-1.0 if cp.vl['STEER_ANGLE']['RATE_DIRECTION'] > 0 else 1.0)
    ret.steeringTorque = cp.vl['STEER_TORQUE']['DRIVER_TORQUE']
    ret.steeringTorqueEps = ret.steeringTorque
    ret.steeringPressed = self.update_steering_pressed(
      abs(ret.steeringTorque) > CarControllerParams.STEER_DRIVER_ALLOWANCE, 5)
    # EPS_FAULT_PERMANENT toggles 0/1 spuriously during normal operation on this
    # platform, so a single frame means nothing. Debounced over ~1 s it is a real
    # fault. steerFaultPermanent stays False - nothing observed warrants latching
    # until the car is restarted.
    self.eps_fault_frames = (self.eps_fault_frames + 1) if \
      cp.vl['STEER_TORQUE']['EPS_FAULT_PERMANENT'] else 0
    ret.steerFaultPermanent = False

    # EPS_STEER_REQUESTED: 1 = the EPS is executing our angle, 2 = it has let go.
    # It reads 2 whenever we are not asking it to steer, and for ~1 s after any
    # driver torque above ~120 raw (the EPS's own override), so on its own it is
    # not a fault. What is one is the EPS letting go while we ARE asking and the
    # driver has NOT touched the wheel: that is the EPS refusing our frames, and
    # openpilot would otherwise keep showing itself in control of a wheel that
    # nobody is steering. On route 000000c9 this fires exactly once, for the
    # unexplained 516-525 s dropout, and on none of the 25 driver releases.
    self.frames_since_steer_echo += 1
    steer_requested = self.steer_cmd_active and \
      self.frames_since_steer_echo <= CarControllerParams.STEER_ECHO_TIMEOUT_FRAMES
    if abs(ret.steeringTorque) > CarControllerParams.STEER_DRIVER_ALLOWANCE:
      self.frames_since_driver_torque = 0
    else:
      self.frames_since_driver_torque += 1
    eps_released = int(cp.vl['STEER_TORQUE']['EPS_STEER_REQUESTED']) != 1
    driver_explained = self.frames_since_driver_torque <= CarControllerParams.EPS_RELEASE_TORQUE_HOLD_FRAMES
    if steer_requested and eps_released and not driver_explained:
      self.eps_release_frames += 1
    else:
      self.eps_release_frames = 0

    ret.steerFaultTemporary = (self.eps_fault_frames > CarControllerParams.EPS_FAULT_FRAMES or
                               self.eps_release_frames > CarControllerParams.EPS_RELEASE_FRAMES)

    # A hard grab disengages outright: `steeringDisengage` drops controls_allowed on
    # the rising edge. Debounced so a single spike cannot do it. Ordinary force to
    # help a turn stays well under this and only hands lateral control back.
    self.disengage_frames = (self.disengage_frames + 1) if \
      abs(ret.steeringTorque) > CarControllerParams.DISENGAGE_TORQUE else 0
    ret.steeringDisengage = self.disengage_frames >= CarControllerParams.DISENGAGE_FRAMES

    self.eps_lka_active = cp_cam.vl['LATERAL_STATE']['LKAS_STATE'] == 5

    # gear
    ret.gearShifter = GEAR_MAP.get(int(cp.vl['GEAR']['GEAR_REAL']), GearShifter.unknown)

    # pedals
    ret.gasPressed = cp.vl['GAS']['GAS_USER'] > 0.
    ret.brakePressed = bool(cp.vl['BRAKE']['BRAKE_PRESSED'])

    # cruise. CRUISE_ENGAGED (0x2ab byte47 bit4) is the engagement flag: it matched
    # all seven labeled ACC/ICC runs of the 2026-08-18 differential drive and was
    # low outside them. The panda safety mode reads the same bit, so openpilot's
    # engaged state and the panda's controls_allowed cannot drift apart.
    ret.cruiseState.enabled = bool(cp_cam.vl['ACC']['CRUISE_ENGAGED'])
    # this car has no plain cruise control - ACC is what the stalk engages - and no
    # separate main-on bit has been identified, so treat it as always available and
    # let cruiseState.enabled do the gating.
    ret.cruiseState.available = True

    # --- openpilot's own engagement -----------------------------------------
    # The stock ACC engages on a HARD down of the gear stalk and ignores a SOFT
    # down completely. Engaging on the soft gesture means the stock ACC never
    # runs, and it is the stock ACC's state machine that chimes on every override
    # and cancel. The panda arms its own latch on the same gesture (gwm.h, gated
    # on GwmSafetyFlags.OP_CRUISE) so the two gates cannot disagree.
    #
    # A soft down is the same physical motion as shifting R->N, and a hard down is
    # N->D, so engagement is gated on the car already being in D for two
    # consecutive frames and moving - otherwise selecting a gear would engage
    # openpilot. The decision is latched at the gesture's rising edge so a slow
    # press cannot be re-evaluated mid-way.
    soft_down = bool(cp.vl['GEAR_STALK']['STALK_DOWN']) and not bool(cp.vl['GEAR_STALK']['STALK_FURTHER'])
    gear_d = ret.gearShifter == GearShifter.drive and self.prev_gear_d
    rising = soft_down and not self.prev_soft_down
    if rising:
      self.engage_latch = gear_d and abs(ret.vEgoRaw) > 0.5
    # buttonEnable is a one-frame request, and must not fire against the brake
    # NOTE: do not assign ret.buttonEnable here. CarInterfaceBase.update() overwrites
    # it unconditionally with self.CS.update_button_enable(...) right after carstate
    # returns, so an assignment made here is silently discarded. Stash the decision
    # and let the override below deliver it, which is how gm and volkswagen do it.
    self.engage_request = bool(rising and self.engage_latch and not ret.brakePressed)
    self.prev_soft_down = soft_down
    self.prev_gear_d = ret.gearShifter == GearShifter.drive

    # Stalk UP cancels. The panda drops controls_allowed on this same bit, so
    # openpilot has to see it too - otherwise the panda disengages, openpilot does
    # not, and two seconds later controlsMismatch throws a red screen. That is what
    # happened on 2026-08-27: AP_CANCEL went high at t=293.07, the panda dropped
    # controls at 293.13, and openpilot stayed enabled until 295.12.
    #
    # Keyed on the cancel bit rather than the stalk position, because both the soft
    # and hard UP gestures set it. car_specific turns a cancel ButtonEvent into
    # buttonCancel on either edge when pcmCruise is False.
    cancel = int(bool(cp.vl['STEER_ANGLE']['AP_CANCEL_COMMAND']))
    cancel_events = create_button_events(cancel, self.prev_cancel, {1: ButtonType.cancel})
    self.prev_cancel = cancel

    # Wheel speed +/- and the following-distance buttons. With openpilot owning
    # engagement the set speed starts at max(vEgo, 40 km/h) and only these events
    # move it, and personality only changes on gapAdjustCruise - without them both
    # were stuck (drive 000000cb: set speed 40 km/h, aggressive, the whole drive).
    # They never engage: update_button_enable() only returns the soft-down gesture.
    # Both distance buttons map to gapAdjustCruise, which cycles the personality.
    if cp.vl['WHEEL_ACC_BUTTONS']['AP_INCREASE_SPEED_COMMAND']:
      cruise_button = 1
    elif cp.vl['WHEEL_ACC_BUTTONS']['AP_DECREASE_SPEED_COMMAND']:
      cruise_button = 2
    elif cp.vl['STEER_ANGLE']['AP_INCREASE_DISTANCE_COMMAND'] or cp.vl['STEER_ANGLE']['AP_REDUCE_DISTANCE_COMMAND']:
      cruise_button = 3
    else:
      cruise_button = 0
    cruise_events = create_button_events(cruise_button, self.prev_cruise_button, {
      1: ButtonType.accelCruise, 2: ButtonType.decelCruise, 3: ButtonType.gapAdjustCruise})
    self.prev_cruise_button = cruise_button

    # Assign the list ONCE. CarState is a capnp builder: assigning a list field
    # orphans the previous list, so `ret.buttonEvents = [*ret.buttonEvents, ...]`
    # reads elements back out of a list that is then thrown away and they come out
    # zeroed - type unknown, pressed False. That ate every stalk cancel: the panda
    # left controls on AP_CANCEL and openpilot never saw it (Controls Mismatch,
    # route 000000cf at 30.38 min).
    ret.buttonEvents = [*cancel_events, *cruise_events]
    ret.cruiseState.standstill = ret.standstill and ret.cruiseState.enabled
    # The stock ACC's set speed, which openpilot displays. Leaving this at -1 fed
    # openpilot a nonsense negative speed. ACC_SPEED_SELECTION is byte 22 of 0x2ab
    # in km/h - verified against the drive of 2026-08-23: set 80 holds an actual
    # p50 of 79.3 km/h and set 100 holds 90.7 rising to 100.8, with 85/90/95
    # appearing transiently as the 5 km/h scroll steps between them.
    ret.cruiseState.speed = cp_cam.vl['ACC']['ACC_SPEED_SELECTION'] * CV.KPH_TO_MS

    # blinkers, belt, door. The lamps blink, so debounce them into a steady signal.
    ret.leftBlinker, ret.rightBlinker = self.update_blinker_from_lamp(
      50, cp.vl['LIGHTS']['LEFT_TURN'], cp.vl['LIGHTS']['RIGHT_TURN'])
    ret.seatbeltUnlatched = bool(cp.vl['SEATBELT']['DRIVER_SEATBELT'])
    ret.doorOpen = bool(cp.vl['DOORS']['DRIVER_DOOR'])

    return ret

  @staticmethod
  def get_can_parsers(CP):
    can_base = CanBusBase(CP, None)
    dbc = DBC[CP.carFingerprint][Bus.pt]
    return {
      Bus.pt: CANParser(dbc, [], can_base.offset),
      Bus.cam: CANParser(dbc, [], can_base.offset + 2),
    }
