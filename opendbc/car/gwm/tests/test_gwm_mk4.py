import random
import unittest

from opendbc.can.packer import CANPacker
from opendbc.car import structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.gwm.gwmcan import create_acc_hud, create_lateral_state, create_longitudinal_command, crc8
from opendbc.car.gwm.interface import CarInterface
from opendbc.car.gwm.values import CAR, CarControllerParams

STEER_CMD = 0x12b
ACC_CMD = 0x143
ACC_HUD = 0x2ab
CAM_BUS = 2
ECHO_BUS = 128
DT_NS = 10_000_000  # card runs at 100 Hz


def camera_frame(i: int) -> bytes:
  # a 64-byte STEER_CMD/ACC_CMD shaped like the camera's: counter in the low
  # nibble of bytes 15 and 23, SecOC freshness in bytes 56-57 (+4 per frame)
  d = bytearray(64)
  d[15] = d[23] = i & 0x0F
  d[56:58] = ((0x1000 + 4 * i) & 0xFFFF).to_bytes(2, "big")
  d[58:64] = bytes([(i * 37 + k) & 0xFF for k in range(6)])
  return bytes(d)


def make_ci():
  CP = CarInterface.get_non_essential_params(CAR.GWM_HAVAL_H6_PHEV19_MK4)
  return CarInterface(CP)


class TestSecOCFrames(unittest.TestCase):
  def test_one_steer_cmd_per_camera_frame(self):
    # A 50 Hz camera with jitter, drifting against the 100 Hz loop, delivers 0, 1
    # or 2 frames per loop. Each must be patched and sent exactly once - never a
    # repeated or skipped freshness value - which is what the old "latest frame on
    # every 2nd loop" scheme got wrong.
    rng = random.Random(0)
    ci = make_ci()
    CC = structs.CarControl().as_reader()
    cam_t, n_cam = 0.0, 0
    sent = []
    for loop in range(2000):
      t_end = (loop + 1) * DT_NS
      msgs = []
      while cam_t < t_end:
        msgs.append((STEER_CMD, camera_frame(n_cam), CAM_BUS))
        n_cam += 1
        cam_t += 20_000_000 * 1.003 + rng.uniform(-3e6, 3e6)
      ci.update([(t_end, msgs)])
      _, sends = ci.apply(CC, t_end)
      sent += [bytes(dat) for addr, dat, _ in sends if addr == STEER_CMD]

    assert len(sent) == n_cam > 900
    fvs = [int.from_bytes(d[56:58], "big") for d in sent]
    assert fvs == [(0x1000 + 4 * i) & 0xFFFF for i in range(n_cam)]
    for i, d in enumerate(sent):
      assert d[56:64] == camera_frame(i)[56:64]                 # trailer untouched
      assert d[15] & 0x0F == d[23] & 0x0F == (i + 1) & 0x0F     # one past the camera's

  def test_nothing_sent_without_a_new_camera_frame(self):
    ci = make_ci()
    CC = structs.CarControl().as_reader()
    ci.update([(DT_NS, [(STEER_CMD, camera_frame(0), CAM_BUS)])])
    assert len([s for s in ci.apply(CC, DT_NS)[1] if s[0] == STEER_CMD]) == 1
    for k in range(2, 6):
      ci.update([(k * DT_NS, [])])
      assert not [s for s in ci.apply(CC, k * DT_NS)[1] if s[0] == STEER_CMD]


class TestEpsRelease(unittest.TestCase):
  def setUp(self):
    self.ci = make_ci()
    self.packer = CANPacker("gwm_haval_h6_phev_mk4")
    self.t = 0

  def step(self, eps_requested: int, driver_torque: int, requesting: bool | None):
    self.t += DT_NS
    msgs = [self.packer.make_can_msg("STEER_TORQUE", 0, {"EPS_STEER_REQUESTED": eps_requested,
                                                          "DRIVER_TORQUE": driver_torque})]
    if requesting is not None:
      echo = bytearray(camera_frame(0))
      echo[21] = 0x3F if requesting else 0x00
      msgs.append((STEER_CMD, bytes(echo), ECHO_BUS))
    return self.ci.update([(self.t, msgs)])

  def run_frames(self, frames, **kw):
    return [self.step(**kw).steerFaultTemporary for _ in range(frames)]

  def test_unexplained_release_while_requesting_is_a_fault(self):
    self.run_frames(200, eps_requested=1, driver_torque=0, requesting=True)
    faults = self.run_frames(50, eps_requested=2, driver_torque=0, requesting=True)
    assert not any(faults[:CarControllerParams.EPS_RELEASE_FRAMES])
    assert all(faults[CarControllerParams.EPS_RELEASE_FRAMES + 1:])
    # and it clears as soon as the EPS takes the angle again
    assert not self.step(eps_requested=1, driver_torque=0, requesting=True).steerFaultTemporary

  def test_release_when_not_requesting_is_not_a_fault(self):
    assert not any(self.run_frames(300, eps_requested=2, driver_torque=0, requesting=False))
    # no echo at all (nothing transmitted) behaves the same
    assert not any(self.run_frames(300, eps_requested=2, driver_torque=0, requesting=None))

  def test_release_after_driver_torque_is_not_a_fault(self):
    self.run_frames(200, eps_requested=1, driver_torque=0, requesting=True)
    self.run_frames(5, eps_requested=1, driver_torque=200, requesting=True)
    # the EPS's own ~1 s override release, hands off again
    assert not any(self.run_frames(100, eps_requested=2, driver_torque=0, requesting=True))

  def test_stale_echo_stops_counting_as_requesting(self):
    self.run_frames(200, eps_requested=1, driver_torque=0, requesting=True)
    # echo stops (we stopped transmitting); a release now is not ours
    assert not any(self.run_frames(200, eps_requested=2, driver_torque=0, requesting=None))


ButtonType = structs.CarState.ButtonEvent.Type


class TestTargetSpeed(unittest.TestCase):
  def test_builder_writes_target_speed_into_byte_14(self):
    stock = bytearray(64)
    stock[14] = 7                       # the idle camera's copy of the current speed
    out = create_longitudinal_command(bytes(stock), 2000, 0, False, True, 38)
    assert out[14] == 38
    # inactive: the camera's frame is left alone
    assert create_longitudinal_command(bytes(stock), 2000, 0, False, False, 38)[14] == 7

  def test_set_speed_reaches_the_powertrain(self):
    # stock ACC holds round(0.97 * set - 1.1): set 40 -> 38 (drive 000000c8)
    CP = CarInterface.get_params(CAR.GWM_HAVAL_H6_PHEV19_MK4, {0: {}, 1: {}, 2: {}}, [],
                                 alpha_long=True, is_release=False, docs=False)
    ci = CarInterface(CP)
    CC = structs.CarControl()
    CC.enabled = CC.longActive = True
    CC.actuators.accel = 1.0
    CC.hudControl.setSpeed = 40 * CV.KPH_TO_MS
    ci.update([(DT_NS, [(ACC_CMD, camera_frame(0), CAM_BUS)])])
    sends = [dat for addr, dat, _ in ci.apply(CC.as_reader(), DT_NS)[1] if addr == ACC_CMD]
    assert len(sends) == 1 and sends[0][14] == 38

  def test_gas_never_exceeds_the_panda_limit(self):
    # 000000cc: full accel at low speed asked for >2500 gas, the panda dropped the
    # frames and the car got no ACC command at all
    CP = CarInterface.get_params(CAR.GWM_HAVAL_H6_PHEV19_MK4, {0: {}, 1: {}, 2: {}}, [],
                                 alpha_long=True, is_release=False, docs=False)
    ci = CarInterface(CP)
    CC = structs.CarControl()
    CC.enabled = CC.longActive = True
    CC.actuators.accel = CarControllerParams.ACCEL_MAX
    CC.orientationNED = [0., 0.15, 0.]   # steep uphill: the grade term adds more gas
    for k in range(1, 20):
      ci.update([(k * DT_NS, [(ACC_CMD, camera_frame(k), CAM_BUS)])])
      for addr, dat, _ in ci.apply(CC.as_reader(), k * DT_NS)[1]:
        if addr == ACC_CMD:
          assert ((dat[27] & 0x1F) << 8 | dat[28]) <= CarControllerParams.GAS_MAX == 3100

  def _long(self, accel, frames=3):
    CP = CarInterface.get_params(CAR.GWM_HAVAL_H6_PHEV19_MK4, {0: {}, 1: {}, 2: {}}, [],
                                 alpha_long=True, is_release=False, docs=False)
    ci = CarInterface(CP)
    CC = structs.CarControl()
    CC.enabled = CC.longActive = True
    CC.actuators.accel = accel
    out = None
    for k in range(1, frames + 1):
      ci.update([(k * DT_NS, [(ACC_CMD, camera_frame(k), CAM_BUS)])])
      for addr, dat, _ in ci.apply(CC.as_reader(), k * DT_NS)[1]:
        if addr == ACC_CMD:
          out = dat
    assert out is not None
    return out[9] & 0x1F, (out[27] & 0x1F) << 8 | out[28], 140 - out[13]   # req, gas, brake_mag

  def test_gentle_slowdown_uses_the_brakes(self):
    # zero gas only coasts on this car, so a deceleration request left on gas does
    # nothing; -0.4 must already brake (it stayed on gas down to -1.0 before)
    req, gas, brake = self._long(-0.4)
    assert req == 13 and gas == 0 and brake > 0

  def test_zero_demand_holds_against_rolling_resistance(self):
    # zero gas decelerates at COAST(v), so holding speed takes a little gas
    from opendbc.car.gwm.carcontroller import coast_accel
    req, gas, _ = self._long(0.0)
    assert req == 12 and abs(gas - (-coast_accel(0.) / CarControllerParams.GAS_FIT_PER_COUNT)) < 2

  def test_gas_matches_the_fit(self):
    P = CarControllerParams
    req, gas, _ = self._long(1.0)
    assert req == 12 and abs(gas - (1.0 - P.GAS_FIT_BASE) / P.GAS_FIT_PER_COUNT) < 2

  def test_mild_slowdown_coasts_instead_of_braking(self):
    # between the regen floor and coasting neither mode can deliver the demand; the
    # old -0.25 switch braked there and overshot (head-bobbing, drive 000000d0)
    from opendbc.car.gwm.carcontroller import brake_floor_accel, coast_accel
    demand = (coast_accel(0.) + brake_floor_accel(0.)) / 2
    req, gas, brake = self._long(demand)
    assert req == 12 and gas == 0 and brake == 0

  def test_full_braking_stays_within_the_panda_limit(self):
    req, gas, brake = self._long(CarControllerParams.ACCEL_MIN)
    assert req == 13 and brake == CarControllerParams.BRAKE_MAX == 60

  def _hold_run(self, frames, v=0.0, state=None, pitch=0.0):
    from opendbc.car.gwm.interface import CarInterface as CI
    CP = CI.get_params(CAR.GWM_HAVAL_H6_PHEV19_MK4, {0: {}, 1: {}, 2: {}}, [], alpha_long=True, is_release=False, docs=False)
    ci = CI(CP)
    CC = structs.CarControl()
    CC.enabled = CC.longActive = True
    CC.actuators.accel = -0.15
    CC.actuators.longControlState = state if state is not None else structs.CarControl.Actuators.LongControlState.stopping
    CC.orientationNED = [0., pitch, 0.]
    out = []
    for k in range(1, frames + 1):
      ci.update([(k * DT_NS, [(ACC_CMD, camera_frame(k), CAM_BUS)])])
      ci.CS.out.vEgo = v
      for addr, dat, _ in ci.apply(CC.as_reader(), k * DT_NS)[1]:
        if addr == ACC_CMD:
          out.append(dat)
    return ci, CC, out

  def test_stopped_openpilot_holds_like_the_stock_acc(self):
    # 5 s stopped on a 4 degree uphill, the hill of the first rollback (000000ce 1.7 min)
    _, _, out = self._hold_run(500, pitch=0.07)
    last = out[-1]
    assert last[9] & 0x1F == 25                       # REQ_HOLD
    assert last[12] & 0x20                            # STANDSTILL
    assert last[12] & 0x80 == 0 and last[29] & 0x80 == 0   # brake state, not gas
    assert ((last[27] & 0x1F) << 8 | last[28]) == 0
    assert 140 - last[13] == CarControllerParams.HOLD_BRAKE
    # ramped, not stepped: the first hold frame is light
    assert 140 - out[0][13] <= 2

  def test_no_hold_while_still_rolling(self):
    _, _, out = self._hold_run(50, v=1.0)
    assert all(d[9] & 0x1F != 25 and not d[12] & 0x20 for d in out)

  def test_no_hold_when_openpilot_wants_to_go(self):
    _, _, out = self._hold_run(50, state=structs.CarControl.Actuators.LongControlState.pid)
    assert all(d[9] & 0x1F != 25 and not d[12] & 0x20 for d in out)

  def test_hold_frames_pass_the_safety_mode(self):
    from opendbc.safety.tests.libsafety import libsafety_py
    from opendbc.car.gwm.values import GwmSafetyFlags
    _, _, out = self._hold_run(500)
    safety = libsafety_py.libsafety
    safety.set_safety_hooks(structs.CarParams.SafetyModel.gwm, GwmSafetyFlags.OP_CRUISE | GwmSafetyFlags.LONG_CONTROL)
    safety.init_tests()
    safety.set_controls_allowed(True)
    for d in out:
      assert safety.safety_tx_hook(libsafety_py.make_CANPacket(ACC_CMD, 0, d))

  def _start_run(self, schedule):
    """schedule: list of (frames, longControlState, accel, vEgoRaw). Returns one
    (req, gas, brake) per 100 Hz loop, a camera frame arriving every loop."""
    from opendbc.car.gwm.interface import CarInterface as CI
    LCS = structs.CarControl.Actuators.LongControlState
    CP = CI.get_params(CAR.GWM_HAVAL_H6_PHEV19_MK4, {0: {}, 1: {}, 2: {}}, [], alpha_long=True, is_release=False, docs=False)
    ci = CI(CP)
    out, k = [], 0
    for frames, state, accel, v in schedule:
      for _ in range(frames):
        k += 1
        CC = structs.CarControl()
        CC.enabled = CC.longActive = True
        CC.actuators.accel = accel
        CC.actuators.longControlState = getattr(LCS, state)
        ci.update([(k * DT_NS, [(ACC_CMD, camera_frame(k), CAM_BUS)])])
        ci.CS.out.vEgo = ci.CS.out.vEgoRaw = v
        for addr, d, _ in ci.apply(CC.as_reader(), k * DT_NS)[1]:
          if addr == ACC_CMD:
            out.append((d[9] & 0x1F, (d[27] & 0x1F) << 8 | d[28], 140 - d[13]))
    return out

  def test_abandoned_start_keeps_pulling_until_the_wheels_turn(self):
    # 000000ce 45.92 min: pid for 0.29 s, then back to stopping before the car moved
    P = CarControllerParams
    out = self._start_run([(200, 'stopping', 0., 0.), (30, 'pid', 0.4, 0.), (60, 'stopping', 0., 0.)])
    assert all(r == 12 and g >= P.START_GAS for r, g, _ in out[230:290]), "latch let go before the wheels turned"

  def test_flicker_does_not_latch(self):
    # 000000ce 20.58 min: pid for 0.04 s
    out = self._start_run([(200, 'stopping', 0., 0.), (4, 'pid', 0.4, 0.), (60, 'stopping', 0., 0.)])
    assert out[-1][0] == 25, "a 40 ms flicker must not start the car"

  def test_latch_ends_once_moving(self):
    out = self._start_run([(200, 'stopping', 0., 0.), (30, 'pid', 0.4, 0.), (10, 'stopping', 0., 0.),
                           (5, 'stopping', 0., 0.5), (100, 'stopping', 0., 0.)])
    assert out[-1][0] == 25, "once moving, openpilot's stop must be obeyed again"

  def test_latch_ends_on_a_real_brake_request(self):
    out = self._start_run([(200, 'stopping', 0., 0.), (30, 'pid', 0.4, 0.), (5, 'pid', -1.0, 0.)])
    assert out[-1][0] == 13 and out[-1][1] == 0

  def test_latch_expires(self):
    P = CarControllerParams
    out = self._start_run([(200, 'stopping', 0., 0.), (30, 'pid', 0.4, 0.),
                           (P.START_LATCH_FRAMES + 50, 'stopping', 0., 0.)])
    assert out[-1][0] == 25

  def test_mapping_matches_every_measured_stock_point(self):
    P = CarControllerParams
    for set_kph, stock in ((30, 28), (40, 38), (50, 47), (130, 125)):
      assert int(round(P.TARGET_SPEED_SCALE * set_kph + P.TARGET_SPEED_OFFSET)) == stock


# a real camera 0x2ab from drive 000000cd: standby, the camera's default set speed
# of 30 km/h in byte 22, valid CRCs
REAL_ACC_HUD = bytes.fromhex(
  "005c4c2800800000d780000000000007ed80128000211e07f400000000000007" +
  "765000214f2d8007fe24219450000007003c7879e0000000032819e236f38a94")


class TestAccHud(unittest.TestCase):
  def test_builder_reproduces_a_real_frame(self):
    # writing the value the camera already sent must give back its exact frame,
    # which pins the byte, the CRC block and its init against real data
    assert REAL_ACC_HUD[22] == 30
    assert create_acc_hud(REAL_ACC_HUD, 30) == REAL_ACC_HUD
    assert create_acc_hud(REAL_ACC_HUD, None) == REAL_ACC_HUD

  def test_builder_changes_only_speed_and_its_crc(self):
    out = create_acc_hud(REAL_ACC_HUD, 85)
    assert out[22] == 85
    assert [i for i in range(64) if out[i] != REAL_ACC_HUD[i]] == [16, 22]

  def _ci(self):
    CP = CarInterface.get_params(CAR.GWM_HAVAL_H6_PHEV19_MK4, {0: {}, 1: {}, 2: {}}, [],
                                 alpha_long=True, is_release=False, docs=False)
    return CarInterface(CP)

  def _huds(self, ci, CC, k):
    ci.update([(k * DT_NS, [(ACC_HUD, REAL_ACC_HUD, CAM_BUS)])])
    return [dat for addr, dat, _ in ci.apply(CC.as_reader(), k * DT_NS)[1] if addr == ACC_HUD]

  def test_engaged_shows_openpilot_set_speed(self):
    ci = self._ci()
    CC = structs.CarControl()
    CC.enabled = CC.longActive = True
    CC.hudControl.setSpeed = 55 * CV.KPH_TO_MS
    sends = self._huds(ci, CC, 1)
    assert len(sends) == 1 and sends[0][22] == 55

  def test_disengaged_relays_the_camera_frame(self):
    ci = self._ci()
    CC = structs.CarControl()
    CC.hudControl.setSpeed = 55 * CV.KPH_TO_MS
    assert self._huds(ci, CC, 1) == [REAL_ACC_HUD]
    # engaged but no set speed yet (255 km/h): leave the camera's
    CC.enabled = True
    CC.hudControl.setSpeed = 255 * CV.KPH_TO_MS
    assert self._huds(ci, CC, 2) == [REAL_ACC_HUD]

  def test_one_out_per_camera_frame(self):
    ci = self._ci()
    CC = structs.CarControl()
    CC.enabled = True
    CC.hudControl.setSpeed = 55 * CV.KPH_TO_MS
    total = 0
    for k in range(1, 50):
      msgs = [(ACC_HUD, REAL_ACC_HUD, CAM_BUS)] if k % 10 == 0 else []
      ci.update([(k * DT_NS, msgs)])
      total += sum(addr == ACC_HUD for addr, _, _ in ci.apply(CC.as_reader(), k * DT_NS)[1])
    assert total == 4

  def test_no_hud_without_longitudinal(self):
    ci = make_ci()
    CC = structs.CarControl()
    CC.enabled = True
    CC.hudControl.setSpeed = 55 * CV.KPH_TO_MS
    assert self._huds(ci, CC, 1) == []


# real camera 0x23d frames from drive 000000d0 seg 49: one raising the hands-off
# warning (byte 19 = 0x30) and an ordinary one, both with valid CRCs
REAL_LAT_STATE_WARN = bytes.fromhex(
  "00000000000000004011000000000009fd5a583000000009d57b62826879ea09" +
  "99800d8700000009000000000000000000000000000000000324c62d1b3661f3")
REAL_LAT_STATE = bytes.fromhex(
  "0000000000000000b511000000000000275a5800000000000c8002826dca5600" +
  "df800ddb00000000000000000000000000000000000000000957806012395b68")
LAT_STATE = 0x23d


class TestLateralStateRelay(unittest.TestCase):
  def test_real_frames_have_valid_crc(self):
    for f in (REAL_LAT_STATE_WARN, REAL_LAT_STATE):
      assert crc8(f[17:24], 0x1D, 0x5E) == f[16]

  def test_warning_cleared_with_a_valid_crc(self):
    d = create_lateral_state(REAL_LAT_STATE_WARN, True)
    assert d[19] & 0x30 == 0
    assert crc8(d[17:24], 0x1D, 0x5E) == d[16]
    # nothing but the warning bits and their block's CRC changes
    diff = [i for i in range(64) if d[i] != REAL_LAT_STATE_WARN[i]]
    assert diff == [16, 19]

  def test_verbatim_when_not_suppressing_or_nothing_to_clear(self):
    assert create_lateral_state(REAL_LAT_STATE_WARN, False) == REAL_LAT_STATE_WARN
    assert create_lateral_state(REAL_LAT_STATE, True) == REAL_LAT_STATE

  def _sent(self, ci, CC, k, frame):
    ci.update([(k * DT_NS, [(LAT_STATE, frame, CAM_BUS)])])
    return [dat for addr, dat, bus in ci.apply(CC.as_reader(), k * DT_NS)[1] if addr == LAT_STATE]

  def test_one_out_per_camera_frame_engaged_or_not(self):
    ci = make_ci()
    for enabled in (True, False):
      CC = structs.CarControl()
      CC.enabled = CC.latActive = enabled
      out = self._sent(ci, CC, 1 if enabled else 2, REAL_LAT_STATE_WARN)
      assert len(out) == 1
      assert (out[0][19] & 0x30 == 0) == enabled

  def test_nothing_sent_without_a_camera_frame(self):
    ci = make_ci()
    CC = structs.CarControl()
    CC.enabled = True
    ci.update([(DT_NS, [])])
    assert not [a for a, _, _ in ci.apply(CC.as_reader(), DT_NS)[1] if a == LAT_STATE]


class TestSteerTrim(unittest.TestCase):
  """An EPS that settles a fixed offset away from what it is sent, as this one
  does (0.3-0.4 deg left at highway speed): the trim must close the gap."""
  def _run(self, seconds, offset=0.4, request=0.5, v=28., torque=0., ci=None):
    ci = ci or make_ci()
    CC = structs.CarControl()
    CC.enabled = CC.latActive = True
    CC.actuators.steeringAngleDeg = request
    sent = request
    for k in range(int(seconds * 100)):
      ci.update([(k * DT_NS, [(STEER_CMD, camera_frame(k), CAM_BUS)] if k % 2 == 0 else [])])
      ci.CS.out.vEgo = ci.CS.out.vEgoRaw = v
      ci.CS.out.steeringAngleDeg = sent + offset
      ci.CS.out.steeringTorque = torque
      sent = ci.apply(CC.as_reader(), k * DT_NS)[0].steeringAngleDeg
    return ci, sent

  def test_offset_is_closed(self):
    ci, sent = self._run(20)
    assert abs((sent + 0.4) - 0.5) < 0.05, f"wheel {sent + 0.4:.2f} vs request 0.5"

  def test_trim_is_bounded(self):
    ci, _ = self._run(30, offset=5.0)
    assert abs(ci.CC.steer_trim) <= CarControllerParams.TRIM_MAX

  def test_no_learning_with_hands_on(self):
    ci, _ = self._run(10, torque=100)
    assert ci.CC.steer_trim == 0.

  def test_bleeds_away_at_low_speed(self):
    ci, _ = self._run(20)
    learned = ci.CC.steer_trim
    ci, _ = self._run(10, v=3., ci=ci)
    assert abs(ci.CC.steer_trim) < abs(learned) * 0.1


class TestSteerLowPass(unittest.TestCase):
  def _run(self, frames, target):
    ci = make_ci()                      # no wheel-speed frames, so vEgo = 0: full filtering
    CC = structs.CarControl()
    CC.latActive = True
    CC.actuators.steeringAngleDeg = target
    out = []
    for k in range(1, frames + 1):
      ci.update([(k * DT_NS, [(STEER_CMD, camera_frame(k), CAM_BUS)])])
      out.append(ci.apply(CC.as_reader(), k * DT_NS)[0].steeringAngleDeg)
    return out

  def test_low_speed_request_is_smoothed(self):
    out = self._run(60, 4.0)
    assert out[0] < 0.5                 # one 10 ms step of a 0.15 s filter: ~6%, not the rate limit
    assert out[-1] > 3.6                # but it still gets there (~0.6 s)

  def test_filter_only_below_15_kph(self):
    import numpy as np
    P = CarControllerParams

    def tau(kph):
      return float(np.interp(kph * CV.KPH_TO_MS, P.STEER_LPF_TAU_BP, P.STEER_LPF_TAU_V))
    assert tau(5) == tau(10) == 0.15
    assert 0. < tau(12) < 0.15
    assert tau(15) == tau(30) == tau(100) == 0.

  def test_filter_follows_the_wheel_while_inactive(self):
    ci = make_ci()
    CC = structs.CarControl().as_reader()
    ci.update([(DT_NS, [(STEER_CMD, camera_frame(0), CAM_BUS)])])
    ci.apply(CC, DT_NS)
    assert ci.CC.angle_filtered == ci.CS.out.steeringAngleDeg


class TestWheelButtons(unittest.TestCase):
  def setUp(self):
    self.ci = make_ci()
    self.packer = CANPacker("gwm_haval_h6_phev_mk4")
    self.t = 0

  def _step(self, speed_up=0, speed_down=0, dist_up=0, dist_down=0):
    self.t += DT_NS
    msgs = [self.packer.make_can_msg("WHEEL_ACC_BUTTONS", 0, {"AP_INCREASE_SPEED_COMMAND": speed_up,
                                                             "AP_DECREASE_SPEED_COMMAND": speed_down}),
            self.packer.make_can_msg("STEER_ANGLE", 0, {"AP_INCREASE_DISTANCE_COMMAND": dist_up,
                                                       "AP_REDUCE_DISTANCE_COMMAND": dist_down})]
    return [(b.type, b.pressed) for b in self.ci.update([(self.t, msgs)]).buttonEvents]

  def _press(self, **kw):
    self._step()
    return self._step(**kw) + self._step()

  def test_speed_buttons(self):
    assert self._press(speed_up=1) == [(ButtonType.accelCruise, True), (ButtonType.accelCruise, False)]
    assert self._press(speed_down=1) == [(ButtonType.decelCruise, True), (ButtonType.decelCruise, False)]

  def test_both_distance_buttons_cycle_personality(self):
    for kw in ({"dist_up": 1}, {"dist_down": 1}):
      assert self._press(**kw) == [(ButtonType.gapAdjustCruise, True), (ButtonType.gapAdjustCruise, False)]

  def _cancel_step(self, cancel):
    self.t += DT_NS
    msgs = [self.packer.make_can_msg("STEER_ANGLE", 0, {"AP_CANCEL_COMMAND": cancel})]
    return [(b.type, b.pressed) for b in self.ci.update([(self.t, msgs)]).buttonEvents]

  def test_stalk_cancel_reaches_openpilot(self):
    # The cancel event used to be built, then read back out of a capnp list that
    # was being replaced, and arrived as (unknown, False): the panda left controls
    # and openpilot did not (route 000000cf, Controls Mismatch).
    self._cancel_step(0)
    assert self._cancel_step(1) == [(ButtonType.cancel, True)]
    assert self._cancel_step(0) == [(ButtonType.cancel, False)]

  def test_cancel_and_a_wheel_button_in_one_frame(self):
    self._cancel_step(0)
    self.t += DT_NS
    msgs = [self.packer.make_can_msg("STEER_ANGLE", 0, {"AP_CANCEL_COMMAND": 1}),
            self.packer.make_can_msg("WHEEL_ACC_BUTTONS", 0, {"AP_INCREASE_SPEED_COMMAND": 1})]
    ev = [(b.type, b.pressed) for b in self.ci.update([(self.t, msgs)]).buttonEvents]
    assert ev == [(ButtonType.cancel, True), (ButtonType.accelCruise, True)]

  def test_speed_buttons_never_engage(self):
    self._step()
    self._step(speed_up=1)
    self.ci.update([(self.t + DT_NS, [])])
    assert not self.ci.CS.update_button_enable([structs.CarState.ButtonEvent(type=ButtonType.accelCruise, pressed=False)])


if __name__ == "__main__":
  unittest.main()
