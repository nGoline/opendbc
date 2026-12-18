import random
import unittest

from opendbc.can.packer import CANPacker
from opendbc.car import structs
from opendbc.car.gwm.interface import CarInterface
from opendbc.car.gwm.values import CAR, CarControllerParams

STEER_CMD = 0x12b
ACC_CMD = 0x143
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


if __name__ == "__main__":
  unittest.main()
