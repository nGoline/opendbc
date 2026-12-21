from dataclasses import dataclass, field
from enum import IntFlag

from opendbc.car import Bus, CarSpecs, DbcDict, PlatformConfig, Platforms, uds
from opendbc.car.structs import CarParams
from opendbc.car.lateral import AngleSteeringLimitsVM
from opendbc.car.docs_definitions import CarDocs, CarHarness, CarParts
from opendbc.car.fw_query_definitions import FwQueryConfig, Request, p16

Ecu = CarParams.Ecu


class GwmSafetyFlags(IntFlag):
  # openpilot owns engagement from the soft-down stalk gesture instead of following
  # the stock ACC. Must be set whenever the port runs pcmCruise=False, or openpilot
  # would believe it is engaged while the panda blocks every frame.
  OP_CRUISE = 1
  # openpilot drives longitudinal. Without it the panda will not transmit ACC_CMD.
  LONG_CONTROL = 2


# GEAR_STALK (0xC7) byte 1 is an enumerated position, always a multiple of 15.
# Measured across 59494 frames: 1 rest, 3 soft UP, 4 hard UP, 5 soft DOWN, 6 hard
# DOWN. Every stock-ACC engagement in our captures was preceded by a hard DOWN;
# soft DOWN appeared 9 times and never once with cruise engaged, so the stock ACC
# ignores it. That is what makes it usable as openpilot's own engage gesture.
STALK_REST = 1
STALK_SOFT_DOWN = 5
STALK_HARD_DOWN = 6


class CarControllerParams:
  # STEER_CMD (0x12b) is a 50 Hz frame, so each command spans two 100 Hz control
  # frames; the angle rate limits are scaled by this. It does NOT schedule the
  # sends: CarController sends one patched frame per camera frame received.
  STEER_STEP = 2

  # Angle-rate limits, in degrees of commanded wheel angle per send step (50 Hz).
  # The breakpoints are v_ego in m/s. These bound how fast openpilot may move the
  # command; the panda safety mode enforces the same envelope independently.
  #
  # Reference measured from the car's own stock lane-centering (STEER_CMD while
  # the EPS was executing it): the command stayed within +-8 deg and moved at a
  # p99 of ~5 deg/s, spiking to ~25 deg/s only at engagement transitions. These
  # limits sit a little above that for authority without approaching the rates
  # the EPS rejects. They are a starting point and want road tuning - if the
  # wheel lags in a curve, raise the high-speed value; if it feels twitchy or
  # faults, lower it.
  ANGLE_LIMITS: AngleSteeringLimitsVM = AngleSteeringLimitsVM(
    300,        # max commanded angle, deg

    # Vehicle-model limits, as Tesla does. The hand-tuned v1 breakpoints allowed
    # 7.5 deg/s at 25 m/s and were cutting into the request in up to 23% of
    # engaged frames, which under-steers curves.
    MAX_LATERAL_ACCEL=3.0,   # m/s^2, ~ISO 11270 comfort
    MAX_LATERAL_JERK=2.5,    # m/s^3, conservative
    MAX_ANGLE_RATE=2.0,      # deg per 20 ms frame (100 deg/s), low-speed backstop
  )

  # Never let the TRANSMITTED angle sit more than this far from the measured wheel.
  # Applied AFTER the rate limiter, which is the whole point: clamping the limiter's
  # INPUT bounds nothing, because when the driver moves the wheel faster than the
  # command may slew, the command cannot follow and the error runs away. Driven
  # 2026-08-22 with the clamp on the input: 19.1% of frames exceeded it, to 88.5 deg.
  # 8.0 deg. This was 4.0, matching the widest error the camera was ever seen to
  # run. That was too tight: entering a turn openpilot wants to lead the wheel by
  # about 7 deg, and capping the lead at 4 left the command 3.5 deg short of the
  # request, so the wheel arrived late. Measured 2026-08-23, |desired - measured|
  # runs to p99 3.78 and a max of 8.18 - that is the lead the controller actually
  # needs, and throttling it is what under-steers turns and trips steerSaturated.
  #
  # This is now a backstop rather than the override mechanism. Overrides are
  # handled by handing control back at OVERRIDE_TORQUE, which stops commanding
  # altogether; the clamp only bounds the EPS during the ~70 ms before that latch
  # engages, and for forces too light to trigger it.
  MAX_ANGLE_ERROR = 8.0  # deg

  # Low-pass on the requested angle, faded out with speed. At low speed the
  # wheel angle for a given curvature is ~curvature * wheelbase * steerRatio, so
  # the model's small curvature noise becomes degrees of wheel: drive 000000cb
  # showed 3-5 deg of 2-5 Hz back-and-forth below 15 km/h, 0.6 deg above 30.
  # Replayed on that drive, tau 0.15 s cut it ~3x for 40-120 ms of lag. Full
  # strength to 10 km/h, faded to zero by 15 km/h: above that the lag cost more
  # than the jitter it removed (tight turns and roundabouts want the response).
  STEER_LPF_TAU_BP = [0., 10 / 3.6, 15 / 3.6]   # m/s (0, 10, 15 km/h)
  STEER_LPF_TAU_V = [0.15, 0.15, 0.]           # s

  # Steady-state tracking trim. The EPS position loop does not quite reach the
  # angle we send: across 122k steady frames of drives 000000ce/cf/d0 the wheel sat
  # 0.3-0.4 deg LEFT of the command above 60 km/h (about 0 below 40), and short of
  # it by ~3% of the angle in curves. The model sees the drift and asks for a
  # right correction (+1.1e-4 1/m of desired curvature on the highway, achieving a
  # third of it), and the car settles where its correction balances the error:
  # 15-25 cm left of the lane centre at 60-140 km/h, hardly dependent on road roll
  # (-2..-3 cm/deg). A slow integral on request - measured, gated to steady,
  # hands-off steering, puts the wheel where it was asked to be.
  TRIM_TAU = 3.0              # s
  TRIM_MAX = 1.5              # deg
  TRIM_MIN_SPEED = 30 / 3.6   # m/s; below this the error is ~0, and the trim bleeds away
  TRIM_MAX_RATE = 5.0         # deg/s of wheel rate: only learn from steady steering
  TRIM_MAX_ERROR = 3.0        # deg: larger is a transient, not an offset
  TRIM_MAX_TORQUE = 40        # raw driver torque: hands off

  # --- driver override -------------------------------------------------------
  # openpilot STOPS COMMANDING when the driver takes the wheel, as Tesla does
  # (lat_active = CC.latActive and hands_on_level < 3). The limiter then returns
  # the measured angle, so the command sits exactly where the wheel is: no error,
  # nothing to fight, nothing to snap back to.
  #
  # Measured on the camera across 34382 frames where it was commanding: driver
  # torque p99 is 129 and p99.9 is 183, and the OEM stops commanding once the
  # driver reaches roughly 176-272. So a gate at 150 sits above ordinary steering
  # and below where the OEM itself gives up.
  OVERRIDE_TORQUE = 150      # sustained |driver torque| that hands control back
  OVERRIDE_FRAMES = 7        # ~70 ms at 100 Hz, so brief spikes do not trigger it

  # Once handed back, STAY handed back for ~1 s before trying again. Without this
  # the latch clears the instant torque dips and openpilot grabs the wheel back
  # several times a second - which is the oscillation seen on 2026-08-22.
  OVERRIDE_HOLD_FRAMES = 100

  # A hard grab disengages outright. Two tiers: OVERRIDE_TORQUE hands lateral
  # control back and stays engaged, this disengages.
  #
  # Torque, NOT wheel rate. A first attempt used rate > 100 deg/s and disengaged on
  # ordinary turns, because that was calibrated against the CAMERA commanding
  # hands-off (max 68 deg/s) rather than against a driver. Measured on the drives
  # of 2026-08-22: while openpilot is steering the wheel rate reaches p99 64 and a
  # max of 117 deg/s, but in manual driving it reaches p99 359 and a max of 3308.
  # There is no rate threshold that separates "override" from "turning the wheel".
  #
  # Driver torque does separate them. While openpilot steers: p99 120, p99.9 242,
  # max 344. 400 never fired across either drive, and leaves the 150-400 band to
  # hand control back without disengaging - which is what forcing a turn should do.
  DISENGAGE_TORQUE = 400
  DISENGAGE_FRAMES = 5   # ~50 ms sustained, so a single spike cannot disengage

  # --- longitudinal ------------------------------------------------------
  # Forward model of the powertrain, fitted to what the car DID with the commands
  # openpilot sent: 270k ACC_CMD frames from drives 000000ce, cf and d0 (gas and
  # pedals released, v > 2 m/s), against the acceleration 0.3 s later. The target
  # is the force-equivalent acceleration F = aEgo + g*sin(pitch), with pitch
  # low-passed as GRADE_TAU below, so road grade is separated from what the
  # powertrain delivered. Without that the earlier fit (000000cb/cc) blamed hills
  # on the pedals: its brake law grew 0.32 counts per m/s of speed because the
  # camera mostly brakes on highway descents, and its gas law had no drag in it.
  #
  #   gas   (req 12):  F = -0.068 + 0.000600*gas - 0.0004*v - 0.00017*v^2   (R2 0.83)
  #   brake (req 13):  F = -0.236 - 0.0369*brake - 0.0053*v                (R2 0.58)
  #
  # Two things fall out of it:
  # - Zero gas coasts at COAST(v) = -0.07 (town) to -0.20 m/s^2 (100 km/h): drag
  #   and rolling resistance. Holding 100 km/h on the flat takes ~350 counts, which
  #   the old law (gas = 2490*demand) never sent - the integrator had to find it.
  # - Brake mode regenerates, so even zero brake magnitude decelerates at
  #   FLOOR(v) = -0.24 (town) to -0.38 m/s^2 (100 km/h). Between FLOOR and COAST
  #   neither mode can deliver the demand. The old -0.25/-0.10 switch sat inside
  #   that gap: it entered brake at -0.25, got ~-0.4, overshot, left at -0.10, and
  #   repeated - the head-bobbing of drive 000000d0.
  GAS_FIT_PER_COUNT = 0.000600   # m/s^2 per raw count
  GAS_FIT_BASE = -0.068          # m/s^2
  GAS_FIT_PER_SPEED = -0.0004    # m/s^2 per m/s
  GAS_FIT_PER_SPEED2 = -0.00017  # m/s^2 per (m/s)^2, aerodynamic drag
  BRAKE_FIT_PER_COUNT = -0.0369  # m/s^2 per count of magnitude below the off baseline
  BRAKE_FIT_BASE = -0.236        # m/s^2, the regen floor at standstill
  BRAKE_FIT_PER_SPEED = -0.0053  # m/s^2 per m/s

  # Road grade. orientationNED pitch carries 0.05-0.08 m/s^2 rms of sub-10 s noise,
  # ~+-150 gas counts on a highway cruise of a few hundred: the 3+ Hz gas
  # flutter seen on the cluster (drive 000000d0). Real grade changes over many
  # seconds, so low-pass it; the fits above used the same filter.
  GRADE_TAU = 1.5  # s

  # Standstill hold, as the stock ACC does it (see gwmcan.REQ_HOLD). Without it
  # openpilot sat at a stop sending gas mode with ~0 gas, nothing held the car,
  # and it rolled back on every uphill stop (drive 000000ce: 25.1, 25.7, 45.2,
  # 48.9, 80.5, 85.5 and 103.6 min, all pitch +0.5..+4 deg, nearly all bookmarked).
  HOLD_SPEED = 0.3          # m/s, below this a stopping openpilot holds
  HOLD_BRAKE = 40           # brake magnitude the stock ACC holds at
  HOLD_BRAKE_RATE = 10.     # counts/s, the stock ramp

  # Pulling away. From a standstill the wheels start turning ~1.1 s after the gas
  # comes on, however much gas (1023 to 2939 counts: 1.08-1.34 s on drive
  # 000000ce; the stock ACC's own ramp, 0.94 s). openpilot's planner does not
  # wait that long: at v < 0.3 with a small accel target should_stop() is true
  # again, so it fell back to stopping before the car moved and sat there while
  # the lead drove away - 25 of 66 starts on 000000ce, the "won't go after
  # stop-and-go". Once a start is clearly intended, keep the gas on until the
  # wheels turn.
  START_CONFIRM_FRAMES = 25   # 0.25 s of pid with START_MIN_ACCEL before latching
  START_MIN_ACCEL = 0.2       # m/s^2
  START_LATCH_FRAMES = 150    # 1.5 s at most
  START_GAS = 1200            # counts, floor while latched (~0.75 m/s^2 by the fit)
  START_CANCEL_ACCEL = -0.5   # a real braking request ends the latch at once
  START_MOVING_SPEED = 0.1    # m/s of raw wheel speed: the car is going

  ACCEL_MIN = -3.5           # m/s^2
  ACCEL_MAX = 2.0            # m/s^2

  # ACC_CMD byte 14 is the target speed the powertrain will accelerate towards,
  # NOT the current speed. Measured with the stock ACC active, in gas and brake mode
  # alike: set 30/40/50 -> 28/38/47 (drive 000000c8) and set 130 -> 125 (000000bb).
  # round(0.97 * set - 1.1) reproduces all four. While idle the camera fills the
  # byte with the current speed instead. We now send what the stock ACC sends.
  # (It was first suspected of the low-speed creep; that turned out to be the
  # panda dropping frames above max_gas - see GAS_MAX.)
  # The panda's max_gas (gwm.h): just above the 3017 the stock ACC uses to pull
  # away. Clamp here so we never send a frame the panda drops - a dropped
  # ACC_CMD means the car gets no longitudinal command at all.
  GAS_MAX = 3100
  # and likewise the panda's max_brake: at ACCEL_MIN the brake law asks for ~70
  BRAKE_MAX = 60

  TARGET_SPEED_SCALE = 0.97
  TARGET_SPEED_OFFSET = -1.1  # km/h

  # EPS_FAULT_PERMANENT toggles spuriously in normal operation, so it only counts
  # as a fault once it has been continuously set for ~1 s.
  EPS_FAULT_FRAMES = 100

  # STEER_TORQUE.EPS_STEER_REQUESTED != 1 while we request steering counts as a
  # temporary fault only when it lasts this long (~0.2 s at 100 Hz) and no driver
  # torque above STEER_DRIVER_ALLOWANCE was seen in the preceding ~1.2 s: the EPS
  # releases for ~1.0 s after every such touch by design.
  EPS_RELEASE_FRAMES = 20
  EPS_RELEASE_TORQUE_HOLD_FRAMES = 120
  # our STEER_CMD echo (50 Hz) older than this means we are not commanding
  STEER_ECHO_TIMEOUT_FRAMES = 10

  # Driver-torque threshold (raw units of STEER_TORQUE.DRIVER_TORQUE) above which
  # the driver is considered to be holding the wheel. Provisional - confirm on
  # the road against a light hand.
  STEER_DRIVER_ALLOWANCE = 120


# Wheel speed is encoded at 0.05924739 km/h per count in the DBC (the value the
# working reference port settled on), so no extra scale factor is needed.
WHEEL_SPEED_FACTOR = 1.0

# Brake pedal position rests at this raw value with the pedal up, not at zero.
BRAKE_PEDAL_REST = 25


@dataclass
class GWMCarDocs(CarDocs):
  package: str = "Intelligent Cruise Control (ICC)"
  car_parts: CarParts = field(default_factory=CarParts.common([CarHarness.custom]))


@dataclass
class GWMPlatformConfig(PlatformConfig):
  dbc_dict: DbcDict = field(default_factory=lambda: {
    Bus.pt: 'gwm_haval_h6_phev_mk4',
  })


class CAR(Platforms):
  # MK4 is the 2024-present generation on the evolved LEMON platform - the one
  # with Coffee OS 3 and the redesigned cluster. It spans four powertrain lines,
  # which is why the platform is named for the line and not just the generation:
  #
  #   HEV2     1.6 kWh, self-charging, no plug
  #   PHEV19   19 kWh, FWD, ~110-115 km EV range   <- the one captured here
  #   PHEV35   35 kWh, AWD, ~175 km, DC charging
  #   GT       PHEV35 mechanicals in a fastback body
  #
  # PHEV35 and GT share a drivetrain and would likely share an entry; HEV2 is
  # the furthest from this one and least likely to share powertrain CAN. Nothing
  # but PHEV19 has been captured, so none of them are listed.
  #
  # wheelbase and the axle split are from the owner's manual for this
  # exact car. Axle loads are 1110 kg front / 805 kg rear, so the center of mass
  # sits 805/1915 of the wheelbase back from the front axle - centerToFront
  # scales with the *rear* fraction, not the front.
  #
  # steerRatio 18.0 is MEASURED on this car, from logged yaw rate against wheel
  # angle, and it is flat across angle (no variable rack). The 14.5 that falls out
  # of the manual's 11.9 m kerb-to-kerb turning circle is ~20% low - that figure
  # includes body overhang, so it overstates the road-wheel angle at lock.
  # steerRatio scales the angle command directly, so 14.5 would under-steer every
  # curve and leave paramsd fighting to make up the difference.
  GWM_HAVAL_H6_PHEV19_MK4 = GWMPlatformConfig(
    [GWMCarDocs("GWM Haval H6 PHEV19 2026")],
    CarSpecs(wheelbase=2.738, centerToFrontRatio=0.420, steerRatio=18.0),
  )


# The DIDs come back concatenated in a single response, so the request asks for
# them together rather than one at a time:
#   b'\xf1\x873612100XEB83000\xf1\x89S013A01XKN34003'
# The engine ECU answers F187 and F189 and ignores F182, so only two come back.
GWM_VERSION_REQUEST = bytes([uds.SERVICE_TYPE.READ_DATA_BY_IDENTIFIER]) + \
  p16(uds.DATA_IDENTIFIER_TYPE.VEHICLE_MANUFACTURER_SPARE_PART_NUMBER) + \
  p16(uds.DATA_IDENTIFIER_TYPE.VEHICLE_MANUFACTURER_ECU_SOFTWARE_VERSION_NUMBER) + \
  p16(uds.DATA_IDENTIFIER_TYPE.APPLICATION_DATA_IDENTIFICATION)

GWM_VERSION_RESPONSE = bytes([uds.SERVICE_TYPE.READ_DATA_BY_IDENTIFIER + 0x40])

# Some ECUs on this platform answer at request + 0x6a instead of the usual + 0x8.
GWM_RX_OFFSET = 0x6a

# The engine ECU is on the DIAGNOSTIC bus (1), not the powertrain bus. Querying
# bus 0 finds nothing at all and the car never fingerprints. Confirmed on this
# car: openpilot's query goes out on bus 1 and 0x7e0 answers on 0x7e8 there.
# The sweep below is deliberately a superset - both rx offsets, OBD multiplexing
# on and off, and bus 0 as a last resort - because it is the combination that has
# actually fingerprinted this car.
FW_QUERY_CONFIG = FwQueryConfig(
  requests=[request for bus, obd_multiplexing in [(1, True), (1, False), (0, False)] for request in [
    Request(
      [GWM_VERSION_REQUEST],
      [GWM_VERSION_RESPONSE],
      whitelist_ecus=[Ecu.engine],
      rx_offset=GWM_RX_OFFSET,
      bus=bus,
      obd_multiplexing=obd_multiplexing,
    ),
    Request(
      [GWM_VERSION_REQUEST],
      [GWM_VERSION_RESPONSE],
      whitelist_ecus=[Ecu.engine],
      bus=bus,
      obd_multiplexing=obd_multiplexing,
    ),
  ]],
  # F187 part number then F189 software version, each behind its echoed DID:
  # b'\xf1\x87' b'3612100XEB83000' b'\xf1\x89' b'S013A01XKN34003'
  fw_version_regex=br"\xf1\x87[0-9A-Z]{10,20}\xf1\x89[0-9A-Z]{10,20}",
)

DBC = CAR.create_dbc_map()
