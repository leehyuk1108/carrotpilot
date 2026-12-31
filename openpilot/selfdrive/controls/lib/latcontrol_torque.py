import copy
from collections import deque

import math
import numpy as np

from openpilot.cereal import log
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N

from opendbc.car.drive_profiles import EXCLUDED_FINGERPRINTS
from opendbc.car.interfaces import LatControlInputs
from opendbc.car.vehicle_model import ACCELERATION_DUE_TO_GRAVITY
from openpilot.selfdrive.controls.lib.latcontrol import LatControl
from openpilot.common.pid import PIDController

from openpilot.common.params import Params
from openpilot.common.realtime import DT_CTRL
from opendbc.car.gm.values import CAR as GM_CAR

HYUNDAI_CUSTOM_STEER_MAX = 409


def is_hkg_torque_enhanced(CP) -> bool:
  """GM·EV6·엘란트라 AD를 완벽히 제외한 현대·기아·제네시스 토크 보정 격리 가드."""
  return (
    CP is not None and
    getattr(CP, "brand", "") == "hyundai" and
    getattr(CP, "carFingerprint", "") not in EXCLUDED_FINGERPRINTS
  )


def get_custom_steer_scale(CP, params) -> float:
  """현대·기아·제네시스 CustomSteerMax 사용 시 순정 STEER_MAX 대비 정규화 토크 배율을 계산한다."""
  if not is_hkg_torque_enhanced(CP) or params is None:
    return 1.0
  try:
    custom_steer_max = int(params.get_int("CustomSteerMax"))
  except Exception:
    return 1.0
  if custom_steer_max <= 0:
    return 1.0
  try:
    from opendbc.car.hyundai.values import CarControllerParams, HyundaiFlags
    stock_max = CarControllerParams(CP).STEER_MAX
    if stock_max <= 0:
      return 1.0
    effective_max = min(custom_steer_max, HYUNDAI_CUSTOM_STEER_MAX)
    if not (int(getattr(CP, "flags", 0)) & int(HyundaiFlags.CANFD)) and (int(getattr(CP, "flags", 0)) & int(HyundaiFlags.ALT_LIMITS_2)):
      effective_max = min(effective_max, 170)
    return float(effective_max) / float(stock_max)
  except Exception:
    return 1.0

# At higher speeds (25+mph) we can assume:
# Lateral acceleration achieved by a specific car correlates to
# torque applied to the steering rack. It does not correlate to
# wheel slip, or to speed.

# This controller applies torque to achieve desired lateral
# accelerations. To compensate for the low speed effects we
# use a LOW_SPEED_FACTOR in the error. Additionally, there is
# friction in the steering wheel that needs to be overcome to
# move it at all, this is compensated for too.

LOW_SPEED_X = [0, 10, 20, 30]
LOW_SPEED_Y = [15, 13, 10, 5]
LOW_SPEED_Y_NN = [12, 3, 1, 0]

LAT_PLAN_MIN_IDX = 5

# FrogPilot parity (2026-11-14) for every Chevrolet platform (user request 2026-11-15; first only the Traverse,
# Trailblazer, Trailblazer CC and Trax). As in FrogPilot it applies only while the car runs NNFF (CI.use_nnff): in this
# fork that is a Chevrolet with its own or a substitute NNFF model, NNFF on and no comma NN feedforward (the Bolt EUV,
# Bolt CC and Volt use comma's). The others keep the torque controller as before. A platform covers every car opendbc
# lists under it, so the GMC Sierra 1500 2020-21 (CHEVROLET_SILVERADO) is included too; the fingerprint cannot tell it
# apart (Codex review).
NNFF_FROGPILOT_PARITY_CARS = tuple(str(platform) for platform in GM_CAR if str(platform).startswith("CHEVROLET_"))

# Trailblazer only (2026-11-16, user request): hold back NNFF's high-lateral-acceleration error blend below 55 km/h.
# Trailblazer logs (11/15 T03-T06, same commit as the Traverse) wind and unwind the wheel at about 0.9 Hz in every
# 33-47 km/h curve, well beyond what the plan asks for. The blend reads the NN at lateral accel = error, whose slope near
# zero is about 4x the setpoint/measurement difference; at 40 km/h and 2 m/s^2 it makes the lateral-accel feedback slope
# (P+F) about 2.1x what a 0.3 blend gives (Codex: -0.84 vs -0.41). The Traverse runs the same controller without hunting;
# that the Trailblazer reacts more strongly to torque at low speed is a hypothesis from closed-loop logs, not identified.
# 0.3 and 55/65 km/h are provisional values from these logs, not a proven stability margin: check on the road.
# Below 1 m/s^2 of desired lateral accel, from 65 km/h, and on other cars (the Traverse included) the computation is the
# stock one; an integrator built up in a slow curve carries over (it has no time decay) until later errors move it.
NNFF_LOW_SPEED_ERROR_BLEND_CARS = ("CHEVROLET_TRAILBLAZER",)
LOW_SPEED_ERROR_BLEND_BP = [55. / 3.6, 65. / 3.6]  # m/s
LOW_SPEED_ERROR_BLEND_V = [0.3, 1.0]
# Traverse only (2026-12-18, user request): half of NNFF's high-lateral-acceleration error blend from 55 km/h (full
# below 45 km/h, linear in between). In hands-off ramp curves at 58-73 km/h (Traverse logs 12/16-17, 1.5-3 m/s^2) the
# wheel winds and unwinds 5-7 deg at about 1.2 Hz while the plan stays steady: it sticks, then jumps ~10 deg, the
# angle-based measurement runs ahead of the request and the blended error response pulls the command from the limit to
# ~0.16 within 0.2 s, and the wheel springs back. Fed the same logged wheel motion, blend 0 about halves the command
# swing and blend 0.3 leaves ~0.7x; the steering-rate jerk input, the torque-limit P filter and Kp 1.2 change it 3-15%.
# Closed-loop Mac replay (the Volt model these drives used, ChevroletSteerFF 2; plants fitted per scene): the +20/-25
# torque rate (12/17) raised the wobble 40-50% in two fast scenes, and half blend cut the wobble beyond the request
# 0.30 -> 0.12, 0.09 -> 0.06 and 0.26 -> 0.17 m/s^2, lower in 23 of 24 runs with other plants, in mirrored scenes
# and in a 69 km/h left curve. It also slows the return from a drift: with the model steering back to its path
# (pure-pursuit approximation) the largest stray from the logged path grew by up to 4 cm inward in the fitted scenes,
# 6 cm outward in the left curve and 7-8 cm with other plants, while outward strays fell 3-5 cm on average. A 1.5x Ki
# or keeping the slow part of the blend in full was better on some measures and worse on others. The 43-44 km/h
# ramps, whose bigger unwinds follow the model's own request, stay nearly stock (their extra inward drift went from
# +5.5 to +0.4 cm; they pass 45 km/h at times): hence the speed gate. Replay only, not confirmed on the road. Other
# cars are unchanged; on the Traverse the computation below 1 m/s^2 of desired lateral accel or 45 km/h is the stock
# one, but an integrator built up in a curve carries over.
NNFF_ERROR_BLEND_SCALE_CARS = {"CHEVROLET_TRAVERSE": 0.5}
# Traverse only (2026-12-18, same request), from 55 km/h with the same fade-in and from 1 m/s^2 of desired lateral
# accel (none below 0.5, so straights and gentle bends keep the stock input): the NN feed-forward's friction input
# takes the lateral-accel error through a 1 s low-pass instead of as it is. That input works like a smoothed sign of
# the error (lat_accel_friction_factor ends up 1.0 once the look-ahead jerk is 0): when the stuck wheel jumps and the
# measurement passes the request, it flips and pulls the feed-forward down by ~0.1-0.17 within 0.2 s, about as much
# as P. On the logged wheel motion of the fast unwinds, removing that error part cut the command swing ~30% beyond
# the half blend. Closed-loop replay (same scenes and plants as above), on top of the half blend: wobble beyond the
# request 0.30 -> 0.07, 0.09 -> 0.06, 0.26 -> 0.11 m/s^2 vs stock in the fitted fast scenes (half blend alone 0.12,
# 0.06, 0.17), 0.51x of stock over the other plants, 0.34x mirrored. Strays from the logged path vs stock: fitted
# scenes up to +4.6 cm inward (mean +1.9), the left curve 10-15 cm closer on average, other plants up to +12 out /
# +14 in. Over every fast curve window of the Mac's full rlogs (16 window x plant runs) the wheel's 1 Hz motion
# (high-passed wheel angle) about halved and the largest stray fell 0.9 cm on average, but grew by 12-15 cm in one 58 km/h curve with plants fitted
# on other curves (+2.5 cm with the neighbouring curve's own). Straights above 60 km/h: unchanged (within 0.5 cm).
# Removing the error part outright gave +15-23 cm, 0.3 s kept more wobble, 1.5-2 s drifted more; gating the change on
# a wobble detector kept the strays nearer stock but left about twice the wobble. Replay only.
NNFF_FRICTION_ERROR_TAU_CARS = {"CHEVROLET_TRAVERSE": 1.0}  # s
NNFF_FRICTION_LP_ACCEL_BP = [0.5, 1.0]  # m/s^2 of desired lateral accel: none of the low-pass below, all of it above
NNFF_HIGH_SPEED_BP = [45. / 3.6, 55. / 3.6]  # m/s: stock below, the car's change above, linear in between
# Both Traverse changes above sit behind TraverseCurveSmooth (carrot web, Advanced torque, default on; user request
# 2026-12-18 so the 12/17 steering stays one switch away). Read at 1 Hz like the other torque settings; a switch fades
# over 1 s. Off is the stock computation (full blend, friction input = the error itself), as before these changes; an
# integrator built up before a switch still carries over.
CURVE_SMOOTH_PARAM = "TraverseCurveSmooth"
CURVE_SMOOTH_FADE_FRAMES = 100  # 1 s at 100 Hz; counted in whole updates so on and off are exactly 1 and 0
# Traverse low-speed tight turns (2026-12-18, user request after a 17-19 km/h, ~200 deg turn that took and let go of
# the wheel four times, 0.8 s apart): the same two changes below 30 km/h (stock from 35, linear in between), behind
# their own carrot web switch TraverseLowSpeedSmooth (default off), and only while the request holds nearly steady.
# Holding ~200 deg there takes 2.7-3.0 Nm of the EPS's 3 Nm, so when the car turns 0.05-0.15 m/s^2 more than asked
# the friction input (0.81 -> 0.50) and the blended error response (+0.2 -> -0.3) flip together, the command falls
# from the limit to 0.2-0.5, the wheel springs back 15-45 deg and the controller grabs it again. Fed the logged wheel
# and request of every hands-off turn below 30 km/h with >= 1 m/s^2 asked (316-318, 12/17-18, 35 windows, 190 s;
# the stock computation had 12 limit-drop-limit cycles where the car had 11), the pair cut them to 3 and the command's
# 0.8-2 Hz swing 0.118 -> 0.098, but held 0.08 more torque while the request unwinds (a slower release out of the
# turn); with the steady-request gate below: 2 cycles, 0.103, +0.03 on the way out and +0.006 on the way in. In the
# closed-loop Mac replay (4 plants fitted on faster driving, which do not reproduce these cycles) the gated change
# moved the wheel and the path about as stock (largest extra stray +20 cm inward / +39 cm outward, the ungated pair
# +37 / +39); the torque-limit P filter on top or a slower torque release (-15) did worse there, dropping the blend
# outright strayed 1-1.5 m. Replay only, not confirmed on the road.
LOW_SPEED_SMOOTH_PARAM = "TraverseLowSpeedSmooth"
NNFF_LOW_SPEED_SMOOTH_BP = [30. / 3.6, 35. / 3.6]  # m/s: the change below, stock above, linear in between
# m/s^3 of |desired lateral accel rate| (0.1 s low-pass): all of the change below, none above (turning in and out)
NNFF_LOW_SPEED_SMOOTH_RATE_BP = [0.5, 1.0]
DESIRED_ACCEL_RATE_TAU = 0.1  # s, low-pass of the desired lateral accel's rate of change
# Traverse turn exits with CustomSteerDelta 20/25 (2026-12-21, user request): letting go of an intersection turn below
# 40 km/h, P pushes the wheel back toward centre at up to full torque, the wheel spins back at 250-490 deg/s and the
# opposite torque comes 0.2-0.8 late, so it swings 40-80 deg past centre (316-32b, 12/17-20: 9 of 49 hands-off turn
# exits went more than 20 deg past, one of them asked by the model). TurnExitDamp (carrot web, default on since 2026-12-21, every GM car):
# while the wheel turns faster than TURN_EXIT_DAMP_RATE toward centre, or past the target angle, the command loses
# TURN_EXIT_DAMP_K per deg/s above that rate, against the turning; all of it below 30 km/h, none from 40. The share
# ramps over TURN_EXIT_DAMP_EDGE deg past centre and past the target, so it never jumps with the angle; toward centre it
# is dropped while the target lies more than TURN_EXIT_DAMP_NEXT_TURN deg beyond centre (letting go into the next turn
# the other way) and once the wheel is TURN_EXIT_DAMP_TURN_IN deg past centre with the target as far ahead (a turn in
# from near centre). Turning in toward a target still ahead, every turn slower than the rate and a wheel the driver
# holds (steeringPressed; back over 0.3 s after) are untouched, so the 20/25 turn-in stays. Stateless: the switch fades
# over 1 s like the Traverse switches. Mac replay of the 41 turn exits and 29 turn entries (the logged wheel as the base, only the command
# change run through a fitted EPS + wheel model, the repo controller and the GM torque limits): the 8 logged >20 deg
# overshoots 51 -> 40 deg on average (84 deg one, which the model asked for, unchanged), mean overshoot 12.3 -> 9.3 deg,
# the turn-in lag the same (10.75 deg), the unwind 0.7 deg later; 10/15 instead gives 34 deg on the 8 but 0.7 deg more
# turn-in lag. Past the target alone did nothing (the toward-centre share does the work). 0.002 did slightly better on
# the fitted model but worse with a 30% livelier wheel (0.0015 there: 51 -> 43); 0.003 made it worse. Replay only.
# Every GM car on this torque controller since 2026-12-21 (user request; the GM cars that come up on LatControlPID, the
# Volt, CT6 ACC and Escalade ESV with NNFF and the custom torque settings off, do not run it and carrot web greys it
# out there; the GM torque is the same 300 = 3 Nm scale and the EPS answers the same,
# 3.0 Nm per unit after 50 ms on the Malibu as on the Traverse). In the friends' logs the others do not swing past like
# this: the Malibu ASCM (51 min below 40 km/h at 10/15) let go faster than 100 deg/s 31 times and stopped at the target
# every time (0.4 deg past on average; its big swings were S-bends the model asked for), and the replay of its 20 turn
# exits and 12 entries (its own fitted wheel, half the Traverse's response to torque) came out the same on and off, at
# 10/15 and at 20/25, the unwind 0.07 deg later. The Bolts had 6 min below 40 km/h (6 fast unwinds, one 12 deg past
# the target), too little to fit or replay; the Trailblazer none.
TURN_EXIT_DAMP_PARAM = "TurnExitDamp"
TURN_EXIT_DAMP_BRANDS = ("gm",)
TURN_EXIT_DAMP_K = 0.0015      # command (of the +-1 range) per deg/s of wheel rate above TURN_EXIT_DAMP_RATE
TURN_EXIT_DAMP_RATE = 100.0    # deg/s
TURN_EXIT_DAMP_EDGE = 10.0     # deg: the share ramps out over this past centre, and in over this past the target
TURN_EXIT_DAMP_NEXT_TURN = 20.0  # deg: none toward centre once the target lies this far beyond it (linear from 0)
TURN_EXIT_DAMP_TURN_IN = 2.0   # deg: none toward centre once the wheel is this far past it with the target this far ahead
TURN_EXIT_DAMP_HANDS_FRAMES = 30  # updates (0.3 s) back after the driver lets go of the wheel (gone at once on a grab)
# m/s: all of it below, none from 40 km/h (as CarState's float32 vEgo holds it), linear in between
TURN_EXIT_DAMP_BP = [30. / 3.6, float(np.float32(40. / 3.6))]
# Bolt EUV, out of a slow turn (2026-12-28, user request; log 2efbab7820da0faf 00000190--28736ab633--22, 17-19 km/h, hands
# off, 10/15 torque rate limits): the wheel stuck for ~0.5 s while the request fell, then P put nearly the full torque toward
# centre, it spun back at 316-334 deg/s and the opposite torque came 0.3-0.5 s late: 111 deg right -> 57 left -> 38 right,
# and 117 -> 66 -> 63 -> 35. The damping above was on and is not enough on this wheel. So with TurnExitDamp on the finished
# command is eased there as well, only ever toward nothing (turn_exit_left; the controller itself does not know of it):
#  - the command holding the wheel in the turn, when the target angle has come down from its latest top (by 10 to 25 %) and is
#    still falling, goes down to TURN_EXIT_EASE_HOLD_MIN as far as the wheel is past where the target will be in
#    TURN_EXIT_EASE_LEAD, so that the wheel is let go earlier. Not while the wheel still turns in, nor for a small dip mid-turn
#    or while the model's path goes on turning;
#  - the command on a wheel already returning goes to nothing with the time left to the target at the speed the wheel closes in
#    on it: the torque takes that long to come off. Not into a next turn, asked for or in the model's path: with 20/25 the
#    command could not catch up in time, and S-turns with a short straight in between came out up to 8 cm wider.
# The easing comes over TURN_EXIT_EASE_MOVE and goes over TURN_EXIT_EASE_FREE, so the command does not jump when the target
# rises again, the model's path changes or the driver takes the wheel. Replay on two wheel models fitted to that log (gain,
# friction and delay varied, the request answering to where the car points): first swing past centre 45 -> 36 deg on average
# (worst 59 -> 54), the swing back 40 -> 33. Not checked on the road.
# These codes also cover the Bolt EV, which nothing in CarParams tells apart from the EUV.
TURN_EXIT_EASE_CARS = ("CHEVROLET_BOLT_ACC_PEDAL", "CHEVROLET_BOLT_EUV", "CHEVROLET_BOLT_CC")
TURN_EXIT_EASE_LEAD = 0.4          # s
TURN_EXIT_EASE_LEAD_CAP = 0.3      # of the target angle: not on a wheel still further short of it than that
TURN_EXIT_EASE_DES_RATE = 10.0     # deg/s: a target angle falling slower than this counts as steady
TURN_EXIT_EASE_DES_TAU = 0.1       # s: low-pass on that rate
TURN_EXIT_EASE_FALL_BP = [0.1, 0.25]   # share the target has fallen by from its latest top: none of the easing, all of it
TURN_EXIT_EASE_IN_BP = [10., 40.]  # deg/s further into the turn: all of the holding command's easing, none
TURN_EXIT_EASE_HOLD_MIN = 0.3      # of the holding command always stays
TURN_EXIT_EASE_EDGE = 10.0         # deg over which the holding command goes, past the target ahead and from centre
TURN_EXIT_EASE_LEFT_BP = [0.1, 0.4]    # s left to the target angle: nothing of the returning command there, all of it here
TURN_EXIT_EASE_RATE_BP = [60., 120.]   # deg/s back toward centre: from easing the holding command to easing the returning one
TURN_EXIT_EASE_TOP_TAU = 0.2       # s: the top comes down to a target that no longer falls: that turn's fall is over
TURN_EXIT_EASE_PLAN = 1.2          # s of the model's path looked at: from TURN_EXIT_EASE_LEAD on for whether the turn goes on
TURN_EXIT_EASE_STAY_BP = [0.8, 1.2]    # (its largest angle there as a share of the target now: no, yes), and for a next turn
TURN_EXIT_EASE_PLAN_BP = [20., 40.]    # deg of wheel it takes: none, one (its command must not start from an eased one)
TURN_EXIT_EASE_PLAN_TAU = 0.3      # s: a next turn seen (up to twice that angle) wears off, the model's path may lose it for a moment
TURN_EXIT_EASE_BP = [22. / 3.6, float(np.float32(30. / 3.6))]   # m/s: all of it below, none from 30 km/h
TURN_EXIT_EASE_MOVE = 0.2          # s from the whole command to nothing at the fastest
TURN_EXIT_EASE_FREE = 0.1          # s and back
# The same cars in a faster curve (2026-12-31, user request; log 2efbab7820da0faf 000001b9--da23015271--57, a left ramp at
# 55-60 km/h, hands off): the request fell from 2.4 to 1.0 m/s^2 in 4 s while the wheel stood at 25 deg. It takes ~1.6 Nm
# to move this wheel, so the command had to come from 0.5 to 0.15 the other way first, P has only ~0.4 per m/s^2 for that,
# and the car went ~0.5 m over the line inside the curve for 7 s. So with TurnExitDamp on, while the wheel stands turned
# further than asked, the command also gathers torque out of the turn (curve_free_step), the more the further it is past
# (up to CURVE_FREE_MAX). It lets go of it when the wheel moves, the request is met or will be, or the driver steers or
# holds the wheel in the turn, and gathers nothing new on a request that rises or with the switch off: a wheel on
# its way in or back out is not what it is for. It takes the command no further against the turn than
# CURVE_FREE_OTHER_WAY (it leaves one the controller itself has there alone), is not in the PID, and is not there near
# straight ahead.
# Replay on 8 wheel models fitted to such curves (gain, friction, sticking; delay and torque rate limits varied), the
# request answering to where the car goes, 4 curves in which the wheel stuck, 43 runs: 0.30 -> 0.19 m/s^2 past the request
# on average, less than half the car's width from the inside line for 1.3 s instead of 3.1 (that log: 2.3 s instead of 6.4,
# and 0.70 m at the closest instead of 0.17). In one run a light wheel that jumps far once it moves came within 0.1 m of
# the outside line. On made-up banked curves, S-turns and lane changes at 50-100 km/h the car strayed less in nearly all;
# in lane changes of 3.2-5.6 s at 60-110 km/h (3.5 m), in which the wheel sticks as well, about as far as without.
# With the logged wheel in 63 min of Bolt steering (110 segments) it was there for 75 s, always in a curve with the wheel
# past the request. Not checked on the road.
CURVE_FREE_BP = [35. / 3.6, 45. / 3.6, 90. / 3.6, 110. / 3.6]   # m/s: none, all of it, all of it, none
CURVE_FREE_TURN_BP = [0.5, 0.8]        # m/s^2 of the wheel's lateral accel: none, all of it; never near straight ahead
CURVE_FREE_PAST_BP = [0.0, 0.1, 0.15, 0.45]   # m/s^2 the wheel turns more than asked: let go, nothing (both), the full rate
CURVE_FREE_OVER_BP = [0.0, 0.05]       # the same without the look ahead below: nothing at most, as much as it says
CURVE_FREE_LEAD = 0.5                  # s the request is looked at ahead of now, at the speed it changes
CURVE_FREE_LEAD_MAX = 0.15             # m/s^2 of a request on its way down that count at most
CURVE_FREE_RISE = 0.15                 # m/s^2 per s the request rises again at which nothing more is gathered
CURVE_FREE_MOVES_DEG = 6.              # deg/s of the wheel, either way, or
CURVE_FREE_MOVES = 0.5                 # m/s^2 per s of the car's lateral accel by it (over CURVE_FREE_MOVES_TAU s): it moves,
CURVE_FREE_MOVES_TAU = 0.1             # at 90 km/h from ~3 deg/s; a stuck one is mostly below 0.2
CURVE_FREE_MOVES_BP = [0.5, 1.0, 2.0]  # times that: it stands (the full rate), nothing more, let go
CURVE_FREE_STOOD = 0.3                 # s the wheel has to stand for the full rate
CURVE_FREE_HAND_BP = [0.25, 0.45]      # Nm of the driver into the turn: as much as without, nothing at most (let go)
CURVE_FREE_HAND_TAU = 0.5              # s in which a hand that gets lighter counts as gone; a heavier one counts at once
CURVE_FREE_IN = 1.2                    # of the full command per second, gathered while the wheel stands
CURVE_FREE_OUT = 4.0                   # the same, let go
CURVE_FREE_OUT_PAST = 10.0             # the same, once the wheel is past centre
CURVE_FREE_MAX = 0.7                   # of the full command, for a wheel as far past the request as
CURVE_FREE_MAX_BP = [0.1, 0.6]         # m/s^2: nothing here, all of it here
CURVE_FREE_OTHER_WAY = 0.4             # of the full command, against the turn: no further than this


# Traverse slow turns (2026-12-27, user request after the wheel stood at ~120 deg for 2 s with 177 deg asked, 15 km/h, at
# 0.75 of the torque). Below ~18 km/h the low-speed factor puts the setpoint and the measurement so far up the Volt NN
# (5.0 and 3.5 there) that it gives nearly the same torque for both (1.01 and 0.97): P is ~0.06 with the wheel a third
# short, the stock error blend only starts at 1 m/s^2 of desired lateral accel (barely reached that slowly) and the
# integrator is frozen below 5 m/s. So the wheel stays where it is, short of the target or past it.
# There the command gets what the error's own NN response has beyond the stock one, all of it below 15.8 km/h, none from
# 17.3 (the integrator works again from 18), never against the driver:
#   short of a target of more than ~30 deg of wheel (all of it at ~42) it adds torque: none up to 5% short, all of it from
#   25%, at 0.6 of the full command per second;
#   judged 0.35 s on where that leaves less (the wheel gaining on the request, the request falling), and less of it for a
#   wheel turning back: none from 40 deg/s
#   far past the target it takes off the torque that holds the wheel in the turn, for more than ~35 deg of wheel (all of
#   it at ~70): none up to 20% past, all of it from 40%, at 2.0 per second, down to zero, never the other way; judged
#   against the request 0.35 s on, so that the wheel starts back in time on the way out. From 5% on, a request falling a
#   little made the torque drop and come back (0.36 to 0.92)
# Both are gone at once and stay out of the PID, so the integrator never has any of it. Without the look ahead a wheel let
# go at the end of a turn got pushed back in, and one with half the fitted damping cycled at 11-14 km/h.
# Closed loop on the Mac (this controller with the car's settings, the GM torque limits and a wheel model fitted to the
# hands-off slow turns of 316-32a and 353-35c; 85 of these, stock -> this): below 18 km/h the wheel was 31 -> 29 deg off
# the request on average (41 -> 38 short above 40 deg asked, 9.7 -> 9.1 past), and 19 -> 11 deg short of a steady request
# of 50-180 deg at 11-17 km/h, with as many take-and-let-go's (3, as on the road but not in the same turns) and the same
# wobble. The logged 15 km/h turn reached 157 deg instead of 124; on the way out it went 21 deg past the request, having got
# further in (stock 18; 24 without the second). From 18 km/h the torque is at the EPS's 3 Nm in most of those frames
# already.
# On the road (2026-12-27 to 29, 23 hands-off turns at 10-15.8 km/h): +0.23 Nm on average for a wheel more than 15%
# short of over 70 deg, +0.07 Nm at 40-70 deg, where it nearly stood 17 deg short with 1.25 Nm left. So (2026-12-30) all
# of the push from 42 deg of wheel instead of 70, and a wheel is no longer taken to catch up with a request that rises
# as fast: up to 15 deg/s of a rise that lasts (0.7 s average) do not count as gained. With all of the rise a wheel
# already turning fast got pushed on and went up to 11 deg further past a request that turned round at its peak; with a
# shorter average the wheel swung more than a request swinging once a second. Closed loop with a wheel model fitted
# again to 767 hands-off stretches of 1.5 s (more friction at small angles than the one above, which turned 11-15 deg
# too far there) and the requests of 54 logged turns: where the request changes slowly at 38-75 deg 9.8 -> 8.5 deg short
# and more than 25% short 18% of the time instead of 32%, no turn more than 2 deg further past it. Known limit: a
# request that rises slowly (12-25 deg/s) and falls at 100 deg/s from its very peak is passed by up to 4 deg more (16 on
# average, +1), gone with 0.2 s at the peak. With the logged wheel angles it gives 2.34 instead of 2.12 Nm to a wheel
# nearly standing short of 40-70 deg (it takes ~2 to turn on). This change is not confirmed on the road.
# Closer still (2026-12-30, user request): the wheel then stood 5-20% short, where the push has little and friction
# holds it, with 1 Nm and more left. For that the command also gathers torque, 0.3 of the full command per second and
# 0.4 at most, while the wheel is more than 5% short of the request (all of the rate from 15%), 0.35 s on as above, and
# does not turn fast either way. It stays while the wheel is within 5% and is let go within 0.07 s when the wheel is at
# the request or will be, the request falls by more than ~5 deg/s, or the driver steers; it goes with the speed and with
# a small request as the push does. A driver who holds the wheel back with less than steeringPressed takes (1 Nm) stops
# it from 0.4 Nm on and has it let go beyond: the car cuts the command from 0.65 Nm on, and all that had gathered
# meanwhile came at once when the driver let go (review; hands off the sensor shows 0.1 to 0.25 Nm that way while the
# wheel stands). Same closed loop: 8.5 -> 6.1 deg short where the request changes slowly, 12.3 -> 10.8 at 40-70 deg and
# 24.9 -> 23.6 at 70-150 deg asked, no more past it (4.4 and 6.1), a steady request of 35-90 deg missed by 5.2 instead
# of 9.5 on average (252 cases: three wheel models, friction, damping and dead time varied; no new swinging, a little
# more in three that swung before). A wheel at the request when that suddenly falls passes it by more degrees than one
# that was short of it (100 deg/s at once from the peak: 6 more on average, 11 at most); it is half way out 0.05 s later
# at most after standing there, ~0.1 s from the peak. Not confirmed on the road either.
NNFF_LOW_SPEED_PUSH_CARS = ("CHEVROLET_TRAVERSE",)
LOW_SPEED_PUSH_BP = [4.4, 4.8]                # m/s; some time for the GM command before the integrator works again (5)
LOW_SPEED_PUSH_SETPOINT_BP = [0.9, 1.2]       # m/s^2 of the further of the two, the low-speed factor in
LOW_SPEED_PUSH_SHORT_BP = [0.05, 0.25]        # share of it that the other is short of it
LOW_SPEED_EASE_WHEEL_BP = [1.0, 2.0]          # m/s^2 of a wheel past the target, as above (~35 to ~70 deg)
LOW_SPEED_EASE_PAST_BP = [0.2, 0.4]           # share of the wheel that it is past the target
LOW_SPEED_PUSH_LEAD = 0.35                    # s: how far ahead the wheel and the request are taken
LOW_SPEED_PUSH_CLIMB_TAU = 0.7                # s: a request that keeps rising, not one that swings
LOW_SPEED_PUSH_CLIMB_MAX = 0.45               # m/s^2 per s of it at most (~15 deg/s): for a wheel that hardly turns
LOW_SPEED_PUSH_BACK_BP = [10., 40.]           # deg/s of a wheel turning away from the target
LOW_SPEED_PUSH_IN = 0.6                       # of the full command per second, torque added
LOW_SPEED_EASE_IN = 2.0                       # the same, torque taken off
LOW_SPEED_HOLD_IN = 0.3                       # of the full command per second, gathered for a wheel that stays short
LOW_SPEED_HOLD_OUT = 6.0                      # the same, let go
LOW_SPEED_HOLD_MAX = 0.4                      # of the full command
LOW_SPEED_HOLD_SHORT_BP = [0.05, 0.15]        # share of the target the wheel is short of it: nothing more, the full rate
LOW_SPEED_HOLD_WHEEL_BP = [-40., -10., 25., 50.]   # deg/s toward the target: nothing more at either end, the full rate between
LOW_SPEED_HOLD_FALL = 0.15                    # m/s^2 per s (~5 deg/s) of a request that falls faster: let go
LOW_SPEED_HOLD_HAND_BP = [0.25, 0.4, 0.6]     # Nm of the driver against it: the full rate, nothing more, let go at HAND_OUT
LOW_SPEED_HOLD_HAND_OUT = 2.0                 # of the full command per second


def low_speed_push(v_ego: float, setpoint: float, measurement: float, short_bp: list[float] | None = None,
                   setpoint_bp: list[float] | None = None) -> float:
  """How much of the error's own NN response to use for a wheel short of the target in a slow turn (0 to 1); with the two
  the other way round, how much for a wheel past it."""
  if not (math.isfinite(setpoint) and math.isfinite(measurement)) or setpoint == 0.0:
    return 0.0
  short = 1.0 - measurement / setpoint   # below 0 past the target
  return float(np.interp(v_ego, LOW_SPEED_PUSH_BP, [1.0, 0.0]) * np.interp(abs(setpoint), setpoint_bp or LOW_SPEED_PUSH_SETPOINT_BP, [0.0, 1.0]) *
               np.interp(short, short_bp or LOW_SPEED_PUSH_SHORT_BP, [0.0, 1.0]))


def low_speed_ahead(setpoint: float, measurement: float, setpoint_rate: float, measurement_rate: float,
                    lasting_rate: float = 0.0) -> tuple[float, float]:
  """(target, wheel) for a wheel short of the target, both LOW_SPEED_PUSH_LEAD on, but only where that leaves less to
  push for: the wheel on its way to the target (one coming back counts where it is now) and the request falling (a rising
  one as it is). The wheel gains only what it does beyond a request that keeps rising: `lasting_rate`, the slower average
  of the request's rate, no more than its rate now and LOW_SPEED_PUSH_CLIMB_MAX."""
  if not (math.isfinite(setpoint_rate) and math.isfinite(measurement_rate) and math.isfinite(lasting_rate)):
    return setpoint, math.nan   # no push
  s = sign(setpoint)
  target = s * max(0.0, abs(setpoint) + min(0.0, s * setpoint_rate * LOW_SPEED_PUSH_LEAD))
  climb = max(0.0, min(s * setpoint_rate, s * lasting_rate, LOW_SPEED_PUSH_CLIMB_MAX))
  wheel = measurement + s * max(0.0, (s * measurement_rate - climb) * LOW_SPEED_PUSH_LEAD)
  return target, wheel


def low_speed_hold_step(setpoint: float, measurement: float, target: float, wheel: float, setpoint_rate: float, wheel_deg_rate: float,
                        hand: float = 0.0) -> float:
  """How fast the torque gathered for a wheel that stays short of the target grows (of the full command per second; below 0 it
  is let go). target and wheel: low_speed_ahead; wheel_deg_rate: deg/s toward the target; hand: Nm of the driver toward it, who
  holds the wheel with up to 1 Nm before steeringPressed, and the car takes less than the command from 0.65 on."""
  s = sign(setpoint)
  if not all(math.isfinite(x) for x in (wheel, target, wheel_deg_rate, hand)) or s * target <= 0.0 or \
     s * measurement >= abs(setpoint) or s * wheel >= abs(target) or s * setpoint_rate < -LOW_SPEED_HOLD_FALL:
    return -LOW_SPEED_HOLD_OUT
  if -hand > LOW_SPEED_HOLD_HAND_BP[1]:
    return float(np.interp(-hand, LOW_SPEED_HOLD_HAND_BP[1:], [0.0, -LOW_SPEED_HOLD_HAND_OUT]))
  return float(np.interp(-hand, LOW_SPEED_HOLD_HAND_BP[:2], [LOW_SPEED_HOLD_IN, 0.0]) * np.interp(1.0 - wheel / target, LOW_SPEED_HOLD_SHORT_BP, [0.0, 1.0]) *
               np.interp(wheel_deg_rate, LOW_SPEED_HOLD_WHEEL_BP, [0.0, 1.0, 1.0, 0.0]))


def low_speed_past(setpoint: float, measurement: float, setpoint_rate: float, measurement_rate: float) -> tuple[float, float]:
  """(target, wheel) for a wheel past the target: the request LOW_SPEED_PUSH_LEAD on, the wheel too if it is on its way
  back already (one still turning in counts where it is now)."""
  if not (math.isfinite(setpoint_rate) and math.isfinite(measurement_rate)):
    return math.nan, measurement   # nothing off
  s = sign(measurement)
  wheel = s * max(0.0, abs(measurement) + min(0.0, s * measurement_rate * LOW_SPEED_PUSH_LEAD))
  return setpoint + setpoint_rate * LOW_SPEED_PUSH_LEAD, wheel


def turn_exit_damp(v_ego: float, angle: float, rate: float, angle_des: float, angle_offset: float) -> float:
  """Command to take off for TurnExitDamp (left positive like the command; 0 when it does not apply).
  angle and angle_des are the measured and target wheel angles (deg, both with the angle offset in), rate deg/s.
  Continuous in all of them; its product with rate is never negative (it only ever works against the turning)."""
  fade = float(np.interp(v_ego, TURN_EXIT_DAMP_BP, [1.0, 0.0]))
  if fade <= 0.0 or not (math.isfinite(rate) and math.isfinite(angle) and math.isfinite(angle_des)):
    return 0.0
  if abs(rate) <= TURN_EXIT_DAMP_RATE:
    return 0.0
  s = 1.0 if rate > 0.0 else -1.0
  past_centre = s * (angle - angle_offset)     # < 0 heading for centre, > 0 past it
  ahead = s * (angle_des - angle)              # > 0 the target still ahead
  beyond = s * (angle_des - angle_offset)      # > 0 the target on the far side of centre
  # past centre with the target still ahead is a turn in (from near centre), not an unwind that went past
  turning_in = float(np.clip(past_centre / TURN_EXIT_DAMP_TURN_IN, 0.0, 1.0)) * \
               float(np.clip(ahead / TURN_EXIT_DAMP_TURN_IN, 0.0, 1.0))
  toward_centre = float(np.clip(1.0 - past_centre / TURN_EXIT_DAMP_EDGE, 0.0, 1.0)) * \
                  float(np.clip(1.0 - beyond / TURN_EXIT_DAMP_NEXT_TURN, 0.0, 1.0)) * (1.0 - turning_in)
  past_target = float(np.clip(-ahead / TURN_EXIT_DAMP_EDGE, 0.0, 1.0))
  share = min(1.0, toward_centre + past_target)
  return fade * share * TURN_EXIT_DAMP_K * s * (abs(rate) - TURN_EXIT_DAMP_RATE)


def curve_free_step(v_ego: float, desired: float, desired_rate: float, actual: float, moves: float, hand: float) -> tuple[float, float]:
  """(what the command gathers, of the full command per second, < 0 let go; how much at most) to free a wheel that stands
  turned further than asked, see CURVE_FREE_BP. Lateral accels in m/s^2 and the request's rate, right positive; how much the
  wheel moves (1: CURVE_FREE_MOVES_DEG or CURVE_FREE_MOVES) and the driver's torque into the turn it is in (Nm)."""
  if not all(math.isfinite(x) for x in (v_ego, desired, desired_rate, actual, moves, hand)):
    return -CURVE_FREE_OUT, 0.0
  s = sign(actual)
  over, rising = s * (actual - desired), s * desired_rate
  past = over - max(rising * CURVE_FREE_LEAD, -CURVE_FREE_LEAD_MAX)   # all of a request on its way up again
  share = float(np.interp(v_ego, CURVE_FREE_BP, [0.0, 1.0, 1.0, 0.0]) * np.interp(abs(actual), CURVE_FREE_TURN_BP, [0.0, 1.0])
                * np.interp(hand, CURVE_FREE_HAND_BP, [1.0, 0.0]))
  most = share * float(np.interp(past, CURVE_FREE_MAX_BP, [0.0, CURVE_FREE_MAX]) * np.interp(over, CURVE_FREE_OVER_BP, [0.0, 1.0]))
  step = float(np.interp(past, CURVE_FREE_PAST_BP, [-CURVE_FREE_OUT, 0.0, 0.0, CURVE_FREE_IN]))
  if step > 0.0:
    step *= share * float(np.interp(moves, CURVE_FREE_MOVES_BP[:2], [1.0, 0.0]) * np.interp(rising, [0.0, CURVE_FREE_RISE], [1.0, 0.0]))
  return min(step, float(np.interp(moves, CURVE_FREE_MOVES_BP[1:], [step, -CURVE_FREE_OUT]))), most


def turn_exit_hold(s: float, angle: float, rate: float, angle_des: float, des_rate: float, fallen: float) -> float:
  """How far (0 to 1) to ease a command that holds the wheel in the turn on the side s (1 left, -1 right), see
  TURN_EXIT_EASE_CARS. Angles in deg from the angle offset, rates in deg/s, fallen the share the target is down by."""
  lead = TURN_EXIT_EASE_LEAD * max(0.0, -s * des_rate - TURN_EXIT_EASE_DES_RATE)
  past = s * (angle - angle_des) + min(lead, TURN_EXIT_EASE_LEAD_CAP * abs(angle_des))
  return min(1.0, float(np.clip(past, 0.0, lead)) / TURN_EXIT_EASE_EDGE) * \
         float(np.clip(s * angle / TURN_EXIT_EASE_EDGE, 0.0, 1.0)) * float(np.interp(fallen, TURN_EXIT_EASE_FALL_BP, [0.0, 1.0])) * \
         float(np.interp(s * rate, TURN_EXIT_EASE_IN_BP, [1.0, 0.0])) * float(np.interp(-s * rate, TURN_EXIT_EASE_RATE_BP, [1.0, 0.0]))


def turn_exit_return(s: float, angle: float, rate: float, angle_des: float, ahead: float) -> float:
  """How far (0 to 1) to ease a command that turns the wheel on the way s it already turns, coming up to its target out of a
  turn or past it; ahead (deg/s, 0 or more) is how fast the target moves on the same way."""
  if s * rate <= TURN_EXIT_EASE_RATE_BP[0]:
    return 0.0
  left = s * (angle_des - angle) / max(s * rate - ahead, 1.0)   # a target moving on takes longer to reach
  turning_in = float(np.clip(s * angle / TURN_EXIT_DAMP_TURN_IN, 0.0, 1.0)) * \
               float(np.clip(s * (angle_des - angle) / TURN_EXIT_DAMP_TURN_IN, 0.0, 1.0))
  return float(np.interp(left, TURN_EXIT_EASE_LEFT_BP, [1.0, 0.0])) * \
         float(np.interp(s * rate, TURN_EXIT_EASE_RATE_BP, [0.0, 1.0])) * (1.0 - turning_in)


def read_switch(params, key: str, last: bool, car: bool) -> bool:
  """A controller switch like TraverseCurveSmooth (see LatControlTorque.read_curve_smooth): never read where it
  switches nothing."""
  if not car:
    return False
  try:
    value = params.get(key)
  except Exception:
    return last
  if value is None:
    return last
  return value is True or (type(value) is int and value == 1)


def get_low_speed_factor(v_ego, nn_table):
  # FrogPilot's NNFF (and twilsonco's original) uses the smaller NN low-speed table.
  return np.interp(v_ego, LOW_SPEED_X, LOW_SPEED_Y_NN if nn_table else LOW_SPEED_Y)**2

def get_error_blend_factor(desired_lateral_accel, v_ego, low_speed_scale, car_scale=1.0):
  """Weight of NNFF's error-input response: 0 below 1 m/s^2 of desired lateral accel, 1 above 2 (FrogPilot/
  sunnypilot). With low_speed_scale (Trailblazer) it is cut to 0.3x up to 55 km/h and back to 1x at 65 km/h;
  car_scale (NNFF_ERROR_BLEND_SCALE_CARS, the Traverse) scales it from 55 km/h, fading in from 45 km/h."""
  factor = float(np.interp(abs(desired_lateral_accel), [1.0, 2.0], [0.0, 1.0]))
  if low_speed_scale:
    factor *= float(np.interp(v_ego, LOW_SPEED_ERROR_BLEND_BP, LOW_SPEED_ERROR_BLEND_V))
  if car_scale != 1.0:
    factor *= float(np.interp(v_ego, NNFF_HIGH_SPEED_BP, [1.0, car_scale]))
  return factor

def get_predicted_lateral_jerk(lat_accels, t_diffs):
  # compute finite difference between subsequent model_data.acceleration.y values
  # this is just two calls of np.diff followed by an element-wise division
  lat_accel_diffs = np.diff(lat_accels)
  lat_jerk = lat_accel_diffs / t_diffs
  # return as python list
  return lat_jerk.tolist()

def sign(x):
  return 1.0 if x > 0.0 else (-1.0 if x < 0.0 else 0.0)

def get_lookahead_value(future_vals, current_val):
  if len(future_vals) == 0:
    return current_val

  same_sign_vals = [v for v in future_vals if sign(v) == sign(current_val)]

  # if any future val has opposite sign of current val, return 0
  if len(same_sign_vals) < len(future_vals):
    return 0.0

  # otherwise return the value with minimum absolute value
  min_val = min(same_sign_vals + [current_val], key=lambda x: abs(x))
  return min_val

# At a given roll, if pitch magnitude increases, the
# gravitational acceleration component starts pointing
# in the longitudinal direction, decreasing the lateral
# acceleration component. Here we do the same thing
# to the roll value itself, then passed to nnff.
def roll_pitch_adjust(roll, pitch):
  return roll * math.cos(pitch)

# Torque-limit P filter (LatTorqueLimitPFilter, user request 2026-11-23): low-pass the P term while the feed-forward
# alone is close to the torque limit. At the limit the feed-forward carries ~0.9 and P the last ~0.1; when the car
# catches up P swings from + to - and takes 0.3 of torque away in 0.5 s, then the car falls behind and P pushes back
# to the limit: the wheel turns and lets go. Traverse rlogs 11/20-11/23: P caused 125 of 129 such drops, the driver
# torque limit 6 of 80. In the closed-loop sim (repo controller, fitted plant, 0.3-0.6 s) the drops fell 20-32% with
# the same tracking and curve exit; lowering P or adding feed-forward/integrator did not help. Blend weight 0 below
# |f| 0.75, full from 0.9, so ordinary steering is untouched; the integrator still sees the raw P as before.
P_FILTER_FF_BP = [0.75, 0.9]
P_FILTER_MAX_CS = 60   # setting cap in 0.01 s


class FrogPilotWindupPID(PIDController):
  """FrogPilot's (stock openpilot's) integrator handling for the FrogPilot-parity cars: while the output is
  clipping the integrator is kept from growing, but it is never cut back to the room the other terms leave.
  carrot's PIDController trims it to that room on every update, so a short P/FF spike at the torque limit
  dumps the integrator and the torque drops when the spike passes. k_f stays (the LateralTorqueKf setting).
  p_filter_tau > 0 adds the torque-limit P filter (see P_FILTER_FF_BP)."""
  p_filter_tau = 0.0
  p_filter_bypass = False

  def reset(self):
    super().reset()
    self._p_lowpass = None

  def update(self, error, error_rate=0.0, speed=0.0, override=False, feedforward=0., freeze_integrator=False):
    self.speed = speed
    self.p = float(error) * self.k_p
    self.f = feedforward * self.k_f
    self.d = error_rate * self.k_d

    if not freeze_integrator:
      i = self.i + error * self.k_i * self.i_rate
      # Don't allow windup if already clipping
      test_control = self.p + i + self.d + self.f
      i_upperbound = self.i if test_control > self.pos_limit else self.pos_limit
      i_lowerbound = self.i if test_control < self.neg_limit else self.neg_limit
      self.i = float(np.clip(i, i_lowerbound, i_upperbound))

    self.p = self._torque_limit_p(self.p)
    control = self.p + self.i + self.d + self.f
    self.control = float(np.clip(control, self.neg_limit, self.pos_limit))
    return self.control

  def _torque_limit_p(self, p):
    if self.p_filter_tau <= 0.0 or self.p_filter_bypass:
      self._p_lowpass = None   # off, or the driver is steering: plain P, and start fresh afterwards
      return p
    if not math.isfinite(p):
      return p                 # never keep a non-finite sample: the next finite P recovers as before (Codex review)
    # keep the low-pass running on every update so it is warm when the feed-forward reaches the limit
    alpha = self.i_rate / (self.p_filter_tau + self.i_rate)
    if self._p_lowpass is None or not math.isfinite(self._p_lowpass):
      self._p_lowpass = p
    else:
      self._p_lowpass += alpha * (p - self._p_lowpass)
    near = float(np.interp(abs(self.f), P_FILTER_FF_BP, [0.0, 1.0]))
    return (1.0 - near) * p + near * self._p_lowpass


class LatControlTorque(LatControl):
  def __init__(self, CP, CI):
    super().__init__(CP, CI)
    self.torque_params = CP.lateralTuning.torque.as_builder()
    # FrogPilot parity (2026-11-11/14): same NNFF path, integrator handling, delay inputs and pitch as FrogPilot
    self.nnff_frogpilot_parity = CI.use_nnff and CP.carFingerprint in NNFF_FROGPILOT_PARITY_CARS
    # Trailblazer: lower error-blend weight below 55 km/h (see NNFF_LOW_SPEED_ERROR_BLEND_CARS)
    self.low_speed_error_blend = bool(CI.use_nnff and CP.carFingerprint in NNFF_LOW_SPEED_ERROR_BLEND_CARS)
    # Traverse: half the error-blend weight from 55 km/h (see NNFF_ERROR_BLEND_SCALE_CARS)
    self.error_blend_scale = float(NNFF_ERROR_BLEND_SCALE_CARS.get(CP.carFingerprint, 1.0)) if CI.use_nnff else 1.0
    # Traverse: 1 s low-pass on the friction input's error from 55 km/h (see NNFF_FRICTION_ERROR_TAU_CARS)
    self.friction_error_tau = float(NNFF_FRICTION_ERROR_TAU_CARS.get(CP.carFingerprint, 0.0)) if CI.use_nnff else 0.0
    self.friction_error_lp = None
    # TraverseCurveSmooth: share of both changes in use (1 on, 0 off, one CURVE_SMOOTH_FADE_FRAMES-th per update between)
    self.curve_smooth_car = self.error_blend_scale != 1.0 or self.friction_error_tau > 0.0
    self.params = Params()
    self.curve_smooth_on = False   # what carrot web shows for a missing value; the manager stores the default at start
    self.curve_smooth_on = self.read_curve_smooth()
    self.curve_smooth_frames = CURVE_SMOOTH_FADE_FRAMES if self.curve_smooth_on else 0
    self.curve_smooth_share = self.curve_smooth_frames / CURVE_SMOOTH_FADE_FRAMES
    # TraverseLowSpeedSmooth: the same changes below 30 km/h, with its own fade (see NNFF_LOW_SPEED_SMOOTH_BP)
    self.low_smooth_on = False
    self.low_smooth_on = self.read_low_speed_smooth()
    self.low_smooth_frames = CURVE_SMOOTH_FADE_FRAMES if self.low_smooth_on else 0
    self.low_smooth_share = self.low_smooth_frames / CURVE_SMOOTH_FADE_FRAMES
    self.desired_accel_prev = None
    self.desired_accel_rate = 0.0
    self.low_share = 0.0   # this update's share of the low-speed change (speed x request rate x switch fade)
    # Traverse: full torque for a wheel short of the target in a slow turn (see NNFF_LOW_SPEED_PUSH_CARS)
    self.low_speed_push_car = bool(CI.use_nnff and CP.carFingerprint in NNFF_LOW_SPEED_PUSH_CARS)
    self.low_speed_push = 0.0   # the part of the command it adds (left positive)
    self.low_speed_hold = 0.0   # what it has gathered for a wheel that stays short (left positive), on top of that
    self.desired_curvature_prev = None
    self.desired_curvature_rate = 0.0
    self.desired_curvature_climb = 0.0   # the same over LOW_SPEED_PUSH_CLIMB_TAU
    # TurnExitDamp: wheel-rate damping out of slow turns (see TURN_EXIT_DAMP_RATE), its own 1 s fade; GM cars only
    self.turn_exit_car = CP.brand in TURN_EXIT_DAMP_BRANDS
    self.turn_exit_on = False
    self.turn_exit_on = self.read_turn_exit_damp()
    self.turn_exit_frames = CURVE_SMOOTH_FADE_FRAMES if self.turn_exit_on else 0
    self.turn_exit_share = self.turn_exit_frames / CURVE_SMOOTH_FADE_FRAMES
    self.turn_exit_hands = 1.0   # 0 while the driver steers, back to 1 over TURN_EXIT_DAMP_HANDS_FRAMES after
    self.turn_exit_ease_car = self.turn_exit_car and CP.carFingerprint in TURN_EXIT_EASE_CARS
    self.reset_turn_exit_ease()
    self.reset_curve_free()
    pid_class = FrogPilotWindupPID if self.nnff_frogpilot_parity else PIDController
    self.pid = pid_class(self.torque_params.kp, self.torque_params.ki,
                         k_f=self.torque_params.kf, pos_limit=self.steer_max, neg_limit=-self.steer_max)
    self.torque_from_lateral_accel = CI.torque_from_lateral_accel()
    self.use_steering_angle = self.torque_params.useSteeringAngle
    self.steering_angle_deadzone_deg = self.torque_params.steeringAngleDeadzoneDeg

    # carrot
    self.CP = CP
    self.hkg_torque_fixes = is_hkg_torque_enhanced(CP) and not self.nnff_frogpilot_parity
    self.frame = 0
    self.lateralTorqueCustom = self.params.get_int("LateralTorqueCustom")
    self.read_torque_limit_p_filter()
    self.steer_max_scale = get_custom_steer_scale(CP, self.params) if self.hkg_torque_fixes else 1.0
    self.latAccelFactor_raw_default = self.torque_params.latAccelFactor
    self.latAccelFactor_default = self.latAccelFactor_raw_default * self.steer_max_scale
    if self.hkg_torque_fixes and self.lateralTorqueCustom == 0:
      self.torque_params.latAccelFactor = self.latAccelFactor_default
    self.latAccelOffset_default = self.torque_params.latAccelOffset
    self.live_lat_accel_offset = self.latAccelOffset_default
    self.friction_default = self.torque_params.friction
    self.kp_default = copy.deepcopy(self.pid._k_p)
    self.ki_default = copy.deepcopy(self.pid._k_i)
    self.kf_default = self.pid.k_f
    self.kd_default = copy.deepcopy(self.pid._k_d)
    self.steer_actuator_delay_param = self.params.get_float("SteerActuatorDelay") * 0.01
    self.live_steer_actuator_delay = float(CP.steerActuatorDelay)

    # Twilsonco's Lateral Neural Network Feedforward
    self.use_nnff = CI.use_nnff
    self.use_nnff_lite = CI.use_nnff_lite

    if self.use_nnff or self.use_nnff_lite:
      # Instantaneous lateral jerk changes very rapidly, making it not useful on its own,
      # however, we can "look ahead" to the future planned lateral jerk in order to guage
      # whether the current desired lateral jerk will persist into the future, i.e.
      # whether it's "deliberate" or not. This lets us simply ignore short-lived jerk.
      # Note that LAT_PLAN_MIN_IDX is defined above and is used in order to prevent
      # using a "future" value that is actually planned to occur before the "current" desired
      # value, which is offset by the steerActuatorDelay.
      self.friction_look_ahead_v = [1.4, 2.0] # how many seconds in the future to look ahead in [0, ~2.1] in 0.1 increments
      self.friction_look_ahead_bp = [9.0, 30.0] # corresponding speeds in m/s in [0, ~40] in 1.0 increments

      # Scaling the lateral acceleration "friction response" could be helpful for some.
      # Increase for a stronger response, decrease for a weaker response.
      self.lat_jerk_friction_factor = 0.4
      self.lat_accel_friction_factor = 0.7 # in [0, 3], in 0.05 increments. 3 is arbitrary safety limit

      # precompute time differences between ModelConstants.T_IDXS
      self.t_diffs = np.diff(ModelConstants.T_IDXS)
      if self.hkg_torque_fixes:
        delay = self.steer_actuator_delay_param if 0.0 < self.steer_actuator_delay_param < math.inf else self.live_steer_actuator_delay
        self.desired_lat_jerk_time = delay + 0.3
      else:
        self.desired_lat_jerk_time = self.params.get_float("SteerActuatorDelay") * 0.01 + 0.3

    if self.use_nnff:
      self.pitch = FirstOrderFilter(0.0, 0.5, 0.01)
      # NN model takes current v_ego, lateral_accel, lat accel/jerk error, roll, and past/future/planned data
      # of lat accel and roll
      # Past value is computed using previous desired lat accel and observed roll
      self.torque_from_nn = CI.get_ff_nn
      self.nn_friction_override = CI.lat_torque_nn_model.friction_override
      self.center_nnff = (CP.carFingerprint == "GENESIS_GV80" and
                          getattr(CI.lat_torque_nn_model, "model_id", "") == "2026-12-08_GV80_PURE_V4_ALL88_ROLL_+1.81DEG_TQ_-0.0180")

      # setup future time offsets
      # FrogPilot adds the lateral delay alone (learned, see update_live_delay); carrot's own path adds 0.2 s
      self.nn_time_offset = CP.steerActuatorDelay + (0.0 if self.nnff_frogpilot_parity else 0.2)
      future_times = [0.3, 0.6, 1.0, 1.5] # seconds in the future
      self.future_times = future_times
      self.nn_future_times = [i + self.nn_time_offset for i in future_times]
      self.nn_future_times_np = np.array(self.nn_future_times)

      # setup past time offsets
      self.past_times = [-0.3, -0.2, -0.1]
      history_check_frames = [int(abs(i)*100) for i in self.past_times]
      self.history_frame_offsets = [history_check_frames[0] - i for i in history_check_frames]
      self.lateral_accel_desired_deque = deque(maxlen=history_check_frames[0])
      self.roll_deque = deque(maxlen=history_check_frames[0])
      self.error_deque = deque(maxlen=history_check_frames[0])
      self.past_future_len = len(self.past_times) + len(self.nn_future_times)

    # The Traverse runs FrogPilot's donor NNFF model (Trailblazer). On the Traverse, Trailblazer and Trax,
    # match FrogPilot's NNFF where it differs: NN low-speed factor, steering-rate/planned jerk kept on a
    # steering-angle car, and desired jerk taken over the lateral delay instead of SteerActuatorDelay + 0.3 s.
    if self.nnff_frogpilot_parity:
      self.desired_lat_jerk_time = self.nn_time_offset

  def update_live_delay(self, lat_delay):
    """FrogPilot: the NN's future inputs and the desired lateral jerk follow the learned lateral delay
    (liveDelay.lateralDelay; FrogPilot's LAT_SMOOTH_SECONDS is 0). HKG enhanced cars update desired_lat_jerk_time when SteerActuatorDelay==0."""
    if not math.isfinite(lat_delay) or lat_delay <= 0.0:
      return
    if self.nnff_frogpilot_parity:
      self.nn_time_offset = lat_delay
      self.nn_future_times = [t + lat_delay for t in self.future_times]
      self.nn_future_times_np = np.array(self.nn_future_times)
      self.desired_lat_jerk_time = lat_delay
    elif getattr(self, "hkg_torque_fixes", False):
      self.live_steer_actuator_delay = lat_delay
      if (self.use_nnff or self.use_nnff_lite) and not (0.0 < self.steer_actuator_delay_param < math.inf):
        self.desired_lat_jerk_time = lat_delay + 0.3


  def update_live_torque_params(self, latAccelFactor, latAccelOffset, friction):
    if getattr(self, "hkg_torque_fixes", False):
      # 수동 토크 게인(LateralTorqueCustom > 0) 사용 시에도 노면 경사·거치대 롤 편향을 상쇄하는 latAccelOffset은 실시간 유지한다.
      self.live_lat_accel_offset = latAccelOffset
      self.torque_params.latAccelOffset = latAccelOffset
    if self.lateralTorqueCustom > 0:
      return

    self.torque_params.latAccelFactor = latAccelFactor
    self.torque_params.latAccelOffset = latAccelOffset
    self.torque_params.friction = friction

  def read_curve_smooth(self) -> bool:
    """TraverseCurveSmooth, read only on the cars with a change to switch. On exactly when carrot web shows it on: the
    stored value reads true (True from the BOOL key, i.e. b"1"; 1 from the tuning simulator's stand-in Params). Any
    other stored value is off. No value (never stored, or a read that failed: the native read gives empty for both)
    and a read that raised keep the last one, so a flaky read never flips it; before the first value that is off, as
    carrot web shows a missing value (the manager stores the default, on, at every start; a drive logged before the
    setting existed ran without the change)."""
    return read_switch(self.params, CURVE_SMOOTH_PARAM, self.curve_smooth_on, self.curve_smooth_car)

  def read_low_speed_smooth(self) -> bool:
    """TraverseLowSpeedSmooth, read the same way as TraverseCurveSmooth (off before the first value; carrot web shows
    a missing value off, which is also its default)."""
    return read_switch(self.params, LOW_SPEED_SMOOTH_PARAM, self.low_smooth_on, self.curve_smooth_car)

  def read_turn_exit_damp(self) -> bool:
    """TurnExitDamp, read the same way as TraverseCurveSmooth: off until a value is read (manager stores the default,
    on, at every start before the controls start); never read on other brands."""
    return read_switch(self.params, TURN_EXIT_DAMP_PARAM, self.turn_exit_on, self.turn_exit_car)

  def read_torque_limit_p_filter(self):
    """LatTorqueLimitPFilter (0.01 s, 0 = off, at most 0.6 s) for the FrogPilot-parity PID; other cars keep their
    PID untouched. Params.get casts in Python (a corrupt value becomes the default); get_int's native std::stoi would
    abort controlsd on one (Codex review). The cap is the range the closed-loop sim checked: a longer filter delays
    the P correction at a curve exit while the feed-forward is still high."""
    if not isinstance(self.pid, FrogPilotWindupPID):
      return
    try:
      value = float(self.params.get("LatTorqueLimitPFilter") or 0)
    except Exception:  # an unknown key (params not rebuilt yet) or a bad value must never stop lateral control
      value = 0.0
    if not math.isfinite(value):
      value = 0.0
    self.pid.p_filter_tau = float(np.clip(value, 0, P_FILTER_MAX_CS)) * 0.01

  def reset_turn_exit_ease(self):
    self.exit_des = None        # deg from the angle offset: the target last update,
    self.exit_des_rate = 0.0    # its filtered rate (deg/s),
    self.exit_des_top = 0.0     # the size of its latest top
    self.exit_steer = 0.0       # the command last update
    self.exit_off = (0.0, 0.0)  # how far it was eased, holding and returning
    self.exit_next = {1.0: 0.0, -1.0: 0.0}   # deg: the next turn to the left and to the right the model's path had, wearing off

  def planned_angles(self, CS, VM, roll: float, model_data) -> dict:
    """The largest wheel angles on the model's path to each side (1 left, -1 right), deg from the angle offset: within
    TURN_EXIT_EASE_PLAN, and of that from TURN_EXIT_EASE_LEAD on. Without a whole path: inf, as if a turn that way came."""
    y = list(model_data.acceleration.y) if model_data is not None else []
    if len(y) < len(ModelConstants.T_IDXS) or not all(math.isfinite(a) for a in y):
      return {1.0: (math.inf, math.inf), -1.0: (math.inf, math.inf)}
    y = [(t, a) for t, a in zip(ModelConstants.T_IDXS, y, strict=False) if t <= TURN_EXIT_EASE_PLAN]
    parts = [a for _, a in y], [a for t, a in y if t >= TURN_EXIT_EASE_LEAD]
    def angle(a):   # y is right positive
      return math.degrees(VM.get_steer_from_curvature(-a / max(CS.vEgo, 1.0) ** 2, CS.vEgo, roll))
    return {1.0: tuple(angle(min(p)) for p in parts), -1.0: tuple(-angle(max(p)) for p in parts)}

  def turn_exit_left(self, CS, steer: float, angle_des: float, angle_offset: float, share: float, planned) -> float:
    """The share (0 to 1) of the finished command to send, see TURN_EXIT_EASE_CARS; planned: planned_angles. The easing comes over
    TURN_EXIT_EASE_MOVE and goes over FREE, also when the driver takes the wheel; a command to the other side starts from its own."""
    des, angle, rate = angle_des - angle_offset, CS.steeringAngleDeg - angle_offset, CS.steeringRateDeg
    if not all(math.isfinite(x) for x in (CS.vEgo, steer, des, angle, rate)) or CS.vEgo >= TURN_EXIT_DAMP_BP[1]:
      self.reset_turn_exit_ease()   # the plain command at once
      return 1.0
    share *= float(np.interp(CS.vEgo, TURN_EXIT_EASE_BP, [1.0, 0.0]))
    last = des if self.exit_des is None else self.exit_des
    des_rate = (des - last) / DT_CTRL
    self.exit_des_rate += (des_rate - self.exit_des_rate) * DT_CTRL / (TURN_EXIT_EASE_DES_TAU + DT_CTRL)
    # the latest top is that of this fall: from here again on the other side of centre or while there is no easing, down to the
    # target soon once that no longer falls
    if des * last <= 0.0 or share <= 0.0:
      self.exit_des_top = abs(des)
    if self.exit_des_rate * math.copysign(1.0, des) > -TURN_EXIT_EASE_DES_RATE:
      self.exit_des_top += (abs(des) - self.exit_des_top) * DT_CTRL / (TURN_EXIT_EASE_TOP_TAU + DT_CTRL)
    self.exit_des_top = max(abs(des), self.exit_des_top)
    self.exit_des = des
    for side, (angles, _) in planned.items():
      seen = self.exit_next[side] * (1.0 - DT_CTRL / TURN_EXIT_EASE_PLAN_TAU)
      self.exit_next[side] = max(seen, min(angles, 2.0 * TURN_EXIT_EASE_PLAN_BP[1]))
    s = 1.0 if steer > 0.0 else -1.0
    # the smaller of the two while it moves the command's way: no longer ahead of the wheel once it has stopped
    ahead = max(0.0, min(s * des_rate, s * self.exit_des_rate))
    fallen = 1.0 - abs(des) / self.exit_des_top if s * des > 0.0 else 1.0
    hold = share * turn_exit_hold(s, angle, rate, des, self.exit_des_rate, fallen)
    if math.isinf(planned[s][1]):   # no whole path to tell by
      hold = 0.0
    elif s * des > 0.0:   # a dip, not the end of the turn, when the model's path goes on turning
      hold *= float(np.interp(planned[s][1] / abs(des), TURN_EXIT_EASE_STAY_BP, [1.0, 0.0]))
    # a next turn on the side the command turns to, asked for or in the model's path: that command is the one that turns into it
    onward = float(np.clip(1.0 - s * des / TURN_EXIT_DAMP_NEXT_TURN, 0.0, 1.0))
    back = share * turn_exit_return(s, angle, rate, des, ahead) * onward * float(np.interp(self.exit_next[s], TURN_EXIT_EASE_PLAN_BP, [1.0, 0.0]))
    off = (hold, back)
    if steer * self.exit_steer > 0.0:
      off = tuple(min(max(o, was - DT_CTRL / TURN_EXIT_EASE_FREE), was + DT_CTRL / TURN_EXIT_EASE_MOVE) for o, was in zip(off, self.exit_off, strict=True))
    self.exit_steer, self.exit_off = steer, off
    return 1.0 - max((1.0 - TURN_EXIT_EASE_HOLD_MIN) * off[0], onward * off[1])   # asked for: at once, whatever went before

  def reset_curve_free(self):
    self.curve_free = 0.0    # gathered against a wheel that stands too far in a curve (left positive), see CURVE_FREE_BP
    self.curve_stood = 0.0   # s the wheel has stood by now, CURVE_FREE_STOOD at most
    self.curve_rate = 0.0    # deg/s of the wheel over CURVE_FREE_MOVES_TAU
    self.curve_hand = 0.0    # Nm of the driver into the turn, see CURVE_FREE_HAND_TAU

  def curve_free_part(self, CS, VM, steer: float, desired: float, actual: float) -> float:
    """What to add to the command (left positive) to free a wheel that stands too far in a curve, see CURVE_FREE_BP."""
    out = 1.0 if actual > 0.0 else -1.0   # out of the turn: left (1) in a right one, lateral accels are right positive
    rate, hand, moves = CS.steeringRateDeg, -out * CS.steeringTorque, math.nan
    if math.isfinite(rate) and math.isfinite(hand) and math.isfinite(CS.vEgo):
      self.curve_rate += (rate - self.curve_rate) * DT_CTRL / (CURVE_FREE_MOVES_TAU + DT_CTRL)
      self.curve_hand = max(hand, self.curve_hand + (hand - self.curve_hand) * DT_CTRL / (CURVE_FREE_HAND_TAU + DT_CTRL))
      accel_rate = VM.calc_curvature(math.radians(self.curve_rate), CS.vEgo, 0.0) * CS.vEgo ** 2
      moves = max(abs(rate) / CURVE_FREE_MOVES_DEG, abs(accel_rate) / CURVE_FREE_MOVES)
    step, most = curve_free_step(CS.vEgo, desired, self.desired_accel_rate, actual, moves, self.curve_hand)
    if CS.steeringPressed or not moves < CURVE_FREE_MOVES_BP[2]:
      self.curve_stood = 0.0
    else:
      self.curve_stood = min(max(self.curve_stood + (DT_CTRL if moves < 1.0 else -2.0 * DT_CTRL), 0.0), CURVE_FREE_STOOD)
    if CS.steeringPressed:
      step = -CURVE_FREE_OUT
    elif step > 0.0:   # nothing new once the switch is off
      step *= self.curve_stood / CURVE_FREE_STOOD if self.turn_exit_on else 0.0
    size = abs(self.curve_free)
    if size > 0.0 and self.curve_free * actual <= 0.0:   # gathered in a turn the other way: the wheel is past centre already
      out = math.copysign(1.0, self.curve_free)
      size = max(size - CURVE_FREE_OUT_PAST * DT_CTRL, 0.0)
    else:
      size = min(max(size + step * DT_CTRL, 0.0), max(most * self.turn_exit_share, size - CURVE_FREE_OUT * DT_CTRL))
    # no further against the turn than CURVE_FREE_OTHER_WAY, and nothing on top of a command already there: not gathered either
    size = min(size, max(0.0, CURVE_FREE_OTHER_WAY - out * steer))
    self.curve_free = out * size
    return self.curve_free

  def update(self, active, CS, VM, params, steer_limited_by_controls, desired_curvature, CC, curvature_limited, model_data=None):
    self.frame += 1
    if self.frame % 100 == 0:
      self.read_torque_limit_p_filter()
      self.curve_smooth_on = self.read_curve_smooth()
      self.low_smooth_on = self.read_low_speed_smooth()
      self.turn_exit_on = self.read_turn_exit_damp()
      if getattr(self, "hkg_torque_fixes", False):
        self.steer_actuator_delay_param = self.params.get_float("SteerActuatorDelay") * 0.01
        if self.use_nnff or self.use_nnff_lite:
          delay = self.steer_actuator_delay_param if 0.0 < self.steer_actuator_delay_param < math.inf else self.live_steer_actuator_delay
          self.desired_lat_jerk_time = delay + 0.3
    step = 1 if self.curve_smooth_on else -1
    self.curve_smooth_frames = min(max(self.curve_smooth_frames + step, 0), CURVE_SMOOTH_FADE_FRAMES)
    self.curve_smooth_share = self.curve_smooth_frames / CURVE_SMOOTH_FADE_FRAMES
    step = 1 if self.low_smooth_on else -1
    self.low_smooth_frames = min(max(self.low_smooth_frames + step, 0), CURVE_SMOOTH_FADE_FRAMES)
    self.low_smooth_share = self.low_smooth_frames / CURVE_SMOOTH_FADE_FRAMES
    step = 1 if self.turn_exit_on else -1
    self.turn_exit_frames = min(max(self.turn_exit_frames + step, 0), CURVE_SMOOTH_FADE_FRAMES)
    self.turn_exit_share = self.turn_exit_frames / CURVE_SMOOTH_FADE_FRAMES
    self.turn_exit_hands = 0.0 if CS.steeringPressed else min(1.0, self.turn_exit_hands + 1.0 / TURN_EXIT_DAMP_HANDS_FRAMES)
    if self.frame % 10 == 0:
      lateralTorqueCustom = self.params.get_int("LateralTorqueCustom")
      if lateralTorqueCustom > 0:
        self.torque_params.latAccelFactor = self.params.get_float("LateralTorqueAccelFactor")*0.001
        self.torque_params.friction = self.params.get_float("LateralTorqueFriction")*0.001
        lateralTorqueKp = self.params.get_float("LateralTorqueKpV")*0.01
        lateralTorqueKi = self.params.get_float("LateralTorqueKiV")*0.01
        lateralTorqueKf = self.params.get_float("LateralTorqueKf")*0.01
        lateralTorqueKd = self.params.get_float("LateralTorqueKd")*0.01
        self.pid._k_p = [[0], [lateralTorqueKp]]
        self.pid._k_i = [[0], [lateralTorqueKi]]
        self.pid.k_f = lateralTorqueKf
        self.pid._k_d = [[0], [lateralTorqueKd]]
        self.torque_params.latAccelOffset = self.live_lat_accel_offset if getattr(self, "hkg_torque_fixes", False) else self.latAccelOffset_default
      elif getattr(self, "hkg_torque_fixes", False) and self.lateralTorqueCustom > 0:  # 1 -> 0 전환 시 기본 게인 및 CustomSteerMax 배율 복원
        self.steer_max_scale = get_custom_steer_scale(self.CP, self.params)
        self.latAccelFactor_default = self.latAccelFactor_raw_default * self.steer_max_scale
        self.torque_params.latAccelFactor = self.latAccelFactor_default
        self.torque_params.friction = self.friction_default
        self.torque_params.latAccelOffset = self.live_lat_accel_offset
        self.pid._k_p = copy.deepcopy(self.kp_default)
        self.pid._k_i = copy.deepcopy(self.ki_default)
        self.pid.k_f = self.kf_default
        self.pid._k_d = copy.deepcopy(self.kd_default)
      elif self.lateralTorqueCustom > 1:  # 1 -> 0, reset to default
        self.torque_params.latAccelFactor = self.latAccelFactor_default
        self.torque_params.friction = self.friction_default
        self.torque_params.latAccelOffset = self.latAccelOffset_default
      self.lateralTorqueCustom = lateralTorqueCustom

    pid_log = log.ControlsState.LateralTorqueState.new_message()
    nn_log = None
    if not active:
      output_torque = 0.0
      steer = -output_torque   # -0.0 as before
      pid_log.active = False
      angle_steers_des = float(CS.steeringAngleDeg)
      if isinstance(self.pid, FrogPilotWindupPID):
        self.pid._p_lowpass = None   # the P filter starts fresh when steering resumes
      self.friction_error_lp = None
      self.desired_accel_prev = None
      self.desired_accel_rate = 0.0
      self.low_share = 0.0
      self.low_speed_push = 0.0
      self.low_speed_hold = 0.0
      self.desired_curvature_prev = None
      self.desired_curvature_rate = 0.0
      self.desired_curvature_climb = 0.0
      self.reset_turn_exit_ease()
      self.reset_curve_free()
    else:
      push_error, push_fade, easing = 0.0, 1.0, False
      hold_toward, hold_step, hold_most = 0.0, 0.0, 0.0
      angle_steers_des = math.degrees(VM.get_steer_from_curvature(-desired_curvature, CS.vEgo, params.roll))
      angle_steers_des += params.angleOffsetDeg

      actual_curvature_vm = -VM.calc_curvature(math.radians(CS.steeringAngleDeg - params.angleOffsetDeg), CS.vEgo, params.roll)
      roll_compensation = params.roll * ACCELERATION_DUE_TO_GRAVITY
      actual_lateral_jerk = 0.0
      if self.use_steering_angle:
        actual_curvature = actual_curvature_vm
        curvature_deadzone = abs(VM.calc_curvature(math.radians(self.steering_angle_deadzone_deg), CS.vEgo, 0.0))
        if self.use_nnff or self.use_nnff_lite:
          actual_curvature_rate = -VM.calc_curvature(math.radians(CS.steeringRateDeg), CS.vEgo, 0.0)
          actual_lateral_jerk = actual_curvature_rate * CS.vEgo ** 2
          if not math.isfinite(actual_lateral_jerk):
            actual_lateral_jerk = 0.0
      else:
        if len(CC.angularVelocity) >= 3:
          actual_curvature_llk = CC.angularVelocity[2] / CS.vEgo #llk.angularVelocityCalibrated.value[2] / CS.vEgo
        else:
          actual_curvature_llk = 0
        actual_curvature = np.interp(CS.vEgo, [2.0, 5.0], [actual_curvature_vm, actual_curvature_llk])
        curvature_deadzone = 0.0
      desired_lateral_accel = desired_curvature * CS.vEgo ** 2
      if self.low_speed_push_car:   # how fast the request turns, whatever the speed does
        rate = (desired_curvature - self.desired_curvature_prev) / DT_CTRL if self.desired_curvature_prev is not None else 0.0
        if math.isfinite(rate):
          self.desired_curvature_rate += (rate - self.desired_curvature_rate) * DT_CTRL / (DESIRED_ACCEL_RATE_TAU + DT_CTRL)
        else:
          self.desired_curvature_rate = 0.0
        self.desired_curvature_climb += (self.desired_curvature_rate - self.desired_curvature_climb) * DT_CTRL / (LOW_SPEED_PUSH_CLIMB_TAU + DT_CTRL)
        self.desired_curvature_prev = desired_curvature
      # how fast the request moves (TraverseLowSpeedSmooth's gate); kept on every car, read only by the switch
      if self.desired_accel_prev is not None and math.isfinite(desired_lateral_accel) and math.isfinite(self.desired_accel_prev):
        rate = (desired_lateral_accel - self.desired_accel_prev) / DT_CTRL
        self.desired_accel_rate += (rate - self.desired_accel_rate) * DT_CTRL / (DESIRED_ACCEL_RATE_TAU + DT_CTRL)
      elif not math.isfinite(desired_lateral_accel):
        self.desired_accel_rate = 0.0
      self.desired_accel_prev = desired_lateral_accel if math.isfinite(desired_lateral_accel) else None
      low_share = 0.0
      self.low_share = 0.0
      if self.low_smooth_share > 0.0:
        low_share = float(np.interp(CS.vEgo, NNFF_LOW_SPEED_SMOOTH_BP, [1.0, 0.0])) * self.low_smooth_share
        if NNFF_LOW_SPEED_SMOOTH_RATE_BP is not None:
          low_share *= float(np.interp(abs(self.desired_accel_rate), NNFF_LOW_SPEED_SMOOTH_RATE_BP, [1.0, 0.0]))
        self.low_share = low_share

      # desired rate is the desired rate of change in the setpoint, not the absolute desired curvature
      # desired_lateral_jerk = desired_curvature_rate * CS.vEgo ** 2
      actual_lateral_accel = actual_curvature * CS.vEgo ** 2
      lateral_accel_deadzone = curvature_deadzone * CS.vEgo ** 2

      low_speed_factor = get_low_speed_factor(CS.vEgo, self.nnff_frogpilot_parity)
      setpoint = desired_lateral_accel + low_speed_factor * desired_curvature
      measurement = actual_lateral_accel + low_speed_factor * actual_curvature
      
      lateral_jerk_setpoint = 0
      lateral_jerk_measurement = 0
      lookahead_lateral_jerk = 0

      model_good = model_data is not None and len(model_data.orientation.x) >= CONTROL_N
      if model_good and (self.use_nnff or self.use_nnff_lite):
        # prepare "look-ahead" desired lateral jerk
        lookahead = np.interp(CS.vEgo, self.friction_look_ahead_bp, self.friction_look_ahead_v)
        friction_upper_idx = next((i for i, val in enumerate(ModelConstants.T_IDXS) if val > lookahead), 16)
        predicted_lateral_jerk = get_predicted_lateral_jerk(model_data.acceleration.y, self.t_diffs)
        desired_lateral_jerk = (np.interp(self.desired_lat_jerk_time, ModelConstants.T_IDXS, model_data.acceleration.y) - desired_lateral_accel) / self.desired_lat_jerk_time
        lookahead_lateral_jerk = get_lookahead_value(predicted_lateral_jerk[LAT_PLAN_MIN_IDX:friction_upper_idx], desired_lateral_jerk)

        # With FrogPilot parity the steering-angle car keeps the steering-rate jerk, as FrogPilot does:
        # the NN sees the planned jerk ahead of a curve and the measured jerk damps winding/unwinding.
        if (self.use_steering_angle and not self.nnff_frogpilot_parity) or lookahead_lateral_jerk == 0.0:
          lookahead_lateral_jerk = 0.0
          actual_lateral_jerk = 0.0
          self.lat_accel_friction_factor = 1.0
        lateral_jerk_setpoint = self.lat_jerk_friction_factor * lookahead_lateral_jerk
        lateral_jerk_measurement = self.lat_jerk_friction_factor * actual_lateral_jerk

      if self.use_nnff and model_good:
        # update past data
        pitch = 0
        roll = params.roll
        if len(CC.orientationNED) > 1:
          pitch = self.pitch.update(CC.orientationNED[1])
          roll = roll_pitch_adjust(roll, pitch)
        self.roll_deque.append(roll)
        self.lateral_accel_desired_deque.append(desired_lateral_accel)

        # prepare past and future values
        # adjust future times to account for longitudinal acceleration
        adjusted_future_times = [t + 0.5*CS.aEgo*(t/max(CS.vEgo, 1.0)) for t in self.nn_future_times]
        past_rolls = [self.roll_deque[min(len(self.roll_deque)-1, i)] for i in self.history_frame_offsets]
        future_rolls = [roll_pitch_adjust(np.interp(t, ModelConstants.T_IDXS, model_data.orientation.x) + roll, np.interp(t, ModelConstants.T_IDXS, model_data.orientation.y) + pitch) for t in adjusted_future_times]
        past_lateral_accels_desired = [self.lateral_accel_desired_deque[min(len(self.lateral_accel_desired_deque)-1, i)] for i in self.history_frame_offsets]
        future_planned_lateral_accels = [np.interp(t, ModelConstants.T_IDXS, model_data.acceleration.y) for t in adjusted_future_times]

        # compute NNFF error response
        nnff_setpoint_input = [CS.vEgo, setpoint, lateral_jerk_setpoint, roll] \
                              + [setpoint] * self.past_future_len \
                              + past_rolls + future_rolls
        # past lateral accel error shouldn't count, so use past desired like the setpoint input
        nnff_measurement_input = [CS.vEgo, measurement, lateral_jerk_measurement, roll] \
                                 + [measurement] * self.past_future_len \
                                 + past_rolls + future_rolls
        torque_from_setpoint = self.torque_from_nn(nnff_setpoint_input)
        torque_from_measurement = self.torque_from_nn(nnff_measurement_input)
        neutral = self.torque_from_nn([CS.vEgo, 0.0]) if self.center_nnff else 0.0

        pid_log.error = float(torque_from_setpoint - torque_from_measurement)
        # TraverseCurveSmooth off (share 0): scale 1.0, the stock blend
        blend_scale = 1.0 + self.curve_smooth_share * (self.error_blend_scale - 1.0)
        error_blend_factor = get_error_blend_factor(desired_lateral_accel, CS.vEgo, self.low_speed_error_blend,
                                                    blend_scale)
        if low_share > 0.0:   # below 35 km/h the factor above holds no Traverse scale (its interp gives 1 there)
          error_blend_factor *= 1.0 + low_share * (self.error_blend_scale - 1.0)
        if error_blend_factor > 0.0:  # blend in stronger error response when in high lat accel
          nnff_error_input = [CS.vEgo, setpoint - measurement, lateral_jerk_setpoint - lateral_jerk_measurement, 0.0]
          torque_from_error = self.torque_from_nn(nnff_error_input) - neutral
          if sign(pid_log.error) == sign(torque_from_error) and abs(pid_log.error) < abs(torque_from_error):
            pid_log.error = float(pid_log.error * (1.0 - error_blend_factor) + torque_from_error * error_blend_factor)
        if self.low_speed_push_car and CS.vEgo < LOW_SPEED_PUSH_BP[1]:
          per_curvature = CS.vEgo ** 2 + low_speed_factor   # how the setpoint and the measurement are made above
          wheel_rate = -VM.calc_curvature(math.radians(CS.steeringRateDeg), CS.vEgo, 0.0) * per_curvature
          rates = (self.desired_curvature_rate * per_curvature, wheel_rate)
          target, wheel = low_speed_ahead(setpoint, measurement, *rates, self.desired_curvature_climb * per_curvature)
          share, toward = low_speed_push(CS.vEgo, target, wheel), sign(setpoint)
          hold_toward = -toward   # left positive, like the wheel's rate and the driver's torque
          hold_step = low_speed_hold_step(setpoint, measurement, target, wheel, rates[0], hold_toward * CS.steeringRateDeg, hold_toward * CS.steeringTorque)
          hold_most = LOW_SPEED_HOLD_MAX * low_speed_push(CS.vEgo, target, 0.0)   # gone with the speed and a small request
          if share > 0.0:   # less against a wheel on its way back (the rate is left positive, the setpoint right)
            push_fade = float(np.interp(toward * CS.steeringRateDeg, LOW_SPEED_PUSH_BACK_BP, [1.0, 0.0]))
          else:
            target, wheel = low_speed_past(setpoint, measurement, *rates)
            share, toward, easing = low_speed_push(CS.vEgo, wheel, target, LOW_SPEED_EASE_PAST_BP, LOW_SPEED_EASE_WHEEL_BP), -sign(measurement), True
          if share > 0.0:
            torque_from_error = self.torque_from_nn([CS.vEgo, target - wheel, lateral_jerk_setpoint - lateral_jerk_measurement, 0.0])
            # what the error's response has toward the target beyond the stock one
            push_error = share * toward * max(0.0, max(0.0, toward * torque_from_error) - max(0.0, toward * pid_log.error))

        # compute feedforward (same as nn setpoint output)
        error = setpoint - measurement
        friction_error = error
        if self.friction_error_tau > 0.0 and not math.isfinite(error):
          self.friction_error_lp = None   # a bad frame passes as stock does and the low-pass restarts after it
        elif self.friction_error_tau > 0.0:
          if self.friction_error_lp is None:
            self.friction_error_lp = error
          self.friction_error_lp += (error - self.friction_error_lp) * DT_CTRL / (self.friction_error_tau + DT_CTRL)
          slow_share = float(np.interp(CS.vEgo, NNFF_HIGH_SPEED_BP, [0.0, 1.0])) * \
                       float(np.interp(abs(desired_lateral_accel), NNFF_FRICTION_LP_ACCEL_BP, [0.0, 1.0])) * \
                       self.curve_smooth_share
          if low_share > 0.0:   # the speed ranges do not overlap; the clip only guards that
            slow_share = min(1.0, slow_share + low_share * float(np.interp(abs(desired_lateral_accel),
                                                                            NNFF_FRICTION_LP_ACCEL_BP, [0.0, 1.0])))
          # TraverseCurveSmooth off: the error itself; the low-pass keeps running so switching on mid-curve is smooth
          if slow_share > 0.0:
            friction_error = (1.0 - slow_share) * error + slow_share * self.friction_error_lp
        friction_input = self.lat_accel_friction_factor * friction_error + self.lat_jerk_friction_factor * lookahead_lateral_jerk
        nn_input = [CS.vEgo, desired_lateral_accel, friction_input, roll] \
                   + past_lateral_accels_desired + future_planned_lateral_accels \
                   + past_rolls + future_rolls
        ff = self.torque_from_nn(nn_input) - neutral

        # apply friction override for cars with low NN friction response. FrogPilot adds the linear torque of
        # zero lateral acceleration here, which is 0 (no friction term), so the parity cars add nothing.
        if self.nn_friction_override and not self.nnff_frogpilot_parity:
          pid_log.error += self.torque_from_lateral_accel(LatControlInputs(0.0, 0.0, CS.vEgo, CS.aEgo), self.torque_params,
                                                          friction_input, lateral_accel_deadzone, friction_compensation=True, gravity_adjusted=False)
        nn_log = nn_input + nnff_setpoint_input + nnff_measurement_input

      else:
        self.friction_error_lp = None
        hkg_fixes = getattr(self, "hkg_torque_fixes", False)
        lat_accel_offset = float(self.torque_params.latAccelOffset) if hkg_fixes else 0.0
        gravity_adjusted_lateral_accel = desired_lateral_accel - roll_compensation - lat_accel_offset
        torque_from_setpoint = self.torque_from_lateral_accel(LatControlInputs(setpoint, roll_compensation, CS.vEgo, CS.aEgo), self.torque_params,
                                                              lateral_jerk_setpoint, lateral_accel_deadzone, friction_compensation=self.use_nnff_lite, gravity_adjusted=False)
        torque_from_measurement = self.torque_from_lateral_accel(LatControlInputs(measurement, roll_compensation, CS.vEgo, CS.aEgo), self.torque_params,
                                                                 lateral_jerk_measurement, lateral_accel_deadzone, friction_compensation=self.use_nnff_lite, gravity_adjusted=False)
        pid_log.error = float(torque_from_setpoint - torque_from_measurement)
        error = (setpoint - measurement) if hkg_fixes else (desired_lateral_accel - actual_lateral_accel)
        if self.use_nnff_lite:
          friction_input = self.lat_accel_friction_factor * error + self.lat_jerk_friction_factor * lookahead_lateral_jerk
        else:
          friction_input = error
        # FrogPilot's fallback (model too short) feed-forward is the plain linear torque, without the friction term
        ff = self.torque_from_lateral_accel(LatControlInputs(gravity_adjusted_lateral_accel, roll_compensation, CS.vEgo, CS.aEgo), self.torque_params,
                                            friction_input, lateral_accel_deadzone, friction_compensation=not self.nnff_frogpilot_parity,
                                            gravity_adjusted=True)

      if getattr(self, "hkg_torque_fixes", False):
        low_speed_windup = CS.vEgo < 5 and (self.pid.i == 0.0 or (self.pid.i * pid_log.error) >= 0.0)
        freeze_integrator = steer_limited_by_controls or CS.steeringPressed or low_speed_windup
        prev_i = self.pid.i
        output_torque = self.pid.update(pid_log.error,
                                        override=bool(CS.steeringPressed),
                                        feedforward=ff,
                                        speed=CS.vEgo,
                                        freeze_integrator=freeze_integrator)
        if CS.vEgo < 5 and not freeze_integrator and (prev_i * self.pid.i) < 0.0:
          self.pid.i = 0.0
          output_torque = float(np.clip(self.pid.p + self.pid.i + self.pid.d + self.pid.f, self.pid.neg_limit, self.pid.pos_limit))
      else:
        freeze_integrator = steer_limited_by_controls or CS.steeringPressed or CS.vEgo < 5
        if isinstance(self.pid, FrogPilotWindupPID):
          self.pid.p_filter_bypass = bool(CS.steeringPressed)   # no P filter while the driver steers
        output_torque = self.pid.update(pid_log.error,
                                        feedforward=ff,
                                        speed=CS.vEgo,
                                        freeze_integrator=freeze_integrator)

      pid_log.active = True
      pid_log.p = float(self.pid.p)
      pid_log.i = float(self.pid.i)
      pid_log.d = float(self.pid.d)
      pid_log.f = float(self.pid.f)
      steer = -output_torque
      share, damp = self.turn_exit_share * self.turn_exit_hands, 0.0   # never against the driver's hands
      if share > 0.0:   # left positive from here on, like the steering angle and its rate
        damp = share * turn_exit_damp(CS.vEgo, CS.steeringAngleDeg, CS.steeringRateDeg, angle_steers_des, params.angleOffsetDeg)
      if self.low_speed_push_car:
        # on top of the PID, not in its error, so that nothing of it goes into the integrator. Only
        # what still fits under the limit counts, in over time, out at once, from nothing after the driver
        more = (float(np.clip(steer - self.pid.k_p * push_error, -self.steer_max, self.steer_max)) - steer) * push_fade
        if easing:   # takes the PID's command down to nothing at most, with the damping in it too, and not the damping itself
          held = min(abs(steer), abs(steer - damp)) if steer * (steer - damp) > 0.0 else 0.0
          more = math.copysign(min(abs(more), held), more) if more * steer < 0.0 else 0.0
        same_way = more * self.low_speed_push > 0.0 or self.low_speed_push == 0.0
        if CS.steeringPressed or not math.isfinite(more) or not same_way:
          self.low_speed_push = 0.0
        else:
          step = (LOW_SPEED_EASE_IN if easing else LOW_SPEED_PUSH_IN) * DT_CTRL
          self.low_speed_push = math.copysign(min(abs(more), abs(self.low_speed_push) + step), more)
        steer += self.low_speed_push
        gathered = hold_toward * self.low_speed_hold + hold_step * DT_CTRL   # one for the other side is gone at once
        room = self.steer_max - max(0.0, hold_toward * steer)
        self.low_speed_hold = 0.0 if CS.steeringPressed else hold_toward * max(0.0, min(gathered, hold_most, room))
        steer += self.low_speed_hold
      if share > 0.0:
        steer = float(np.clip(steer - damp, -self.steer_max, self.steer_max))
      if self.turn_exit_ease_car:
        steer += self.curve_free_part(CS, VM, steer, desired_lateral_accel, actual_lateral_accel)
      full = steer
      if self.turn_exit_ease_car:   # last, on the finished command: nothing before it knows of it
        planned = self.planned_angles(CS, VM, params.roll, model_data)
        steer *= self.turn_exit_left(CS, steer, angle_steers_des, params.angleOffsetDeg, share, planned)
      pid_log.output = float(steer)   # output + (p + i + d + f): the damping, low_speed_push and _hold (when not clipped) and turn_exit_left
      pid_log.actualLateralAccel = float(actual_lateral_accel)
      pid_log.desiredLateralAccel = float(desired_lateral_accel)
      # the command with the damping (the same value as before whenever that is off), before turn_exit_left
      pid_log.saturated = bool(self._check_saturation(self.steer_max - abs(full) < 1e-3, CS, steer_limited_by_controls, curvature_limited))
      #if nn_log is not None:
      #  pid_log.nnLog = nn_log

    # TODO left is positive in this convention
    return steer, angle_steers_des, pid_log
