#!/usr/bin/env python3
"""GM body outputs over the Bluetooth OBD dongle (mapped on the Traverse). Several jobs share the one dongle link:

- pocket lamps (ObdPocketLight): keep the door-pocket and storage lamps at full brightness onroad.
- turn-signal hold (ObdTurnSignalHold): while openpilot changes lanes, keep that side's turn lamps flashing after the
  driver's lever stops (one-touch flashes end, lever released) until the change is done.
- night mode (ObdNightMode, cleared when the car goes offroad): both front turn lamps lit steadily, handed back to the
  BCM whenever the driver's lever or the hazards flash them; during a turn-signal hold the other front lamp stays lit.
- lamp test (ObdLampTest, cleared when the car goes offroad): one bit of CPID 02's middle pair (bytes 2-3) held lit, to
  tell apart the high beam, the upper brake lamp and the reverse lamps that `02 0000FFFF00` lit together. Only in P at a
  standstill with the lever and the hazards off (the brake and reverse lamps must not light while driving).
- high-beam buttons (ObdHighBeamButton): a Carrot web press flashes the high beam five times fast (CPID 02 middle-pair
  bit 0x02); ObdHighBeamLamp (cleared on every on/off of the car) holds it lit, carried in every CPID 02 frame.
- hazard button (ObdTurnButtons + ObdHazardLamp, cleared on every on/off of the car): a Carrot web press flashes all four
  turn lamps at the flasher's rhythm (CPID 02 0xF0) until pressed again; the driver's lever or the car's own hazards take
  the lamps back while on, and it wins over a lane-change hold. The BCM does not know, so by itself the cluster shows no
  telltale: b1_alerts shows it from this status file ("turn", "flash"). Lamps and cluster always go together (AGENTS.md).
- reverse lamps (ObdReverseLamp, cleared on every on/off of the car): CPID 2A held lit in any gear, moving or not (to see
  behind in the dark); with ObdReverseButton a Carrot web press flashes them five times fast.
- loading light (ObdTrunkLight): the same reverse lamps while the trunk is open in the dark, in P at a standstill. b1_remote
  hears the trunk and the outside light on the low-speed CAN and asks through b1_parked.ASK; with the ignition off it
  lights them itself over its own link.
- light show (ObdLightShow, turns itself off when done): about 19 s of the mapped lamps switched one by one (SHOW_TIMELINE),
  in P at a standstill only, then AE 00 hands every lamp back.
- windows, sunroof and horn for the phone app: while this process has the link, b1_remote asks here (BODY_PATH) instead
  of opening its own. One frame, held for its time, let go with its own mask 0 so the lamps stay lit; AE 00 follows at
  the next moment no lamp flashes (in P with the pocket lamps lit: once those go off, or the car leaves P). One request is sent at most once, and never after its deadline.

ObdControl (on by default) is the master switch: off, every job above counts as off (the settings keep their values),
what is lit is handed back, and the dongle is let go so a phone or a Mac can use it.

The Traverse BCM (diagnostic id 0x241, answers on 0x641) takes GMLAN DeviceControl ($AE) without security access, through
the iCarPro (Vgate ELM327 v2.3) dongle in the OBD port. CPID 1B with FF in all five control bytes lights the door-pocket and
storage lamps at full brightness. CPID 02 drives the exterior turn lamps: byte0 picks the lamps held (0x10 front left,
0x20 rear left, 0x40 front right, 0x80 rear right), byte1 lights them, and with no lamp picked the BCM drives them itself
(`02 00FFFFFFFF` lit nothing). Found 2026-12-13, see docs/user/ko/settings.md "OBD 제어". A turn lamp driven this way
shows nothing on the cluster and leaves the BCM turn-signal state (0x140) alone, so carState never sees it and it cannot
feed back into the lane change. The flash rhythm is made here, one request per edge. The outputs were mapped on the
Traverse; the user tried the same requests on six other Chevrolets on 2026-12-16 and they worked there too, so every GM
platform gets them (is_gm) and nothing is lit on another brand (releasing a marker left behind is still done anywhere).

An output the BCM is told to drive stays latched: it does not time out when the tester goes quiet (checked in the car on
2026-12-13). So this process turns the lamps off itself (OFF, then end of device control, both confirmed by the BCM) when the
car goes offroad, when the setting is turned off, and on its own start when a crash or reboot left them lit and they should
not be. LIT_PATH marks "lit and not yet confirmed off": it is written (and read back) before the first ON goes out and removed
only after both confirmations. TURN_PATH does the same for a turn lamp: written before the first ON of a hold, removed after
the confirmed release that ends it. They are plain files, not Params, so a settings backup restore cannot clear them.
While requests keep coming, though, the BCM let an output go every few seconds unless TesterPresent came too (12/14, see
TESTER_S): 3E goes out while something we want kept is held.

The dongle takes one classic Bluetooth (RFCOMM) client at a time, so the link is held only while there is something to do
(for the turn-signal hold: the whole drive, a connect takes seconds). Only the requests below can be sent, and only to the BCM.
"""
import fcntl
import functools
import json
import os
import re
import select
import signal
import socket
import time
from contextlib import suppress

from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.carrot.b1_parked import ASK as LOAD_PATH, ASK_FRESH_S as LOAD_FRESH_S, fresh
from openpilot.selfdrive.carrot.b1_remote import MOVES
from openpilot.selfdrive.carrot.pass_conditions import OBD_STATUS, current_highway

BCM_TX, BCM_RX = 0x241, 0x641
RFCOMM_CHANNEL = 1
POCKET_ON = "AE1BFFFFFFFFFF"
POCKET_OFF = "AE1B0000000000"
END_CONTROL = "AE00"   # GMLAN: device control ends, the BCM drives its outputs itself again
TESTER_PRESENT = "3E"  # GMLAN TesterPresent (the BCM answers 7E): keeps its device control alive, see TESTER_S
SIDE_BITS = {"left": 0x30, "right": 0xC0, "hazard": 0xF0}   # CPID 02 lamp bits: front + rear of one side, or all four
FRONT_BITS = {"left": 0x10, "right": 0x40}
NIGHT_BITS = 0x50                           # both front lamps
# ObdLampTest value -> CPID 02 middle-pair bits: 1-8 one bit each (0x01 .. 0x80), 9 all of them
LAMP_TEST_BITS = (0, 0x01, 0x02, 0x04, 0x08, 0x10, 0x20, 0x40, 0x80, 0xFF)


def turn_frame(bits, test=0):
  """CPID 02 request holding and lighting exactly `bits` (turn lamps, bytes 0-1) and `test` (middle pair, bytes 2-3);
  every other output of the CPID stays with the BCM."""
  return f"AE02{bits:02X}{bits:02X}{test:02X}{test:02X}00"


TURN_ON = {side: turn_frame(b) for side, b in SIDE_BITS.items()}   # AE023030000000 / AE02C0C0000000
TURN_RELEASE = turn_frame(0)   # no turn lamp held: the BCM drives them again (lever, hazards)
NIGHT_ON = turn_frame(NIGHT_BITS)
# night mode during a hold: flashing side lit plus the other front lamp, then the other front lamp alone
TURN_FRAMES = tuple(turn_frame(b) for b in (0x30, 0xC0, 0x50, 0x70, 0xD0, 0x10, 0x40, 0xF0))
# lamp test: one middle-pair bit (or all), alone or with night mode's front lamps
TEST_FRAMES = tuple(turn_frame(n, b) for n in (0, NIGHT_BITS) for b in LAMP_TEST_BITS[1:])
HIGH_BEAM_BIT = 0x02        # CPID 02 middle pair: the high beam (12/14 in the car with ObdLampTest; lit only while the
                            # headlights are on, and the cluster shows no high-beam telltale)
BEAM_FRAMES = tuple(turn_frame(n, HIGH_BEAM_BIT) for n in (0, NIGHT_BITS))
# the high beam held (ObdHighBeamLamp) rides along in the turn-lamp frames
HOLD_FRAMES = tuple(turn_frame(b, HIGH_BEAM_BIT) for b in (0x30, 0xC0, 0x50, 0x70, 0xD0, 0x10, 0x40, 0xF0))


def _off(frame):
  """The same CPID with every control byte 0: nothing held, the BCM drives those outputs itself again."""
  return frame[:4] + "0" * (len(frame) - 4)


# Light show (ObdLightShow, P at a standstill only): the Traverse BCM outputs the user lit one at a time in the car on
# 12/12-13 (notes in traverse-obd mac/panel_config.json), each with the frame seen to light it and let go with its mask 0.
# Nothing else of those CPIDs is sent: 74's other bits switch the surround-view camera, and the window, lock, horn,
# wiper, seat-heater and transport-mode CPIDs are left out altogether.
FL, RL, FR, RR = 0x10, 0x20, 0x40, 0x80   # CPID 02 turn lamps
SHOW_TAIL = "AE07FFFFFFFFFF"         # tail lamps
SHOW_TAIL_LEFT = "AE07FFFF000000"    # left tail lamp with the left lower DRL
SHOW_PLATE = "AE0FFFFF000000"        # licence-plate lamp
SHOW_BRAKE_UPPER = "AE0F0000FFFF00"  # rear brake lamps, upper left and right
SHOW_BRAKE = "AE0FFFFFFFFFFF"        # brake lamps with the centre high-mount lamp
SHOW_REVERSE = "AE2AFFFFFFFFFF"      # reverse lamps
SHOW_DRL_RIGHT = "AE31FFFFFFFFFF"    # right front upper DRL, bright
SHOW_DRL_LOW = "AE740808"            # front lower DRLs
SHOW_DOME = "AE08FFFF000000"         # roof lamp
SHOW_POCKET = POCKET_ON              # door-pocket and storage lamps
SHOW_TRUNK = "AE1CFFFF000000"        # cargo-area lamp
SHOW_START = "AE39FFFFFFFFFF"        # start-button lights


SHOW_BEAT_S = 0.2   # one frame a beat: a request takes ~0.17 s, about all one link carries (12/13 "Christmas": 5.5/s)
SHOW_MID_HB = HIGH_BEAM_BIT   # CPID 02 middle pair 0x02: the high beam (only while the headlights are on)
SHOW_MID_REAR = 0xFF          # CPID 02 middle pair 0xFF: high beam + upper brake lamps + reverse lamps (12/13 in the car)


def _show_timeline():
  """(seconds from the start, frame), one frame every SHOW_BEAT_S for about 19 s: the turn lamps, the high beam, the upper
  brake and reverse lamps change together in CPID 02 frames, fast and in many combinations, between flashes of the tail,
  brake and DRL lamps; the interior glows meanwhile. Every CPID ends let go (its mask 0), then AE 00."""
  t = turn_frame
  HB, RE = SHOW_MID_HB, SHOW_MID_REAR
  L, R, F, B = FL | RL, FR | RR, FL | FR, RL | RR
  X1, X2, ALL = FL | RR, FR | RL, FL | RL | FR | RR
  seq = [
    # wake (2 s): the interior comes on between flashes of everything outside
    SHOW_DOME, t(ALL, RE), SHOW_TAIL, SHOW_POCKET, t(0), SHOW_TRUNK, t(ALL, HB), SHOW_START, SHOW_DRL_LOW, t(0),
  ]
  # ping-pong (3 s): left with the high beam, right with the rear lamps
  seq += [t(L, HB) if i % 2 == 0 else t(R, RE) for i in range(15)]
  # spin (3 s): round the car twice clockwise, then back the other way, the rear lamps on the rear beats
  ring = (FL, FR, RR, RL)
  seq += [t(b, RE if b & B else 0) for b in ring * 2]
  seq += [t(b | ring[(i + 2) % 4], HB) for i, b in enumerate(reversed(ring * 2))][:7]
  # rear strobe (3 s): the brake lamps and the rear of CPID 02 take turns with the front
  seq += [t(B, RE), SHOW_BRAKE, t(F, HB), _off(SHOW_BRAKE)] * 3 + [t(B, RE), SHOW_REVERSE, t(0)]
  # diagonals (2 s)
  seq += [t(X1, HB) if i % 2 == 0 else t(X2, RE) for i in range(10)]
  # chaos (3.2 s): combinations with the tail, DRL and brake lamps flicking in between
  seq += [t(X1, RE), _off(SHOW_TAIL), t(F, 0), SHOW_DRL_RIGHT, t(B, HB), SHOW_TAIL, t(ALL, 0), _off(SHOW_REVERSE),
          t(L, RE), SHOW_BRAKE_UPPER, t(R, HB), _off(SHOW_DRL_RIGHT), t(0, RE), SHOW_PLATE, t(X2, HB), SHOW_DRL_RIGHT]
  # finale (1.6 s): everything strobing
  seq += [t(ALL, RE) if i % 2 == 0 else t(0) for i in range(8)]
  # blackout (1.8 s): everything lit, then out one after another, the turn lamps last
  seq += [t(ALL, RE), _off(SHOW_DRL_RIGHT), _off(SHOW_BRAKE), _off(SHOW_TAIL), _off(SHOW_DRL_LOW), _off(SHOW_START),
          _off(SHOW_TRUNK), _off(SHOW_POCKET), _off(SHOW_DOME), _off(SHOW_REVERSE), t(0)]
  return tuple((round(i * SHOW_BEAT_S, 2), f) for i, f in enumerate(seq))


SHOW_TIMELINE = _show_timeline()
REVERSE_ON = SHOW_REVERSE   # ObdReverseLamp: the reverse lamps held lit, any gear
REVERSE_OFF = _off(REVERSE_ON)   # the reverse blink's OFF (mask 0): dark between flashes; the hand-back is still AE 00
SHOW_LEN_S = round(SHOW_TIMELINE[-1][0] + 0.4, 2)   # the show's end (AE 00 hands everything back), just after its last frame
SHOW_LOOP_S = 0.01            # the loop's pause while a show (or a fast blink) plays: a frame every beat, not one every
                              # beat + FAST_LOOP_S
SHOW_START_WAIT_S = 15.0      # a show asked for and not started this long after (no dongle, not parked): dropped
SHOW_INPUT_MAX_AGE_S = 0.15   # carState older than this stops the show (100 Hz; a loop with a request takes ~0.22 s and
                              # reads the newest message at its start): no new lamp lights on a P read before a shift
SHOW_FRAMES = tuple(dict.fromkeys(f for _, f in SHOW_TIMELINE))
ROOF_READ = "2290E01"         # sunroof position (6290E0xx, 00 closed): a read, nothing moves
BODY_FRAMES = tuple(dict.fromkeys(g for f, _, _ in MOVES.values() for g in (f, _off(f))))
REQUESTS = tuple(dict.fromkeys((POCKET_ON, POCKET_OFF, END_CONTROL, TESTER_PRESENT, *TURN_FRAMES, *TEST_FRAMES,
                                *BEAM_FRAMES, *HOLD_FRAMES, TURN_RELEASE, REVERSE_ON, REVERSE_OFF, *SHOW_FRAMES,
                                ROOF_READ, *BODY_FRAMES)))
# Adapter settings only; none of them puts a frame on the bus. ATRV reads the supply voltage (keeps the link busy).
INIT = ("ATE0", "ATL0", "ATS0", "ATH0", "ATSP6", "ATCAF1", "ATST19", "ATAT1", f"ATSH{BCM_TX:03X}", f"ATCRA{BCM_RX:03X}")
AT_COMMANDS = ("ATZ", *INIT, "ATRV")
BUS_ERRORS = ("CANERROR", "BUSERROR", "BUSBUSY", "RXERROR", "DATAERROR", "FBERROR", "BUFFERFULL", "STOPPED", "?")
BUSY = "7FAE78"
ADDRESS = re.compile(r"^[0-9A-F]{2}(:[0-9A-F]{2}){5}$")

LOOP_S = 1.0
FAST_LOOP_S = 0.05          # while the turn-signal hold is on (modelV2 runs at 20 Hz)
STOP_BUDGET_S = 1.5         # the hand-back's requests on exit, from the stop signal: manager kills 5 s after it, the
                            # last write may run its 1 s past this and closing a BLE link its 2 s Disconnect on top
PARAMS_S = 1.0              # settings and IsOnroad are read at most this often
KEEPALIVE_S = 10.0          # the RFCOMM link to this dongle idled out after 40-80 s on the Mac
REFRESH_S = 2.0             # resend ON this often while it should be lit: 12/14 in the car night mode and the pocket
                            # lamps went dark between the old 60 s resends while the Mac panel's 2 s resends kept them.
                            # Still resent with TesterPresent going: it lights them again if the BCM took them back anyway
TESTER_S = 1.5              # TesterPresent this often while the BCM holds an output we want (with the 1 s loop and the
                            # round trips about every 2.3 s; 1.5 s while turn lamps or night mode run the fast loop). 12/14 in the car, ON resent every 2 s alone: the pocket
                            # lamps went dark ~1 s every ~6 s, and every 7-13 s the BCM answered 7F AE 78 first (taking
                            # them up again); one ON, then 3E every 2 s: lit all along, every 3E answered 7E. So while
                            # requests keep coming the BCM lets device control go unless 3E comes too (12/13, with
                            # nothing sent at all, they stayed lit: when exactly it lets go is not pinned down). The
                            # multipack sends 3E every 2 s too
TESTER_GAP_S = 0.15         # during a lane-change flash, TesterPresent goes out in a lit phase with this much or more
                            # left before the next edge (one request takes ~0.17 s over Bluetooth, the loop 0.05 s: the
                            # first free step of a 0.40 s ON has ~0.18 s left, of a 0.35 s OFF ~0.13 s), so that edge
                            # comes at most ~0.05 s late
TESTER_LATE_S = 2.0         # ... or in any lit phase once it is this overdue (the BCM waited ~5 s): an ON a little longer
RETRY_S = 15.0              # next connect attempt after a failure (the dongle may be held by another tool)
BUSY_BACKOFF_S = 30.0       # the BCM answered 7F AE 78 (busy) only: leave the pocket lamps alone for a while
RELEASE_GIVE_UP_S = 600.0   # offroad, keep trying to turn the lamps off this long (the dongle sleeps once the car is off)
BLINK_ON_S = 0.40           # stock Traverse flasher: lamp lit ~0.4 s per flash (0x106 phase bits over 30 drives)
BLINK_OFF_S = 0.35          # ~80 flashes a minute; one request takes ~0.17 s over Bluetooth
BLINK_CATCH_S = 0.2         # an edge up to this late does not move the ones after it: the Carrot-B1 board keeps the same beat
BLINK_COMMIT_S = 0.08       # a hold that ends this shortly before a flash has that one too: the board could not be told in time
TURN_WAIT_S = 1.0           # answer wait for a turn-lamp request (the BCM itself answers in ~30 ms)
HAZARD_GAP_S = TESTER_GAP_S  # the web hazards: another lamp's request goes between their edges this far or more from the
                            # next, as TesterPresent does (a lit phase's first free step has ~0.18 s left with a 0.17 s
                            # round trip): that edge comes at most ~0.05 s late, and nothing waits for the hazards to end
HAZARD_KEEP_S = 8.0         # ... but lamps already lit are resent this much later than REFRESH_S while the hazards flash:
                            # TesterPresent keeps them, and one resend between two edges held a flash lit 0.6 s instead of
                            # 0.4 s (12/23 in the car: the hazards stuttered, left and right, which wait, did not)
TESTER_FLASH_S = 1.2        # while a lane change flashes left or right, TesterPresent waits this much longer than TESTER_S:
                            # most holds are over by then, so nothing goes between their edges (12/23 on the road: lit
                            # phases of 0.5-0.6 s among the 0.4 s ones). At most ~4.2 s apart (TESTER_LATE_S); the BCM waited ~5 s
# The driver's one-touch signal (three flashes) reads on for 2.25-2.28 s, and its last dark phase is over the moment it
# reads off: that is when the held flash has to light. 12/23 on the road it came 0.1-0.45 s after that (dark 0.4-0.8 s
# instead of 0.4 s), later when a pocket-lamp resend or TesterPresent was under way.
ARM_TESTER_S = 1.4          # one TesterPresent this long into the lever's signal ...
ARM_QUIET_S = (1.7, 2.6)    # ... and from here to here nothing else goes to the dongle: it is free for the first flash
# A lever that was latched goes off anywhere in the beat, mostly while the lamps are dark (11 of 14 on the road): the held
# flash waits for the stock flasher's next beat instead of lighting 0.1 s after the last flash.
ONE_TOUCH_S = (2.2, 2.4)    # a signal this long was a one-touch one: over with its beat, whatever the beat's count says
LEVER_BEAT_S = 0.75         # the stock flasher's beat, counted from the lever coming on (23 signals: 0.7504 s, 22 s long ones too)
LEVER_BEAT_LATE_S = 0.15    # seen off this little into a beat (a one-touch signal: 0-0.03 s): the flash goes at once
ARM_FREE_S = 0.2            # with the lever latched, other requests start only this early in a beat, over before the next
TURN_RETRY_S = 0.3          # an unconfirmed release during a hold goes out again this soon
TURN_END_RETRY_S = 1.0      # an unconfirmed release ending a hold goes out again this often
TURN_RECONNECT_S = 2.0      # link lost onroad while a turn lamp may be held: connect again this soon
TURN_END_FORCE_TRIES = 3    # release / hand-back refused this often in a row: end device control for everything anyway
INPUT_MAX_AGE_S = 0.5       # modelV2 / carState older than this: no hold
BEAM_FLASHES = 5            # one press of the Carrot web high-beam blink button flashes the high beam this often
BEAM_ON_S = 0.10            # lit per flash, fast: an edge also waits for the request before it (~0.1-0.17 s each), and
BEAM_OFF_S = 0.10           # the loop pauses only SHOW_LOOP_S while it blinks
REV_FLASHES = 5             # one press of the Carrot web reverse blink button flashes the reverse lamps this often
REV_ON_S = 0.10
REV_OFF_S = 0.10
BEAM_PRESS_MAX_AGE_S = 2.0  # a press not started within this long is dropped (no link, lever, hazards, lane change)
BEAM_CLOCK_SLACK_S = 0.05   # a press stamped this little after the moment it is read still counts (read vs write race)
STATE_DIR = "/data/obd_control"
LIT_PATH = STATE_DIR + "/pocket_lit"
TURN_PATH = STATE_DIR + "/turn_held"
ADDRESS_PATH = STATE_DIR + "/dongle_address"
STATUS_PATH = OBD_STATUS
BEAM_PATH = "/dev/shm/obd-high-beam"   # carrot_server writes time.monotonic() of a high-beam button press here
REV_BLINK_PATH = "/dev/shm/obd-reverse-blink"   # the same for a reverse blink button press
HB_LAMP_PATH = "/dev/shm/obd-high-beam-lamp"   # carrot_server writes the time of every switch-on of the held high beam
BODY_PATH = "/dev/shm/obd-body"                 # b1_remote: {"id", "command", "until"} (time.monotonic)
BODY_RESULT_PATH = "/dev/shm/obd-body-result"   # answered here: {"id", "state", "roof"}, "sending" before the frame goes
CHECK_PATH = "/dev/shm/obd-signal-check"         # carrot_server: {"id", "side", "at"} (time.monotonic), the settings page's
CHECK_RESULT_PATH = "/dev/shm/obd-signal-check-result"   # turn-signal test; answered here: {"id", "state"}
CHECK_FLASHES = 4             # one test flashes the side this often; the cluster follows through the status file
CHECK_WAIT_S = 25.0           # a test that has not lit this long after the press is dropped (the dongle connects first)
CHECK_MAX_S = 8.0             # ... and one that has not finished this long after its first flash
LENT_PATH = "/dev/shm/hl-pedal-cal"   # see lent()
LENT_S = 10.0
SHOW_PATH = STATE_DIR + "/light_show"   # outputs beyond CPID 02 and the pocket lamps may be lit (the light show, the
                                        # reverse lamps): the hand-back is AE 00, not a mask

# Same rule as the Hyundai cluster hold (opendbc hyundaicanfd._blink_hold_change).
HOLD_CROSS_NEAR_M = 1.0       # the target-side line came this close to the car centre ...
HOLD_CROSS_JUMP_M = 1.5       # ... then moved this far away again: the model relabelled it, the centre is across
HOLD_RELEASE_PROGRESS = 0.6   # release once the car centre has moved this fraction of a lane width over
# A change openpilot let go of before the car was across (the driver's hand against it for a moment, or its end came
# early) while the car still goes over: the side flashes on to the same point (LaneChangeHold._drifting). GM only.
HOLD_DRIFT_MAX_S = 4.5        # at most this long after the change; the crossings came 2-3.5 s after it (2026-12-25)
HOLD_DRIFT_START_S = 2.5      # by now the car must have come ...
HOLD_DRIFT_START_M = 0.15     # ... this much closer to the line than at the change's end, else it stays in its lane
HOLD_DRIFT_BACK_M = 0.4       # the line is this much further away again than at its closest ...
HOLD_DRIFT_BACK_S = 0.5       # ... for this long: the car goes back (a relabelled line jumps further, in up to 0.4 s)
HOLD_DRIFT_NEAR_M = 0.8       # a change that ran to its end counts as not across only this close to the line ...
HOLD_DRIFT_OFFSET_M = 1.0     # ... with the other line this much further away
TRAVERSE = "CHEVROLET_TRAVERSE"   # where the BCM outputs were mapped (2026-12-13/14)


@functools.cache
def _gm_models():
  from opendbc.car.gm.values import CAR
  return frozenset(str(c) for c in CAR)


def is_gm(model) -> bool:
  """Lighting is allowed on every GM platform: the requests were mapped on the Traverse and worked the same on the six
  other Chevrolets the user tried (2026-12-16)."""
  return bool(model) and str(model) in _gm_models()


class Stop(BaseException):
  """Raised from the SIGINT/SIGTERM handler so a Bluetooth connect in progress is cut short (manager waits 5 s).
  A BaseException, so no `except Exception` on the way swallows it."""


class ElmLink:
  """One connection to an ELM327 dongle, set up to talk to the BCM: an RFCOMM socket (classic Bluetooth) or a BLE GATT
  pair that behaves like one (obd_ble.GattSerial). Raises OSError when the dongle does not agree."""
  INIT = INIT
  ALLOWED = frozenset((*AT_COMMANDS, *REQUESTS))   # nothing else can be sent

  def __init__(self, sock, address=""):
    self.s = sock
    self.address = address
    self.pending = False   # a command was sent and its answer not read to the prompt: later answers cannot be trusted
    self.s.settimeout(0.05)
    reset = self.cmd("ATZ", 4.0)
    if not any("ELM" in line.upper() for line in reset):
      raise OSError(f"not an ELM327: {reset}")
    for c in self.INIT:
      if "OK" not in [line.upper() for line in self.cmd(c)]:
        raise OSError(f"ELM refused {c}")

  def connected(self):
    # Watch RFCOMM hangups between keepalives without sending another command.
    try:
      poller = select.poll()
      poller.register(self.s, select.POLLERR | select.POLLHUP | select.POLLNVAL)
      return not poller.poll(0)
    except (OSError, ValueError, TypeError):
      return False

  def _drain(self):
    self.s.settimeout(0.0)
    try:
      while True:
        try:
          chunk = self.s.recv(4096)
        except (socket.timeout, BlockingIOError):
          return
        if not chunk:
          raise OSError("ELM link closed")
    finally:
      self.s.settimeout(0.05)

  def cmd(self, text, wait=2.0):
    if text not in self.ALLOWED:
      raise ValueError(f"refused {text}")
    if self.pending:
      raise OSError("ELM link was interrupted mid-command")
    self._drain()   # a late answer to an earlier command must not be read as this one's
    self.pending = True
    buf, end = b"", time.monotonic() + wait   # one deadline for the write and the answer (a BLE write can take a while)
    self.s.sendall((text + "\r").encode())
    while not buf.rstrip().endswith(b">"):
      if time.monotonic() >= end:
        raise OSError(f"ELM gave no prompt for {text}")
      try:
        chunk = self.s.recv(4096)
      except socket.timeout:
        continue
      if not chunk:
        raise OSError("ELM link closed")
      buf += chunk
    if buf.count(b">") != 1:   # two answers in one read: cannot tell which belongs to this command
      raise OSError(f"ELM answer for {text} is ambiguous")
    self.pending = False
    text_out = buf.decode(errors="replace").replace(">", "").replace("\n", "\r")
    return [line.strip() for line in text_out.split("\r") if line.strip()]

  def request(self, payload, wait=2.0):
    """'ok' (the BCM confirmed and said nothing else), 'busy' (only 7F AE 78), 'refused' (another 7F AE), 'bus' (an adapter
    or CAN error) or 'none' (anything else, including no answer)."""
    lines = [line.replace(" ", "").upper() for line in self.cmd(payload, wait)]
    if any(err in line for line in lines for err in BUS_ERRORS):
      return "bus"
    confirm = "EE" + payload[2:4]
    if confirm in lines and all(line in (confirm, BUSY) for line in lines):
      return "ok"
    if lines and all(line == BUSY for line in lines):
      return "busy"
    if any(line.startswith("7FAE") for line in lines):
      return "refused"
    return "none"

  def close(self):
    try:
      self.s.close()
    except OSError:
      pass


def dongle_lock(path, *, exclusive):
  """The controller owns a shared lease for the lifetime of its link. Web setup never evicts it."""
  os.makedirs(os.path.dirname(path), exist_ok=True)
  lock = open(str(path) + ".lock", "a")
  try:
    fcntl.flock(lock, (fcntl.LOCK_EX if exclusive else fcntl.LOCK_SH) | fcntl.LOCK_NB)
  except BaseException:
    lock.close()
    raise
  return lock


def saved_address(path):
  try:
    with open(path) as f:
      addr = f.read(64).strip().upper()
  except (OSError, UnicodeError, ValueError):
    return None
  return addr if ADDRESS.fullmatch(addr) else None


def address_revision(path):
  try:
    st = os.stat(path)
    return st.st_ino, st.st_mtime_ns
  except OSError:
    return None


def rfcomm_connect(address, link=ElmLink):
  s = socket.socket(socket.AF_BLUETOOTH, socket.SOCK_STREAM, socket.BTPROTO_RFCOMM)
  try:
    s.settimeout(8)
    s.connect((address, RFCOMM_CHANNEL))
    return link(s, address)
  except BaseException:
    s.close()
    raise


def ble_connect(address, link=ElmLink):
  from openpilot.selfdrive.carrot import obd_ble   # jeepney: only when a BLE dongle is used
  serial = obd_ble.gatt_serial(address)
  try:
    return link(serial, address)
  except BaseException:
    serial.close()
    raise


def _connector(transport):
  return ble_connect if transport == "ble" else rfcomm_connect   # looked up per call (tests replace them)


def saved_transport(address_path, address):
  """How the dongle at address answered when it was registered: "ble" or "classic". The registration meta names the
  registered one ("transport") and keeps the one it replaced too ("transports"), so a replacement that stopped between
  writing the meta and the address file still connects the old dongle its own way. A registration from before BLE, or
  an address the meta does not name, is classic."""
  try:
    with open(address_path + ".json") as f:
      meta = json.loads(f.read(4096))
  except (OSError, ValueError, RecursionError):
    return "classic"
  if not isinstance(meta, dict):
    return "classic"
  if meta.get("address") == address:
    transport = meta.get("transport")
  else:
    known = meta.get("transports")
    transport = known.get(address) if isinstance(known, dict) else None
  return "ble" if transport == "ble" else "classic"


def dongle_connect(address, transport="classic", **link):
  return _connector(transport)(address, **link)


# The other transport is tried only with this much of the deadline left: an RFCOMM page and the ELM327 check take up to
# about 8 s, a BLE connect, GATT discovery and the check about 20 s (its one reconnect after a stalled discovery more).
PROBE_SECOND_MIN_S = {"classic": 10.0, "ble": 20.0}


def probe(address, first="classic", deadline=None, clock=time.monotonic):
  """Registration's check: the dongle answers the ELM327 adapter commands over `first`, else over the other transport
  (while at least its PROBE_SECOND_MIN_S of the deadline is left). Returns the transport that answered (the link is
  closed again); raises the last error when neither did."""
  order = [first, "ble" if first == "classic" else "classic"]
  error = None
  for transport in order:
    if error is not None and deadline is not None and deadline - clock() < PROBE_SECOND_MIN_S[transport]:
      break
    try:
      _connector(transport)(address).close()
      return transport
    except (OSError, ValueError) as e:
      error = e
  raise error


def car_model(params):
  from openpilot.cereal import car, messaging
  raw = params.get("CarParams")
  return str(messaging.log_from_bytes(raw, car.CarParams).carFingerprint) if raw else ""


def _write_file(path, text):
  os.makedirs(os.path.dirname(path), exist_ok=True)
  tmp = path + ".tmp"
  with open(tmp, "w") as f:
    f.write(text)
    f.flush()
    os.fsync(f.fileno())
  os.replace(tmp, path)
  _sync_dir(path)


def _sync_dir(path):
  fd = os.open(os.path.dirname(path), os.O_RDONLY)
  try:
    os.fsync(fd)   # the rename / unlink itself survives a power cut
  finally:
    os.close(fd)


def _read_marker(path):
  """None when no marker is there, else the address of the dongle it names ("" if unreadable)."""
  if not os.path.lexists(path):
    return None
  try:
    with open(path) as f:
      addr = f.read().strip().upper()
  except (OSError, UnicodeDecodeError, ValueError):
    return ""
  return addr if ADDRESS.match(addr) else ""


def _set_marker(path, addr):
  """Record `addr` (or no marker, None) durably. True only when the file now says exactly that."""
  if addr is not None and _read_marker(path) == addr:
    return True   # already on disk (the pocket lamps are resent every REFRESH_S: no write and fsync for each)
  try:
    if addr is not None:
      _write_file(path, addr + "\n")
    elif os.path.lexists(path):
      os.remove(path)
      _sync_dir(path)
  except OSError as e:
    cloudlog.error(f"obd_control: marker write failed: {e}")
  return _read_marker(path) == addr


def lamps_known(cs):
  """carState has a fresh BCM lamp frame (0x140: lever and hazard state). Without one, a missing hazard reads False."""
  return cs is not None and bool(getattr(getattr(cs, "exteriorLamps", None), "valid", False))


def driver_signal(cs):
  """The driver's lever or the hazards are on, or that is unknown: the BCM must drive the turn lamps."""
  return not lamps_known(cs) or bool(cs.leftBlinker or cs.rightBlinker or getattr(cs, "hazardLights", False))


def lever_side(cs):
  """The side the driver's lever flashes, None with the hazards on or when it is unknown."""
  if not lamps_known(cs) or getattr(cs, "hazardLights", False) or bool(cs.leftBlinker) == bool(cs.rightBlinker):
    return None
  return "left" if cs.leftBlinker else "right"


def parked(cs):
  """Fresh carState says P and stopped (the lamp test lights brake and reverse lamps: never while driving)."""
  return cs is not None and str(getattr(cs, "gearShifter", "")) == "park" and bool(getattr(cs, "standstill", False))


def _param_bool(params, key) -> bool:
  """A setting newer than the Params build (deployed without the reboot that rebuilds it) reads as off."""
  try:
    return bool(params.get_bool(key))
  except Exception:
    return False


def lent(path=LENT_PATH) -> bool:
  """Carrot Web's pedal calibration needs the dongle for itself: it writes the time (monotonic) there every second or so."""
  try:
    with open(path) as f:
      return 0 <= time.monotonic() - float(f.read()) < LENT_S
  except (OSError, ValueError):
    return False


def control_on(params) -> bool:
  """ObdControl, the master switch. A build whose Params does not know the key yet (deployed without the reboot that
  rebuilds it) reads it as on, the behaviour from before the switch. Off while the pedal calibration needs the dongle."""
  if lent():
    return False
  try:
    return bool(params.get_bool("ObdControl"))
  except Exception:
    return True


def lamp_test_bits(params):
  """Middle-pair bits the ObdLampTest setting asks for (0: off or out of range)."""
  try:
    v = int(params.get_int("ObdLampTest"))
  except (TypeError, ValueError, AttributeError):
    return 0
  return LAMP_TEST_BITS[v] if 0 < v < len(LAMP_TEST_BITS) else 0


def signal_check(path=CHECK_PATH, now=time.monotonic):
  """The turn-signal test asked for on the settings page and still young enough to start, or None."""
  try:
    with open(path) as f:
      m = json.load(f)
    m = {"id": str(m["id"]), "side": str(m["side"]), "at": float(m["at"])}
  except (OSError, ValueError, KeyError, TypeError):
    return None
  return m if m["side"] in SIDE_BITS and -BEAM_CLOCK_SLACK_S <= now() - m["at"] < CHECK_WAIT_S else None


class LaneChangeHold:
  """The side whose turn lamps openpilot's lane change should keep flashing: 'left', 'right' or None.

  Same rule as the Hyundai cluster hold (hyundaicanfd._blink_hold_side): DesireHelper's request
  (modelV2.meta.laneChangeBlinkerHold: a lever-requested change waiting, or a next change queued) wins; otherwise the
  confirmed change (desire laneChangeLeft/Right = laneChangeStarting + laneChangeFinishing) holds until the model's lane
  lines show the car centre 60 % of a lane width over from where it started, i.e. 0.1 lane width past the crossed line
  (laneChangeFinishing lasts 2-3 s past that), or to the end of the desire when no crossing is seen. Nothing while the
  driver's lever (BCM) flashes a lamp itself or the hazards are on, or when the model or carState is missing or stale;
  a gap in the input does not forget a crossing already seen for this change, but a starting phase seen after a
  finishing one is a new change.

  Beyond the Hyundai rule: a change that ended before that point holds on while the lane lines show the car still going
  over (_drifting). A hand that only rests on the wheel ends a change within its first 2 s, and the lamps then stopped
  after the lever's own three flashes, 1.5-2.4 s before the car crossed the line (three of eight on 2026-12-25).
  """

  def __init__(self):
    self.reset()

  def reset(self):
    self.side, self.crossed, self.released, self.y_min, self.finishing = None, False, False, None, False
    self.drift = None     # the change is over, the car still goes over: when it ended, the line's distance then
    self.back = None      # ... and since when the car has been going back
    self.waiting = None   # the side to take over the moment the driver's lever, on for it now, goes off
    self.own = False      # the side is the model's own move, asked for by nobody
    return None

  def update(self, md, cs, t=None):
    """`t`: the caller's clock (s). Without it a change never holds on past its end."""
    self.waiting, self.own = None, False
    if md is None or cs is None:
      return None
    requested = str(md.meta.laneChangeBlinkerHold)
    change = self._change(md, cs, t)
    if self.drift is not None and requested in ("left", "right") and requested != change:
      self.reset()   # the next change goes the other way
    side = requested if requested in ("left", "right") else change
    # The driving model moves over on its own (desire_lib/model_lane_move.py). What was asked for goes first, but not a change that is over.
    own = str(getattr(md.meta, "modelLaneChange", "none"))
    if own in ("left", "right") and (side is None or (self.drift is not None and requested not in ("left", "right") and own != side)):
      self.reset()
      side, self.own = own, True
    if driver_signal(cs):
      self.waiting = side if side is not None and side == lever_side(cs) else None
      return None   # the BCM is flashing lamps for the driver (or the lamp frame is stale): leave them to it
    return side

  def _change(self, md, cs, t):
    desire = str(md.meta.desire)
    side = {"laneChangeLeft": "left", "laneChangeRight": "right"}.get(desire)
    phase = str(getattr(md.meta, "laneChangeState", ""))
    if side is None and self.side is not None and (desire == "none" or desire.endswith(self.side.capitalize())) and \
        self._drifting(md, cs, t):
      return self.side   # (slowing down on the way makes it a turn to the same side)
    if side != self.side or self.drift is not None or (self.finishing and phase == "laneChangeStarting"):
      self.reset()   # a new change (a starting phase after a finishing one means an input gap hid the end between)
      self.side = side
    self.finishing = self.finishing or phase == "laneChangeFinishing"
    if side is None or self.released:
      return None
    self._follow(self._lines(md))
    return None if self.released else side

  def _lines(self, md):
    """How far the car centre is from the line it goes over and from the other one (m), None without lane lines."""
    lines = md.laneLines
    if len(lines) < 3 or not len(lines[1].y) or not len(lines[2].y):
      return None
    target, other = (1, 2) if self.side == "left" else (2, 1)
    return abs(float(lines[target].y[0])), abs(float(lines[other].y[0]))

  def _follow(self, lines):
    if lines is None:
      return
    y_target, y_other = lines
    # The relabel is spread over 2-3 model frames, so compare with the closest approach, not the previous frame.
    self.y_min = y_target if self.y_min is None else min(self.y_min, y_target)
    if not self.crossed and self.y_min < HOLD_CROSS_NEAR_M and y_target - self.y_min > HOLD_CROSS_JUMP_M:
      self.crossed = True
    if self.crossed and y_other >= (HOLD_RELEASE_PROGRESS - 0.5) * (y_target + y_other):
      self.released = True

  def _drifting(self, md, cs, t):
    """openpilot is done with the change; the car is not across yet and still goes there. The driver's hand against the
    wheel ends the change but often not the move, so only the lane lines tell: no line, no hold. Over at once when a
    blind-spot signal turned the change back, at a standstill, or with the lever to the other side or the hazards on."""
    lines = self._lines(md)
    lever = lever_side(cs)
    if (t is None or lines is None or self.released or getattr(cs, "standstill", False) or
        str(getattr(md.meta, "laneChangeBsmAbort", "none")) == self.side or
        (lamps_known(cs) and driver_signal(cs) and lever != self.side)):
      return False
    y_target, y_other = lines
    if self.drift is None:
      if self.finishing and not (y_target < HOLD_DRIFT_NEAR_M and y_other - y_target > HOLD_DRIFT_OFFSET_M):
        return False   # it ran to its end and the car is in the new lane (or never left the old one)
      self.drift = (t, y_target)
      cloudlog.info(f"obd_control: lane change {self.side} over before the line ({y_target:.1f} m away): holding on")
    self._follow(lines)
    since, y_end = self.drift
    if not self.crossed:
      self.back = (self.back or t) if y_target > self.y_min + HOLD_DRIFT_BACK_M else None
      if self.back is not None and t - self.back >= HOLD_DRIFT_BACK_S:
        return False
      if t - since >= HOLD_DRIFT_START_S and self.y_min > y_end - HOLD_DRIFT_START_M:
        return False
    return not self.released and t - since < HOLD_DRIFT_MAX_S


class ObdControl:
  def __init__(self, params, connect=None, model=None, now=time.monotonic,
               lit_path=LIT_PATH, address_path=ADDRESS_PATH, status_path=STATUS_PATH, turn_path=TURN_PATH,
               beam_path=BEAM_PATH, show_path=SHOW_PATH, rev_blink_path=REV_BLINK_PATH, hb_lamp_path=HB_LAMP_PATH,
               body_path=BODY_PATH, body_result_path=BODY_RESULT_PATH, check_path=CHECK_PATH,
               check_result_path=CHECK_RESULT_PATH, load_path=LOAD_PATH):
    self.params = params
    # The registered dongle over the transport it answered on at registration (classic RFCOMM or BLE).
    self.connect = connect or (lambda addr: dongle_connect(addr, saved_transport(self.address_path, addr)))
    self.link_lock = None
    self.revision = None
    self.check_revision_at = 0.0
    self.model = model or (lambda: car_model(params))
    self.now = now
    self.lit_path, self.address_path, self.status_path, self.turn_path = lit_path, address_path, status_path, turn_path
    self.beam_path = beam_path
    self.show_path = show_path
    self.rev_blink_path = rev_blink_path
    self.hb_lamp_path = hb_lamp_path
    self.body_path, self.body_result_path = body_path, body_result_path
    self.check_path, self.check_result_path = check_path, check_result_path
    self.load_path = load_path
    self.check = None          # the settings page's turn-signal test: id, side, at, flashes sent / answered, first one's time
    self.check_seen = None
    self.link = None
    self.lit_addr = _read_marker(self.lit_path)   # set when a crash or a reboot left lamps lit: the dongle they were lit through
    self.lit = self.lit_addr is not None
    self.turn_addr = _read_marker(self.turn_path)   # the same for a turn lamp
    self.turn_held = self.turn_addr is not None
    show_addr = _read_marker(self.show_path)   # a light show was cut short: its lamps go back with AE 00
    if show_addr is not None and (not self.turn_held or not self.turn_addr):
      self.turn_addr, self.turn_held = show_addr, True   # (an unreadable turn marker does not hide a readable show one)
    self.show_owed = show_addr is not None   # a show's lamps may be lit: the hand-back is AE 00 alone, nothing first
    self.saved_addr = saved_address(self.address_path)
    self.turn_on = False       # the hold or night mode is on, onroad, on a GM car (needs carState, the fast loop)
    self.hold_on = self.night_on = False
    self.turn_session = False  # this process started the hold the turn marker is for, and it has not ended
    self.turn_side = None      # side being flashed now
    self.own_side = None       # ... for the model's own move: no request, and none has to wait for it (web_lane.read_turn_status)
    self.turn_ack_side = None  # side whose last turn-on frame the BCM answered positively (the web lane-change button
    self.turn_ack_mono = 0.0   # waits for one sent after its press: status turn_ack / turn_ack_mono)
    self.turn_night = False    # night mode lighting now
    self.turn_test = 0         # lamp-test bits lit now (middle pair)
    self.test_sent = 0         # lamp-test bits of a frame that went out with no confirmed AE 00 since
    self.turn_lit = False      # a turn-lamp frame went out and no release was confirmed since
    self.flash_lit = False     # the flashing side's lamps may be lit (a flash ON went out, no OFF confirmed since)
    self.flash_for = None      # what that ON was for: (side, whether nobody asked for it: own_side)
    self.flash_edge = None     # the phase of a flash edge whose request is on its way (_flash), else None
    self.beat = None           # when the lamps of the flash under way (or the next one) go on; None: out of its rhythm
    self.beat_new = False      # no flash of this side went out yet
    self.last_flash = False    # the hold is over, but its next flash was too near to call off
    self.flash_pass = False    # the last flash was a pass proposal's (one taken back gets no such flash)
    self.night_sent = False    # the steady frame (night mode and/or lamp test) was confirmed and nothing changed it since
    self.night_refresh = 0.0
    self.night_fails = 0
    self.night_gave_up = False  # the BCM kept refusing the night frame: off until night mode is turned off and on
    self.test_on = 0            # lamp-test bits wanted (setting on, onroad, GM); lit only while parked
    self.test_fails = 0
    self.test_gave_up = False   # the BCM kept refusing this test bit: off until another number is picked
    self.beam_on = False        # the Carrot web high-beam button is on (onroad, GM): presses are read
    self.beam_seen = now()      # time.monotonic() of the last press read from beam_path: one written before this
                                # process started (a restart within 2 s of a press) is not flashed again
    self.beam_from = 0.0        # time of the press being flashed: its first ON goes only while it is young enough
    self.beam_press = None      # a fresh press not started yet (its time)
    self.beam_left = 0          # high-beam flashes still to light for the press being flashed
    self.beam_lit = False       # a high-beam ON went out and no frame without it was confirmed since
    self.beam_was = False       # the last _turn was flashing the high beam
    self.driver_was = False     # the last _turn saw the lever or the hazards on (or no carState)
    self.hb_on = self.hb_wanted = False   # ObdHighBeamLamp on, onroad, GM: the high beam held lit
    self.hz_on = self.hz_wanted = False   # ObdHazardLamp (with ObdTurnButtons) on, onroad, GM: all four flash
    self.tb_on = self.tb_wanted = False   # ObdTurnButtons on, onroad, GM: the link stays up for the web buttons
    self.turn_hb = False        # the high beam is held now (in the steady frame and the turn-lamp frames)
    self.hb_fails = 0
    self.hb_gave_up = False     # the BCM kept refusing the held high beam: off until the button turns it off and on
    self.hb_lamp_seen = now()   # time of the last switch-on read from hb_lamp_path (a newer one ends hb_gave_up)
    self.hb_waiting = False     # the held high beam was switched on and no confirmed ON has gone out since
    self.hb_asked = 0.0         # ... at this time (carrot_server's stamp, time.monotonic)
    self.hb_lit = False         # the last confirmed CPID 02 frame carried the high beam
    self.revb_on = self.revb_wanted = False   # ObdReverseButton on, onroad, GM: reverse blink presses are read
    self.rev_seen = now()       # like beam_seen, for rev_blink_path
    self.rev_press = None       # a fresh reverse blink press not started yet (its time)
    self.rev_from = 0.0         # time of the press being flashed
    self.rev_blink_left = 0     # reverse flashes still to light
    self.rev_blink_lit = False  # a reverse blink ON went out and no OFF (or AE 00) was confirmed since
    self.rev_blink_next = 0.0
    self.rev_blink_fails = 0
    self.rev_waited = False     # the last step had a reverse edge or hand-back due but a turn-lamp request took it
    self.rev_on = self.rev_wanted = False   # ObdReverseLamp on (or the loading light asked for), onroad, GM
    self.load_on = self.load_wanted = self.load_asked = False   # ObdTrunkLight on, onroad, GM; asked for in P right now
    self.rev_lit = False        # a reverse-lamp ON went out and no AE 00 was confirmed since
    self.rev_addr = None        # the dongle it went out through (only its AE 00 counts)
    self.rev_next = 0.0         # next reverse-lamp ON (the refresh, or a refused ON's retry)
    self.rev_off_next = 0.0     # next try of an unconfirmed reverse-lamp hand-back
    self.rev_fails = 0
    self.body_ask = None        # a window, sunroof, horn or sunroof-position request not started yet
    self.body = None            # the one held now: its id, mask-0 frame, end time and failed ends
    self.body_report = None     # (id, state) of one that is over and not answered yet
    self.body_addr = None       # its frame went out through this dongle and no AE 00 was confirmed since
    self.body_free = False      # ... but its own mask-0 frame was: the AE 00 may wait for the pocket lamps (_body_waits)
    self.in_park = False        # parked(carState) this step
    self.lever = False          # the lever or the hazards are on for sure (carState fresh), not just unknown
    self.turn_freed = False     # the turn lamps were handed back with the mask since the lever or the hazards came on
    self.body_next = 0.0        # next try of an unconfirmed end
    self.body_seen = (self._read_body() or {}).get("id")   # asked before this start: it may have gone out already
    self.show_on = False        # a light show is asked for (setting on, onroad, GM)
    self.show_wanted = False
    # A show played (or cut short by a crash, the marker says) counts as the ask used up until the setting reads off:
    # a restart, or a setting write that did not go through, must not play it again.
    self.show_block = self.show_owed
    if self.show_owed:
      self._show_param_off()
    self.show_asked = None      # when the ask was first seen and not started yet
    self.show_active = False    # the light show owns the lamps now
    self.show_t0 = 0.0
    self.show_next = 0          # index of the next SHOW_TIMELINE frame
    self.md_fresh = False       # this step had fresh modelV2
    self.requests = 0           # link requests sent (one per step while turn lamps are held)
    self.pocket_off_done = False  # POCKET_OFF confirmed in this release; AE 00 still to go
    self.full_owed = show_addr is not None   # an AE 00 the driver's signal (or a light show) needed went unconfirmed:
                                             # retried before anything new
    self.bcm_owed = False       # a hold ended with the mask-0 hand-back only (pocket lamps kept): end device control
                                # once the driver's lever or the hazards need the lamps
    self.turn_next = 0.0
    self.turn_end_fails = 0
    self.turn_release_fails = 0
    self.turn_gave_up = False   # the BCM kept refusing releases in this hold: no more lighting until it ends
    self.gave_up_own = False    # ... in a move the model made on its own: with those lamps back, a request may light again
    self.own_dark = None        # ... and the side of that move, which stays dark until it is over, whatever lights in between
    self.owed_next = 0   # which owed dongle to try next (they take turns while one cannot be reached)
    self.hold = LaneChangeHold()
    self.armed = None        # the side a lane change will flash as soon as the driver's lever, on for it now, goes off
    self.lever_was = None    # the side the lever flashes, and since when
    self.lever_at = 0.0
    self.lever_slack = 0.0   # ... give or take (the loop looks every 0.05 s, later after a request)
    self.step_was = now()
    self.lever_off = 0.0     # when the lever's signal was last seen going off
    self.hold_note = None    # how the held flash under way kept its rhythm (_note_hold)
    self.first_on = 0.0      # the held flash that follows it starts on the stock flasher's next beat, at this time
    self.turn_ready = False  # the turn marker is on disk for that, with nothing lit yet (turn_held stays False)
    self.pass_signal = 0
    self.pass_ack = 0
    self.pass_handoff = 0
    self.pass_side = None
    self.onroad = False
    self.inputs = None
    self.next_params = 0.0
    self.next_connect = self.next_keepalive = self.next_refresh = 0.0
    self.busy_until = 0.0
    self.next_tester = 0.0   # next TesterPresent while the BCM holds an output for us
    self.release_deadline = None
    self.is_gm = None   # read once per drive, once CarParams is there
    self.last_want = None
    self.stop_requested = False   # a stop signal came while an answer was in flight: stop after this step
    self.stopping = False
    self.stop_by = None           # the hand-back's requests end by this time (set by the stop signal or stop())
    self.state = "idle"
    self.error = ""
    self._status = None
    self._status_at = 0.0

  # --- state on disk ---------------------------------------------------------------------------------------------------
  def _mark(self, addr):
    """Record pocket lamps lit through dongle `addr`, or off (None). ON must not go out unless the marker naming this
    dongle is on disk."""
    ok = _set_marker(self.lit_path, addr)
    if ok:
      self.lit_addr, self.lit = addr, addr is not None
    return ok

  def _mark_turn(self, addr):
    ok = _set_marker(self.turn_path, addr)
    if ok:
      self.turn_addr, self.turn_held, self.turn_ready = addr, addr is not None, False
    return ok

  def _arm(self, t, cs, side):
    """The driver's lever flashes the side a lane change will go on with. Everything the first flash needs is done while
    the BCM still flashes: the marker is on disk (its fsync takes 5 ms or much longer), the loop and the cluster look
    every few ms, and the dongle is kept free around the end of a one-touch signal (_quiet)."""
    lever = lever_side(cs)
    if lever != self.lever_was:
      gap = min(t - self.step_was, 0.5)   # it changed at some time since the last look
      self.first_on = self._lever_beat(t) if side is not None and side == self.lever_was else 0.0
      if lever is None:
        self.lever_off = t
      self.lever_was, self.lever_at, self.lever_slack = lever, t - gap / 2, gap / 2
    self.step_was = t
    self.armed = self.hold.waiting if self.hold_on and not self.hz_on else None
    if self.armed and self.link is not None and self._may_light():
      if not self.turn_held and not self.turn_ready:
        self.turn_ready = _set_marker(self.turn_path, self.link.address)
      if self.next_tester and self.next_tester < self.lever_at + ARM_QUIET_S[1] and t >= self.lever_at + ARM_TESTER_S:
        self.next_tester = min(self.next_tester, t)   # now rather than in the quiet time
    elif self.turn_ready and side is None:
      self._unready()   # the lane change is off: nothing was lit

  def _lever_beat(self, t):
    """When the held flash starts after the lever's signal, seen off now: at once (0) or on the stock flasher's next beat."""
    on = t - self.lever_at
    late = on % LEVER_BEAT_S
    if ONE_TOUCH_S[0] - self.lever_slack <= on <= ONE_TOUCH_S[1] + self.lever_slack or late < LEVER_BEAT_LATE_S or \
        late > LEVER_BEAT_S - 0.03:
      return 0.0
    return t + LEVER_BEAT_S - late

  def _unready(self):
    if self.turn_ready and (self.turn_held or _set_marker(self.turn_path, None)):
      self.turn_ready = False

  def _quiet(self, t):
    """The lever's signal may end and the held flash start: a request sent now would make it late."""
    on = t - self.lever_at
    return self.armed is not None and on >= ARM_QUIET_S[0] and (on < ARM_QUIET_S[1] or on % LEVER_BEAT_S >= ARM_FREE_S)

  def _owed(self):
    """Addresses of the dongles that still owe a confirmed release, a turn lamp first."""
    out = []
    for a, o in ((self.turn_addr, self.turn_held), (self.body_addr, True), (self.rev_addr, self.rev_lit),
                 (self.lit_addr, self.lit)):
      if o and a and a not in out:
        out.append(a)
    return out

  def _may_light(self):
    """A recovery marker can authorize a release only, never a new output."""
    return self.saved_addr is not None and self.link.address == self.saved_addr

  # --- inputs ----------------------------------------------------------------------------------------------------------
  def _want(self):
    """(pocket lamps wanted on, car onroad, turn-signal hold on, night mode on, lamp-test bits, high-beam button on).
    Lighting needs a GM car; releasing does not."""
    onroad = self.params.get_bool("IsOnroad")
    if not onroad:
      self.is_gm = None
      self._check_over("ignition")
      self.show_wanted = self.rev_wanted = self.hb_wanted = self.revb_wanted = self.hz_wanted = self.tb_wanted = self.load_wanted = False
      return False, False, False, False, 0, False
    if not control_on(self.params):
      # The master switch off: as if every OBD setting were off. What is lit goes back as usual, then the link closes
      # and manager stops the process, so the dongle is free for a phone or a Mac. The other settings keep their values.
      self.show_wanted = self.rev_wanted = self.hb_wanted = self.revb_wanted = self.hz_wanted = self.tb_wanted = self.load_wanted = False
      self._clear_hazard()   # switched off with the rest: switching the master back on must not light it again
      self._check_over("obd_off")
      return False, True, False, False, 0, False
    pocket = self.params.get_bool("ObdPocketLight")
    turn = self.params.get_bool("ObdTurnSignalHold")
    night = self.params.get_bool("ObdNightMode")
    test = lamp_test_bits(self.params)
    beam = self.params.get_bool("ObdHighBeamButton")
    rev = self.params.get_bool("ObdReverseLamp")
    hbl = self.params.get_bool("ObdHighBeamLamp")
    revb = self.params.get_bool("ObdReverseButton")
    load = _param_bool(self.params, "ObdTrunkLight")
    show = self.params.get_bool("ObdLightShow")
    tb = _param_bool(self.params, "ObdTurnButtons")
    hz = _param_bool(self.params, "ObdHazardLamp")
    if hz and not tb:
      self._clear_hazard()   # the buttons hidden: showing them again must not light the hazards by itself
      hz = False
    if not show:
      self.show_block = False
    show = show and not self.show_block
    if (pocket or turn or night or test or beam or show or rev or hbl or revb or tb or load or self.check) and self.is_gm is None:
      try:
        model = self.model()
      except Exception:
        model = ""
      if model:   # empty until card writes CarParams for this drive: ask again next time
        self.is_gm = is_gm(model)
    ok = bool(self.is_gm)
    if self.is_gm is False:
      self._check_over("unsupported")
    self.show_wanted = show and ok
    self.rev_wanted = rev and ok
    self.hb_wanted = hbl and ok
    self.revb_wanted = revb and ok
    self.load_wanted = load and ok
    self.hz_wanted = hz and ok
    self.tb_wanted = tb and ok
    return pocket and ok, True, turn and ok, night and ok, test if ok else 0, beam and ok

  def _read_inputs(self, t):
    self.inputs, self.next_params = self._want(), t + PARAMS_S
    test_was = self.test_on
    self.onroad, self.hold_on, self.night_on, self.test_on, self.beam_on = self.inputs[1:6]
    self.show_on = self.show_wanted
    self.load_on = self.load_wanted
    self.rev_on = self.rev_wanted or (self.load_on and self.load_asked)
    self.hb_on, self.revb_on, self.hz_on, self.tb_on = self.hb_wanted, self.revb_wanted, self.hz_wanted, self.tb_wanted
    self.turn_on = self.hold_on or self.night_on or bool(self.test_on) or self.beam_on or self.show_on or self.rev_on or \
      self.hb_on or self.revb_on or self.hz_on or self.tb_on or self.load_on or self.check is not None
    if not self.night_on:
      self.night_gave_up = False
    if not self.hb_on:
      self.hb_fails, self.hb_gave_up, self.hb_waiting = 0, False, False
    elif self._hb_switched_on():
      self.hb_fails, self.hb_gave_up = 0, False   # (also switched off and on again faster than the settings are read)
      self.hb_waiting = True
    if not self.beam_on:
      self.beam_left = 0      # the button or the car turned off: no more flashes (the OFF of a lit one still goes)
    if not self.revb_on:
      self.rev_blink_left, self.rev_press = 0, None   # also with no link: never carried into the next drive
    if self.test_on != test_was:
      self.test_fails, self.test_gave_up = 0, False   # another number (or off): a fresh start for it
    return self.inputs

  def _clear_hazard(self):
    """ObdHazardLamp off (only when on: no write every settings read)."""
    if _param_bool(self.params, "ObdHazardLamp"):
      try:
        self.params.put_bool("ObdHazardLamp", False)
        cloudlog.info("obd_control: hazard switch cleared (its button or the master switch is off)")
      except Exception:
        cloudlog.exception("obd_control: could not clear ObdHazardLamp")

  def _hb_cancel(self, why):
    """A held-high-beam switch-on that never lit is dropped, the setting with it (the Carrot web shows it off): it must
    not light by itself much later, once a lost link is back."""
    self.hb_waiting = False
    self.hb_on = self.hb_wanted = False
    try:
      self.params.put_bool("ObdHighBeamLamp", False)
    except Exception:
      cloudlog.exception("obd_control: could not clear ObdHighBeamLamp")
    cloudlog.info(f"obd_control: held high beam switch-on dropped ({why})")

  def _hb_switched_on(self):
    """carrot_server wrote a held-high-beam switch-on newer than the last one read."""
    try:
      with open(self.hb_lamp_path) as f:
        v = float(f.read().split()[0])
    except (OSError, ValueError, IndexError):
      return False
    if v <= self.hb_lamp_seen:
      return False
    self.hb_lamp_seen = self.hb_asked = v
    return True

  # --- link ------------------------------------------------------------------------------------------------------------
  def _close(self):
    if self.link is not None:
      self.link.close()
      self.link = None
    if self.link_lock is not None:
      self.link_lock.close()
      self.link_lock = None

  def _keep_link(self):
    """The turn-signal hold keeps the link for the whole drive: a connect takes seconds."""
    return self.turn_on or self.turn_held or self.turn_lit or self.show_active or self.rev_lit or bool(self.body_addr)

  def _fail(self, t, msg):
    if msg != self.error:
      cloudlog.warning(f"obd_control: {msg}")
    if self.show_active:
      self._show_over("link lost")
      self.turn_session = False   # the owed hand-back (_turn) runs once the link is back ...
      self.full_owed = True       # ... as far as AE 00: lamps of several CPIDs may be lit
    # A blink cut by a lost link is over: never resumed later (in the next drive, say). What it may have left lit goes
    # back through the normal paths once the link is back: the held lamps lit again, or AE 00.
    self.beam_left, self.beam_press = 0, None
    self.rev_blink_left, self.rev_blink_lit, self.rev_press, self.rev_blink_fails = 0, False, None, 0
    self.rev_next = 0.0
    self._body_over("unknown")   # its AE 00 (body_addr) goes out once the link is back
    self.body_free = False
    if self.hb_waiting and not self.hb_lit:
      self._hb_cancel("link lost before it lit")
    self.hb_lit = False
    self.beat = None   # nothing drives the lamps now: the board must not flash the cluster on by itself
    self.error = msg
    self.state = "connecting"
    self._close()
    lamp_may_be_held = self.turn_lit or self.turn_held or self.rev_lit or self.body_addr
    self.next_connect = t + (TURN_RECONNECT_S if lamp_may_be_held and self.onroad else RETRY_S)

  def _open(self, t):
    try:
      self.link_lock = dongle_lock(self.address_path, exclusive=False)
    except BlockingIOError:
      self.next_connect = t + .5
      return
    except OSError:
      # A storage error must not prevent a release to an already marked device.
      if not self._owed():
        self.state, self.error = "retry", "dongle storage unavailable"
        self.next_connect = t + RETRY_S
        return
    try:
      self.revision = address_revision(self.address_path)
      self.saved_addr = saved_address(self.address_path) if self.link_lock else None
      if self.lit or self.turn_held or self.rev_lit or self.body_addr:
        owed = self._owed()
        if not owed:
          self.state, self.error = "retry", "lit marker names no dongle"
          self.next_connect = t + RETRY_S
          return
        addr = owed[self.owed_next % len(owed)]
      else:
        addr = self.saved_addr
      if addr is None:
        # Registration is explicit even if only one nearby adapter answers.
        self.state, self.error = "no_dongle", "no registered dongle"
        self.next_connect = t + RETRY_S
        return
      try:
        self.link = self.connect(addr)
        self.owed_next = 0
      except (OSError, ValueError) as e:
        self.owed_next += 1
        # the retry counts from when the attempt gave up: a BLE discovery and connect can take most of RETRY_S
        self._fail(max(t, self.now()), f"connect {addr}: {e}")
    finally:
      if self.link is None:
        self._close()

  def _bcm_held(self):
    """An output we want kept is ours by device control ($AE): TesterPresent keeps the BCM from letting it go. Not one
    being handed back (its OFF or AE 00 still owed, or its ON refused): that one may go."""
    want = bool(self.inputs and self.inputs[0])
    # night_sent: the steady frame (night mode, the held high beam, a lamp test) confirmed and still the one wanted; a
    # hand-back (the lever, hazards, a setting off) clears it before its release goes out
    return bool((self.lit and want) or self.night_sent or (self.rev_lit and self.rev_on)
                or (self.turn_lit and self.turn_side is not None) or self.body is not None)

  def _bcm_owed(self):
    """Anything at all may still be lit by us (held, or being handed back): TesterPresent's clock keeps running."""
    return bool(self.lit or self.rev_lit or self.night_sent or self.hb_lit or self.turn_lit or self.turn_held or self.body_addr)

  def _request(self, payload, wait=2.0):
    if self.stopping and self.stop_by is not None:
      wait = min(wait, self.stop_by - self.now())
      if wait <= 0:
        raise OSError("stop budget spent")   # its marker stays: the next start hands it back
    self.requests += 1
    return self.link.request(payload, wait)

  def _drop_foreign_link(self, t):
    """Keep the link only to the dongle owed first (a turn lamp before pocket lamps), or with nothing owed to the saved
    dongle; otherwise let it go so the right one is connected next."""
    owed = self._owed()
    keep = self.link.address == owed[0] if owed else self._may_light()
    if keep and len(owed) > 1 and self.turn_end_fails and not self.turn_session:
      keep, self.owed_next = False, 1   # its hand-back keeps failing: see to the other dongle while waiting
    if not keep:
      self._close()
      self.next_connect = t

  # --- main step -------------------------------------------------------------------------------------------------------
  def _pass_ready(self, connected=None):
    return bool(self.hold_on and self.link is not None and not self.link.pending and not self.error and
                self._may_light() and (self.link.connected() if connected is None else connected))

  def step(self, md=None, cs=None):
    """One pass. md / cs: the latest fresh modelV2 and carState, or None (no new hold without them)."""
    t = self.now()
    if self.hb_lit:
      self.hb_waiting = False   # it lit: from now on a lost link lights it again once back
    self._poll_check(t)
    asked, self.load_asked = self.load_asked, self.load_on and parked(cs) and fresh(self.load_path, LOAD_FRESH_S, self.now)
    if self.inputs is None or t >= self.next_params or self.turn_lit or self.turn_session or asked != self.load_asked:
      self._read_inputs(t)   # every step while a turn lamp is in play: turning it off must not wait a second
    want, onroad, hold_on, night_on, test_on, beam_on = self.inputs
    turn_on = hold_on or night_on or bool(test_on) or beam_on or self.show_on or self.rev_on or self.hb_on or \
      self.revb_on or self.hz_on or self.tb_on or self.load_on or self.check is not None
    self._poll_beam(t)
    self._poll_rev(t)
    self._poll_body()
    if not self.show_on:
      self.show_asked = None
    elif not self.show_active:
      if self.show_asked is None:
        self.show_asked = t
      elif t - self.show_asked > SHOW_START_WAIT_S:
        self._show_over("not started in time (no dongle, or not in P at a standstill)")
        turn_on = hold_on or night_on or bool(test_on) or beam_on or self.rev_on or self.hb_on or self.revb_on or \
          self.hz_on or self.tb_on or self.load_on or self.check is not None
    side = self.hold.update(md, cs, t) if hold_on else self.hold.reset()
    if md is not None and self.own_dark != str(getattr(md.meta, "modelLaneChange", "none")):
      self.own_dark = None
    if self.hold.own and self.own_dark:
      side = self.hold.waiting = None
    self._arm(t, cs, side)
    # the web hazard button flashes all four, over a lane-change hold; the driver's lever or the car's hazards (or a
    # stale lamp frame) give the lamps back to the BCM
    hazard = self.hz_on and not driver_signal(cs)
    # A matching *positive* turn-on reply is required. flash_lit alone also
    # covers commands whose outcome was unknown and still require a release.
    proposal = int(getattr(md.meta, "passSignalStartMonoTime", 0)) if md is not None else 0
    token = proposal if side and not hazard and not self.hold.own else 0
    if token:
      # A delayed or mixed-version proposal must not turn into an ordinary
      # lever hold. Recheck opt-in in this process before the first blink.
      try:
        allowed = (self._pass_ready() and 0 <= t - token * 1e-9 < 2.0 and self.params.get_bool("TraversePassNudge") and
                   self.params.get_bool("LaneChangeBsmAbort") and str(md.meta.laneChangeState) == "off")
      except Exception:
        allowed = False
      if not allowed:
        side, token = None, 0
    # Preserve the identity of a positively acknowledged flash across the
    # driver's takeover. A missing request, hazard or stale lamp frame is
    # never a handoff. Do not publish success until END_CONTROL succeeded.
    if (proposal and hold_on and lamps_known(cs) and not self.error and self.link is not None and
        not getattr(cs, "hazardLights", False) and cs.leftBlinker != cs.rightBlinker and
        0 <= t - proposal * 1e-9 < 2.0):
      driver_side = "left" if cs.leftBlinker else "right"
      if (self.pass_signal == self.pass_ack == proposal and self.turn_side == driver_side and
          self.turn_session and self.turn_held):
        self.pass_handoff, self.pass_side = proposal, driver_side
      elif (self.pass_handoff, self.pass_side) != (proposal, driver_side):
        self.pass_handoff, self.pass_side = 0, None
    else:
      self.pass_handoff, self.pass_side = 0, None
    if token != self.pass_signal:
      self.pass_signal, self.pass_ack = token, 0
    if hazard:
      side = "hazard"
    side = self._check_side(t, side, cs)
    if side in ("left", "right") and self.hold.own:
      self.own_side = side
    elif side == self.own_side or self.turn_side != self.own_side:   # asked for by now, or let go
      self.own_side = None
    if self.link is None and side != self.turn_side:
      self.turn_side = self.turn_ack_side = None   # nobody wants the side a lost link cut any more: its hand-back is
                                                   # still owed (turn_held), but the next flash there is another one
    night = night_on and self._night_ok(cs)
    test = test_on if test_on and self._test_ok(cs) else 0
    driver = driver_signal(cs)
    hb = self.hb_on and not driver and not self.hb_gave_up   # the lever and the hazards get CPID 02 back, as night mode
    owed = self.lit or self.turn_held or self.turn_lit or self.rev_lit or bool(self.body_addr)
    if want or onroad:
      self.release_deadline = None   # onroad the dongle is awake: keep trying for as long as it takes
    elif owed and self.release_deadline is None:
      self.release_deadline = t + RELEASE_GIVE_UP_S

    if not (want or turn_on or owed):
      self.state = "idle"
      self._close()
      return self._publish()
    if not (want or turn_on) and self.release_deadline is not None and t > self.release_deadline:
      if self.state != "gave_up":
        cloudlog.error("obd_control: could not turn the lamps off; trying again on the next drive or start")
      self.state = "gave_up"
      self._close()
      return self._publish()
    if want != self.last_want:
      self.last_want = want
      self.next_refresh = 0.0   # a change of mind goes out at once; repeats and retries are spaced

    if self.link is None:
      if not owed and t < self.next_connect and t >= self.check_revision_at:
        self.check_revision_at = t + 1.0
        if address_revision(self.address_path) != self.revision:
          self.next_connect = t  # registration or explicit reconnect, without a restart
      if t < self.next_connect:
        return self._publish()
      self._open(t)
      if self.link is None:
        return self._publish()
      if self.hb_waiting and not self.hb_lit and t - self.hb_asked >= BEAM_PRESS_MAX_AGE_S:
        self._hb_cancel("no dongle link when it was switched on")
      self.next_keepalive = t + KEEPALIVE_S
      self.next_refresh = 0.0
      self.turn_next = 0.0
      want, onroad, hold_on, night_on, test_on, beam_on = self._read_inputs(t)   # connecting can take seconds: the latest
      turn_on = hold_on or night_on or bool(test_on) or beam_on or self.show_on or self.rev_on or self.hb_on or \
        self.revb_on or self.hz_on or self.tb_on or self.load_on or self.check is not None   # state
      side, night, driver, test, hb = None, False, True, 0, False   # inputs read before the connect: nothing new
                                                                     # lights on them
      if not hold_on:
        self.hold.reset()
      if not (want or turn_on or self.lit or self.turn_held or self.turn_lit or self.rev_lit or self.body_addr):
        self.state = "idle"
        self._close()
        return self._publish()
      if not want and not self.lit:
        self.state, self.error = "ready", ""

    try:
      n0 = self.requests
      self.md_fresh = md is not None
      self.in_park, self.lever = parked(cs), lamps_known(cs) and driver_signal(cs)
      self.turn_freed = self.turn_freed and self.lever
      if self._show(t, cs):
        return self._publish()   # the light show owns every lamp this step: no pocket refresh or keepalive in between
      # A reverse edge or hand-back that a turn-lamp request took the step from last time goes first now (a fast
      # high-beam blink sends every step and would push it back to the blink's end); never with the lever or hazards on,
      # nor while the turn lamps are to go back (the car or the lamp test turned off, a hand-back owed): that goes first.
      rev_first = self.rev_waited and not driver and self._turn_keeps(side, night, test, hb) and self._rev_due(t)
      self.rev_waited = False
      body_first = self.body is not None and t >= self.body["until"]   # a horn must not sound on for a lamp's edge
      if body_first:
        self._body_off(t)
      elif rev_first:
        self._reverse(t, self._recovering(), idle=False, free=True)
      if self.stop_requested:
        return self._publish()
      if not ((rev_first or body_first) and self.requests > n0 and (self.turn_session or self.turn_lit)):
        self._turn(t, side, night, driver, test, hb)
      if self.stop_requested:
        return self._publish()
      # While turn lamps are held, carState is read between requests (the lever must not be missed): one per step.
      lean = self.turn_session or self.turn_lit
      want = self.inputs[0]
      quiet = self._quiet(t)
      # The hazards flash for as long as they are on: a step with nothing sent and the next edge far enough off lets the
      # other lamps (pocket lamps, reverse) go out between the edges instead of waiting for an end that may never come.
      hazard_gap = (self.turn_side == "hazard" and self.requests == n0 and not self.beam_left and not self.beam_lit and
                    self.turn_next - t >= HAZARD_GAP_S)
      beam_flashing = self.turn_session and ((self.turn_side is not None and not hazard_gap) or
                                             bool(self.beam_left or self.beam_lit))
      flashing = beam_flashing or self._rev_blinking()
      # an owed turn hand-back (not just the AE 00 kept back for the pocket lamps): nothing new lights before it
      recovering = self._recovering()
      foreign = self.lit and self.lit_addr != self.saved_addr   # pocket lamps lit through a dongle not the saved one
      # The reverse lamps go back even during a high-beam flash (between its edges); an ON (or its resend) waits for a
      # step with nothing else sent and no flash; a reverse blink edge for a step with nothing else sent.
      if self.link is not None and self.requests == n0 and not flashing and not recovering and not quiet:
        self._body_step(t)
      if self.link is not None and not rev_first:
        if not (lean and self.requests > n0):
          self._reverse(t, recovering, idle=self.requests == n0 and not beam_flashing and not quiet, free=self.requests == n0)
        else:
          self.rev_waited = self._rev_due(t)
      if self.stop_requested:
        return self._publish()
      keep = HAZARD_KEEP_S if (self.turn_side is not None or self.armed) and want and self.state == "on" and \
        self.next_refresh else 0.0
      if self.link is not None and not flashing and not quiet and not (lean and self.requests > n0) and t >= self.busy_until \
          and t >= self.next_refresh + keep:
        if not want or foreign:
          if self.lit and self.body is None:   # its AE 00 would stop a window half-way: a few seconds later
            self._release(t, split=lean)
        elif recovering or not self._may_light():
          pass   # _drop_foreign_link reconnects to the saved dongle
        elif not self._mark(self.link.address):
          self.state, self.error = "retry", "could not record the lit marker"
          self.next_refresh = t + RETRY_S
        elif not self._read_inputs(t)[0]:
          pass   # turned off during the marker sync: the OFF goes out next step
        else:
          self.pocket_off_done = False
          self._after(t, self._request(POCKET_ON), on=True)
      if self.stop_requested:
        return self._publish()
      held = self._bcm_held()
      if not self._bcm_owed():
        self.next_tester = 0.0
      elif not self.next_tester:
        # the first one TESTER_S after device control began (the $AE starts the clock); a lamp that is between flashes,
        # or a resend that got no answer, does not start it over
        self.next_tester = t + TESTER_S
      if self.link is not None and not quiet and not (lean and self.requests > n0):
        # Pocket lamps, night mode, the held high beam and the reverse lamps stay ours only with TesterPresent going.
        # During a lane-change flash it goes out in a lit phase, between edges (TESTER_GAP_S); during a fast high-beam
        # or reverse blink (a second or two; a reverse blink may have started in this very step) not at all.
        fast_blink = self._rev_blinking() or (flashing and self.turn_side is None)
        between = not flashing and not fast_blink or (
          not fast_blink and self.turn_side is not None and self.flash_lit
          and (self.turn_next - t >= TESTER_GAP_S or t >= self.next_tester + TESTER_LATE_S))
        wait = TESTER_FLASH_S if self.turn_side in ("left", "right") and self.turn_session else 0.0
        if held and between and t >= self.next_tester + wait:
          self.requests += 1
          self.link.cmd(TESTER_PRESENT)   # answer not checked: a missed one is caught by the next (the BCM waits ~5 s)
          self.next_tester = t + TESTER_S
          self.next_keepalive = t + KEEPALIVE_S
        elif not held and not flashing and not fast_blink and t >= self.next_keepalive:
          self.requests += 1
          self.link.cmd("ATRV")
          self.next_keepalive = t + KEEPALIVE_S
      if self.link is not None:
        self._drop_foreign_link(t)
    except (OSError, ValueError) as e:
      self._fail(t, str(e))
    return self._publish()

  @property
  def hurry(self):
    """The loop must not pause: the lever may go off any moment and the held flash start (armed), or TesterPresent is due in
    this lit phase (the sooner it goes, the surer it is over before the next edge)."""
    wait = TESTER_FLASH_S if self.turn_side in ("left", "right") else 0.0
    return self.armed is not None or \
      self.turn_side is not None and self.flash_lit and 0 < self.next_tester <= self.now() - wait

  def _recovering(self):
    """An owed turn hand-back (not just the AE 00 kept back for the pocket lamps): nothing new lights before it."""
    return self.turn_held and not self.turn_session and not (self.bcm_owed and not self.full_owed)

  def _turn_keeps(self, side, night, test, hb):
    """_turn this step lights or keeps lamps lit, rather than hand any back."""
    if self._recovering() or self.turn_gave_up or not self._may_light():
      return False
    if self.test_sent and test != self.test_sent:
      return False   # a lamp-test bit goes back with AE 00 first
    return side is not None or night or bool(test) or hb or bool(self.beam_left)

  def _rev_due(self, t):
    """_reverse has a blink edge, a press's first flash or a hand-back to send now (not a resend of held lamps)."""
    if self.link is None:
      return False
    if self.rev_press is not None and self.revb_on and not self._rev_blinking():
      return True
    here = self.link.address == self.rev_addr
    if self.rev_blink_lit and here or self.rev_blink_left:
      return t >= self.rev_blink_next
    return self.rev_lit and here and not self.rev_on and t >= self.rev_off_next

  # --- turn lamps: turn-signal hold, night mode, lamp test, high-beam button ---------------------------------------------
  # --- light show ------------------------------------------------------------------------------------------------------
  def _show(self, t, cs):
    """The light show (ObdLightShow): SHOW_TIMELINE's frames on time, one per step so carState is read between, then
    AE 00 hands every lamp back. Only in P at a standstill with the lever and the hazards off: anything else (or the
    setting or the car turned off, or a lamp's OFF not confirmed) ends it at once with AE 00 as its first request. Night
    mode, the lamp test, a high-beam flash and the pocket lamps pause; whatever CPID 02 held goes back with AE 00 before
    the show starts. True while it owns the lamps (this step's request, if any, was its own)."""
    if not self.show_active:
      if not self.show_on:
        return False
      if cs is not None and str(getattr(cs, "gearShifter", "")) not in ("", "park"):
        self._show_over("only in P at a standstill")
        return False
      if driver_signal(cs) or not parked(cs) or not self._may_light() or (self.body_addr and not self.body_free):
        return False   # carState missing, lever or hazards on, still rolling: wait (dropped after SHOW_START_WAIT_S)
      if self.turn_held or self.turn_session or self.turn_lit or self.test_sent or self.rev_lit or self.body_addr:
        # Night mode, a high-beam flash, the lamp test, a hand-back kept back for the pocket lamps or one owed from
        # before: all of it goes back with AE 00 first. The show starts on a later step, on fresh inputs.
        self.beam_left, self.beam_press = 0, None
        self.rev_blink_left, self.rev_press = 0, None
        if t >= self.turn_next:
          self._turn_end(t, force=True)
        return True
      if not self._mark_turn(self.link.address) or not _set_marker(self.show_path, self.link.address):
        self.error = "could not record the light show marker"
        return False
      self.show_owed = True
      self.turn_session = self.turn_lit = True   # the turn marker is this show's; AE 00 ends it
      self.flash_lit = self.night_sent = self.beam_lit = False
      self.turn_side, self.turn_night, self.turn_test, self.turn_hb = None, False, 0, False
      self.beam_left, self.beam_press = 0, None
      self.rev_blink_left, self.rev_press = 0, None
      self.show_active, self.show_t0, self.show_next, self.show_asked = True, t, 0, None
      self.error = ""
      cloudlog.info("obd_control: light show start")
      return True   # the marker sync took time: the first frame goes next step, on fresh inputs
    if not self.show_on or driver_signal(cs) or not parked(cs):
      self._show_stop(t, "setting or car turned off" if not self.show_on else "lever, hazards, out of P or no carState")
      return True
    el = t - self.show_t0
    frame = None
    while self.show_next < len(SHOW_TIMELINE) and SHOW_TIMELINE[self.show_next][0] <= el:
      at, f = SHOW_TIMELINE[self.show_next]
      self.show_next += 1
      # running late: a frame whose CPID already has a later one due is skipped
      if not any(g[:4] == f[:4] for a, g in SHOW_TIMELINE[self.show_next:] if a <= el):
        frame = f
        break
    if frame is not None:
      st = self._request(frame, TURN_WAIT_S)
      if st != "ok":
        self.error = f"BCM answer to light show {frame}: {st}"
        if frame[:4] == "AE02" or set(frame[4:]) == {"0"}:
          # a frame that lets lamps go (all of CPID 02's frames may) not confirmed: one may still be lit, so the rest
          # is not played and AE 00 hands everything back
          self._show_stop(t, f"BCM did not confirm {frame}: {st}")
      return True
    if self.show_next >= len(SHOW_TIMELINE) and el >= SHOW_LEN_S:
      self._show_stop(t, None)   # AE 00: every lamp of the show goes back (and the pocket lamps light again)
    return True

  def _show_stop(self, t, why):
    """Stop a running show: AE 00 is the first request (not the CPID 02 mask first: a link that keeps dropping on it
    would never get to AE 00), the setting goes off only after it."""
    self.show_active = False
    self.full_owed = True   # until AE 00 is confirmed (a retry after a refusal or a lost link goes as far as AE 00)
    try:
      self._turn_end(t, force=True)
    finally:
      self._show_over(why)

  def _show_over(self, why):
    """The show ended (why=None), stopped or was dropped: the setting goes back off, so it plays once per ask."""
    self.show_active = False
    self.show_on = self.show_wanted = False
    self.show_asked = None
    self.show_block = True   # until the setting reads off, even if the write below does not go through
    self.beam_press = None
    self.beam_seen = max(self.beam_seen, self.now())   # a high-beam press made during the show is not flashed after it
    self.rev_press = None
    self.rev_seen = max(self.rev_seen, self.now())     # nor a reverse blink press
    if why:
      self.error = f"light show stopped: {why}"
      cloudlog.warning(f"obd_control: {self.error}")
    else:
      cloudlog.info("obd_control: light show done")
    self._show_param_off()

  def _show_param_off(self):
    try:
      self.params.put_bool("ObdLightShow", False)
    except Exception:
      cloudlog.exception("obd_control: could not turn ObdLightShow off")

  def _poll_beam(self, t):
    """Read a Carrot web high-beam press: carrot_server writes its time.monotonic() to beam_path (the same clock as
    self.now on the device). Only a press newer than the last one read and younger than BEAM_PRESS_MAX_AGE_S counts,
    so a file left from earlier in the drive (or before a restart) does nothing. The clock is read after the file, so
    a press written just before is not taken for one from the future and lost."""
    if not self.beam_on:
      self.beam_press = None
      return
    v, self.beam_seen = self._read_press(self.beam_path, self.beam_seen)
    if v is None:
      return
    if self._beam_started() or self.show_active:
      # decided as it is read, before a lever, the hazards or a lane change can cancel the flash under way and leave
      # this press to start two more once they are over
      cloudlog.info("obd_control: high beam press ignored (a flash is under way)")
      self.beam_press = None
    else:
      self.beam_press = v

  def _read_press(self, path, seen):
    """(press time or None, newest time read) from a press file carrot_server writes: a press newer than `seen` and
    younger than BEAM_PRESS_MAX_AGE_S. One stamped ahead of this clock is left unread rather than marked as seen."""
    try:
      with open(path) as f:
        v = float(f.read().split()[0])
    except (OSError, ValueError, IndexError):
      return None, seen
    now = self.now()
    if v <= seen or v > now + BEAM_CLOCK_SLACK_S:
      return None, seen
    return (v if now - v < BEAM_PRESS_MAX_AGE_S else None), v

  def _poll_rev(self, t):
    """Read a Carrot web reverse blink press (ObdReverseButton), as _poll_beam."""
    if not self.revb_on:
      self.rev_press = None
      return
    v, self.rev_seen = self._read_press(self.rev_blink_path, self.rev_seen)
    if v is None:
      return
    if self._rev_blinking() or self.show_active:
      cloudlog.info("obd_control: reverse blink press ignored (a blink is under way)")
      self.rev_press = None
    else:
      self.rev_press = v

  def _rev_blinking(self):
    return bool(self.rev_blink_left or self.rev_blink_lit)

  @property
  def blinking(self):
    """A fast blink plays (high beam or reverse lamps): the loop pauses only SHOW_LOOP_S so its edges keep time."""
    return self.link is not None and (bool(self.turn_session and (self.beam_left or self.beam_lit)) or
                                      self._rev_blinking())

  def _beam_started(self):
    """A high-beam flash has lit (its first ON went out) and is not over: lit now, or between its flashes."""
    return self.beam_lit or 0 < self.beam_left < BEAM_FLASHES

  def _night_ok(self, cs):
    """Night mode may light now: fresh carState, the driver's lever and the hazards off, the BCM not refusing."""
    return not self.night_gave_up and not driver_signal(cs)

  def _test_ok(self, cs):
    """The lamp test may light now: fresh carState, P at a standstill, the lever and the hazards off, the BCM not
    refusing this bit."""
    return not self.test_gave_up and not driver_signal(cs) and parked(cs)

  def _turn(self, t, side, night=False, driver=False, test=0, hb=False):
    """Drive the turn lamps: flash `side` (one request per edge) with the other front lamp lit in night mode, or keep
    both front lamps (night mode) and / or the lamp-test bits lit; `hb` holds the high beam lit in every frame (not with
    the lamp test, which owns the middle pair; dark only in a high-beam blink's OFF); with none of them, hand back a lamp
    that may still be held. `driver`: the lever or the hazards are on (or carState is unknown), so the hand-back goes at
    once: the mask-0 release with pocket lamps kept (see _turn_end), AE 00 without them or with carState unknown."""
    if self.beam_press is not None and t - self.beam_press >= BEAM_PRESS_MAX_AGE_S:
      self.beam_press = None   # checked first: also while an earlier hand-back is still owed
      cloudlog.info("obd_control: high beam press dropped (lever, hazards, lane change, lamp test, no carState or "
                    "an earlier hand-back still owed)")
    if self.beam_left == BEAM_FLASHES and not self.beam_lit and t - self.beam_from >= BEAM_PRESS_MAX_AGE_S:
      self.beam_left = 0   # taken but its first ON never went (marker sync, retries): too late; a newer press may go
      cloudlog.info("obd_control: high beam press dropped (too late for its first flash)")
    if driver and not self.driver_was and (self.turn_session or self.turn_lit):
      self.turn_next = t   # the lever or the hazards came on: whatever is held goes back now, not at its retry time
    self.driver_was = driver
    # Nobody asks for a side any more (what the model does on its own right after a change is no part of it).
    over = self.hold.side is None and self.md_fresh and not driver and not self.own_dark and \
      (side is None or (side != "hazard" and self.hold.own))
    if over and (side is None or not self.turn_session):
      self.turn_gave_up = False   # the change itself is over, not just a lever, hazard or stale moment
    if self.gave_up_own and side is not None and not self.turn_session:
      self.turn_gave_up = self.gave_up_own = False   # asked for: the move that gave up is own_dark
    if self.turn_held and not self.turn_session and not (self.bcm_owed and not self.full_owed and
                                                         (not driver or self.turn_freed)):
      # A hand-back owed from before (a crash, a failed end, a dropped link, an unconfirmed AE 00) comes before any new
      # lighting; with carState unknown, or an AE 00 already owed, it goes as far as AE 00.
      # (Lamps handed back with the mask alone while pocket lamps stay lit do not block new lighting: bcm_owed.)
      self.turn_side, self.turn_night, self.turn_test, self.turn_hb = None, False, 0, False
      if t >= self.turn_next:
        self._turn_end(t, full=driver or self.full_owed, force=self.show_owed and not self._body_waits())
      return
    if self.turn_gave_up:
      side, night, test, hb = None, False, 0, False   # the BCM kept refusing to let a lamp go: nothing lit until this
                                                      # change is over
    if not self._may_light():
      side, night, test, hb = None, False, 0, False
    if side is None and not driver and not self.flash_lit and self.turn_session and self.turn_side in ("left", "right") and \
        self.hold_on and self.md_fresh and self.check is None and not self.turn_gave_up and self._may_light() and \
        self.beat is not None and not self.beat_new and not self.flash_pass and (self.last_flash or 0 <= self.turn_next - t <= BLINK_COMMIT_S):
      self.last_flash = True
      if t < self.turn_next:
        return
      side = self.turn_side   # a whole flash, then the lamps go back: no arrow that only blinks up in the cluster
    if side is not None:
      test = 0   # the flash frames carry turn lamps (and the held high beam) only
    if test:
      hb = False   # the lamp test owns the middle pair
    hold = HIGH_BEAM_BIT if hb else 0
    if side is None and not driver and self.flash_lit and self.turn_session and self.turn_side in ("left", "right") and \
        self.hold_on and self.md_fresh and self.check is None and not self.turn_gave_up and t < self.turn_next:
      return   # the lane change is over with the lamps lit: this last flash is as long as the others, then they go back
    beam_ok = side is None and not test and not driver and self.beam_on and self._may_light() and not self.turn_gave_up
    if self.beam_press is not None and beam_ok:
      if self._beam_started():
        cloudlog.info("obd_control: high beam press ignored (a flash is under way)")
      else:
        # a newer press while the first ON still waits (marker sync) takes its place: its age counts from now on
        self.beam_left, self.beam_from = BEAM_FLASHES, self.beam_press
        cloudlog.info("obd_control: high beam button")
      self.beam_press = None
    if not beam_ok:
      self.beam_left = 0   # a lane change, the lever, the hazards or a lamp test: no more flashes
    flashing = beam_ok and bool(self.beam_left or self.beam_lit)
    if self.beam_was and not flashing:
      self.turn_next = t   # cancelled (or over): the OFF, the frame without the high beam, or the end goes out at once
    self.beam_was = flashing
    # Cancelled with the high beam lit and nothing else to take over (the button or the car turned off, the BCM gave
    # up): its own OFF goes first, with its retries and the forced end. The lever, hazards, a lane change or a lamp test
    # hand it back with their own frame (none of them carries it) or with AE 00.
    beam = flashing or (self.beam_lit and side is None and not driver and not test)
    if side != self.turn_side or night != self.turn_night or test != self.turn_test or hb != self.turn_hb:
      if side != self.turn_side:
        self.turn_ack_side = None
      self.turn_side, self.turn_night, self.turn_test, self.turn_hb = side, night, test, hb
      self.night_sent = False
      self.turn_next = t   # a new hold, a side change, night, test or the held beam on, off or changed, or the end goes
                           # out at once
      if side is not None and not self.turn_session and self.first_on > t:
        self.turn_next = self.first_on   # but for the lever's rhythm
      self.first_on = 0.0
      self.beat, self.beat_new, self.last_flash = self.turn_next, True, False
    steady = night or bool(test) or hb
    if side is None and steady and self.night_sent and t >= self.night_refresh:
      self.night_sent = False   # resend now and then, in case the BCM took the lamps back
    if t < self.turn_next:
      return
    if self.test_sent and test != self.test_sent and (self.turn_session or self.turn_lit):
      # Lamp-test bits always go back with AE 00 (whether the mask alone hands an output back is not checked in the
      # car), also before another bit or night mode alone lights: one lamp at a time.
      self._turn_end(t, full=True)
      return
    if side is None and not steady and not beam:
      if self.turn_session or self.turn_lit:
        self._turn_end(t, full=driver)
      return
    if side is None and self.night_sent and not beam:
      return
    self.next_keepalive = t + KEEPALIVE_S   # the requests keep the link busy
    base = NIGHT_BITS if night else 0
    if self.flash_lit:
      # Turn the flashing side off: in night mode only the other front lamp stays held. Lamp-test bits are not added
      # here: with the flash over they go out next step, after the settings check before every ON.
      off = base & ~SIDE_BITS[side] if side is not None else base
      due = self._due(t)
      self.beat = due + BLINK_OFF_S
      st = self._flash(False, turn_frame(off, hold))
      if st == "ok":
        self.flash_lit = self.beam_lit = False
        self.hb_lit = bool(hold)
        self.turn_lit = off != 0 or hold != 0
        self.turn_release_fails = 0
        if side is None and not test:
          self._night_done(t)
        self.turn_next = due + BLINK_OFF_S if side is not None else t
        return
      self.beat = None
      self.turn_release_fails += 1
      self.error = f"BCM answer to turn release: {st}"
      if self.turn_release_fails >= TURN_END_FORCE_TRIES:
        self.gave_up_own = self.flash_for is not None and self.flash_for[1]
        # stuck lit: stop flashing for this hold (unless it is over by now) and end device control
        self.turn_gave_up = self.gave_up_own or self.check is not None or not over
        if self.gave_up_own:
          self.own_dark = self.flash_for[0]
        if side is None:
          self.night_gave_up = self.night_gave_up or night   # (the flash end carries no test bit: nothing to blame)
        self._turn_end(t, force=True)
      else:
        self.turn_next = t + TURN_RETRY_S
      return
    if beam and self.beam_lit:
      # High-beam flash OFF: the mask hands the high beam back to the BCM (the Mac panel's 02 0F0FFFFFFF <-> 0 blink
      # flashed it this way); night mode's front lamps stay held. A held high beam goes dark too, and is lit again
      # with the steady frame once the blink is over.
      st = self._request(turn_frame(base), TURN_WAIT_S)
      if st == "ok":
        self.beam_lit = self.hb_lit = False
        self.turn_lit = base != 0
        self.turn_release_fails = 0
        if night and not hold:
          self._night_done(t)
        elif hold:
          self.night_sent = False   # the held beam is dark: the steady frame lights it again once the blink is over
        self.turn_next = t + (BEAM_OFF_S if self.beam_left else 0.0)
        return
      self.turn_release_fails += 1
      self.error = f"BCM answer to high beam off: {st}"
      if self.turn_release_fails >= TURN_END_FORCE_TRIES:
        self.beam_left = 0
        self._turn_end(t, force=True)   # stuck lit: end device control for everything
      else:
        self.turn_next = t + TURN_RETRY_S
      return
    if not self.turn_session:
      ready = self.turn_ready or self.turn_held   # already on disk: written while the lever was on, or kept (bcm_owed)
      if not self._mark_turn(self.link.address):
        self.error = "could not record the turn marker"
        self.beat = None   # no flash goes out: the first ON starts the rhythm
        self.turn_next = t + TURN_END_RETRY_S
        return
      self.turn_session = True
      self.turn_next = t   # the marker sync takes time: the first ON goes next step, on inputs read after it
      if not ready:
        return
    _, _, hold_on, night_on, test_on, beam_on = self._read_inputs(t)   # settings and IsOnroad as of now before every ON
    checking = self.check is not None and self.check["side"] == side
    side_on = checking or (self.hz_on if side == "hazard" else hold_on)
    if side is not None and not side_on or night and not night_on or test and test_on != test or hb and not self.hb_on:
      self.turn_side, self.turn_night, self.turn_test, self.turn_hb = None, False, 0, False
      if not (side_on and side is not None or night_on and night or test and test_on or hb and self.hb_on):
        self._turn_end(t)
      else:
        self.turn_next = t   # what is still on (or the other test bit) goes out next step
      return
    if beam and not beam_on:
      self.beam_left = 0
      self.turn_next = t   # the button was turned off (or the car): what is still on, or the end, goes out next step
      return
    self.turn_lit = True   # sent: it may have taken even without a confirmation, so a release follows either way
    if side is not None:
      self.flash_lit, self.flash_for = True, (side, side == self.own_side)
      self.beat = due = t if self.beat_new else self._due(t)   # the first flash starts the rhythm
      self.beat_new = self.last_flash = False
      self.flash_pass = bool(self.pass_signal)
      st = self._flash(True, turn_frame(base | SIDE_BITS[side], hold))
      self.error = "" if st == "ok" else f"BCM answer to turn on: {st}"
      self.turn_ack_side, self.turn_ack_mono = (side, t) if st == "ok" else (None, 0.0)   # t: sent no earlier than this
      if checking:
        self.check["sent"] += 1
        self.check["ok"] += st == "ok"
        self.check["first"] = self.check["first"] or t
      if st != "ok":
        self.beat = None   # the cluster shows what is known of the lamps then, not a rhythm they may not have
      else:
        self.pass_ack = self.pass_signal
        self.beam_lit = False   # the flash frame leaves the middle pair to the BCM
        self.hb_lit = bool(hold)
      self.turn_next = due + BLINK_ON_S
      return
    if beam:
      if self.beam_left == BEAM_FLASHES and self.now() - self.beam_from >= BEAM_PRESS_MAX_AGE_S:
        # The first ON waited too long (an earlier hand-back, the marker sync): too late to be the driver's flash.
        self.beam_left = 0
        self.turn_next = t
        cloudlog.info("obd_control: high beam press dropped (too late for its first flash)")
        return
      self.beam_lit = True   # sent: it may have taken even without a confirmation, so the OFF follows either way
      self.beam_left -= 1
      st = self._request(turn_frame(base, HIGH_BEAM_BIT), TURN_WAIT_S)
      self.hb_lit = st == "ok"
      cloudlog.info(f"obd_control: high beam flash{' with night mode' if night else ''}: {st}")
      self.error = "" if st == "ok" else f"BCM answer to high beam: {st}"
      self.turn_next = t + BEAM_ON_S
      return
    self.test_sent = self.test_sent or test   # sent: it may have taken even without a confirmation
    st = self._request(turn_frame(base, test or hold), TURN_WAIT_S)
    if test:
      cloudlog.info(f"obd_control: lamp test 0x{test:02X}{' with night mode' if night else ''}: {st}")
    self.hb_lit = st == "ok" and bool(hold)
    if st == "ok":
      self.beam_lit = False   # the steady frame carries no high-beam flash (a held beam is the hold's own)
      self._night_done(t)
      self.test_fails = self.hb_fails = 0
    elif test:
      # The test bit is the new part of the frame: its refusals count against it, not against night mode.
      self.test_fails += 1
      self.error = f"BCM answer to lamp test 0x{test:02X}: {st}"
      if self.test_fails >= TURN_END_FORCE_TRIES:
        self.test_gave_up = True   # this bit will not take: off until another number is picked
        cloudlog.warning(f"obd_control: lamp test 0x{test:02X} not taken {self.test_fails} times (last: {st}), given up")
      self.turn_next = t + TURN_END_RETRY_S
    elif hold:
      # The held beam is the part night mode does not need: its refusals count against it first, so night mode carries
      # on alone if that frame takes.
      self.hb_fails += 1
      self.error = f"BCM answer to high beam hold: {st}"
      if self.hb_fails >= TURN_END_FORCE_TRIES:
        self.hb_gave_up = True   # off until the button turns it off and on
        self.hb_lamp_seen = max(self.hb_lamp_seen, self.now())   # a switch-on from before does not count
        cloudlog.warning(f"obd_control: high beam hold not taken {self.hb_fails} times (last: {st}), given up")
      self.turn_next = t + TURN_END_RETRY_S
    else:
      self.night_fails += 1
      self.error = f"BCM answer to night mode: {st}"
      if self.night_fails >= TURN_END_FORCE_TRIES:
        self.night_gave_up = True   # the BCM will not take it: leave night mode off until it is turned off and on
      self.turn_next = t + TURN_END_RETRY_S

  def _due(self, t):
    """When the edge that goes out now should have gone: a little late, the rhythm stays where it was."""
    return self.turn_next if 0 <= t - self.turn_next < BLINK_CATCH_S else t

  def _flash(self, lit, frame):
    """One flash edge. The status file says so before the request goes out: the lamps change ~0.04 s after it, but the
    ELM327's prompt takes ~0.17 s (12/23 in the car), and a cluster told only then lagged the lamps by 0.15-0.25 s,
    never twice the same. An OFF the BCM did not take reads as lit again after this step."""
    self.flash_edge = lit
    self._publish()
    sent = self.now()
    try:
      return self._request(frame, TURN_WAIT_S)
    finally:
      self.flash_edge = None
      if self.turn_side in ("left", "right") and self.check is None:
        n = self.hold_note = self.hold_note or {"side": self.turn_side, "first": sent - self.lever_off, "late": 0.0, "slow": 0.0, "edges": 0}
        n["late"], n["slow"] = max(n["late"], sent - self.turn_next), max(n["slow"], self.now() - sent)
        n["edges"] += 1

  def _note_hold(self):
    """One line per held flash, to see on the road what a complaint about its rhythm was."""
    n, self.hold_note = self.hold_note, None
    if n:
      cloudlog.info(f"obd_control: held {n['side']}: first flash {n['first']:.2f} s after the lever, edges up to {n['late']:.2f} s late, "
                    f"slowest answer {n['slow']:.2f} s, {n['edges']} edges")

  def _night_done(self, t):
    self.night_sent, self.night_fails, self.error = True, 0, ""
    self.night_refresh = t + REFRESH_S

  def _turn_end(self, t, wait=TURN_WAIT_S, force=False, full=False):
    """Hand the turn lamps back to the BCM: the mask-0 release, then device control ends (AE 00, the documented full
    release). Only a confirmed AE 00 clears the marker. With pocket lamps lit, confirmed and still wanted (and not
    `full`), AE 00 waits: the confirmed mask-0 release is enough for now and the marker stays with bcm_owed, so AE 00
    goes out when the pocket lamps go off, or after a restart. The same goes for the driver's lever and the hazards: the
    mask alone gives the turn lamps back (12/23 in the car: the hazards pressed 0.5 s after a flash that had ended with
    the mask lit all four within 0.06 s, before any AE 00 could have reached the BCM), and AE 00 made the pocket lamps
    blink at every lever after a lane change. A mask the BCM does not confirm is followed by AE 00 at once then. Forced, or
    after TURN_END_FORCE_TRIES failed hand-backs, AE 00 goes out at once. Whenever AE 00 goes out with pocket lamps on,
    they count as unconfirmed and are lit again after a fresh settings check."""
    self.turn_session = False
    self.turn_side, self.turn_night, self.turn_test, self.turn_hb = None, False, 0, False
    self.beam_left = 0
    if self._status and self._status["turn"]:
      self._publish()   # as in _flash: the cluster goes dark with the lamps, not after the BCM's answer
    self._note_hold()
    if self.turn_held and self.turn_addr != self.link.address:
      self.error = "turn marker names another dongle"
      self.turn_next = t + TURN_END_RETRY_S
      return
    pocket_on = self._pocket_kept()
    # Lamp-test bits always go back with AE 00 (whether the mask alone hands an output back is not checked in the car).
    # (a window or the sunroof still moving keeps it back as well: AE 00 would stop it half-way)
    # (the lever with the high beam held as well: AE 00 as before, only the turn lamps were seen to come back)
    lever = self.lever and not self.full_owed and not self.beam_lit and not self.hb_lit
    keep_pocket = (pocket_on or self.body is not None) and (not full or lever) and not self.test_sent
    if force or self.turn_end_fails >= TURN_END_FORCE_TRIES:
      st = "forced"   # the hand-back keeps failing (refused or the link drops on it): end device control instead
    else:
      try:
        st = self._request(TURN_RELEASE, wait)
      except (OSError, ValueError):
        self._turn_failed(t, "link error")
        raise
      if st == "ok":
        # The mask is off: nothing is held any more. The marker stays until AE 00 is confirmed (whether the mask
        # alone gives the lamps back to the BCM is not checked in the car).
        self.turn_lit = self.flash_lit = self.night_sent = self.beam_lit = self.hb_lit = False
        self.turn_release_fails = 0
        if keep_pocket:
          self.bcm_owed, self.turn_end_fails, self.error = True, 0, ""
          self.turn_freed = self.lever
          return
      elif keep_pocket and not self.lever and self.turn_end_fails + 1 < TURN_END_FORCE_TRIES:
        self._turn_failed(t, st)
        return
    if pocket_on:
      self.state, self.next_refresh = "retry", 0.0   # AE 00 lets the pocket lamps go too: light them again
    try:
      end = self._request(END_CONTROL, wait)
    except (OSError, ValueError):
      if self.turn_held:
        self.full_owed = True
        self._turn_failed(t, "link error")
      raise
    if end == "ok":
      self.bcm_owed = self.full_owed = False
      self.test_sent = 0
      self._end_control_done(t)
      self._turn_done(t)
    elif self.turn_held:
      self.full_owed = True
      self._turn_failed(t, st if st != "ok" else end)
    else:
      self.error = f"BCM answer to end of control: {end}"
      self.turn_next = t + TURN_END_RETRY_S

  def _pocket_kept(self):
    """The pocket lamps are lit, confirmed and still wanted: an AE 00 would make them blink."""
    return self.lit and self.state == "on" and bool(self.inputs and self.inputs[0]) and not self.stopping

  def _body_waits(self):
    """The AE 00 after a window, the sunroof or the horn waits for the pocket lamps to go off: their own mask-0 frame was
    confirmed. Only in P: that the mask alone gives these back too (the switches in the doors, the horn button) is known
    from the turn lamps, not checked in the car, so driving off sends it."""
    return self.body_addr is not None and self.body is None and self.body_free and self.in_park and self._pocket_kept() \
      and not self.rev_lit and not self.full_owed

  def _turn_done(self, t):
    """After a confirmed AE 00 (or a release that ends a hold): the markers go."""
    # (reverse lamps still lit, through another dongle: their AE 00 mark stays)
    others = self.rev_lit or bool(self.body_addr)
    if (others or _set_marker(self.show_path, None)) and (not self.turn_held or self._mark_turn(None)):
      self.show_owed = others
      self.turn_lit = self.flash_lit = self.night_sent = self.beam_lit = self.hb_lit = False
      self.turn_end_fails = self.turn_release_fails = 0
      self.error = ""
    else:
      self.error = "could not clear the turn marker"
      self.turn_next = t + TURN_END_RETRY_S

  def _turn_failed(self, t, st):
    self.turn_end_fails += 1
    self.error = f"turn hand-back not confirmed: {st}"
    self.turn_next = t + TURN_END_RETRY_S

  def _end_control_done(self, t):
    """AE 00 was confirmed: every output went back to the BCM, the reverse lamps too (lit again next if still wanted)."""
    here = self.link.address if self.link is not None else None
    if self.rev_lit and here == self.rev_addr:
      self.rev_lit, self.rev_next = False, t
      self.rev_blink_lit = False
    if self.body_addr is not None and here == self.body_addr:
      self._body_over("unknown")   # the driver's signal needed AE 00 while it moved: it may have stopped half-way
      self.body_addr, self.body_free = None, False
    if self.show_owed and not self.show_active and not self.rev_lit and not self.body_addr \
        and _read_marker(self.show_path) in (here, None) and _set_marker(self.show_path, None):
      self.show_owed = False

  # --- reverse lamps ---------------------------------------------------------------------------------------------------
  def _reverse(self, t, recovering, idle=True, free=True):
    """The reverse lamps, CPID 2A. ObdReverseLamp holds them lit in any gear, moving or not (the driver's choice: to see
    behind in the dark), resent every REFRESH_S. A reverse blink press (ObdReverseButton) flashes them REV_FLASHES times
    fast, one edge per step with nothing else sent (`free`): ON, then the mask-0 OFF, which only darkens them between
    flashes; after the last OFF they are held again, or handed back. The hand-back is AE 00, never the mask alone:
    whether the mask gives an output back to the BCM (lit again in R) is not checked in the car. AE 00 lets the pocket
    lamps and CPID 02 go too; they light again."""
    ok = self._may_light() and not recovering and (not self.rev_lit or self.link.address == self.rev_addr)
    if self.rev_press is not None:
      if t - self.rev_press >= BEAM_PRESS_MAX_AGE_S:
        self.rev_press = None
        cloudlog.info("obd_control: reverse blink press dropped (no dongle, or a hand-back owed first)")
      elif ok and self.revb_on and not self._rev_blinking():
        self.rev_blink_left, self.rev_from, self.rev_press, self.rev_blink_next = REV_FLASHES, self.rev_press, None, t
        cloudlog.info("obd_control: reverse blink button")
    if not (ok and self.revb_on):
      self.rev_blink_left = 0   # the button or the car turned off, a hand-back owed first: no more flashes
    if self.rev_blink_lit and self.link.address == self.rev_addr:
      if t < self.rev_blink_next or not free:
        return
      st = self._request(REVERSE_OFF, TURN_WAIT_S)
      if st == "ok":
        self.rev_blink_lit, self.rev_blink_fails = False, 0
        self.rev_blink_next = t + (REV_OFF_S if self.rev_blink_left else 0.0)
        if not self.rev_blink_left:
          self.rev_next = t   # held: lit again at once; not: AE 00 hands them back
        return
      self.rev_blink_fails += 1
      self.error = f"BCM answer to reverse blink off: {st}"
      if self.rev_blink_fails >= TURN_END_FORCE_TRIES:
        self.rev_blink_left, self.rev_blink_lit, self.rev_blink_fails = 0, False, 0   # AE 00 (below) or the hold next
        self.rev_off_next = t
      else:
        self.rev_blink_next = t + TURN_RETRY_S
      return
    if self.rev_blink_left:
      if t < self.rev_blink_next or not free:
        return
      first = self.rev_blink_left == REV_FLASHES
      if first and self.now() - self.rev_from >= BEAM_PRESS_MAX_AGE_S:
        self.rev_blink_left = 0   # its first ON waited too long (an owed hand-back, the marker sync)
        cloudlog.info("obd_control: reverse blink press dropped (too late for its first flash)")
        return
      fresh = False
      if not self.rev_lit:
        if not _set_marker(self.show_path, self.link.address):   # on disk before the first ON: a crash ends in AE 00
          self.error, self.rev_blink_left = "could not record the reverse lamp marker", 0
          return
        fresh = not self.show_owed
        self.show_owed, self.rev_addr = True, self.link.address
      self._read_inputs(t)   # every ON: the button and the car as of now
      too_late = first and self.now() - self.rev_from >= BEAM_PRESS_MAX_AGE_S   # the marker sync took the rest
      if not self.revb_on or too_late:
        self.rev_blink_left = 0
        if too_late:
          cloudlog.info("obd_control: reverse blink press dropped (too late for its first flash)")
        if fresh:
          self._unmark_show()   # nothing went out: no AE 00 owed for it
        return
      self.rev_lit = self.rev_blink_lit = True   # sent: it may have taken even without a confirmation
      self.rev_blink_left -= 1
      st = self._request(REVERSE_ON, TURN_WAIT_S)
      self.error = "" if st == "ok" else f"BCM answer to reverse blink: {st}"
      self.rev_blink_next = t + REV_ON_S
      return
    want = self.rev_on and ok
    if want:
      if t < self.rev_next + (HAZARD_KEEP_S if self.turn_side is not None and self.rev_lit and not self.rev_fails else 0.0) \
          or not idle:
        return   # lit and resent not long ago, a refused ON waiting for its retry, or this step is taken
      fresh = False
      if not self.rev_lit:
        if not _set_marker(self.show_path, self.link.address):   # on disk before the first ON: a crash ends in AE 00
          self.error, self.rev_next = "could not record the reverse lamp marker", t + RETRY_S
          return
        fresh = not self.show_owed
        self.show_owed, self.rev_addr = True, self.link.address
      self._read_inputs(t)   # every ON (resends and retries too): the setting and the car as of now
      if not self.rev_on:
        if fresh:
          self._unmark_show()   # nothing went out: no AE 00 owed for it
        return   # switched off meanwhile: the hand-back (if one is owed) goes next step
      self.rev_lit = True   # sent: it may have taken even without a confirmation, so AE 00 follows either way
      st = self._request(REVERSE_ON, TURN_WAIT_S)
      if st == "ok":
        if self.rev_fails:
          self.error = ""
        self.rev_fails, self.rev_next = 0, t + REFRESH_S
      else:
        self.rev_fails += 1
        self.error = f"BCM answer to reverse lamps: {st}"
        self.rev_next = t + (REFRESH_S if self.rev_fails < TURN_END_FORCE_TRIES else RETRY_S)
      return
    if not self.rev_lit or t < self.rev_off_next or self.link.address != self.rev_addr:
      return   # nothing lit, an unconfirmed AE 00 waiting for its retry, or lit through another dongle (_owed: it is
               # connected next)
    st = self._request(END_CONTROL, TURN_WAIT_S)
    if st != "ok":
      self.error, self.rev_off_next = f"BCM answer to end of control (reverse lamps): {st}", t + TURN_END_RETRY_S
      return
    cloudlog.info("obd_control: reverse lamps handed back")
    self._all_handed_back(t)

  def _all_handed_back(self, t):
    """An AE 00 sent for one output was confirmed: the lamps we still want went too and are lit again."""
    self.bcm_owed = self.full_owed = False
    self.test_sent = 0
    self._end_control_done(t)
    if self.turn_held and self.turn_addr == self.link.address and not self.turn_session:
      self._turn_done(t)   # AE 00 handed an owed turn lamp back as well
    elif self.turn_session:
      self.turn_lit = self.flash_lit = self.night_sent = self.beam_lit = self.hb_lit = False   # let go too: light them again
      self.turn_next = t
    if self.lit:
      self.state, self.next_refresh = "retry", 0.0   # the pocket lamps went too: light them again

  def _unmark_show(self):
    """Take back an end-of-control mark written for reverse lamps that never went out."""
    if not self.show_active and _set_marker(self.show_path, None):
      self.show_owed = False

  # --- windows, sunroof, horn (the phone app) ----------------------------------------------------------------------------
  # --- the settings page's turn-signal test -----------------------------------------------------------------------------
  def _poll_check(self, t):
    m = signal_check(self.check_path, self.now)
    if m is None or m["id"] == self.check_seen:
      return
    self.check_seen = m["id"]
    self._check_over("busy")   # a newer press takes the place of one under way
    self.check = dict(m, sent=0, ok=0, first=None)
    self.next_params = 0.0     # the car, the master switch and the model as of now
    self.next_connect = min(self.next_connect, t)   # somebody is waiting: not at the retry time

  def _check_side(self, t, side, cs):
    """The side to flash: a real one (lane change, web hazards) as it is, else the one under test. Only in P at a
    standstill with the lever and the hazards off, CHECK_FLASHES times. The status file carries it like any other flash,
    so the cluster (b1_alerts) goes with the lamps here too. Ends the test with what became of it."""
    c = self.check
    if c is None:
      return side
    if side is not None or self.show_active:
      state = "busy"
    elif c["sent"] >= CHECK_FLASHES and not self.flash_lit:
      state = "ok" if c["ok"] >= CHECK_FLASHES - 1 else "failed"   # the last OFF was answered too
    elif cs is not None and not parked(cs):
      state = "not_parked"
    elif lamps_known(cs) and driver_signal(cs):
      state = "driver"
    elif c["sent"] and (self.turn_gave_up or t - c["first"] > CHECK_MAX_S):
      state = "failed"
    elif not c["sent"] and t - c["at"] > CHECK_WAIT_S:
      state = "no_dongle" if self.link is None else "failed"
    else:
      return c["side"] if not driver_signal(cs) else None   # (no carState yet: wait for it)
    self._check_over(state)
    return side

  def _check_over(self, state):
    if self.check is None:
      return
    c, self.check = self.check, None
    cloudlog.info(f"obd_control: turn signal test {c['side']}: {state} ({c['ok']}/{c['sent']} flashes answered)")
    try:
      with open(self.check_result_path + ".tmp", "w") as f:
        json.dump({"id": c["id"], "state": state}, f)
      os.replace(self.check_result_path + ".tmp", self.check_result_path)
    except OSError:
      cloudlog.exception("obd_control: could not answer the turn signal test")

  def _read_body(self):
    try:
      with open(self.body_path) as f:
        m = json.load(f)
      return {"id": str(m["id"]), "command": str(m["command"]), "until": float(m["until"])}
    except (OSError, ValueError, KeyError, TypeError):
      return None

  def _poll_body(self):
    if self.body_ask is not None and self.now() >= self.body_ask["until"]:
      self.body_ask = None   # too late: b1_remote says it was not sent
    m = self._read_body()
    if m is None or m["id"] == self.body_seen:
      return
    self.body_seen = m["id"]
    if m["command"] == "ROOF" or m["command"] in MOVES:
      self.body_ask = m

  def _body_answer(self, ident, state, roof=None):
    try:
      tmp = self.body_result_path + ".tmp"
      with open(tmp, "w") as f:
        json.dump({"id": ident, "state": state, "roof": roof}, f)
      os.replace(tmp, self.body_result_path)
      return True
    except OSError:
      return False

  def _body_over(self, state):
    """The held one ended without its own confirmed end: answered at once, with no sunroof position."""
    if self.body is not None:
      self.body_report = (self.body["id"], state)
      self.body = None
    if self.body_report is not None:
      self._body_answer(*self.body_report)
      self.body_report = None

  def _body_off(self, t):
    """Its time is up: the mask-0 frame (the BCM answered EE to it for all three CPIDs, 12/12), AE 00 when that fails."""
    end = self.body["fails"] >= TURN_END_FORCE_TRIES
    st = self._request(END_CONTROL if end else self.body["off"], TURN_WAIT_S)
    if st != "ok":
      self.body["fails"] += 1
      self.body["until"] = t + TURN_RETRY_S
      return
    self.body_report, self.body = (self.body["id"], "ok"), None
    self.body_free = not end
    if end:
      self._all_handed_back(t)

  def _body_step(self, t):
    """One request of a window, the sunroof or the horn, in a step nothing else used and no lamp flashes in: the answer
    with the sunroof position, the AE 00 owed, or the start of the next one."""
    if self.body is not None:
      return
    if self.body_report is not None:
      ident, state = self.body_report
      self._body_answer(ident, state, self._roof())
      self.body_report = None
    elif self.body_addr is not None and not self._body_waits():
      if t < self.body_next or self.link.address != self.body_addr:
        return
      if self._request(END_CONTROL, TURN_WAIT_S) == "ok":
        self._all_handed_back(t)
      else:
        self.body_next = t + TURN_END_RETRY_S
    elif self.body_ask is not None and self._may_light():
      ask, self.body_ask = self.body_ask, None
      if ask["command"] == "ROOF":
        self.body_report = (ask["id"], "ok")
        self._body_step(t)
        return
      frame, hold, _ = MOVES[ask["command"]]
      fresh = not self.show_owed
      if not _set_marker(self.show_path, self.link.address):   # on disk before the frame: a crash ends in AE 00
        return
      self.show_owed = True
      if self.now() >= ask["until"] or not self._body_answer(ask["id"], "sending"):
        if fresh:
          self._unmark_show()   # nothing went out: no AE 00 owed for it
        return
      self.body_addr, self.body_free = self.link.address, False   # sent: it may have taken even without a confirmation
      self.body = {"id": ask["id"], "off": _off(frame), "until": float("inf"), "fails": 0}
      st = self._request(frame, TURN_WAIT_S)
      cloudlog.info(f"obd_control: {ask['command']}: {st}")
      if st in ("ok", "busy"):   # busy: 7F AE 78, taken and answered later
        self.body["until"] = self.now() + hold
      else:
        self._body_over("refused" if st == "refused" else "unknown")

  def _roof(self):
    self.requests += 1
    m = re.search(r"6290E0([0-9A-F]{2})", "".join(self.link.cmd(ROOF_READ)).replace(" ", "").upper())
    return int(m[1], 16) if m else None

  # --- pocket lamps ----------------------------------------------------------------------------------------------------
  def _release(self, t, wait=2.0, split=False):
    """POCKET_OFF, then AE 00. With `split` (turn lamps held), AE 00 waits for the next step so the lever is read between."""
    if self.lit_addr != self.link.address:
      return   # the marker names another dongle, or none readable: never release (or forget it) through a guess
    st = "ok"
    if not self.pocket_off_done:
      st = self._request(POCKET_OFF, wait)
      if st == "ok":
        self.pocket_off_done = True
        if split:
          self.state, self.error, self.next_refresh = "releasing", "", t
          return
    if st == "ok":
      st = self._request(END_CONTROL, wait)
      if st == "ok":
        self.bcm_owed = self.full_owed = False
        self.test_sent = 0
        self._end_control_done(t)
      if st == "ok" and self.turn_held and self.turn_addr == self.link.address and not self.turn_session:
        self._turn_done(t)   # AE 00 handed the turn lamps back as well
      elif st == "ok" and self.turn_session:
        # AE 00 let the held turn lamps go too: light them again (the marker stays for this session)
        self.turn_lit = self.flash_lit = self.night_sent = self.beam_lit = self.hb_lit = False
        self.turn_next = t
      if st == "ok" and self._mark(None):
        self.pocket_off_done = False
        self.state, self.error = "idle", ""
        self.release_deadline = None
        if not self._keep_link():
          self._close()   # free the dongle for other tools
        else:
          self.state = "ready"
        return
    self.pocket_off_done = False   # a retry starts again from POCKET_OFF
    self._after(t, st, on=False)

  def _after(self, t, st, on):
    was_on = on and self.state == "on"
    if st == "ok":
      self.state, self.error = ("on" if on else "releasing"), ""
      self.next_refresh = t + REFRESH_S
    elif st == "busy":
      self.state, self.error = "busy", "BCM busy (7F AE 78)"
      self.busy_until = t + BUSY_BACKOFF_S
      if not self._keep_link():
        self._close()
        self.next_connect = self.busy_until
    else:
      self.state, self.error = "retry", f"BCM answer: {st}"
      # No answer to an ON (the dongle missed it): try again at the refresh pace, or the BCM lets the lamps go in the
      # meantime. Refusals and errors keep the slow retry.
      self.next_refresh = t + (REFRESH_S if on and st == "none" else RETRY_S)
      if was_on:
        cloudlog.warning(f"obd_control: pocket lamps, {self.error}")   # to see on the road what went with a lamp that blinked
        if st == "bus":
          # One frame of ours was lost (CAN ERROR, about once in ten minutes in the car on 12/25) and the next one was
          # fine: light them again in the next step. A second error in a row keeps the slow retry.
          self.next_refresh = t

  def stop(self):
    """On exit: one quick try to hand every lamp back (manager kills 5 s after asking; the BCM answers in about 30 ms).
    What does not go through keeps its marker, manager keeps the process wanted and the next start tries again."""
    self.stopping = True
    if self.stop_by is None:
      self.stop_by = self.now() + STOP_BUDGET_S
    if self.show_active:
      self._show_over("process stopped")   # the AE 00 below hands its lamps back (stopping: the pocket lamps too)
    if self.link is not None and not self.link.pending:
      try:
        if self.turn_lit or self.turn_held:
          self._turn_end(self.now(), wait=1.0, force=self.show_owed)
        if self.lit:
          self._release(self.now(), wait=1.0)
        if (self.rev_lit or self.body_addr) and self._request(END_CONTROL, 1.0) == "ok":
          self._end_control_done(self.now())
      except (OSError, ValueError):
        pass
    self._unready()
    self._body_over("unknown")
    self._close()
    self._publish()   # connected: false, so the web button says the dongle is gone instead of taking presses

  def _publish(self):
    connected = self.link is not None and self.link.connected()
    status = {"stopped": self.stopping, "state": self.state, "lit": self.lit, "connected": connected, "error": self.error,
              "dongle": self.link.address if self.link is not None else self.saved_addr,
              "pass_ready": self._pass_ready(connected),
              "turn": self.turn_side, "night": self.turn_night,
              "turn_own": self.turn_side is not None and self.turn_side == self.own_side,
              "test": self.turn_test, "turn_lit": self.turn_lit,
              "turn_ack": self.turn_ack_side if self.turn_ack_side == self.turn_side else None,
              "turn_ack_mono": self.turn_ack_mono if self.turn_ack_side == self.turn_side else 0.0,
              "turn_held": self.turn_held, "test_gave_up": self.test_gave_up, "night_gave_up": self.night_gave_up,
              "beam": bool(self.beam_left or self.beam_lit), "show": self.show_active, "reverse": self.rev_lit,
              "high_beam": bool(self.turn_hb and self.turn_lit and self.hb_lit), "reverse_blink": self._rev_blinking()}
    if self.armed:
      status["armed"] = self.armed   # b1_alerts looks as often as during a flash: the cluster's first one is on time too
      # ... and the board may go on by itself the moment the lever's signal ends: the dongle is there and ready for it
      status["take"] = connected and (self.turn_ready or self.turn_held) and not self.turn_gave_up and self._may_light()
    # (an OFF that failed leaves the other side lit: never shown as this one)
    lit = self.flash_lit and (self.flash_for is None or self.flash_for[0] == self.turn_side) if self.flash_edge is None else self.flash_edge
    status["flash"] = bool(self.turn_side and lit)
    # Told ahead of the first flash only when nothing but its time is left to wait for (the marker is on disk).
    if self.turn_side and self.beat is not None and connected and \
        (not self.beat_new or self.turn_ready or self.turn_held and not self.turn_session):
      status["beat"] = round(self.beat, 3)   # the board flashes the cluster by itself on this beat (b1_alerts)
    if self.pass_signal:
      status["pass_signal"] = self.pass_signal
      status["pass_ack"] = self.pass_ack if self.link is not None and not self.error and self.turn_side else 0
    elif (self.pass_handoff and self.link is not None and not self.error and
          not self.turn_held and not self.turn_session and not self.turn_lit and not self.turn_side):
      status["pass_handoff"] = self.pass_handoff
      status["pass_side"] = self.pass_side
    now = self.now()
    # Bound the age of idle readiness. Never refresh a flash or handoff ACK
    # just because this process is still running.
    interval = .25 if status["pass_ready"] else 1.
    heartbeat = not (self.pass_signal or self.pass_handoff) and now - self._status_at >= interval
    if status != self._status or heartbeat:
      try:
        tmp = self.status_path + ".tmp"
        with open(tmp, "w") as f:
          json.dump(dict(status, time=time.time(), mono=now), f)   # mono: the HUD's age check
        os.replace(tmp, self.status_path)
        self._status, self._status_at = status, now
      except OSError:
        pass
    return status


def fresh_inputs(sm, now=time.monotonic, now_ns=time.monotonic_ns, cs_max_age=INPUT_MAX_AGE_S):
  """(modelV2, carState), each None unless it was published and received within INPUT_MAX_AGE_S and is valid; carState
  also needs its CAN. The hold needs both, night mode only carState. Both publishers stamp logMonoTime with
  time.monotonic (cereal new_message)."""
  t, t_ns = now(), now_ns()

  def ok(s, age=INPUT_MAX_AGE_S):
    return bool(sm.recv_frame[s]) and t - sm.recv_time[s] < age and bool(sm.valid[s]) and \
      (t_ns - sm.logMonoTime[s]) * 1e-9 < age
  md = sm["modelV2"] if ok("modelV2") else None
  if md is not None and getattr(getattr(md, "meta", None), "passSignalStartMonoTime", 0):
    # Navigation may have changed since modeld requested the first flash.
    if (not ok("carrotMan", .3) or not sm.alive["carrotMan"] or sm.logMonoTime["carrotMan"] > t_ns or
        not current_highway(sm["carrotMan"], t_ns)):
      md = None
  cs = sm["carState"] if ok("carState", cs_max_age) else None
  if cs is not None and (not cs.canValid or cs.canTimeout):
    cs = None
  return md, cs


def _make_sm():
  from openpilot.cereal import messaging
  return messaging.SubMaster(["modelV2", "carState", "carrotMan"])


def run(ctl, loop_s=LOOP_S, fast_s=FAST_LOOP_S, make_sm=_make_sm):
  def _stop(*_):
    if ctl.stop_by is None:
      ctl.stop_by = ctl.now() + STOP_BUDGET_S   # an answer still in flight comes out of the hand-back's time
    link = ctl.link
    if link is not None and link.pending:
      ctl.stop_requested = True   # let the answer in flight finish: a cut-off answer leaves no link for the hand-back
      return
    raise Stop()

  old = {s: signal.signal(s, _stop) for s in (signal.SIGINT, signal.SIGTERM)}   # manager stops processes with SIGINT
  sm = None
  try:
    while not ctl.stop_requested:
      md = cs = None
      if ctl.turn_on and make_sm is not None:
        if sm is None:
          sm = make_sm()   # subscribed only once the hold is wanted
        sm.update(0)
        md, cs = fresh_inputs(sm, cs_max_age=SHOW_INPUT_MAX_AGE_S if (ctl.show_on or ctl.show_active) else INPUT_MAX_AGE_S)
      ctl.step(md, cs)
      if ctl.stop_requested:
        break
      # fast while a turn-lamp session lasts too: its end (AE 00) must not wait a slow loop after the settings went off
      pause = (SHOW_LOOP_S if ctl.show_active or ctl.blinking or ctl.hurry else
               fast_s if (ctl.turn_on or ctl.turn_lit or ctl.turn_session or ctl.body_addr) else loop_s)
      # a flash edge goes out when it is due, not up to a loop later: the rhythm stays even
      edge = ctl.turn_next - ctl.now() if ctl.turn_side is not None else 0.0
      time.sleep(min(pause, edge) if edge > 0 else pause)
  except Stop:
    pass
  finally:
    for s in old:
      signal.signal(s, signal.SIG_IGN)   # a second signal must not cut the lamp-off short
    try:
      ctl.stop()
    finally:
      for s, h in old.items():
        signal.signal(s, h)


def raise_priority():
  """A flash edge that waits for a processor is a late edge: 12/23 on the road this process had waited 177 s for one and
  run 46 s. Below openpilot's realtime processes, above everything else; without the right to, as before."""
  with suppress(OSError):
    os.setpriority(os.PRIO_PROCESS, 0, -10)


def main():
  raise_priority()
  from openpilot.common.params import Params
  run(ObdControl(Params()))


if __name__ == "__main__":
  main()
