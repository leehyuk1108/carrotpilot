import json
import os
import signal
import socket
import threading
import time
from pathlib import Path

import pytest

from openpilot.selfdrive.carrot import obd_control as oc

ADDR = "13:E0:2F:8D:4A:FB"


class FakeParams:
  def __init__(self, **values):
    self.v = {"IsOnroad": False, "ObdControl": True, "ObdPocketLight": False, "ObdTurnSignalHold": False,
              "ObdNightMode": False, "ObdLampTest": 0, "ObdHighBeamButton": False, "ObdLightShow": False,
              "ObdReverseLamp": False}
    self.v.update(values)

  def get_bool(self, k):
    return bool(self.v.get(k))

  def put_bool(self, k, v):
    self.v[k] = bool(v)

  def get_int(self, k):
    return int(self.v.get(k) or 0)

  def get(self, k):
    return self.v.get(k)


class FakeLink:
  def __init__(self, rig, address):
    self.rig = rig
    self.address = address
    self.pending = False
    self.closed = False

  def connected(self):
    return not self.closed

  def request(self, payload, wait=2.0):
    self.rig.waits.append((payload, wait))
    self.pending = True
    try:
      return self._request(payload)
    finally:
      self.pending = False

  def _request(self, payload):
    self.rig.sent.append(payload)
    self.rig.sent_to.append((payload, self.address))
    self.rig.lit_when_sent.append((payload, self.rig.marker()))
    self.rig.turn_when_sent.append((payload, self.rig.turn_marker()))
    self.rig.t += self.rig.req_s   # the dongle round trip, when a test sets one
    if payload in self.rig.raise_on or payload in self.rig.raise_always:
      self.rig.raise_on.discard(payload)
      raise OSError("ELM link closed")
    hook = self.rig.on_request.pop(payload, None)
    if hook:
      hook()
    return self.rig.answers.get(payload, "ok")

  def cmd(self, text, wait=2.0):
    self.rig.waits.append((text, wait))
    self.rig.sent.append(text)
    return ["12.4V"]

  def close(self):
    self.closed = True


class Rig:
  def __init__(self, tmp_path, lit=False, address=ADDR, brand=oc.TRAVERSE, turn_held=False, show_held=False, **params):
    self.params = FakeParams(**params)
    self.lit_path = str(tmp_path / "state" / "pocket_lit")
    self.turn_path = str(tmp_path / "state" / "turn_held")
    self.show_path = str(tmp_path / "state" / "light_show")
    if turn_held:
      oc._write_file(self.turn_path, (ADDR if turn_held is True else turn_held) + "\n")
    if show_held:
      oc._write_file(self.show_path, ADDR + "\n")
    self.address_path = str(tmp_path / "state" / "dongle_address")
    if lit:
      oc._write_file(self.lit_path, (ADDR if lit is True else lit) + "\n")
    if address:
      oc._write_file(self.address_path, address + "\n")
    self.t = 100.0
    self.sent = []
    self.waits = []
    self.answers = {}
    self.on_request = {}
    self.sent_to = []
    self.connects = []
    self.fail_connect = set()
    self.on_connect = None
    self.links = []
    self.lit_when_sent = []
    self.turn_when_sent = []
    self.raise_on = set()
    self.raise_always = set()
    self.req_s = 0.0
    self.brand_calls = 0
    self.brand_value = brand
    self.ctl = oc.ObdControl(self.params, connect=self._connect, model=self._brand,
                             now=lambda: self.t, lit_path=self.lit_path, address_path=self.address_path,
                             status_path=str(tmp_path / "status.json"), turn_path=self.turn_path,
                             beam_path=str(tmp_path / "beam"), show_path=self.show_path,
                             rev_blink_path=str(tmp_path / "rev_blink"), hb_lamp_path=str(tmp_path / "hb_lamp"),
                             body_path=str(tmp_path / "body"), body_result_path=str(tmp_path / "body_result"),
                             check_path=str(tmp_path / "check"), check_result_path=str(tmp_path / "check_result"),
                             load_path=str(tmp_path / "load_light"))
    self.load_path = str(tmp_path / "load_light")
    self.check_path, self.check_result_path = str(tmp_path / "check"), str(tmp_path / "check_result")
    self.body_path, self.body_result_path = str(tmp_path / "body"), str(tmp_path / "body_result")
    self.hb_lamp_path = str(tmp_path / "hb_lamp")
    self.beam_path = str(tmp_path / "beam")
    self.rev_blink_path = str(tmp_path / "rev_blink")

  def _brand(self):
    self.brand_calls += 1
    return self.brand_value

  def _connect(self, addr):
    self.connects.append(addr)
    if self.on_connect:
      self.on_connect()
    if addr in self.fail_connect or "*" in self.fail_connect:
      raise OSError("Host is down")
    link = FakeLink(self, addr)
    self.links.append(link)
    return link

  @property
  def lit(self):
    return os.path.exists(self.lit_path)

  def marker(self):
    return open(self.lit_path).read().strip() if os.path.isfile(self.lit_path) else None

  def turn_marker(self):
    return open(self.turn_path, errors="replace").read().strip() if os.path.isfile(self.turn_path) else None

  @property
  def turn_held(self):
    return os.path.exists(self.turn_path)

  def ask_body(self, command, ident="a", wait=12.0):
    oc._write_file(self.body_path, json.dumps({"id": ident, "command": command, "until": self.t + wait}))

  def body_answer(self):
    return json.load(open(self.body_result_path)) if os.path.isfile(self.body_result_path) else None

  def ask_check(self, side, ident="c", age=0.0):
    oc._write_file(self.check_path, json.dumps({"id": ident, "side": side, "at": self.t - age}))

  def check_answer(self):
    return json.load(open(self.check_result_path))["state"] if os.path.isfile(self.check_result_path) else None

  def step(self, dt=1.0, md=None, cs=None):
    self.t += dt
    return self.ctl.step(md, cs)

  def steps(self, n):
    for _ in range(int(n)):
      self.step()


def test_does_nothing_while_off(tmp_path):
  r = Rig(tmp_path, IsOnroad=True)
  r.steps(5)
  assert r.ctl.state == "idle" and r.connects == [] and r.sent == []


def test_lights_onroad_and_marks_before_sending(tmp_path):
  r = Rig(tmp_path, IsOnroad=True, ObdPocketLight=True)
  st = r.step()
  assert r.connects == [ADDR] and r.sent == [oc.POCKET_ON]
  assert r.lit_when_sent == [(oc.POCKET_ON, ADDR)]   # a crash right after sending still leaves "turn it off" behind
  assert st["state"] == "on" and st["lit"] and st["connected"]


def test_not_a_gm_never_lights(tmp_path):
  r = Rig(tmp_path, brand="hyundai", IsOnroad=True, ObdPocketLight=True)
  r.steps(30)
  assert r.connects == [] and r.sent == []
  assert r.brand_calls == 1   # read once per drive


def test_not_a_gm_still_turns_lamps_off(tmp_path):
  r = Rig(tmp_path, lit=True, brand="hyundai", IsOnroad=True, ObdPocketLight=True)
  r.step()
  assert r.sent == [oc.POCKET_OFF, oc.END_CONTROL] and not r.lit


def test_keepalive_and_refresh(tmp_path):
  r = Rig(tmp_path, IsOnroad=True, ObdPocketLight=True)
  r.steps(60)
  # 12/14 in the car the BCM let the pocket lamps go between the old 60 s resends: ON goes out every REFRESH_S
  assert 60 / oc.REFRESH_S - 1 <= r.sent.count(oc.POCKET_ON) <= 60 / oc.REFRESH_S + 1 and len(r.connects) == 1
  # ... and with ON alone every 2 s they still went dark ~1 s every ~6 s: TesterPresent every TESTER_S keeps them, and
  # keeps the link busy too (no ATRV while lit)
  # about every 2 s with the 1 s loop (TESTER_S plus the loop), well inside the ~5 s the BCM waits
  assert 60 / 2.5 <= r.sent.count(oc.TESTER_PRESENT) <= 60 / oc.TESTER_S + 1
  assert set(r.sent) == {oc.POCKET_ON, oc.TESTER_PRESENT}


def test_refresh_is_short_enough_for_the_bcm():
  # The BCM drops $AE outputs after a few seconds without a request (GMLAN's 5 s; the Mac panel's 2 s resend kept them
  # lit). Keep the resend well inside that, with room for a slow Bluetooth answer (TURN_WAIT_S).
  assert oc.REFRESH_S + oc.TURN_WAIT_S <= 3.5


def test_refresh_does_not_rewrite_the_marker(tmp_path, monkeypatch):
  r = Rig(tmp_path, IsOnroad=True, ObdPocketLight=True)
  writes = []
  real = oc._write_file
  monkeypatch.setattr(oc, "_write_file", lambda path, text: (writes.append(path), real(path, text)))
  r.steps(20)
  assert r.sent.count(oc.POCKET_ON) >= 9 and writes.count(r.lit_path) == 1 and r.marker() == ADDR


@pytest.mark.parametrize("change", ["IsOnroad", "ObdPocketLight"])
def test_turns_off_and_frees_the_dongle(tmp_path, change):
  r = Rig(tmp_path, IsOnroad=True, ObdPocketLight=True)
  r.step()
  r.params.v[change] = False
  st = r.step()
  assert r.sent[-2:] == [oc.POCKET_OFF, oc.END_CONTROL] and not r.lit
  assert r.links[-1].closed and not st["connected"] and st["state"] == "idle"
  n = len(r.sent)
  r.steps(30)
  assert len(r.sent) == n and len(r.connects) == 1


def test_start_with_lamps_left_on_turns_them_off(tmp_path):
  r = Rig(tmp_path, lit=True)   # offroad, setting off: a crash or reboot left them lit
  r.step()
  assert r.sent == [oc.POCKET_OFF, oc.END_CONTROL] and not r.lit


@pytest.mark.parametrize("which,answer", [(oc.POCKET_OFF, "none"), (oc.POCKET_OFF, "refused"), (oc.POCKET_OFF, "bus"),
                                          (oc.END_CONTROL, "none"), (oc.END_CONTROL, "refused"), (oc.END_CONTROL, "busy")])
def test_off_or_end_not_confirmed_keeps_the_marker_and_retries(tmp_path, which, answer):
  r = Rig(tmp_path, lit=True)
  r.answers[which] = answer
  r.step()
  assert r.lit
  r.answers.pop(which)
  r.steps(oc.BUSY_BACKOFF_S + 2)
  assert not r.lit and r.sent[-2:] == [oc.POCKET_OFF, oc.END_CONTROL]


def test_marker_that_cannot_be_written_blocks_on(tmp_path):
  r = Rig(tmp_path, IsOnroad=True, ObdPocketLight=True)
  os.makedirs(r.lit_path)   # a directory where the marker file should go: writing it fails
  r.step()
  assert oc.POCKET_ON not in r.sent and r.ctl.state == "retry"


def test_busy_backs_off(tmp_path):
  r = Rig(tmp_path, IsOnroad=True, ObdPocketLight=True)
  r.answers[oc.POCKET_ON] = "busy"
  assert r.step()["state"] == "busy" and r.links[-1].closed
  r.steps(oc.BUSY_BACKOFF_S - 2)
  assert len(r.connects) == 1
  r.answers[oc.POCKET_ON] = "ok"
  r.steps(4)
  assert len(r.connects) == 2 and r.ctl.state == "on"


def test_one_can_error_relights_at_once_and_a_second_waits(tmp_path):
  r = Rig(tmp_path, IsOnroad=True, ObdPocketLight=True)
  r.steps(3)
  assert r.ctl.state == "on"
  r.answers[oc.POCKET_ON] = "bus"
  while r.ctl.state == "on":
    r.step()
  n = r.sent.count(oc.POCKET_ON)
  r.answers[oc.POCKET_ON] = "ok"
  r.step()
  assert r.sent.count(oc.POCKET_ON) == n + 1 and r.ctl.state == "on" and r.ctl.error == ""   # not 15 s later
  r.answers[oc.POCKET_ON] = "bus"
  while r.ctl.state == "on":
    r.step()
  r.step()   # the quick one fails too
  n = r.sent.count(oc.POCKET_ON)
  r.steps(oc.RETRY_S - 2)
  assert r.sent.count(oc.POCKET_ON) == n and r.sent.count(oc.TESTER_PRESENT) > 3   # what is lit is still kept
  r.answers[oc.POCKET_ON] = "ok"
  r.steps(3)
  assert r.ctl.state == "on"


@pytest.mark.parametrize("answer", ["refused", "busy"])
def test_a_refusal_is_not_repeated_at_once(tmp_path, answer):
  r = Rig(tmp_path, IsOnroad=True, ObdPocketLight=True)
  r.steps(3)
  r.answers[oc.POCKET_ON] = answer
  while r.ctl.state == "on":
    r.step()
  n = r.sent.count(oc.POCKET_ON)
  r.steps(oc.RETRY_S - 2)
  assert r.sent.count(oc.POCKET_ON) == n


def test_connect_failure_retries_later(tmp_path):
  r = Rig(tmp_path, IsOnroad=True, ObdPocketLight=True)
  r.fail_connect = {"*"}
  r.step()
  r.steps(oc.RETRY_S - 2)
  assert len(r.connects) == 1
  r.fail_connect = set()
  r.steps(3)
  assert r.ctl.state == "on" and len(r.connects) == 2


def test_turned_off_while_connecting_sends_off_not_on(tmp_path):
  r = Rig(tmp_path, lit=True, IsOnroad=True, ObdPocketLight=True)
  r.on_connect = lambda: r.params.v.update(IsOnroad=False, ObdPocketLight=False)
  r.step()
  assert oc.POCKET_ON not in r.sent and r.sent[:2] == [oc.POCKET_OFF, oc.END_CONTROL]


def test_offroad_gives_up_after_the_limit_then_retries_next_drive_with_setting_off(tmp_path):
  r = Rig(tmp_path, lit=True)
  r.fail_connect = {"*"}   # the dongle sleeps with the car off
  r.step()
  r.t += oc.RELEASE_GIVE_UP_S + 1
  assert r.step()["state"] == "gave_up" and r.lit
  n = len(r.connects)
  r.steps(60)
  assert len(r.connects) == n
  r.fail_connect = set()
  r.params.v["IsOnroad"] = True   # next drive, setting still off
  r.steps(oc.RETRY_S + 1)
  assert not r.lit and r.sent[-2:] == [oc.POCKET_OFF, oc.END_CONTROL]


def test_onroad_never_gives_up_releasing(tmp_path):
  r = Rig(tmp_path, lit=True, IsOnroad=True)
  r.fail_connect = {"*"}
  r.t += oc.RELEASE_GIVE_UP_S * 2
  r.steps(oc.RETRY_S + 1)
  assert r.ctl.state != "gave_up" and len(r.connects) >= 2


def test_stop_turns_off(tmp_path):
  r = Rig(tmp_path, IsOnroad=True, ObdPocketLight=True)
  r.step()
  r.ctl.stop()
  assert r.sent[-2:] == [oc.POCKET_OFF, oc.END_CONTROL] and not r.lit


def test_a_slow_hand_back_stops_within_the_budget(tmp_path):
  # every round trip slow (a BLE link in trouble): the hand-back stops asking once STOP_BUDGET_S from the signal is gone,
  # well inside manager's 5 s, and what did not go through keeps its marker for the next start
  r = turn_rig(tmp_path, ObdPocketLight=True)
  r.step(1.0)
  run_for(r, 0.1, model("laneChangeLeft"), car())
  r.req_s = 0.6   # four hand-back requests: 2.4 s without the budget
  n, start = len(r.sent), r.t
  r.ctl.stop()
  assert r.sent[n:] == [oc.TURN_RELEASE, oc.END_CONTROL, oc.POCKET_OFF]   # the last END_CONTROL is not asked
  assert r.t - start <= oc.STOP_BUDGET_S + r.req_s
  assert r.waits[-1][1] <= oc.STOP_BUDGET_S - 2 * r.req_s + 1e-9
  assert r.ctl.lit and r.ctl.link is None   # the pocket lamps keep their marker for the next start


def test_stop_without_confirmation_keeps_the_marker(tmp_path):
  r = Rig(tmp_path, IsOnroad=True, ObdPocketLight=True)
  r.step()
  r.answers[oc.END_CONTROL] = "none"
  r.ctl.stop()
  assert r.lit


def test_registration_wakes_an_idle_controller_without_a_restart(tmp_path):
  r = Rig(tmp_path, address=None, IsOnroad=True, ObdPocketLight=True)
  r.steps(120)
  assert r.connects == [] and r.ctl.state == "no_dongle" and not os.path.exists(r.address_path)
  oc._write_file(r.address_path, ADDR + "\n")
  r.step(1.1)
  assert r.connects == [ADDR] and r.ctl.state == "on"


def test_reconnect_retries_only_the_saved_dongle(tmp_path):
  r = Rig(tmp_path, IsOnroad=True, ObdPocketLight=True)
  r.fail_connect.add(ADDR)
  r.step()
  r.fail_connect.clear()
  r.step()
  assert r.connects == [ADDR]
  oc._write_file(r.address_path, ADDR + "\n")
  r.step(1.1)
  assert r.connects == [ADDR, ADDR] and r.ctl.state == "on"


def test_stop_signal_cuts_a_connect_short(tmp_path):
  r = Rig(tmp_path, IsOnroad=True, ObdPocketLight=True)
  r.ctl.connect = lambda _: time.sleep(8)
  threading.Timer(0.3, os.kill, (os.getpid(), signal.SIGINT)).start()
  start = time.monotonic()
  oc.run(r.ctl, loop_s=0.05)
  assert time.monotonic() - start < 2.0
  assert signal.getsignal(signal.SIGINT) is signal.default_int_handler


class FakeSock:
  def __init__(self, reply):
    self.reply = reply
    self.out = []
    self.pending = b""

  def settimeout(self, t):
    pass

  def sendall(self, data):
    cmd = data.decode().strip()
    self.out.append(cmd)
    self.pending = self.reply(cmd).encode()

  def recv(self, n):
    if not self.pending:
      raise socket.timeout()
    d, self.pending = self.pending, b""
    return d

  def close(self):
    pass


def elm_reply(cmd, answer="EE1B\r\r>", refuse=None):
  if cmd == refuse:
    return "?\r\r>"
  if cmd == "ATZ":
    return "\r\rELM327 v2.3\r\r>"
  if cmd.startswith("AT"):
    return "OK\r\r>"
  return answer


def elm_with(answer):
  return oc.ElmLink(FakeSock(lambda cmd: elm_reply(cmd, answer)))


@pytest.mark.parametrize("answer,status", [
  ("EE1B\r\r>", "ok"),
  ("7F AE 78\rEE 1B\r\r>", "ok"),
  ("7FAE78\r\r>", "busy"),
  ("7F AE 31\r\r>", "refused"),
  ("CAN ERROR\r\r>", "bus"),
  ("NO DATA\r\r>", "none"),
  ("EE\r1B\r\r>", "none"),             # split over two lines is not a confirmation
  ("EE1B\r7F AE 31\r\r>", "refused"),
  ("EE1B\r41 0C 1A F8\r\r>", "none"),  # anything else in the answer
])
def test_request_answers(answer, status):
  assert elm_with(answer).request(oc.POCKET_ON) == status


def test_two_prompts_in_one_read_is_not_trusted():
  with pytest.raises(OSError):
    elm_with("EE1B\r>\r7F AE 31\r\r>").request(oc.POCKET_OFF)


def test_end_control_confirmation():
  assert elm_with("EE00\r\r>").request(oc.END_CONTROL) == "ok"
  assert elm_with("EE1B\r\r>").request(oc.END_CONTROL) == "none"


@pytest.mark.parametrize("refuse", ["ATZ", "ATSP6", "ATSH241", "ATCRA641", "ATCAF1"])
def test_link_setup_must_be_accepted(refuse):
  with pytest.raises(OSError):
    oc.ElmLink(FakeSock(lambda cmd: elm_reply(cmd, refuse=refuse)))


def test_link_sets_up_the_bcm_and_sends_nothing_else():
  sock = FakeSock(elm_reply)
  link = oc.ElmLink(sock)
  assert sock.out[0] == "ATZ" and "ATSH241" in sock.out and "ATCRA641" in sock.out
  assert all(c.startswith("AT") for c in sock.out)
  for bad in ("AE15FFFFFFFFFF", "AE1BFFFFFFFF", "AE02F0F0FDFD00", "AE210000FFFF", "ATSH7E0", "3E00", "14FFFFFF", "ATMA",
              "AE7420200", "AE742020", "AE10FFFF000000", "AE3BFFFFFFFFFF", "AE4CFFFFFFFFFF", "AE22FFFFFFFF", "AE5DFFFFFFFFFF", "AE49FFFFFFFFFF",
              "ae1bffffffffff", "AE1BFFFFFFFFFF\rAE15FF"):
    with pytest.raises(ValueError):
      link.cmd(bad)


def test_manager_runs_it_only_for_a_gm_or_while_lamps_are_lit(tmp_path, monkeypatch):
  from types import SimpleNamespace
  pytest.importorskip("openpilot.common.params_pyx")   # native Params: runs on the device
  from openpilot.system.manager import process_config as pc
  lit, held, show = tmp_path / "pocket_lit", tmp_path / "turn_held", tmp_path / "light_show"
  monkeypatch.setattr(oc, "LIT_PATH", str(lit))
  monkeypatch.setattr(oc, "TURN_PATH", str(held))
  monkeypatch.setattr(oc, "SHOW_PATH", str(show))
  gm, hyundai = SimpleNamespace(carFingerprint=oc.TRAVERSE), SimpleNamespace(carFingerprint="HYUNDAI_IONIQ_5")
  on, off, turn = FakeParams(ObdPocketLight=True), FakeParams(ObdPocketLight=False), FakeParams(ObdTurnSignalHold=True)
  assert pc.obd_control(True, on, gm)
  assert pc.obd_control(True, on, SimpleNamespace(carFingerprint="CHEVROLET_BOLT_EUV"))   # any GM, not only the Traverse
  assert not pc.obd_control(True, on, hyundai)
  assert pc.obd_control(True, turn, gm)
  assert pc.obd_control(True, FakeParams(ObdNightMode=True), gm)
  assert not pc.obd_control(True, FakeParams(ObdNightMode=True), hyundai)
  assert pc.obd_control(True, FakeParams(ObdLampTest=3), gm)
  assert not pc.obd_control(True, FakeParams(ObdLampTest=3), hyundai)
  assert not pc.obd_control(False, FakeParams(ObdLampTest=3), gm)
  assert pc.obd_control(True, FakeParams(ObdHighBeamButton=True), gm)
  assert not pc.obd_control(True, FakeParams(ObdPocketLight=True, ObdTurnSignalHold=True, ObdControl=False), gm)
  assert not pc.obd_control(True, FakeParams(ObdHighBeamButton=True), hyundai)
  assert not pc.obd_control(False, FakeParams(ObdHighBeamButton=True), gm)
  assert pc.obd_control(True, FakeParams(ObdLightShow=True), gm)
  assert pc.obd_control(True, FakeParams(ObdReverseLamp=True), gm)
  assert not pc.obd_control(True, FakeParams(ObdReverseLamp=True), hyundai)
  assert not pc.obd_control(True, FakeParams(ObdLightShow=True), hyundai)
  assert not pc.obd_control(False, on, gm)
  assert not pc.obd_control(False, turn, gm)
  assert not pc.obd_control(True, on, hyundai)
  assert not pc.obd_control(True, turn, hyundai)
  assert not pc.obd_control(True, off, gm)
  assert not pc.obd_control(True, on, None)
  lit.write_text("1\n")
  assert pc.obd_control(False, off, hyundai)
  assert pc.obd_control(True, FakeParams(ObdPocketLight=True, ObdControl=False), gm)   # lit lamps still go back first
  lit.unlink()
  held.write_text("1\n")
  assert pc.obd_control(False, off, hyundai)


def test_stop_signal_during_the_brand_read_is_not_swallowed(tmp_path):
  r = Rig(tmp_path, IsOnroad=True, ObdPocketLight=True)
  r.ctl.model = lambda: time.sleep(8) or oc.TRAVERSE
  threading.Timer(0.3, os.kill, (os.getpid(), signal.SIGINT)).start()
  start = time.monotonic()
  oc.run(r.ctl, loop_s=0.05)
  assert time.monotonic() - start < 2.0


def test_interrupted_link_is_not_trusted_for_the_lamp_off(tmp_path):
  r = Rig(tmp_path, IsOnroad=True, ObdPocketLight=True)
  r.step()
  r.links[-1].pending = True   # stopped while waiting for an answer
  n = len(r.sent)
  r.ctl.stop()
  assert len(r.sent) == n and r.lit and r.links[-1].closed


def test_elm_refuses_new_commands_after_an_interrupted_one():
  link = elm_with("EE1B\r\r>")
  link.pending = True
  with pytest.raises(OSError):
    link.request(oc.POCKET_OFF)


def test_marker_names_the_dongle_and_only_that_one_turns_lamps_off(tmp_path):
  other = "11:22:33:44:55:66"
  r = Rig(tmp_path, lit=other, address=ADDR)   # lit through another dongle; a different one is saved
  r.step()
  assert r.connects == [other] and set(a for _, a in r.sent_to) == {other} and not r.lit


def test_marker_without_a_dongle_never_releases_through_a_guess(tmp_path):
  r = Rig(tmp_path, address=None)
  oc._write_file(r.lit_path, "1\n")   # unreadable address
  r.ctl = oc.ObdControl(r.params, connect=r._connect, model=r._brand, now=lambda: r.t,
                        lit_path=r.lit_path, address_path=r.address_path, status_path=str(tmp_path / "s.json"),
                        turn_path=r.turn_path)
  r.steps(60)
  assert r.connects == [] and r.lit


def test_late_carparams_still_lights_this_drive(tmp_path):
  r = Rig(tmp_path, brand="", IsOnroad=True, ObdPocketLight=True)
  r.steps(5)
  assert r.sent == []
  r.brand_value = oc.TRAVERSE
  r.step()
  assert r.sent == [oc.POCKET_ON]


def test_release_retries_are_spaced(tmp_path):
  r = Rig(tmp_path, IsOnroad=True, ObdPocketLight=True)
  r.step()
  r.params.v["ObdPocketLight"] = False
  r.answers[oc.END_CONTROL] = "refused"
  r.steps(3600)
  assert r.sent.count(oc.POCKET_OFF) <= 3600 / oc.RETRY_S + 2 and r.lit


def test_turning_off_goes_out_at_once_even_right_after_on(tmp_path):
  r = Rig(tmp_path, IsOnroad=True, ObdPocketLight=True)
  r.step()
  r.params.v["ObdPocketLight"] = False
  r.step()
  assert r.sent[-2:] == [oc.POCKET_OFF, oc.END_CONTROL] and not r.lit


# --- turn-signal hold ---------------------------------------------------------------------------------------------------
from types import SimpleNamespace as NS   # noqa: E402

LANE = 3.5


def model(desire="none", hold="none", lines=None, phase=None):
  """modelV2 with laneLines 0-3; lines = (|y| of line 1, |y| of line 2) at the car, or None for no lane lines."""
  ll = [NS(y=[0.0]) for _ in range(4)] if lines is not None else []
  if lines is not None:
    ll[1].y, ll[2].y = [lines[0]], [-lines[1]]
  if phase is None:
    phase = "laneChangeStarting" if desire.startswith("laneChange") else "off"
  return NS(meta=NS(desire=desire, laneChangeBlinkerHold=hold, laneChangeState=phase), laneLines=ll)


def car(left=False, right=False, hazard=False, lamps=True, gear="drive", standstill=False):
  return NS(leftBlinker=left, rightBlinker=right, hazardLights=hazard, canValid=True, canTimeout=False,
            exteriorLamps=NS(valid=lamps), gearShifter=gear, standstill=standstill)


def turn_rig(tmp_path, **kw):
  params = dict(IsOnroad=True, ObdTurnSignalHold=True)
  params.update(kw.pop("params", {}))
  return Rig(tmp_path, **kw, **params)


def run_for(r, seconds, md, cs, dt=0.05):
  for _ in range(int(round(seconds / dt))):
    r.step(dt, md, cs)


def let_go(r, cs=None):
  """The lane change is over: the flash that is lit lasts out its time, then the lamps go back."""
  for _ in range(10):
    r.step(0.05, model(), cs or car())
    if r.ctl.turn_side is None:
      return
  raise AssertionError("the held flash does not end")


def test_pass_readiness_detects_transport_hangup_without_writing():
  link = oc.ElmLink.__new__(oc.ElmLink)
  link.s, peer = socket.socketpair()
  with link.s:
    with peer:
      assert link.connected()
      peer.setblocking(False)
      with pytest.raises(BlockingIOError):
        peer.recv(1)
    assert not link.connected()
  assert not link.connected()


def test_pass_link_heartbeat_expires_and_does_not_extend_an_ack(tmp_path):
  from openpilot.selfdrive.carrot.pass_conditions import pass_link_status
  r = turn_rig(tmp_path)
  r.step(1., model(), car())
  c = r.ctl
  now = round(r.t * 1e9)
  assert pass_link_status(now, c.status_path)
  assert pass_link_status(now + 550_000_001, c.status_path) is None
  r.t += .3
  c._publish()
  assert pass_link_status(now + 600_000_000, c.status_path)
  c.pass_signal = c.pass_ack = now
  c.turn_side = "left"
  c._publish()
  r.t += .6
  c._publish()
  assert pass_link_status(round(r.t * 1e9), c.status_path) is None


def test_hold_rule_follows_the_lane_change_and_the_lever():
  h = oc.LaneChangeHold()
  assert h.update(model(), car()) is None
  assert h.update(model("laneChangeLeft"), car()) == "left"
  assert h.update(model("laneChangeLeft"), car(left=True)) is None     # the lever is flashing it itself
  assert h.update(model("laneChangeLeft"), car(right=True)) is None
  assert h.update(model("laneChangeRight"), car()) == "right"
  assert h.update(model("none", hold="right"), car()) == "right"     # lever-requested change waiting / queued
  assert h.update(model("laneChangeLeft", hold="right"), car()) == "right"
  assert h.update(None, car()) is None and h.update(model("laneChangeLeft"), None) is None   # stale input


def own_move(side, **kw):
  m = model(**kw)
  m.meta.modelLaneChange = side
  return m


def test_hold_rule_lights_the_side_the_model_goes_over_to_on_its_own():
  h = oc.LaneChangeHold()
  assert h.update(own_move("left"), car()) == "left" and h.update(own_move("right"), car()) == "right"
  assert h.update(own_move("none"), car()) is None
  assert h.update(own_move("left"), car(left=True)) is None and h.waiting == "left"   # the lever's own flashes, then ours
  assert h.update(own_move("left"), car(right=True)) is None and h.waiting is None
  assert h.update(own_move("left"), car(hazard=True)) is None
  assert h.update(own_move("left"), car(lamps=False)) is None
  assert h.update(own_move("left", hold="right"), car()) == "right"           # what was asked for goes first
  assert h.update(own_move("left", desire="laneChangeRight"), car()) == "right"


def test_the_models_own_move_goes_before_the_rest_of_a_change_that_is_over():
  h, t = oc.LaneChangeHold(), 10.0
  for y in (1.7, 1.4, 1.1):
    t += 0.05
    assert h.update(model("laneChangeLeft", lines=(y, 3.5 - y)), car(), t) == "left"
  still = model(lines=(1.0, 2.5))
  assert h.update(still, car(), t + 0.05) == "left" and h.drift is not None and not h.own   # the car still goes over
  still.meta.modelLaneChange = "right"
  assert h.update(still, car(), t + 0.10) == "right" and h.own
  still.meta.modelLaneChange = "none"
  assert h.update(still, car(), t + 0.15) is None                                          # and the old one is forgotten


def test_the_status_says_whose_lamp_it_is_until_it_is_out(tmp_path):
  from openpilot.selfdrive.controls.lib.desire_lib.web_lane import read_turn_status
  r = turn_rig(tmp_path)

  def seen():
    raw = json.loads(Path(r.ctl.status_path).read_text())
    return raw["turn"], raw["turn_own"], read_turn_status(raw["mono"], r.ctl.status_path)["turn"]
  run_for(r, 1.0, own_move("none"), car())
  assert seen() == (None, False, None)
  run_for(r, 1.0, own_move("left"), car())
  assert seen() == ("left", True, None)              # nobody has to wait for it
  run_for(r, 0.1, own_move("none", hold="left"), car())
  assert seen() == ("left", False, "left")           # somebody asked for that side by now
  let_go(r)
  assert seen() == (None, False, None)
  run_for(r, 0.3, own_move("left"), car())
  r.step(0.05, own_move("none", hold="right"), car())
  while r.ctl.turn_side == "left":                   # its last flash lasts out its time
    assert seen() == ("left", True, None)
    r.step(0.05, own_move("none", hold="right"), car())
  assert seen() == ("right", False, "right")


@pytest.mark.parametrize("answer", ["refused", "none"])
def test_a_side_that_would_not_go_off_is_not_shown_as_the_one_asked_for_since(tmp_path, answer):
  r = turn_rig(tmp_path)
  r.step(1.0)
  run_for(r, 0.15, own_move("left"), car())
  assert r.ctl.flash_lit and r.ctl.turn_side == "left"
  r.answers[oc.turn_frame(0)] = answer
  n = len(r.sent)
  while oc.TURN_ON["right"] not in r.sent and len(r.sent) - n < oc.TURN_END_FORCE_TRIES:
    r.step(0.05, own_move("left", hold="right"), car())
    raw = json.loads(Path(r.ctl.status_path).read_text())
    assert not raw["flash"] and raw["turn_ack"] is None, raw


@pytest.mark.parametrize("asked", ["left", "right", "hazard"])
def test_a_given_up_move_of_the_model_does_not_keep_what_is_asked_for_dark(tmp_path, asked):
  """No frame in between with nothing to flash: the move goes on while the button or ATC comes."""
  r = turn_rig(tmp_path, params=dict(ObdTurnButtons=True))
  r.step(1.0)
  run_for(r, 0.1, own_move("left"), car())
  r.answers[oc.turn_frame(0)] = "refused"
  for _ in range(100):
    r.step(0.05, own_move("left"), car())
    if r.ctl.turn_gave_up and not r.turn_held:
      break
  r.answers.clear()
  n = len(r.sent)
  run_for(r, 1.0, own_move("left"), car())
  assert ae(r, n) == [] and r.ctl.turn_gave_up      # the move itself stays dark until it is over
  if asked == "hazard":
    r.params.v["ObdHazardLamp"] = True
  run_for(r, 1.0, own_move("left", **({} if asked == "hazard" else {"hold": asked})), car())
  assert r.ctl.turn_side == asked and r.ctl.turn_ack_side == asked and not r.ctl.turn_gave_up
  r.params.v["ObdHazardLamp"] = False                # over: the move that gave up is still the same one
  run_for(r, 1.0, own_move("left"), car())
  n = len(r.sent)
  run_for(r, 2.0, own_move("left"), car())
  assert ae(r, n) == [] and r.ctl.turn_side is None
  run_for(r, 0.1, own_move("none"), car())
  run_for(r, 0.5, own_move("left"), car())           # the next one flashes
  assert r.ctl.turn_side == r.ctl.turn_ack_side == "left"


@pytest.mark.parametrize("asked", ["left", "right", "hazard"])
@pytest.mark.parametrize("night", [False, True])
@pytest.mark.parametrize("comes", ["at once", "while the hand-back is still owed", "during the move"])
def test_a_request_that_gave_up_is_over_when_only_the_models_move_is_left(tmp_path, asked, night, comes):
  """The web hazards go off and the model moves over in the same step; the next request comes before that move ends."""
  r = turn_rig(tmp_path, params=dict(ObdTurnButtons=True, ObdHazardLamp=True, ObdNightMode=night))
  for _ in range(100):
    r.step(0.05, own_move("none"), car())
    if r.ctl.turn_side == "hazard" and r.ctl.flash_lit:
      break
  r.params.v["ObdHazardLamp"] = False
  off = oc.turn_frame((oc.NIGHT_BITS & ~oc.SIDE_BITS["left"]) if night else 0)
  r.answers[off] = "refused"
  if comes == "while the hand-back is still owed":
    r.answers[oc.END_CONTROL] = "refused"
  n = len(r.sent)
  for _ in range(100):
    r.step(0.05, own_move("left"), car())
    if oc.END_CONTROL in r.sent[n:]:
      break
  assert not r.ctl.gave_up_own and r.ctl.turn_held == (comes == "while the hand-back is still owed")
  if comes == "during the move":
    r.answers.clear()
    run_for(r, 1.0, own_move("left"), car())
    assert r.ctl.turn_side == r.ctl.turn_ack_side == "left" and not r.ctl.turn_gave_up    # nobody's request: not the one that failed
  if asked == "hazard":
    r.params.v["ObdHazardLamp"] = True
  n = len(r.sent)
  if r.ctl.turn_held and comes != "during the move":
    run_for(r, 0.2, own_move("left", **({} if asked == "hazard" else {"hold": asked})), car())
    assert ae(r, n) == [] and r.ctl.turn_side is None   # nothing lights before it is handed back
  r.answers.clear()
  run_for(r, 3.0, own_move("left", **({} if asked == "hazard" else {"hold": asked})), car())
  assert r.ctl.turn_side == r.ctl.turn_ack_side == asked


def test_a_request_that_gave_up_stays_dark_while_it_lasts(tmp_path):
  r = turn_rig(tmp_path)
  r.step(1.0)
  run_for(r, 0.1, own_move("left", hold="right"), car())
  r.answers[oc.turn_frame(0)] = "refused"
  for _ in range(100):
    r.step(0.05, own_move("left", hold="right"), car())
    if r.ctl.turn_gave_up:
      break
  r.answers.clear()
  n = len(r.sent)
  run_for(r, 2.0, own_move("left", hold="right"), car())
  assert ae(r, n) == [] and r.ctl.turn_gave_up


@pytest.mark.parametrize("then", ["none", "right"])
def test_a_side_nobody_wants_any_more_is_not_told_on_over_a_lost_link(tmp_path, then):
  """The cluster, the seat and the reverse hazards go by it; the dongle's status goes on being written every second."""
  r = turn_rig(tmp_path)

  def seen():
    raw = json.loads(Path(r.ctl.status_path).read_text())
    return raw["turn"], raw["flash"], raw["turn_own"], raw["connected"], raw["turn_held"]
  r.step(1.0)
  run_for(r, 0.15, own_move("left"), car())
  assert seen() == ("left", True, True, True, True)
  r.raise_always.add(oc.turn_frame(0))
  r.fail_connect.add("*")
  while r.ctl.link is not None:
    r.step(0.05, own_move("left"), car())
  run_for(r, 0.5, own_move("left"), car())
  assert seen()[0] == "left" and not seen()[3]        # it still goes over: the flash comes back with the link
  md = own_move("none") if then == "none" else own_move("none", hold="right")
  run_for(r, 3.0, md, car())
  assert seen() == (None, False, False, False, True)   # what may still be lit is handed back once the link is there
  run_for(r, 1.0, own_move("left"), car())
  assert seen() == (None, False, False, False, True) and r.ctl.turn_ack_side is None      # another move: not lit yet
  run_for(r, 0.1, own_move("none"), car())
  r.raise_always.clear()
  r.fail_connect.clear()
  run_for(r, 5.0, own_move("none"), car())
  assert seen() == (None, False, False, True, False)


def test_the_hazards_from_the_web_are_never_the_models(tmp_path):
  r = turn_rig(tmp_path, params=dict(ObdTurnButtons=True))
  r.step(1.0)
  run_for(r, 0.5, own_move("left"), car())
  r.params.v["ObdHazardLamp"] = True
  run_for(r, 1.0, own_move("left"), car())
  raw = json.loads(Path(r.ctl.status_path).read_text())
  assert (raw["turn"], raw["turn_own"]) == ("hazard", False)


def test_the_models_own_lane_change_flashes_from_the_first_frame_and_gives_the_lamps_back(tmp_path):
  r = turn_rig(tmp_path)
  run_for(r, 1.0, own_move("none"), car())
  assert r.ctl.turn_side is None
  run_for(r, 0.1, own_move("left"), car())
  assert r.ctl.turn_side == "left"
  run_for(r, 3.0, own_move("left"), car())
  assert r.ctl.turn_side == "left"
  let_go(r)
  off = turn_rig(tmp_path / "off", params=dict(ObdTurnSignalHold=False))
  run_for(off, 1.0, own_move("left"), car())
  assert off.ctl.turn_side is None


def test_hold_rule_lets_go_once_the_car_is_in_the_new_lane():
  h = oc.LaneChangeHold()
  frames = [(1.7, 1.8), (0.8, 2.7), (0.3, 3.2), (3.3, 0.2)]   # line 1 comes to the centre, then the model relabels
  assert [h.update(model("laneChangeLeft", lines=f), car()) for f in frames] == ["left"] * 4
  assert h.update(model("laneChangeLeft", lines=(3.0, 0.5)), car()) is None   # 0.5 m >= 10 % of the lane past the line
  assert h.update(model("laneChangeLeft", lines=(1.7, 1.8)), car()) is None   # stays let go for this change
  h.update(model(), car())
  assert h.update(model("laneChangeLeft", lines=(1.7, 1.8)), car()) == "left"   # the next change holds again


def test_hold_without_lane_lines_lasts_to_the_end_of_the_change():
  h = oc.LaneChangeHold()
  assert all(h.update(model("laneChangeRight"), car()) == "right" for _ in range(200))


def move(h, side, path, desire="none", t0=100.0, cs=None, meta=None, dt=0.05):
  """How long the side goes on flashing after the change was let go of. path(t): the target line's distance (m)."""
  t = 0.0
  while t < 10.0:
    near = path(t)
    md = model(desire, lines=(near, LANE - near) if side == "left" else (LANE - near, near))
    for k, v in (meta or {}).items():
      setattr(md.meta, k, v)
    if h.update(md, cs(t) if cs else car(), t0 + t) != side:
      return t
    t += dt
  return t


def cancelled(side="left", lines=1.7):
  h = oc.LaneChangeHold()
  both = (lines, LANE - lines) if side == "left" else (LANE - lines, lines)
  assert h.update(model("laneChange" + side.capitalize(), lines=both), car(), 100.0) == side
  return h


@pytest.mark.parametrize("side", ["left", "right"])
def test_a_change_let_go_of_holds_on_until_the_car_is_across(side):
  """12/25: a hand on the wheel ended five of eight changes within 2 s. The driver went over all the same, and the lamps
  went out 1.5-2.4 s before the line."""
  over = lambda t: 1.7 - 0.5 * t if t < 3.0 else 3.3 - 0.5 * (t - 3.0)   # noqa: E731  (the line, relabelled at 3 s)
  assert 3.0 < move(cancelled(side), side, over) < 3.6            # 60 % of a lane over, as for a change left alone
  turn = "turn" + side.capitalize()
  assert 3.0 < move(cancelled(side), side, over, desire=turn) < 3.6   # slowing down: a turn the same way
  assert move(cancelled(side), side, over, desire="turnRight" if side == "left" else "turnLeft") == 0.0


def test_a_change_the_driver_took_back_stops_flashing_soon():
  back = lambda t: 1.7 - 0.5 * t if t < 1.5 else 0.95 + 0.6 * (t - 1.5)   # noqa: E731
  assert 1.5 < move(cancelled(), "left", back) < 3.0
  assert move(cancelled(), "left", lambda t: 1.7) == pytest.approx(oc.HOLD_DRIFT_START_S, abs=0.11)   # stays in its lane
  slow = lambda t: 1.7 - 0.1 * t   # noqa: E731
  assert move(cancelled(), "left", slow) == pytest.approx(oc.HOLD_DRIFT_MAX_S, abs=0.11)   # never for longer


@pytest.mark.parametrize("cs, meta", [
  (car(right=True), None), (car(hazard=True), None), (car(standstill=True), None),
  (None, {"laneChangeBsmAbort": "left"})])   # openpilot itself turned back for a car in the blind spot
def test_a_change_let_go_of_does_not_hold_on(cs, meta):
  h = cancelled()
  assert move(h, "left", lambda t: 1.7 - 0.5 * t, cs=(lambda t: cs) if cs else None, meta=meta) == 0.0
  assert h.update(model(lines=(1.2, 2.3)), car(), 100.1) is None and h.side is None   # nor once that is gone
  h = cancelled()
  assert h.update(model(), car(), 100.05) is None                  # no lane lines
  h = cancelled()
  assert h.update(model(lines=(1.6, 1.9)), car()) is None          # no clock


def test_a_change_that_ran_to_its_end_holds_on_only_short_of_the_line():
  def finished(lines):
    h = oc.LaneChangeHold()
    for phase in ("laneChangeStarting", "laneChangeFinishing"):
      assert h.update(model("laneChangeLeft", lines=lines, phase=phase), car(), 100.0) == "left"
    return h
  assert move(finished((1.5, 1.6)), "left", lambda t: 1.5) == 0.0   # in the new lane, the crossing was not seen
  assert 1.0 < move(finished((0.4, 3.1)), "left", lambda t: 0.4 - 0.2 * t if t < 1.0 else 3.1 - 0.3 * (t - 1.0)) < 1.8


def test_a_new_change_while_holding_on_starts_afresh():
  h = cancelled()
  assert h.update(model(lines=(1.4, 2.1)), car(), 100.1) == "left" and h.drift
  assert h.update(model("laneChangeLeft", lines=(1.4, 2.1)), car(), 100.2) == "left" and h.drift is None
  h = cancelled()
  assert h.update(model(lines=(1.4, 2.1)), car(), 100.1) == "left"
  assert h.update(model("laneChangeRight", lines=(1.4, 2.1)), car(), 100.2) == "right"
  h = cancelled()
  assert h.update(model(lines=(1.4, 2.1)), car(), 100.1) == "left"
  assert h.update(model(hold="right", lines=(1.4, 2.1)), car(), 100.2) == "right"
  assert h.update(model(lines=(1.4, 2.1)), car(), 100.3) is None


def test_flashes_the_held_side_and_marks_before_the_first_on(tmp_path):
  r = turn_rig(tmp_path)
  r.step(1.0)   # connects, nothing to hold yet
  assert r.connects == [ADDR] and r.sent == [] and r.ctl.state == "ready"
  run_for(r, 3.0, model("laneChangeLeft"), car())
  turn = [p for p in r.sent if p.startswith("AE02")]
  assert turn[0] == oc.TURN_ON["left"] and oc.TURN_ON["right"] not in turn
  assert turn[:6] == [oc.TURN_ON["left"], oc.TURN_RELEASE] * 3
  assert 3 <= turn.count(oc.TURN_ON["left"]) <= 5   # ~0.75 s a flash
  assert r.turn_when_sent[0] == (oc.TURN_ON["left"], ADDR)   # a crash right after still leaves the release owed
  assert oc.END_CONTROL not in r.sent and r.turn_held


def test_end_of_hold_hands_the_lamps_back_and_ends_control(tmp_path):
  r = turn_rig(tmp_path)
  r.step(1.0)
  run_for(r, 1.0, model("laneChangeLeft"), car())
  let_go(r)
  assert r.sent[-2:] == [oc.TURN_RELEASE, oc.END_CONTROL] and not r.turn_held and not r.ctl.turn_lit
  n = len(r.sent)
  run_for(r, 5.0, model(), car())
  assert len(r.sent) == n and r.links[-1].closed is False   # the link stays up for the next change


def test_the_last_flash_of_a_hold_is_not_cut_short_but_the_driver_never_waits(tmp_path):
  for k, (md, cs, setting) in enumerate([(model(), car(), True), (model(), car(right=True), True), (None, car(), True),
                                         (model(), None, True), (model(), car(), False)]):
    (tmp_path / str(k)).mkdir()
    r = turn_rig(tmp_path / str(k))
    r.step(1.0)
    while not r.ctl.flash_lit:
      r.step(0.05, model("laneChangeLeft"), car())
    on = r.t
    r.params.v["ObdTurnSignalHold"] = setting
    while r.ctl.turn_side is not None:
      r.step(0.01, md, cs)
      assert json.load(open(r.ctl.status_path))["flash"] is (r.ctl.turn_side is not None)   # the cluster stays with the lamps
    assert r.t - on == pytest.approx(oc.BLINK_ON_S if k == 0 else 0.01, abs=0.011), k
    assert r.sent[-2:] == [oc.TURN_RELEASE, oc.END_CONTROL]


def test_end_of_hold_with_pocket_lamps_lit_keeps_device_control(tmp_path):
  r = turn_rig(tmp_path, params=dict(ObdPocketLight=True))
  r.step(1.0)
  assert r.sent == [oc.POCKET_ON] and r.lit
  run_for(r, 1.0, model("laneChangeRight"), car())
  let_go(r)
  assert r.sent[-1] == oc.TURN_RELEASE and oc.END_CONTROL not in r.sent and r.lit
  assert r.turn_held and r.ctl.bcm_owed   # AE 00 is still owed: the marker stays for it


def test_lever_on_the_whole_change_sends_nothing(tmp_path):
  r = turn_rig(tmp_path)
  r.step(1.0)
  run_for(r, 5.0, model("laneChangeLeft"), car(left=True))
  assert not [p for p in r.sent if p.startswith("AE")] and not r.ctl.turn_held
  assert r.turn_marker() == ADDR   # ready for the lever going off ...
  r.step(0.05, model(), car())
  assert not r.turn_held and not [p for p in r.sent if p.startswith("AE")]   # ... and gone with the change: nothing was lit


def test_lever_going_off_mid_change_starts_flashing_at_once(tmp_path):
  r = turn_rig(tmp_path)
  r.step(1.0)
  run_for(r, 2.25, model("laneChangeLeft"), car(left=True))
  assert r.turn_marker() == ADDR and not r.ctl.turn_held and oc.TURN_ON["left"] not in r.sent   # marked while the lever is on
  r.step(0.05, model("laneChangeLeft"), car())   # so the first ON goes in the very step that sees it go off
  assert r.sent[-1] == oc.TURN_ON["left"] and r.ctl.turn_held
  run_for(r, 0.5, model("laneChangeLeft"), car(left=True))   # pressed again: the BCM takes over
  assert r.sent[-2:] == [oc.TURN_RELEASE, oc.END_CONTROL] and not r.ctl.turn_held


@pytest.mark.parametrize("change", ["IsOnroad", "ObdTurnSignalHold"])
def test_setting_or_car_off_mid_hold_hands_back(tmp_path, change):
  r = turn_rig(tmp_path)
  r.step(1.0)
  run_for(r, 0.2, model("laneChangeLeft"), car())
  assert r.ctl.turn_lit
  r.params.v[change] = False
  run_for(r, 1.0, model("laneChangeLeft"), car())
  assert r.sent[-2:] == [oc.TURN_RELEASE, oc.END_CONTROL] and not r.turn_held
  r.step(1.0)
  assert r.links[-1].closed   # nothing left to do: the dongle is free again


def test_stale_inputs_mid_hold_hand_back(tmp_path):
  r = turn_rig(tmp_path)
  r.step(1.0)
  run_for(r, 0.2, model("laneChangeLeft"), car())
  r.step(0.05, None, None)
  assert r.sent[-2:] == [oc.TURN_RELEASE, oc.END_CONTROL] and not r.turn_held


def test_side_change_releases_before_lighting_the_other_side(tmp_path):
  r = turn_rig(tmp_path)
  r.step(1.0)
  run_for(r, 0.2, model("laneChangeLeft"), car())
  run_for(r, 0.5, model("laneChangeRight"), car())   # released at once, the right side lit one off-time later
  assert [p for p in r.sent if p.startswith("AE")] == [oc.TURN_ON["left"], oc.TURN_RELEASE, oc.TURN_ON["right"]]


def test_unconfirmed_on_is_still_followed_by_a_release(tmp_path):
  r = turn_rig(tmp_path)
  r.answers[oc.TURN_ON["left"]] = "none"
  r.step(1.0)
  run_for(r, 0.6, model("laneChangeLeft"), car())
  assert r.sent[-2:] == [oc.TURN_ON["left"], oc.TURN_RELEASE]


def test_unconfirmed_release_during_a_hold_retries_soon(tmp_path):
  r = turn_rig(tmp_path)
  r.step(1.0)
  run_for(r, 0.1, model("laneChangeLeft"), car())
  r.answers[oc.TURN_RELEASE] = "busy"
  run_for(r, 1.0, model("laneChangeLeft"), car())
  assert r.sent.count(oc.TURN_RELEASE) >= 2 and r.sent.count(oc.TURN_ON["left"]) == 1 and r.ctl.turn_lit


def test_unconfirmed_end_keeps_the_marker_and_retries(tmp_path):
  r = turn_rig(tmp_path)
  r.step(1.0)
  run_for(r, 0.1, model("laneChangeLeft"), car())
  r.answers[oc.END_CONTROL] = r.answers[oc.TURN_RELEASE] = "refused"
  run_for(r, 3.0, model(), car())
  assert r.turn_held and 2 <= r.sent.count(oc.END_CONTROL) <= 4   # spaced about a second apart
  assert oc.TURN_ON["left"] not in r.sent[-6:]
  r.answers.pop(oc.END_CONTROL)
  r.answers.pop(oc.TURN_RELEASE)
  run_for(r, 1.5, model(), car())
  assert not r.turn_held


def test_link_lost_mid_hold_reconnects_fast_and_hands_back_first(tmp_path):
  r = turn_rig(tmp_path)
  r.step(1.0)
  run_for(r, 0.1, model("laneChangeLeft"), car())
  assert r.ctl.turn_lit
  r.raise_on.add(oc.TURN_RELEASE)
  run_for(r, 0.5, model("laneChangeLeft"), car())
  assert r.links[0].closed and len(r.connects) == 1
  run_for(r, oc.TURN_RECONNECT_S, model(), car())
  assert len(r.connects) == 2 and r.sent[-2:] == [oc.TURN_RELEASE, oc.END_CONTROL] and not r.turn_held


def test_start_with_a_turn_lamp_left_held_hands_it_back(tmp_path):
  r = Rig(tmp_path, turn_held=True)   # offroad, setting off: a crash or reboot mid-hold
  r.step()
  assert r.sent == [oc.TURN_RELEASE, oc.END_CONTROL] and not r.turn_held
  r.step()
  assert r.links[-1].closed


def test_turn_marker_naming_an_unreachable_dongle_blocks_new_lighting(tmp_path):
  other = "11:22:33:44:55:66"
  r = turn_rig(tmp_path, lit=True, turn_held=other, params=dict(ObdPocketLight=True))
  r.fail_connect = {other}
  run_for(r, 10.0, model("laneChangeLeft"), car())
  assert other in r.connects and ADDR in r.connects   # they take turns
  assert not [p for p in r.sent if p.startswith("AE02")] and oc.POCKET_ON not in r.sent
  assert r.turn_marker() == other


def test_stop_mid_hold_hands_back(tmp_path):
  r = turn_rig(tmp_path)
  r.step(1.0)
  run_for(r, 0.1, model("laneChangeLeft"), car())
  r.ctl.stop()
  assert r.sent[-2:] == [oc.TURN_RELEASE, oc.END_CONTROL] and not r.turn_held


def test_not_a_gm_never_flashes(tmp_path):
  r = turn_rig(tmp_path, brand="hyundai")
  run_for(r, 3.0, model("laneChangeLeft"), car())
  assert r.connects == [] and r.sent == []


def test_hold_on_alone_keeps_the_link_and_sends_only_keepalives(tmp_path):
  r = turn_rig(tmp_path)
  r.steps(35)
  assert len(r.connects) == 1 and set(r.sent) == {"ATRV"} and r.sent.count("ATRV") == 3


def test_pocket_refresh_waits_while_flashing(tmp_path):
  r = turn_rig(tmp_path, params=dict(ObdPocketLight=True))
  r.step(1.0)
  r.t += oc.REFRESH_S   # the refresh is due ...
  run_for(r, 1.0, model("laneChangeLeft"), car())
  assert r.sent.count(oc.POCKET_ON) == 1   # ... but not in the middle of the flashing
  run_for(r, 1.0, model(), car())
  assert r.sent.count(oc.POCKET_ON) == 2


def test_fresh_inputs_checks_each_message_on_its_own():
  class SM:
    def __init__(self):
      self.recv_frame = {"modelV2": 5, "carState": 9}
      self.recv_time = {"modelV2": 10.0, "carState": 10.2}
      self.logMonoTime = {"modelV2": int(9.95e9), "carState": int(10.15e9)}
      self.valid = {"modelV2": True, "carState": True}
      self.cs = car()

    def __getitem__(self, k):
      return self.cs if k == "carState" else k

  def fresh(sm, t=10.3):
    return oc.fresh_inputs(sm, now=lambda: t, now_ns=lambda: int(t * 1e9))
  sm = SM()
  assert fresh(sm) == ("modelV2", sm.cs)
  assert fresh(sm, 10.75) == (None, None)           # both received too long ago
  assert fresh(sm, 10.55) == (None, sm.cs)          # the model only
  sm.recv_frame["carState"] = 0
  assert fresh(sm) == ("modelV2", None)             # never received
  sm = SM()
  sm.logMonoTime["modelV2"] = int(9.0e9)             # published long ago, read late
  assert fresh(sm) == (None, sm.cs)
  for s, bad in (("modelV2", "valid"), ("carState", "valid"), ("carState", "canValid"), ("carState", "canTimeout")):
    sm = SM()
    if bad == "valid":
      sm.valid[s] = False
    elif bad == "canValid":
      sm.cs.canValid = False
    else:
      sm.cs.canTimeout = True
    want = (None, sm.cs) if s == "modelV2" else ("modelV2", None)
    assert fresh(sm) == want, (s, bad)


def test_run_subscribes_only_with_the_hold_on_and_flashes_from_live_messages(tmp_path):
  r = turn_rig(tmp_path)
  r.ctl.now = time.monotonic
  made = []

  class SM:
    def __init__(self):
      self.updates = 0
      self.recv_frame = {"modelV2": 1, "carState": 1}
      self.recv_time = {}
      self.valid = {"modelV2": True, "carState": True}

    def update(self, timeout):
      self.updates += 1
      self.recv_time = {"modelV2": time.monotonic(), "carState": time.monotonic()}
      self.logMonoTime = {"modelV2": time.monotonic_ns(), "carState": time.monotonic_ns()}

    def __getitem__(self, k):
      return model("laneChangeLeft") if k == "modelV2" else car()

  def make_sm():
    made.append(SM())
    return made[-1]
  threading.Timer(1.0, os.kill, (os.getpid(), signal.SIGINT)).start()
  oc.run(r.ctl, loop_s=0.2, fast_s=0.05, make_sm=make_sm)
  assert len(made) == 1 and made[0].updates >= 10   # one subscription, ~20 Hz once the hold setting was read
  assert oc.TURN_ON["left"] in r.sent and oc.TURN_RELEASE in r.sent
  assert r.sent[-2:] == [oc.TURN_RELEASE, oc.END_CONTROL] and not r.turn_held   # stop hands the lamps back


def test_run_never_subscribes_without_the_hold(tmp_path):
  r = Rig(tmp_path, IsOnroad=True, ObdPocketLight=True)
  r.ctl.now = time.monotonic
  made = []
  threading.Timer(0.5, os.kill, (os.getpid(), signal.SIGINT)).start()
  oc.run(r.ctl, loop_s=0.05, make_sm=lambda: made.append(1))
  assert made == [] and r.sent[0] == oc.POCKET_ON


# --- review round 1 ------------------------------------------------------------------------------------------------------
def test_refused_hand_back_still_ends_control_and_lets_the_pocket_lamps_off(tmp_path):
  r = turn_rig(tmp_path, params=dict(ObdPocketLight=True))
  r.step(1.0)
  run_for(r, 0.1, model("laneChangeLeft"), car())
  r.answers[oc.TURN_RELEASE] = "refused"
  r.params.v["IsOnroad"] = False
  run_for(r, 3.0, model("laneChangeLeft"), car())
  assert oc.END_CONTROL in r.sent and not r.turn_held   # AE 00 is the full release and was confirmed
  assert oc.POCKET_OFF in r.sent and not r.lit


def test_refused_hand_back_with_pocket_lamps_kept_ends_control_after_a_few_tries_and_relights(tmp_path):
  r = turn_rig(tmp_path, params=dict(ObdPocketLight=True))
  r.step(1.0)
  run_for(r, 0.1, model("laneChangeLeft"), car())
  r.answers[oc.TURN_RELEASE] = "refused"
  run_for(r, oc.TURN_END_FORCE_TRIES * oc.TURN_END_RETRY_S + 0.5, model(), car())
  assert r.sent.count(oc.END_CONTROL) == 1 and not r.turn_held
  assert r.sent.count(oc.POCKET_ON) == 2 and r.lit   # lit again right after AE 00 let them go


def test_a_hand_back_owed_from_before_comes_before_any_new_lighting(tmp_path):
  r = turn_rig(tmp_path, turn_held=True)
  r.fail_connect = {"*"}
  r.step(1.0)
  r.fail_connect = set()
  run_for(r, oc.RETRY_S + 1, model("laneChangeRight"), car())
  ae = [p for p in r.sent if p.startswith("AE")]
  assert ae[:3] == [oc.TURN_RELEASE, oc.END_CONTROL, oc.TURN_ON["right"]]


def test_a_refused_recovery_blocks_new_lighting_until_confirmed(tmp_path):
  r = turn_rig(tmp_path, turn_held=True)
  r.answers[oc.TURN_RELEASE] = r.answers[oc.END_CONTROL] = "refused"
  r.step(1.0)
  run_for(r, 3.0, model("laneChangeLeft"), car())
  assert oc.TURN_ON["left"] not in r.sent and r.turn_held
  r.answers.clear()
  run_for(r, 1.5, model("laneChangeLeft"), car())
  assert not r.turn_held or r.ctl.turn_session
  assert oc.TURN_ON["left"] in r.sent


def test_nothing_lights_in_the_step_that_connected(tmp_path):
  r = turn_rig(tmp_path)
  r.step(0.05, model("laneChangeLeft"), car())   # connects in this step
  assert r.connects == [ADDR] and oc.TURN_ON["left"] not in r.sent and not r.turn_held
  r.step(0.05, model("laneChangeLeft"), car())   # marker
  r.step(0.05, model("laneChangeLeft"), car())
  assert r.sent[-1] == oc.TURN_ON["left"]


@pytest.mark.parametrize("change", ["IsOnroad", "ObdTurnSignalHold"])
def test_no_on_after_the_setting_or_car_goes_off(tmp_path, change):
  r = turn_rig(tmp_path)
  r.step(1.0)
  run_for(r, 0.2, model("laneChangeLeft"), car())
  r.params.v[change] = False
  n = len(r.sent)
  run_for(r, 2.0, model("laneChangeLeft"), car())
  assert oc.TURN_ON["left"] not in r.sent[n:] and r.sent[-2:] == [oc.TURN_RELEASE, oc.END_CONTROL]


def test_hazards_take_over(tmp_path):
  r = turn_rig(tmp_path)
  r.step(1.0)
  run_for(r, 0.2, model("laneChangeLeft"), car())
  r.step(0.05, model("laneChangeLeft"), car(hazard=True))
  assert r.sent[-2:] == [oc.TURN_RELEASE, oc.END_CONTROL]
  n = len(r.sent)
  run_for(r, 1.0, model("laneChangeLeft"), car(hazard=True))
  assert len(r.sent) == n


def test_stop_signal_while_an_answer_is_in_flight_still_hands_back(tmp_path):
  r = turn_rig(tmp_path)
  r.ctl.now = time.monotonic
  r.on_request[oc.TURN_ON["left"]] = lambda: os.kill(os.getpid(), signal.SIGINT)

  class SM:
    recv_frame = {"modelV2": 1, "carState": 1}
    valid = {"modelV2": True, "carState": True}

    def update(self, timeout):
      self.recv_time = {"modelV2": time.monotonic(), "carState": time.monotonic()}
      self.logMonoTime = {"modelV2": time.monotonic_ns(), "carState": time.monotonic_ns()}

    def __getitem__(self, k):
      return model("laneChangeLeft") if k == "modelV2" else car()
  backstop = threading.Timer(3.0, os.kill, (os.getpid(), signal.SIGINT))
  backstop.start()
  try:
    oc.run(r.ctl, loop_s=0.05, fast_s=0.05, make_sm=SM)
  finally:
    backstop.cancel()
    backstop.join()
  i = r.sent.index(oc.TURN_ON["left"])
  assert r.sent[i + 1:] == [oc.TURN_RELEASE, oc.END_CONTROL] and not r.turn_held


def test_hand_back_owed_by_another_dongle_then_light_only_through_the_saved_one(tmp_path):
  other = "11:22:33:44:55:66"
  r = turn_rig(tmp_path, turn_held=other)
  r.step(1.0)                                   # connects to the owed dongle and hands back there
  assert r.connects == [other] and r.sent == [oc.TURN_RELEASE, oc.END_CONTROL] and not r.turn_held
  run_for(r, 1.0, model("laneChangeLeft"), car())
  assert r.connects == [other, ADDR]
  assert set(a for p, a in r.sent_to if p == oc.TURN_ON["left"]) == {ADDR}


def test_pocket_on_one_dongle_and_turn_owed_by_another_both_get_released(tmp_path):
  other = "11:22:33:44:55:66"
  r = Rig(tmp_path, lit=True, turn_held=other)
  r.steps(3)
  assert r.connects[:2] == [other, ADDR] and not r.lit and not r.turn_held
  assert (oc.TURN_RELEASE, other) in r.sent_to and (oc.POCKET_OFF, ADDR) in r.sent_to


def test_refused_pocket_on_does_not_keep_device_control_after_a_hold(tmp_path):
  r = turn_rig(tmp_path, params=dict(ObdPocketLight=True))
  r.answers[oc.POCKET_ON] = "refused"
  r.step(1.0)
  assert r.lit and r.ctl.state == "retry"
  run_for(r, 0.1, model("laneChangeLeft"), car())
  let_go(r)
  assert r.sent[-2:] == [oc.TURN_RELEASE, oc.END_CONTROL]


def test_a_gap_in_the_input_does_not_bring_back_a_finished_hold():
  h = oc.LaneChangeHold()
  for f in [(1.7, 1.8), (0.5, 3.0), (3.0, 0.5)]:
    h.update(model("laneChangeLeft", lines=f), car())
  assert h.released
  assert h.update(None, None) is None
  assert h.update(model("laneChangeLeft", lines=(1.8, 1.7)), car()) is None


def test_broken_markers_do_not_crash_or_block_the_other_release(tmp_path):
  r = Rig(tmp_path)
  with open(r.turn_path, "wb") as f:
    f.write(b"\xff\xfe")
  oc._write_file(r.lit_path, ADDR + "\n")
  r.ctl = oc.ObdControl(r.params, connect=r._connect, model=r._brand, now=lambda: r.t,
                        lit_path=r.lit_path, address_path=r.address_path, status_path=str(tmp_path / "s.json"),
                        turn_path=r.turn_path)
  r.step()
  assert not r.lit and r.turn_held   # pocket released; the unreadable turn marker never guesses a dongle
  r2 = Rig(tmp_path / "b", turn_held=True)
  oc._write_file(r2.lit_path, "1\n")
  r2.ctl = oc.ObdControl(r2.params, connect=r2._connect, model=r2._brand, now=lambda: r2.t,
                         lit_path=r2.lit_path, address_path=r2.address_path, status_path=str(tmp_path / "s2.json"),
                         turn_path=r2.turn_path)
  r2.step()
  assert r2.connects == [ADDR] and not r2.turn_held


def test_not_a_gm_platform_never_lights(tmp_path):
  r = turn_rig(tmp_path, brand="HYUNDAI_IONIQ_5", params=dict(ObdPocketLight=True))
  run_for(r, 3.0, model("laneChangeLeft"), car())
  assert r.connects == [] and r.sent == []


def test_is_gm_takes_every_gm_platform_and_nothing_else():
  # 2026-12-16: the user tried the Traverse requests on six other Chevrolets and they worked, so every GM platform
  # gets them (no more Traverse-only gate).
  for name in ("CHEVROLET_TRAVERSE", "CHEVROLET_BOLT_EUV", "CHEVROLET_MALIBU_ASCM", "CHEVROLET_BOLT_ACC_PEDAL",
               "CADILLAC_ESCALADE", "GMC_YUKON", "BUICK_LACROSSE"):
    assert oc.is_gm(name), name
  for name in ("HYUNDAI_IONIQ_5", "hyundai", "gm", "", None):
    assert not oc.is_gm(name), name


@pytest.mark.parametrize("brand", ["CHEVROLET_BOLT_EUV", "CHEVROLET_MALIBU_ASCM"])
def test_another_gm_lights_and_flashes_like_the_traverse(tmp_path, brand):
  r = Rig(tmp_path / "pocket", brand=brand, IsOnroad=True, ObdPocketLight=True)
  r.step()
  assert r.connects == [ADDR] and r.sent == [oc.POCKET_ON]
  t = turn_rig(tmp_path / "turn", brand=brand)
  t.step(1.0)
  run_for(t, 0.5, model(hold="left"), car())
  assert oc.TURN_ON["left"] in t.sent


# --- review round 2 ------------------------------------------------------------------------------------------------------
@pytest.mark.parametrize("pocket", [False, True])
def test_a_flash_release_refused_in_a_row_ends_device_control(tmp_path, pocket):
  r = turn_rig(tmp_path, params=dict(ObdPocketLight=pocket))
  r.step(1.0)
  r.answers[oc.TURN_RELEASE] = "refused"
  run_for(r, 2.0, model("laneChangeLeft"), car())
  ae = [p for p in r.sent if p.startswith("AE0")]
  assert ae.count(oc.TURN_ON["left"]) == 1 and ae.count(oc.TURN_RELEASE) == oc.TURN_END_FORCE_TRIES
  assert oc.END_CONTROL in ae and not r.turn_held
  if pocket:
    assert r.sent.count(oc.POCKET_ON) == 2   # AE 00 let the pocket lamps go: lit again
  n = len(r.sent)
  run_for(r, 1.0, model("laneChangeLeft"), car())   # the rest of this change: no more lighting
  assert oc.TURN_ON["left"] not in r.sent[n:]
  r.answers.clear()
  run_for(r, 0.2, model(), car())
  run_for(r, 0.2, model("laneChangeLeft"), car())   # the next change lights again
  assert oc.TURN_ON["left"] in r.sent[n:]


def test_an_owed_hand_back_blocks_a_new_pocket_on_even_when_refused(tmp_path):
  r = Rig(tmp_path, turn_held=True, IsOnroad=True, ObdPocketLight=True)
  r.answers[oc.TURN_RELEASE] = r.answers[oc.END_CONTROL] = "refused"
  r.steps(4)
  assert oc.POCKET_ON not in r.sent and r.turn_held and not r.lit
  r.answers.clear()
  r.steps(2)
  assert not r.turn_held and oc.POCKET_ON in r.sent
  assert r.sent.index(oc.POCKET_ON) > r.sent.index(oc.END_CONTROL)


@pytest.mark.parametrize("change", ["IsOnroad", "ObdPocketLight"])
def test_no_pocket_relight_when_turned_off_during_the_forced_end(tmp_path, change):
  r = turn_rig(tmp_path, params=dict(ObdPocketLight=True))
  r.step(1.0)
  run_for(r, 0.1, model("laneChangeLeft"), car())
  r.answers[oc.TURN_RELEASE] = "refused"
  r.on_request[oc.END_CONTROL] = lambda: r.params.v.__setitem__(change, False)
  run_for(r, oc.TURN_END_FORCE_TRIES * oc.TURN_END_RETRY_S + 1.0, model(), car())
  i = r.sent.index(oc.END_CONTROL)
  assert oc.POCKET_ON not in r.sent[i:]


def test_settings_off_during_the_marker_sync_sends_no_on(tmp_path):
  r = turn_rig(tmp_path)
  r.step(1.0)
  r.step(0.05, model("laneChangeLeft"), car())   # marker written in this step
  assert r.turn_held and oc.TURN_ON["left"] not in r.sent
  r.params.v["ObdTurnSignalHold"] = False
  run_for(r, 0.5, model("laneChangeLeft"), car())
  assert oc.TURN_ON["left"] not in r.sent and not r.turn_held


def test_a_broken_pocket_marker_is_never_released_through_the_turn_dongle(tmp_path):
  other = "11:22:33:44:55:66"
  r = Rig(tmp_path, turn_held=other)
  oc._write_file(r.lit_path, "1\n")
  r.ctl = oc.ObdControl(r.params, connect=r._connect, model=r._brand, now=lambda: r.t,
                        lit_path=r.lit_path, address_path=r.address_path, status_path=str(tmp_path / "s.json"),
                        turn_path=r.turn_path)
  r.steps(3)
  r.ctl.stop()
  assert not r.turn_held and r.marker() == "1" and oc.POCKET_OFF not in r.sent


def test_without_a_saved_dongle_the_recovery_dongle_lights_nothing(tmp_path):
  other = "11:22:33:44:55:66"
  r = turn_rig(tmp_path, address=None, turn_held=other, params=dict(ObdPocketLight=True))
  run_for(r, 3.0, model("laneChangeLeft"), car())
  assert not r.turn_held
  assert not [p for p, a in r.sent_to if a == other and p in (oc.TURN_ON["left"], oc.POCKET_ON)]


def test_owed_dongles_take_turns_when_one_cannot_be_reached(tmp_path):
  other = "11:22:33:44:55:66"
  r = Rig(tmp_path, lit=True, turn_held=other)   # offroad: both owe a release
  r.fail_connect = {other}
  r.steps(30)
  assert not r.lit and r.turn_held and (oc.POCKET_OFF, ADDR) in r.sent_to
  r2 = Rig(tmp_path / "b", lit=other, turn_held=True)
  r2.fail_connect = {other}
  r2.steps(30)
  assert not r2.turn_held and r2.lit and (oc.TURN_RELEASE, ADDR) in r2.sent_to


def test_pocket_lamps_lit_through_a_dongle_not_saved_are_released_even_when_wanted(tmp_path):
  other = "11:22:33:44:55:66"
  r = Rig(tmp_path, lit=other, IsOnroad=True, ObdPocketLight=True)
  r.steps(4)
  assert (oc.POCKET_OFF, other) in r.sent_to and (oc.POCKET_ON, ADDR) in r.sent_to and r.marker() == ADDR


def test_a_confirmed_hand_back_survives_a_link_error_right_after(tmp_path):
  r = turn_rig(tmp_path)
  r.step(1.0)
  run_for(r, 0.1, model("laneChangeLeft"), car())
  r.raise_on = {oc.END_CONTROL}
  let_go(r)
  assert r.turn_held and r.sent[-2:] == [oc.TURN_RELEASE, oc.END_CONTROL]   # AE 00 unconfirmed: the marker stays
  n = len(r.sent)
  run_for(r, oc.TURN_RECONNECT_S + 1.5, model(), car())
  assert not r.turn_held and ae(r, n)[-1] == oc.END_CONTROL


def test_pocket_off_and_end_control_also_clear_an_owed_turn_marker(tmp_path):
  r = Rig(tmp_path, lit=True, turn_held=True)   # offroad
  r.answers[oc.TURN_RELEASE] = "refused"
  r.answers[oc.END_CONTROL] = "refused"
  r.step()
  assert r.turn_held and r.lit
  r.answers.pop(oc.END_CONTROL)
  r.ctl.turn_next = r.t + 1000   # only the pocket-lamp release runs next
  r.step(oc.RETRY_S + 1)
  assert not r.turn_held and not r.lit


def test_an_unanswered_forced_end_counts_the_pocket_lamps_as_off(tmp_path):
  r = turn_rig(tmp_path, params=dict(ObdPocketLight=True))
  r.step(1.0)
  run_for(r, 0.1, model("laneChangeLeft"), car())
  r.answers[oc.TURN_RELEASE] = "refused"
  r.answers[oc.END_CONTROL] = "none"
  run_for(r, oc.TURN_END_FORCE_TRIES * oc.TURN_END_RETRY_S + 0.2, model(), car())
  assert r.ctl.state != "on"
  r.answers.clear()
  run_for(r, 2.0, model(), car())
  i = r.sent.index(oc.END_CONTROL)
  assert oc.POCKET_ON in r.sent[i:] and not r.turn_held


def test_stop_during_a_pocket_on_skips_the_keepalive(tmp_path):
  r = Rig(tmp_path, IsOnroad=True, ObdPocketLight=True)
  r.ctl.now = time.monotonic
  r.step()
  r.ctl.next_keepalive = r.ctl.next_refresh = 0.0
  r.on_request[oc.POCKET_ON] = lambda: os.kill(os.getpid(), signal.SIGINT)
  oc.run(r.ctl, loop_s=0.05, fast_s=0.05, make_sm=None)
  i = len(r.sent) - 1 - r.sent[::-1].index(oc.POCKET_ON)
  assert r.sent[i + 1:] == [oc.POCKET_OFF, oc.END_CONTROL] and not r.lit


def test_a_new_change_after_an_input_gap_holds_again():
  h = oc.LaneChangeHold()
  for f in [(1.7, 1.8), (0.5, 3.0), (3.0, 0.5)]:
    h.update(model("laneChangeLeft", lines=f), car())
  assert h.released
  h.update(model("laneChangeLeft", lines=(3.2, 0.4), phase="laneChangeFinishing"), car())
  for _ in range(60):
    h.update(None, None)
  assert h.update(model("laneChangeLeft", lines=(1.8, 1.7)), car()) == "left"   # starting again: a new change


# --- review round 3 ------------------------------------------------------------------------------------------------------
def test_a_given_up_hold_stays_off_through_a_lever_or_stale_moment(tmp_path):
  r = turn_rig(tmp_path)
  r.step(1.0)
  r.answers[oc.TURN_RELEASE] = "refused"
  run_for(r, 2.0, model("laneChangeLeft"), car())
  assert oc.END_CONTROL in r.sent and not r.turn_held
  r.answers.clear()
  n = len(r.sent)
  r.step(0.05, None, None)                                   # one stale frame
  r.step(0.05, model("laneChangeLeft"), car(hazard=True))    # a hazard blink
  run_for(r, 1.0, model("laneChangeLeft"), car())
  assert oc.TURN_ON["left"] not in r.sent[n:]


def test_a_forced_end_sends_no_more_releases(tmp_path):
  r = turn_rig(tmp_path)
  r.step(1.0)
  r.answers[oc.TURN_RELEASE] = "refused"
  run_for(r, 2.0, model("laneChangeLeft"), car())
  i = r.sent.index(oc.END_CONTROL)
  assert r.sent[i - oc.TURN_END_FORCE_TRIES:i] == [oc.TURN_RELEASE] * oc.TURN_END_FORCE_TRIES
  assert r.sent.count(oc.TURN_RELEASE) == oc.TURN_END_FORCE_TRIES


def test_a_link_that_drops_on_every_hand_back_still_gets_end_control(tmp_path):
  r = Rig(tmp_path, lit=True, turn_held=True)   # offroad
  for _ in range(40):
    r.raise_on.add(oc.TURN_RELEASE)
    r.step(oc.RETRY_S + 1)
    if not r.turn_held:
      break
  assert not r.turn_held and oc.END_CONTROL in r.sent and r.sent.count(oc.TURN_RELEASE) == oc.TURN_END_FORCE_TRIES


def test_no_turn_command_without_explicit_registration(tmp_path):
  r = turn_rig(tmp_path, address=None, params=dict(ObdPocketLight=True))
  run_for(r, 3.0, model("laneChangeLeft"), car())
  assert r.connects == [] and r.sent == [] and not os.path.exists(r.address_path)


def test_a_refusing_turn_dongle_does_not_starve_the_pocket_dongle(tmp_path):
  other = "11:22:33:44:55:66"
  r = Rig(tmp_path, lit=True, turn_held=other)   # offroad: pocket on ADDR, turn on other
  r.answers[oc.TURN_RELEASE] = r.answers[oc.END_CONTROL] = "refused"
  r.on_request[oc.POCKET_OFF] = lambda: r.answers.pop(oc.END_CONTROL, None)
  r.steps(20)
  assert ADDR in r.connects and (oc.POCKET_OFF, ADDR) in r.sent_to and not r.lit


def test_pocket_on_waits_when_the_car_goes_off_during_the_marker_sync(tmp_path, monkeypatch):
  r = Rig(tmp_path, IsOnroad=True, ObdPocketLight=True)
  real = oc._set_marker

  def slow(path, addr):
    ok = real(path, addr)
    if addr is not None and path == r.lit_path:
      r.params.v["IsOnroad"] = False
    return ok
  monkeypatch.setattr(oc, "_set_marker", slow)
  r.step()
  assert oc.POCKET_ON not in r.sent


# --- night mode ----------------------------------------------------------------------------------------------------------
def night_rig(tmp_path, **kw):
  params = dict(IsOnroad=True, ObdNightMode=True)
  params.update(kw.pop("params", {}))
  return Rig(tmp_path, **kw, **params)


def ae(r, start=0):
  return [p for p in r.sent[start:] if p.startswith("AE")]


def test_night_frames_are_the_only_new_requests():
  assert oc.NIGHT_ON == "AE025050000000" and oc.TURN_ON == {"left": "AE023030000000", "right": "AE02C0C0000000",
                                                            "hazard": "AE02F0F0000000"}
  for bits in (0x50, 0x70, 0xD0, 0x10, 0x40):
    assert oc.turn_frame(bits) in oc.REQUESTS


def test_night_mode_lights_both_front_lamps_steadily(tmp_path):
  r = night_rig(tmp_path)
  r.step(1.0)                                    # connect
  run_for(r, 0.1, model(), car())                # marker, then the frame
  assert ae(r) == [oc.NIGHT_ON] and r.turn_held and r.ctl.turn_night
  run_for(r, oc.REFRESH_S - 0.2, model(), car())
  assert ae(r) == [oc.NIGHT_ON]                  # steady: nothing more until the refresh
  run_for(r, 10.0, model(), car())
  # resent every REFRESH_S, nothing else: the BCM lets the output go after a few seconds without a request
  assert set(ae(r)) == {oc.NIGHT_ON} and 10.0 / oc.REFRESH_S <= ae(r).count(oc.NIGHT_ON) - 1 <= 10.0 / oc.REFRESH_S + 1


@pytest.mark.parametrize("cs", [car(left=True), car(right=True), car(hazard=True), None])
def test_lever_hazards_or_unknown_car_state_hand_the_lamps_back(tmp_path, cs):
  r = night_rig(tmp_path)
  r.step(1.0)
  run_for(r, 0.1, model(), car())
  n = len(r.sent)
  r.step(0.05, model(), cs)
  assert ae(r, n) == [oc.TURN_RELEASE, oc.END_CONTROL] and not r.turn_held
  n = len(r.sent)
  run_for(r, 2.3, model(), cs)                    # the lever's own flashing: hands off
  assert ae(r, n) == []
  run_for(r, 0.1, model(), car())                 # lever off: lit again
  assert ae(r, n) == [oc.NIGHT_ON] and r.turn_held


def test_the_lever_gets_the_lamps_at_once_and_the_pocket_lamps_stay_lit(tmp_path):
  r = night_rig(tmp_path, params=dict(ObdPocketLight=True))
  r.step(1.0)
  run_for(r, 0.1, model(), car())
  assert r.lit and oc.NIGHT_ON in r.sent
  n = len(r.sent)
  run_for(r, 0.1, model(), car(left=True))
  assert ae(r, n) == [oc.TURN_RELEASE] and not r.ctl.turn_lit   # the mask gives them back (12/23), no AE 00
  run_for(r, 5.0, model(), car(left=True))
  assert oc.END_CONTROL not in r.sent and ae(r, n).count(oc.TURN_RELEASE) == 1 and r.ctl.state == "on"


@pytest.mark.parametrize("answer", ["refused", "none"])
def test_a_release_the_bcm_does_not_confirm_ends_control_at_once_for_the_lever(tmp_path, answer):
  r = night_rig(tmp_path, params=dict(ObdPocketLight=True))
  r.step(1.0)
  run_for(r, 0.1, model(), car())
  r.answers[oc.TURN_RELEASE] = answer
  n = len(r.sent)
  run_for(r, 0.1, model(), car(left=True))
  assert ae(r, n)[:2] == [oc.TURN_RELEASE, oc.END_CONTROL]


def test_unknown_car_state_ends_control_even_with_pocket_lamps_kept(tmp_path):
  r = night_rig(tmp_path, params=dict(ObdPocketLight=True))
  r.step(1.0)
  run_for(r, 0.1, model(), car())
  n = len(r.sent)
  run_for(r, 0.1, model(), car(lamps=False))
  assert ae(r, n)[:2] == [oc.TURN_RELEASE, oc.END_CONTROL] and oc.POCKET_ON in r.sent[n:]   # pocket lamps lit again


def test_a_mask_only_hand_back_is_repeated_when_the_lever_comes_on(tmp_path):
  r = turn_rig(tmp_path, params=dict(ObdPocketLight=True))
  r.step(1.0)
  run_for(r, 0.1, model("laneChangeLeft"), car())
  let_go(r)                 # hold over: mask-0 hand-back only, pocket lamps kept
  assert ae(r)[-1] == oc.TURN_RELEASE and oc.END_CONTROL not in r.sent and r.ctl.bcm_owed
  n = len(r.sent)
  run_for(r, 0.2, model(), car(left=True))
  assert ae(r, n) == [oc.TURN_RELEASE] and r.ctl.bcm_owed and r.turn_held   # once more, and the marker stays
  run_for(r, 2.0, model(), car(left=True))
  run_for(r, 1.0, model(), car())
  assert ae(r, n).count(oc.TURN_RELEASE) == 1
  run_for(r, 0.2, model(), car(hazard=True))
  assert ae(r, n).count(oc.TURN_RELEASE) == 2 and oc.END_CONTROL not in r.sent   # the next one again
  r.params.v["ObdPocketLight"] = False
  run_for(r, 2.5, model(), car())
  assert ae(r, n).count(oc.END_CONTROL) == 1 and not r.ctl.bcm_owed and not r.turn_held   # with the pocket lamps, all of it


def test_night_mode_during_a_hold_keeps_the_other_front_lamp(tmp_path):
  r = night_rig(tmp_path, params=dict(ObdTurnSignalHold=True))
  r.step(1.0)
  run_for(r, 0.1, model(), car())
  n = len(r.sent)
  run_for(r, 1.6, model("laneChangeLeft"), car())
  frames = ae(r, n)
  assert frames[:4] == [oc.turn_frame(0x70), oc.turn_frame(0x40), oc.turn_frame(0x70), oc.turn_frame(0x40)]
  n = len(r.sent)
  run_for(r, 0.5, model(), car())                 # hold over: both front lamps again
  assert ae(r, n)[-1] == oc.NIGHT_ON and r.turn_held
  n = len(r.sent)
  run_for(r, 1.2, model("laneChangeRight"), car())
  assert ae(r, n)[:2] == [oc.turn_frame(0xD0), oc.turn_frame(0x10)]


@pytest.mark.parametrize("change", ["ObdNightMode", "IsOnroad"])
def test_night_mode_off_or_offroad_turns_the_lamps_off(tmp_path, change):
  r = night_rig(tmp_path)
  r.step(1.0)
  run_for(r, 0.1, model(), car())
  r.params.v[change] = False
  n = len(r.sent)
  run_for(r, 2.0, model(), car())
  assert ae(r, n) == [oc.TURN_RELEASE, oc.END_CONTROL] and not r.turn_held


def test_refused_night_frame_gives_up_until_turned_off_and_on(tmp_path):
  r = night_rig(tmp_path)
  r.answers[oc.NIGHT_ON] = "refused"
  r.step(1.0)
  run_for(r, 6.0, model(), car())
  assert ae(r).count(oc.NIGHT_ON) == oc.TURN_END_FORCE_TRIES and not r.turn_held and r.ctl.night_gave_up
  r.answers.clear()
  run_for(r, 2.0, model(), car())
  assert ae(r).count(oc.NIGHT_ON) == oc.TURN_END_FORCE_TRIES
  r.params.v["ObdNightMode"] = False
  r.step(1.1, model(), car())
  r.params.v["ObdNightMode"] = True
  run_for(r, 1.2, model(), car())
  assert ae(r).count(oc.NIGHT_ON) == oc.TURN_END_FORCE_TRIES + 1


def test_pocket_lamps_turned_off_during_night_mode_relight_the_front_lamps(tmp_path):
  r = night_rig(tmp_path, params=dict(ObdPocketLight=True))
  r.step(1.0)
  run_for(r, 0.1, model(), car())
  r.params.v["ObdPocketLight"] = False
  n = len(r.sent)
  run_for(r, 1.5, model(), car())
  assert r.sent[n:n + 2] == [oc.POCKET_OFF, oc.END_CONTROL] and ae(r, n)[-1] == oc.NIGHT_ON and not r.lit


def test_night_mode_needs_a_gm(tmp_path):
  r = night_rig(tmp_path, brand="HYUNDAI_IONIQ_5")
  run_for(r, 3.0, model(), car())
  assert r.connects == [] and r.sent == []


# --- night mode review round 1 -------------------------------------------------------------------------------------------
def test_a_stale_lamp_frame_counts_as_the_driver_signalling(tmp_path):
  r = night_rig(tmp_path, params=dict(ObdTurnSignalHold=True))
  r.step(1.0)
  run_for(r, 0.1, model(), car())
  n = len(r.sent)
  run_for(r, 3.0, model("laneChangeLeft"), car(lamps=False))   # 0x140 gone: hazard state unknown
  assert ae(r, n) == [oc.TURN_RELEASE, oc.END_CONTROL] and not r.turn_held
  assert oc.LaneChangeHold().update(model("laneChangeLeft"), car(lamps=False)) is None


def test_a_refused_end_of_control_keeps_the_marker_and_is_retried(tmp_path):
  r = night_rig(tmp_path)
  r.step(1.0)
  run_for(r, 0.1, model(), car())
  r.answers[oc.END_CONTROL] = "refused"
  n = len(r.sent)
  run_for(r, 3.0, model(), car(left=True))
  assert r.turn_held and ae(r, n).count(oc.END_CONTROL) >= 2
  r.answers.clear()
  run_for(r, 1.5, model(), car(left=True))
  assert not r.turn_held


def test_end_of_control_kept_back_for_the_pocket_lamps_survives_a_restart(tmp_path):
  r = night_rig(tmp_path, params=dict(ObdPocketLight=True))
  r.step(1.0)
  run_for(r, 0.1, model(), car())
  r.params.v["ObdNightMode"] = False
  run_for(r, 1.0, model(), car())
  assert oc.END_CONTROL not in r.sent and r.turn_held and r.ctl.bcm_owed
  r.ctl = oc.ObdControl(r.params, connect=r._connect, model=r._brand, now=lambda: r.t,
                        lit_path=r.lit_path, address_path=r.address_path, status_path=str(tmp_path / "s.json"),
                        turn_path=r.turn_path)
  r.step(1.0)
  assert oc.END_CONTROL in r.sent and not r.turn_held
  run_for(r, 1.0, model(), car())
  assert r.lit and r.sent.count(oc.POCKET_ON) == 2   # lit again after AE 00


def test_pocket_lamps_lit_again_while_end_of_control_is_kept_back(tmp_path):
  r = turn_rig(tmp_path, params=dict(ObdPocketLight=True))
  r.step(1.0)
  run_for(r, 0.1, model("laneChangeLeft"), car())
  let_go(r)
  assert r.ctl.bcm_owed
  run_for(r, 0.3, model("laneChangeLeft"), car())   # a new hold may start
  assert ae(r)[-1] == oc.TURN_ON["left"] or oc.TURN_ON["left"] in ae(r)[-3:]


def test_one_request_per_step_while_lamps_are_held(tmp_path):
  r = night_rig(tmp_path, params=dict(ObdPocketLight=True))
  r.step(1.0)
  run_for(r, 0.2, model(), car())
  assert r.ctl.turn_session
  r.ctl.next_refresh = r.ctl.next_keepalive = 0.0
  r.ctl.night_sent, r.ctl.night_refresh = True, 0.0   # night refresh due as well
  start = len(r.waits)
  for _ in range(6):
    n = len(r.waits)
    r.step(0.05, model(), car())
    assert len(r.waits) - n <= 1
  sent = [p for p, _ in r.waits[start:]]
  assert sent[:2] == [oc.NIGHT_ON, oc.POCKET_ON]   # in separate steps
  r.ctl.next_keepalive, r.ctl.next_tester = 0.0, 1e-9   # both due: lamps held, so TesterPresent goes, alone
  n = len(r.waits)
  r.step(0.05, model(), car())
  assert [p for p, _ in r.waits[n:]] == [oc.TESTER_PRESENT]


def test_tester_present_keeps_night_mode(tmp_path):
  # 변태모드 alone (no pocket lamps): its steady frame is device control too, the BCM times it out the same way
  r = night_rig(tmp_path)
  r.step(1.0)
  run_for(r, 0.1, model(), car())
  assert ae(r) == [oc.NIGHT_ON]
  n = len(r.sent)
  for _ in range(int(20.0 / 0.05)):
    k = len(r.waits)
    r.step(0.05, model(), car())
    assert len(r.waits) - k <= 1   # the lever is still read between requests
  new = r.sent[n:]
  assert 20.0 / 2.5 <= new.count(oc.TESTER_PRESENT) <= 20.0 / oc.TESTER_S + 1
  assert set(new) == {oc.NIGHT_ON, oc.TESTER_PRESENT}


def _lane_change_with_pocket_lamps(tmp_path, monkeypatch, tester):
  if not tester:
    monkeypatch.setattr(oc, "TESTER_S", 1e9)   # the same drive with no TesterPresent, for the flasher's own rhythm
  r = turn_rig(tmp_path, params={"ObdPocketLight": True})
  r.req_s = 0.17   # Bluetooth round trip as in the car
  r.step(1.0)
  run_for(r, 3.0, model(), car())
  assert r.lit
  tester_at, edges = [], []
  for _ in range(int(8.0 / 0.05)):
    k = len(r.waits)
    t0 = r.t + 0.05   # this step's request (one at most) starts here
    r.step(0.05, model("laneChangeLeft"), car())
    new = [p for p, _ in r.waits[k:]]
    assert len(new) <= 1
    if new == [oc.TESTER_PRESENT]:
      tester_at.append(t0)
    elif new and new[0].startswith("AE02"):
      edges.append(t0)
  assert r.ctl.turn_side == "left" and len(edges) >= 15
  return tester_at, [b - a for a, b in zip(edges, edges[1:], strict=False)]


def test_tester_present_between_lane_change_edges(tmp_path, monkeypatch):
  # Pocket lamps lit, then a long lane change at the car's request pace: TesterPresent keeps going in lit phases ...
  tester_at, gaps = _lane_change_with_pocket_lamps(tmp_path / "a", monkeypatch, tester=True)
  assert len(tester_at) >= 3
  assert max(b - a for a, b in zip(tester_at, tester_at[1:], strict=False)) <= oc.TESTER_S + oc.TESTER_LATE_S + 0.5
  # ... and the flash edges keep their rhythm: no gap more than ~0.06 s longer than with no TesterPresent at all
  (tmp_path / "b").mkdir()
  _, plain = _lane_change_with_pocket_lamps(tmp_path / "b", monkeypatch, tester=False)
  assert max(gaps) <= max(plain) + 0.06


def test_no_tester_present_for_pocket_lamps_being_turned_off(tmp_path):
  r = Rig(tmp_path, IsOnroad=True, ObdPocketLight=True)
  r.steps(5)
  assert r.lit and r.sent.count(oc.TESTER_PRESENT) >= 1
  r.answers[oc.POCKET_OFF] = "refused"   # the hand-back does not go through: the lamps stay owed
  r.params.v["ObdPocketLight"] = False
  n = len(r.sent)
  r.steps(30)
  assert r.lit and oc.POCKET_OFF in r.sent[n:] and oc.TESTER_PRESENT not in r.sent[n:]


def test_tester_present_keeps_its_pace_through_an_unanswered_resend(tmp_path):
  r = Rig(tmp_path, IsOnroad=True, ObdPocketLight=True)
  r.req_s = 0.17
  times = []
  for i in range(40):
    if i == 10:
      r.answers[oc.POCKET_ON] = "none"   # one resend the dongle got no answer to
    if i == 13:
      r.answers.pop(oc.POCKET_ON)
    n = len(r.sent)
    r.step()
    times += [r.t] * r.sent[n:].count(oc.TESTER_PRESENT)
  assert max(b - a for a, b in zip(times, times[1:], strict=False)) <= 3.5   # well inside the ~5 s the BCM waits


def test_tester_present_during_a_lane_change_alone(tmp_path):
  # the turn-signal hold with nothing else lit: the lamp is dark between flashes, the clock keeps running
  r = turn_rig(tmp_path)
  r.req_s = 0.09
  r.step(1.0)
  run_for(r, 0.5, model(), car())
  n = len(r.sent)
  run_for(r, 8.0, model("laneChangeLeft"), car())
  assert oc.TURN_ON["left"] in r.sent[n:] and r.sent[n:].count(oc.TESTER_PRESENT) >= 8.0 / (oc.TESTER_S + oc.TESTER_LATE_S)


def test_no_tester_present_while_the_held_high_beam_is_handed_back(tmp_path):
  r = hb_rig(tmp_path)
  r.step(1.0, model(), car())
  run_for(r, 3.0, model(), car())
  assert r.ctl.night_sent and r.sent.count(oc.TESTER_PRESENT) >= 1
  r.answers[oc.TURN_RELEASE] = r.answers[oc.END_CONTROL] = "refused"   # the hand-back does not go through
  n = len(r.sent)
  run_for(r, 8.0, model(), car(hazard=True))
  assert oc.TURN_RELEASE in r.sent[n:] and oc.TESTER_PRESENT not in r.sent[n:]


def test_reverse_blink_over_held_lamps_gets_no_tester_present_in_between(tmp_path):
  r = revb_rig(tmp_path, params={"ObdReverseLamp": True})
  r.req_s = 0.17
  r.step(1.0, model(), car())
  run_for(r, 0.5, model(), car())
  assert ae(r) == [oc.REVERSE_ON] and r.ctl._bcm_held()
  r.ctl.next_tester = r.t + 0.01   # TesterPresent falls due just as the blink starts
  n = len(r.sent)
  rev_press(r)
  run_for(r, 2.5, model(), car())
  burst = r.sent[n:]
  first, last = burst.index(oc.REVERSE_ON), len(burst) - 1 - burst[::-1].index(oc.REVERSE_OFF)
  assert oc.TESTER_PRESENT not in burst[first:last] and oc.TESTER_PRESENT in burst[last:]


def test_no_tester_present_once_everything_is_handed_back(tmp_path):
  r = night_rig(tmp_path)
  r.step(1.0)
  run_for(r, 5.0, model(), car())
  assert r.sent.count(oc.TESTER_PRESENT) >= 1
  r.params.v["ObdNightMode"] = False
  run_for(r, 2.0, model(), car())
  assert not r.ctl._bcm_held()
  n = len(r.sent)
  run_for(r, 25.0, model(), car())
  assert oc.TESTER_PRESENT not in r.sent[n:]   # nothing held: the link is let go (or only kept alive with ATRV)
  assert set(r.sent[n:]) <= {"ATRV"}


def test_a_given_up_flash_keeps_night_mode_off_until_the_change_ends(tmp_path):
  r = night_rig(tmp_path, params=dict(ObdTurnSignalHold=True))
  r.step(1.0)
  run_for(r, 0.1, model(), car())
  r.answers[oc.turn_frame(0x40)] = "refused"
  n = len(r.sent)
  run_for(r, 2.0, model("laneChangeLeft"), car())
  frames = ae(r, n)
  assert oc.END_CONTROL in frames and oc.NIGHT_ON not in frames[frames.index(oc.END_CONTROL):]
  r.answers.clear()
  run_for(r, 0.3, model(), car())
  assert ae(r)[-1] == oc.NIGHT_ON


# --- night mode review round 2 -------------------------------------------------------------------------------------------
def test_a_refused_end_of_control_is_retried_before_anything_new(tmp_path):
  r = turn_rig(tmp_path, params=dict(ObdPocketLight=True))
  r.step(1.0)
  run_for(r, 0.1, model("laneChangeLeft"), car())
  let_go(r)
  assert r.ctl.bcm_owed
  r.answers[oc.END_CONTROL] = "refused"
  run_for(r, 0.1, model(), car(lamps=False))   # carState unknown: as far as AE 00
  assert r.turn_held and r.ctl.full_owed
  r.answers.clear()
  n = len(r.sent)
  run_for(r, 3.0, model("laneChangeLeft"), car())   # lever off, a new change wanted: AE 00 first
  frames = ae(r, n)
  assert oc.END_CONTROL in frames and frames.index(oc.END_CONTROL) < frames.index(oc.TURN_ON["left"])
  assert not r.ctl.full_owed


def test_a_lever_during_a_refused_hand_back_gets_end_of_control_at_once(tmp_path):
  r = night_rig(tmp_path, params=dict(ObdPocketLight=True))
  r.step(1.0)
  run_for(r, 0.1, model(), car())
  r.answers[oc.TURN_RELEASE] = "refused"
  r.params.v["ObdNightMode"] = False
  run_for(r, 0.05, model(), car())
  assert r.turn_held and oc.END_CONTROL not in r.sent
  n = len(r.sent)
  run_for(r, oc.TURN_END_RETRY_S + 0.1, model(), car(left=True))
  assert oc.END_CONTROL in ae(r, n) and not r.turn_held


@pytest.mark.parametrize("want", [dict(desire="laneChangeLeft"), dict(hold="left")])   # changing, or held before it
def test_a_model_gap_does_not_end_a_given_up_change(tmp_path, want):
  r = night_rig(tmp_path, params=dict(ObdTurnSignalHold=True))
  r.step(1.0)
  run_for(r, 0.1, model(), car())
  r.answers[oc.turn_frame(0x40)] = "refused"
  run_for(r, 2.0, model(**want), car())
  assert r.ctl.turn_gave_up
  r.answers.clear()
  n = len(r.sent)
  run_for(r, 0.3, None, car())                      # model input gap
  run_for(r, 0.3, model(**want), car(left=True))    # a lever moment
  run_for(r, 0.5, model(**want), car())
  assert ae(r, n) == [] and r.ctl.turn_gave_up
  run_for(r, 0.3, model(), car())                   # the change is over
  assert ae(r, n) == [oc.NIGHT_ON]


# --- night mode review round 3 -------------------------------------------------------------------------------------------
def test_pocket_lamps_off_during_night_mode_reads_the_lever_between_requests(tmp_path):
  r = night_rig(tmp_path, params=dict(ObdPocketLight=True))
  r.step(1.0)
  run_for(r, 0.1, model(), car())
  r.params.v["ObdPocketLight"] = False
  n = len(r.waits)
  r.step(0.05, model(), car())
  assert [p for p, _ in r.waits[n:]] == [oc.POCKET_OFF]
  r.step(0.05, model(), car(left=True))   # the lever comes on between: the turn hand-back goes first
  assert [p for p, _ in r.waits[n + 1:]][:1] == [oc.TURN_RELEASE]
  run_for(r, 1.0, model(), car(left=True))
  assert not r.lit and not r.turn_held and r.sent.count(oc.POCKET_OFF) == 1


def test_an_unconfirmed_end_of_control_comes_before_pocket_lamps(tmp_path):
  r = turn_rig(tmp_path, params=dict(ObdPocketLight=True))
  r.step(1.0)
  run_for(r, 0.1, model("laneChangeLeft"), car())
  let_go(r)
  r.answers[oc.END_CONTROL] = "refused"
  run_for(r, 0.1, model(), car(lamps=False))
  assert r.ctl.bcm_owed and r.ctl.full_owed
  r.answers.clear()
  r.ctl.next_refresh = 0.0
  n = len(r.sent)
  run_for(r, 2.0, model(), car())
  after = r.sent[n:]
  assert oc.END_CONTROL in after and (oc.POCKET_ON not in after or after.index(oc.END_CONTROL) < after.index(oc.POCKET_ON))


def test_setup_and_live_link_are_mutually_exclusive(tmp_path):
  r = turn_rig(tmp_path)
  with oc.dongle_lock(r.address_path, exclusive=True):
    r.step()
    assert r.connects == []
  r.step()
  assert r.connects == [ADDR]
  with pytest.raises(BlockingIOError):
    oc.dongle_lock(r.address_path, exclusive=True)
  r.params.v["ObdControl"] = False
  r.step(1.1)
  with oc.dongle_lock(r.address_path, exclusive=True):
    assert r.links[0].closed


# --- lamp test -----------------------------------------------------------------------------------------------------------
P = dict(gear="park", standstill=True)


def lamp_test_rig(tmp_path, bit=1, **kw):
  params = dict(IsOnroad=True, ObdLampTest=bit)
  params.update(kw.pop("params", {}))
  return Rig(tmp_path, **kw, **params)


def test_lamp_test_frames_and_setting_values():
  assert oc.turn_frame(0, 0x01) == "AE020000010100" and oc.turn_frame(0x50, 0xFF) == "AE025050FFFF00"
  assert oc.turn_frame(0x30) == oc.TURN_ON["left"] and oc.NIGHT_ON == "AE025050000000"   # turn frames unchanged
  for b in oc.LAMP_TEST_BITS[1:]:
    assert oc.turn_frame(0, b) in oc.REQUESTS and oc.turn_frame(oc.NIGHT_BITS, b) in oc.REQUESTS
  assert [oc.lamp_test_bits(FakeParams(ObdLampTest=v)) for v in (0, 1, 2, 8, 9, 10, -1)] == \
    [0, 0x01, 0x02, 0x80, 0xFF, 0, 0]


def test_lamp_test_lights_one_middle_bit_in_park(tmp_path):
  r = lamp_test_rig(tmp_path, bit=3)
  r.step(1.0)                                    # connect
  run_for(r, 0.1, model(), car(**P))             # marker, then the frame
  assert ae(r) == ["AE020000040400"] and r.turn_held and r.ctl.turn_test == 0x04
  run_for(r, oc.REFRESH_S - 0.2, model(), car(**P))
  assert ae(r) == ["AE020000040400"]             # held: nothing more until the refresh
  run_for(r, 10.0, model(), car(**P))
  assert set(ae(r)) == {"AE020000040400"} and ae(r).count("AE020000040400") - 1 >= 10.0 / oc.REFRESH_S


@pytest.mark.parametrize("cs", [car(), car(gear="park"), car(standstill=True), car(left=True, **P),
                                car(hazard=True, **P), car(lamps=False, **P), None])
def test_lamp_test_lights_nothing_unless_parked_with_the_signals_off(tmp_path, cs):
  r = lamp_test_rig(tmp_path)
  r.step(1.0)
  run_for(r, 2.0, model(), cs)
  assert ae(r) == [] and not r.turn_held


def test_leaving_park_hands_the_test_lamp_back_with_end_of_control(tmp_path):
  r = lamp_test_rig(tmp_path, params=dict(ObdPocketLight=True))
  r.step(1.0)
  run_for(r, 0.2, model(), car(**P))
  assert "AE020000010100" in r.sent and r.lit
  n = len(r.sent)
  run_for(r, 0.2, model(), car(gear="reverse", standstill=True))
  assert ae(r, n)[:2] == [oc.TURN_RELEASE, oc.END_CONTROL] and not r.turn_held   # not kept back for the pocket lamps
  run_for(r, 2.0, model(), car(gear="reverse", standstill=True))
  assert oc.POCKET_ON in r.sent[n:] and "AE020000010100" not in r.sent[n:]


def test_another_bit_is_lit_only_after_the_last_one_was_handed_back(tmp_path):
  r = lamp_test_rig(tmp_path, bit=1)
  r.step(1.0)
  run_for(r, 0.1, model(), car(**P))
  r.params.v["ObdLampTest"] = 2
  run_for(r, 0.3, model(), car(**P))
  assert ae(r) == ["AE020000010100", oc.TURN_RELEASE, oc.END_CONTROL, "AE020000020200"] and r.turn_held
  r.params.v["ObdLampTest"] = 9
  run_for(r, 0.3, model(), car(**P))
  assert ae(r)[-3:] == [oc.TURN_RELEASE, oc.END_CONTROL, "AE020000FFFF00"]


@pytest.mark.parametrize("change", ["ObdLampTest", "IsOnroad"])
def test_lamp_test_off_or_offroad_turns_the_lamp_off(tmp_path, change):
  r = lamp_test_rig(tmp_path)
  r.step(1.0)
  run_for(r, 0.1, model(), car(**P))
  r.params.v[change] = 0
  n = len(r.sent)
  run_for(r, 2.0, model(), car(**P))
  assert ae(r, n) == [oc.TURN_RELEASE, oc.END_CONTROL] and not r.turn_held


def test_lamp_test_with_night_mode_then_night_mode_alone(tmp_path):
  r = lamp_test_rig(tmp_path, bit=8, params=dict(ObdNightMode=True))
  r.step(1.0)
  run_for(r, 0.1, model(), car(**P))
  assert ae(r) == ["AE025050808000"] and r.ctl.turn_night and r.ctl.turn_test == 0x80
  r.params.v["ObdLampTest"] = 0
  n = len(r.sent)
  run_for(r, 0.3, model(), car(**P))
  assert ae(r, n) == [oc.TURN_RELEASE, oc.END_CONTROL, oc.NIGHT_ON] and r.turn_held


def test_refused_lamp_test_gives_up_until_another_bit(tmp_path):
  r = lamp_test_rig(tmp_path, bit=1)
  r.answers["AE020000010100"] = "refused"
  r.step(1.0)
  run_for(r, 6.0, model(), car(**P))
  assert ae(r).count("AE020000010100") == oc.TURN_END_FORCE_TRIES and r.ctl.test_gave_up and not r.turn_held
  assert r.ctl._publish()["test_gave_up"]                    # the give-up stays visible after the hand-back
  r.params.v["ObdLampTest"] = 2
  run_for(r, 1.2, model(), car(**P))
  assert "AE020000020200" in r.sent and not r.ctl.test_gave_up


# --- lamp test review round 1 ----------------------------------------------------------------------------------------------
class FlipParams(FakeParams):
  """get_int answers the old ObdLampTest value `keep` more times, then 0 (a change between two reads of one step)."""
  keep = None

  def get_int(self, k):
    if k == "ObdLampTest" and self.keep is not None:
      if self.keep == 0:
        self.v["ObdLampTest"] = 0
      self.keep -= 1
    return super().get_int(k)


def test_a_test_turned_off_right_before_a_resend_still_ends_control_with_pocket_lamps_kept(tmp_path):
  r = lamp_test_rig(tmp_path, bit=9, params=dict(ObdPocketLight=True, ObdTurnSignalHold=True))
  r.params.__class__ = FlipParams
  r.step(1.0)
  run_for(r, 0.3, model(), car(**P))
  assert "AE020000FFFF00" in r.sent and r.lit and r.turn_held
  n = len(r.sent)
  r.params.keep = 1                          # the resend is due: the step's first read still says 9, the one
  r.step(oc.REFRESH_S, model(), car(**P))    # right before the resend says 0
  assert "AE020000FFFF00" not in r.sent[n:]
  run_for(r, 0.3, model(), car(**P))
  assert oc.END_CONTROL in r.sent[n:] and not r.turn_held and not r.ctl.bcm_owed and not r.ctl.test_sent


def test_lamp_test_refusals_leave_night_mode_lit(tmp_path):
  r = lamp_test_rig(tmp_path, bit=1, params=dict(ObdNightMode=True))
  r.answers[oc.turn_frame(oc.NIGHT_BITS, 0x01)] = "refused"
  r.step(1.0)
  run_for(r, 6.0, model(), car(**P))
  assert ae(r).count(oc.turn_frame(oc.NIGHT_BITS, 0x01)) == oc.TURN_END_FORCE_TRIES and r.ctl.test_gave_up
  assert not r.ctl.night_gave_up and ae(r)[-1] == oc.NIGHT_ON and r.turn_held   # night mode alone again
  n = len(r.sent)
  run_for(r, 5.0, model(), car())                 # driving: night mode stays
  assert oc.turn_frame(oc.NIGHT_BITS, 0x01) not in r.sent[n:] and r.ctl.turn_night


def test_a_given_up_test_bit_is_not_retried_when_night_mode_is_toggled(tmp_path):
  r = lamp_test_rig(tmp_path, bit=1)
  r.answers["AE020000010100"] = "refused"
  r.step(1.0)
  run_for(r, 6.0, model(), car(**P))
  r.params.v["ObdNightMode"] = True
  n = len(r.sent)
  run_for(r, 2.0, model(), car(**P))
  assert ae(r, n) == [oc.NIGHT_ON] and r.ctl.test_gave_up


def test_refusals_of_one_bit_do_not_count_against_the_next(tmp_path):
  r = lamp_test_rig(tmp_path, bit=1)
  r.answers["AE020000010100"] = "refused"
  r.answers["AE020000020200"] = "refused"
  r.step(1.0)
  run_for(r, 2.1, model(), car(**P))
  assert ae(r).count("AE020000010100") == 2 and not r.ctl.test_gave_up
  r.params.v["ObdLampTest"] = 2
  run_for(r, 1.1, model(), car(**P))
  assert ae(r).count("AE020000020200") == 1 and not r.ctl.test_gave_up and r.ctl.test_fails == 1


def test_the_flash_end_frame_carries_no_test_bit(tmp_path):
  r = lamp_test_rig(tmp_path, bit=1, params=dict(ObdTurnSignalHold=True))
  r.step(1.0)
  run_for(r, 0.1, model("laneChangeLeft"), car(**P))   # a flash ON goes out (test bits stay out of flash frames)
  assert ae(r)[-1] == oc.TURN_ON["left"] and r.ctl.flash_lit
  n = len(r.sent)
  let_go(r, car(**P))                       # hold over, parked: the flash end goes alone
  assert ae(r, n) == [oc.TURN_RELEASE] and not r.ctl.test_sent
  run_for(r, 0.2, model(), car(**P))
  assert ae(r, n)[-1] == "AE020000010100"               # then the test bit, through the check before every ON


def test_lamp_test_needs_a_gm(tmp_path):
  r = lamp_test_rig(tmp_path, brand="HYUNDAI_IONIQ_5")
  run_for(r, 3.0, model(), car(**P))
  assert r.connects == [] and r.sent == []


def test_a_refused_flash_end_does_not_give_up_the_test_bit(tmp_path):
  r = lamp_test_rig(tmp_path, bit=1, params=dict(ObdTurnSignalHold=True))
  r.step(1.0)
  run_for(r, 0.1, model("laneChangeLeft"), car(**P))
  r.answers[oc.TURN_RELEASE] = "refused"
  run_for(r, 1.5, model(), car(**P))                    # the flash end is refused three times: forced AE 00
  assert oc.END_CONTROL in r.sent and not r.ctl.test_gave_up
  r.answers.clear()
  run_for(r, 1.0, model(), car(**P))
  assert "AE020000010100" in r.sent


# --- Carrot web high-beam button ----------------------------------------------------------------------------------------

def beam_rig(tmp_path, **kw):
  params = dict(IsOnroad=True, ObdHighBeamButton=True)
  params.update(kw.pop("params", {}))
  return Rig(tmp_path, **kw, **params)


def press(r, at=None):
  oc._write_file(r.beam_path, f"{r.t if at is None else at:.3f}\n")


def flashes(r, start=0):
  return [p for p in ae(r, start) if p in oc.BEAM_FRAMES]


def test_high_beam_frames_are_allowed():
  assert oc.BEAM_FRAMES == ("AE020000020200", "AE025050020200")
  assert all(f in oc.REQUESTS for f in oc.BEAM_FRAMES)


def test_button_on_keeps_the_link_and_the_fast_loop(tmp_path):
  r = beam_rig(tmp_path)
  r.step(1.0)
  assert r.ctl.turn_on and r.ctl.beam_on and len(r.connects) == 1 and ae(r) == []   # nothing lit until a press
  run_for(r, 5.0, model(), car())
  assert ae(r) == [] and r.ctl._keep_link()


def test_a_press_flashes_the_high_beam_five_times_then_hands_back(tmp_path):
  assert oc.BEAM_FLASHES == 5
  r = beam_rig(tmp_path)
  r.step(1.0)
  run_for(r, 0.2, model(), car())
  press(r)
  run_for(r, 3.0, model(), car())
  assert ae(r) == ["AE020000020200", oc.TURN_RELEASE] * oc.BEAM_FLASHES + [oc.TURN_RELEASE, oc.END_CONTROL]
  assert not r.turn_held and not r.ctl.beam_lit and r.ctl.beam_left == 0
  run_for(r, 5.0, model(), car())
  assert len(flashes(r)) == oc.BEAM_FLASHES   # one press, one burst


def test_flash_timing(tmp_path):
  r = beam_rig(tmp_path)
  r.step(1.0)
  run_for(r, 0.2, model(), car())
  press(r)
  times = []
  for _ in range(60):
    n = len(r.sent)
    r.step(0.05, model(), car())
    times += [(round(r.t, 2), p) for p in r.sent[n:] if p.startswith("AE")]
  on = [t for t, p in times if p == "AE020000020200"]
  off = [t for t, p in times if p == oc.TURN_RELEASE]
  assert len(on) == oc.BEAM_FLASHES and off[0] - on[0] == pytest.approx(oc.BEAM_ON_S, abs=0.06)
  assert on[1] - off[0] == pytest.approx(oc.BEAM_OFF_S, abs=0.06)
  assert oc.BEAM_ON_S <= 0.12 and oc.BEAM_OFF_S <= 0.12 and on[-1] - on[0] <= 1.0   # fast: five in about a second


def test_night_mode_stays_lit_through_a_flash(tmp_path):
  r = beam_rig(tmp_path, params=dict(ObdNightMode=True))
  r.step(1.0)
  run_for(r, 0.3, model(), car())
  assert ae(r) == [oc.NIGHT_ON]
  n = len(r.sent)
  press(r)
  run_for(r, 1.6, model(), car())
  assert ae(r, n) == ["AE025050020200", oc.NIGHT_ON] * oc.BEAM_FLASHES
  assert r.ctl.night_sent and r.turn_held and oc.END_CONTROL not in r.sent[n:]


def test_pocket_lamps_stay_lit_after_a_flash(tmp_path):
  r = beam_rig(tmp_path, params=dict(ObdPocketLight=True))
  r.step(1.0)
  run_for(r, 0.3, model(), car())
  n = len(r.sent)
  press(r)
  run_for(r, 2.0, model(), car())
  assert flashes(r, n) == ["AE020000020200"] * oc.BEAM_FLASHES
  assert oc.END_CONTROL not in r.sent[n:] and r.lit and r.ctl.bcm_owed   # handed back with the mask, pocket kept


@pytest.mark.parametrize("at", [-2.5, -100.0])
def test_old_presses_do_nothing(tmp_path, at):
  r = beam_rig(tmp_path)
  press(r, at=r.t + at)   # left from earlier in the drive or before a restart
  r.step(1.0)
  run_for(r, 3.0, model(), car())
  assert flashes(r) == []


def test_the_same_press_flashes_once(tmp_path):
  r = beam_rig(tmp_path)
  r.step(1.0)
  run_for(r, 0.2, model(), car())
  press(r)
  run_for(r, 1.0, model(), car())
  oc._write_file(r.beam_path, open(r.beam_path).read())   # rewritten with the same time
  run_for(r, 3.0, model(), car())
  assert len(flashes(r)) == oc.BEAM_FLASHES


def test_a_second_press_flashes_again(tmp_path):
  r = beam_rig(tmp_path)
  r.step(1.0)
  run_for(r, 0.2, model(), car())
  press(r)
  run_for(r, 3.0, model(), car())
  press(r)
  run_for(r, 3.0, model(), car())
  assert len(flashes(r)) == 2 * oc.BEAM_FLASHES


def test_button_off_ignores_presses(tmp_path):
  r = beam_rig(tmp_path, params=dict(ObdHighBeamButton=False, ObdTurnSignalHold=True))
  r.step(1.0)
  run_for(r, 0.2, model(), car())
  press(r)
  run_for(r, 3.0, model(), car())
  assert flashes(r) == []


def test_not_a_gm_never_flashes_the_high_beam(tmp_path):
  r = beam_rig(tmp_path, brand="HYUNDAI_IONIQ_5")
  r.step(1.0)
  press(r)
  run_for(r, 3.0, model(), car())
  assert r.sent == [] and r.connects == []


@pytest.mark.parametrize("cs", [car(left=True), car(hazard=True), car(lamps=False), None])
def test_no_flash_while_the_lever_or_hazards_are_on_or_unknown(tmp_path, cs):
  r = beam_rig(tmp_path)
  r.step(1.0)
  run_for(r, 0.2, model(), car())
  press(r)
  run_for(r, oc.BEAM_PRESS_MAX_AGE_S + 0.1, model(), cs)
  assert flashes(r) == [] and r.ctl.beam_press is None   # dropped once too old
  run_for(r, 1.5, model(), car())
  assert flashes(r) == []


def test_a_press_waits_briefly_for_the_lever(tmp_path):
  r = beam_rig(tmp_path)
  r.step(1.0)
  run_for(r, 0.2, model(), car())
  press(r)
  run_for(r, 0.5, model(), car(left=True))
  run_for(r, 2.0, model(), car())
  assert len(flashes(r)) == oc.BEAM_FLASHES


def test_the_lever_mid_flash_hands_everything_back(tmp_path):
  r = beam_rig(tmp_path, params=dict(ObdPocketLight=True))
  r.step(1.0)
  run_for(r, 0.3, model(), car())
  n = len(r.sent)
  press(r)
  run_for(r, 0.1, model(), car())
  assert flashes(r, n) == ["AE020000020200"]
  run_for(r, 0.3, model(), car(left=True))
  assert ae(r, n)[1:3] == [oc.TURN_RELEASE, oc.END_CONTROL]   # the lever needs the lamps: device control ends
  run_for(r, 2.0, model(), car(left=True))
  assert flashes(r, n) == ["AE020000020200"] and not r.ctl.beam_lit


def test_a_lane_change_flash_takes_over(tmp_path):
  r = beam_rig(tmp_path, params=dict(ObdTurnSignalHold=True))
  r.step(1.0)
  run_for(r, 0.2, model(), car())
  n = len(r.sent)
  press(r)
  run_for(r, 0.1, model(), car())
  assert flashes(r, n) == ["AE020000020200"]
  run_for(r, 2.0, model("laneChangeLeft"), car())
  assert flashes(r, n) == ["AE020000020200"] and oc.TURN_ON["left"] in r.sent[n:]   # the flash frame drops the beam
  assert not r.ctl.beam_lit


def test_turning_the_button_off_mid_flash_ends_it(tmp_path):
  r = beam_rig(tmp_path)
  r.step(1.0)
  run_for(r, 0.2, model(), car())
  n = len(r.sent)
  press(r)
  run_for(r, 0.1, model(), car())
  r.params.v["ObdHighBeamButton"] = False
  run_for(r, 2.0, model(), car())
  assert flashes(r, n) == ["AE020000020200"] and oc.END_CONTROL in r.sent[n:] and not r.turn_held


def test_turning_the_button_off_mid_flash_in_night_mode_puts_the_high_beam_out_at_once(tmp_path):
  r = beam_rig(tmp_path, params=dict(ObdNightMode=True))
  r.step(1.0)
  run_for(r, 0.3, model(), car())
  assert ae(r) == [oc.NIGHT_ON] and r.ctl.night_sent
  press(r)
  run_for(r, 0.1, model(), car())
  assert r.ctl.beam_lit
  n = len(r.sent)
  r.params.v["ObdHighBeamButton"] = False
  run_for(r, 0.1, model(), car())
  assert ae(r, n) == [oc.NIGHT_ON] and not r.ctl.beam_lit   # not left lit until the next refresh
  run_for(r, 1.5, model(), car())
  assert not flashes(r, n) and r.ctl.night_sent and r.turn_held


def test_button_off_mid_flash_in_night_mode_still_forces_the_end_when_the_off_goes_unanswered(tmp_path):
  r = beam_rig(tmp_path, params=dict(ObdNightMode=True))
  r.step(1.0)
  run_for(r, 0.3, model(), car())
  press(r)
  run_for(r, 0.1, model(), car())
  assert r.ctl.beam_lit
  r.answers[oc.NIGHT_ON] = "none"   # the frame without the high beam is not confirmed
  n = len(r.sent)
  r.params.v["ObdHighBeamButton"] = False
  run_for(r, 2.0, model(), car())
  assert ae(r, n)[:3] == [oc.NIGHT_ON] * 3 and oc.END_CONTROL in r.sent[n:]   # its own retries, then AE 00


def test_a_press_that_outlives_the_lever_by_a_hair_is_still_dropped(tmp_path):
  r = beam_rig(tmp_path)
  r.step(1.0)
  run_for(r, 0.2, model(), car())
  press(r)
  run_for(r, 1.98, model(), car(left=True))
  run_for(r, 3.0, model(), car())
  assert flashes(r) == []


def test_a_press_whose_first_flash_waits_too_long_is_dropped(tmp_path, monkeypatch):
  r = beam_rig(tmp_path)
  r.step(1.0)
  run_for(r, 0.2, model(), car())
  real = oc._write_file

  def failing(path, text):
    if path == r.turn_path:
      raise OSError("disk full")
    return real(path, text)
  monkeypatch.setattr(oc, "_write_file", failing)
  press(r)
  run_for(r, 3.0, model(), car())   # the turn marker cannot be recorded
  monkeypatch.setattr(oc, "_write_file", real)
  run_for(r, 3.0, model(), car())
  assert flashes(r) == [] and r.ctl.beam_left == 0


def test_a_restarted_process_does_not_flash_the_last_press_again(tmp_path):
  r = beam_rig(tmp_path)
  r.step(1.0)
  run_for(r, 0.2, model(), car())
  press(r)
  run_for(r, 1.5, model(), car())
  assert len(flashes(r)) == oc.BEAM_FLASHES
  r.ctl.stop()
  n = len(r.sent)
  r.ctl = oc.ObdControl(r.params, connect=r._connect, model=r._brand, now=lambda: r.t,
                        lit_path=r.lit_path, address_path=r.address_path, status_path=str(tmp_path / "status.json"),
                        turn_path=r.turn_path, beam_path=r.beam_path, show_path=r.show_path)
  r.step(0.05)
  run_for(r, 3.0, model(), car())
  assert flashes(r, n) == []


def test_a_press_stamped_a_hair_after_it_is_read_still_counts(tmp_path):
  r = beam_rig(tmp_path)
  r.step(1.0)
  run_for(r, 0.2, model(), car())
  press(r, at=r.t + 0.05 + 0.0004)   # stamped a moment after the next loop reads its clock
  run_for(r, 2.0, model(), car())
  assert len(flashes(r)) == oc.BEAM_FLASHES


def test_a_second_press_during_a_flash_is_ignored(tmp_path):
  r = beam_rig(tmp_path)
  r.step(1.0)
  run_for(r, 0.2, model(), car())
  press(r)
  run_for(r, 0.4, model(), car())
  assert r.ctl.beam_left
  press(r)
  run_for(r, 3.0, model(), car())
  assert len(flashes(r)) == oc.BEAM_FLASHES


def test_stop_publishes_the_link_as_closed(tmp_path):
  r = beam_rig(tmp_path)
  r.step(1.0)
  assert json.load(open(tmp_path / "status.json"))["connected"] is True
  r.ctl.stop()
  assert json.load(open(tmp_path / "status.json"))["connected"] is False


def test_a_missed_answer_to_a_held_pocket_on_retries_at_the_refresh_pace(tmp_path):
  r = Rig(tmp_path, IsOnroad=True, ObdPocketLight=True)
  r.steps(3)
  assert r.sent.count(oc.POCKET_ON) >= 1
  r.answers[oc.POCKET_ON] = "none"
  n = len(r.sent)
  while r.sent[n:].count(oc.POCKET_ON) < 1:
    r.step(0.5)
  del r.answers[oc.POCKET_ON]
  t0 = r.t
  while r.sent[n:].count(oc.POCKET_ON) < 2:
    r.step(0.5)
  assert r.t - t0 <= oc.REFRESH_S + 1.0   # not the 15 s connect-failure retry


def test_a_refused_off_retries_then_ends_control(tmp_path):
  r = beam_rig(tmp_path)
  r.step(1.0)
  run_for(r, 0.2, model(), car())
  r.answers[oc.TURN_RELEASE] = "refused"
  press(r)
  run_for(r, 3.0, model(), car())
  assert flashes(r) == ["AE020000020200"]   # no second flash while the first will not go off
  assert oc.END_CONTROL in r.sent and r.ctl.beam_left == 0


def test_status_shows_a_flash(tmp_path):
  r = beam_rig(tmp_path)
  r.step(1.0)
  run_for(r, 0.2, model(), car())
  press(r)
  st = r.step(0.05, model(), car())
  st = r.step(0.05, model(), car())
  assert st["beam"] is True
  run_for(r, 3.0, model(), car())
  assert r.step(0.05, model(), car())["beam"] is False


# --- Codex review 2 of the high-beam button -----------------------------------------------------------------------------

def test_the_lever_after_an_unanswered_beam_off_hands_back_at_once(tmp_path):
  r = beam_rig(tmp_path)
  r.step(1.0)
  run_for(r, 0.2, model(), car())
  press(r)
  while not flashes(r):
    r.step(0.05, model(), car())
  r.params.v["ObdHighBeamButton"] = False   # the button turned off with the high beam lit
  r.answers[oc.TURN_RELEASE] = "none"
  n = len(r.sent)
  r.step(0.05, model(), car())              # its OFF goes unanswered: a retry is due in TURN_RETRY_S
  assert ae(r, n) == [oc.TURN_RELEASE] and r.ctl.beam_lit
  r.answers.clear()
  for cs in (car(hazard=True),):
    n = len(r.sent)
    r.step(0.05, model(), cs)               # the hazards: AE 00 in this very step, not at the retry time
    assert ae(r, n) == [oc.TURN_RELEASE, oc.END_CONTROL] and not r.turn_held


@pytest.mark.parametrize("cs", [car(hazard=True), car(left=True), None])
def test_a_press_read_mid_flash_does_not_start_two_more_after_a_cancel(tmp_path, cs):
  r = beam_rig(tmp_path)
  r.step(1.0)
  run_for(r, 0.2, model(), car())
  press(r)
  while not flashes(r):
    r.step(0.05, model(), car())
  assert r.ctl.beam_lit
  press(r, at=r.t + 0.05)                   # pressed again while the first flash is lit ...
  r.step(0.05, model(), cs)                 # ... read in the step the lever, the hazards or a carState gap cancel it
  run_for(r, 0.6, model(), cs)
  run_for(r, 3.0, model(), car())           # signal over: no flash without a new press
  assert len(flashes(r)) == 1 and oc.END_CONTROL in r.sent


def test_a_new_press_is_kept_when_a_taken_press_expires_before_its_first_flash(tmp_path):
  dt = 0.125   # exact in binary: the 2 s edge falls on a step
  r = beam_rig(tmp_path)
  r.step(1.0)
  run_for(r, 0.25, model(), car(), dt=dt)
  t0 = r.t
  press(r)
  run_for(r, 1.75, model(), car(left=True), dt=dt)   # the lever holds the press back ...
  r.step(dt, model(), car())                          # ... until 1.875 s: taken, the marker sync goes first
  assert r.ctl.beam_left == oc.BEAM_FLASHES and flashes(r) == []
  press(r, at=r.t + dt)                               # pressed again just as the first one turns 2 s old
  r.step(dt, model(), car())
  assert r.t - t0 == 2.0
  run_for(r, 3.0, model(), car(), dt=dt)
  assert len(flashes(r)) == oc.BEAM_FLASHES           # the new press flashes; the old one does not add more


def test_run_keeps_the_fast_loop_while_a_turn_lamp_session_lasts(monkeypatch):
  slept = []

  class Ctl:
    turn_on = turn_lit = show_active = blinking = False
    turn_session = True
    stop_requested = False
    link = turn_side = None
    hurry = False

    def step(self, md, cs):
      if slept:
        self.stop_requested = True

    def stop(self):
      pass
  monkeypatch.setattr(oc.time, "sleep", slept.append)
  oc.run(Ctl(), loop_s=1.0, fast_s=0.05, make_sm=None)
  assert slept == [0.05]


# --- light show ---------------------------------------------------------------------------------------------------------

FORBIDDEN_CPIDS = {"15", "66", "7A", "92", "7F", "83",   # never
                   "10", "22", "21", "5D", "49", "48", "3C", "7D", "52", "0B", "2B", "30", "74"}


def show_rig(tmp_path, **kw):
  params = dict(IsOnroad=True, ObdLightShow=True)
  params.update(kw.pop("params", {}))
  return Rig(tmp_path, **kw, **params)


def show_frames():
  return [f for _, f in oc.SHOW_TIMELINE]


def test_show_sends_only_checked_lamp_frames_and_leaves_every_lamp_released():
  tl = oc.SHOW_TIMELINE
  assert list(tl) == sorted(tl, key=lambda e: e[0]) and 18.0 <= tl[-1][0] <= oc.SHOW_LEN_S <= 21.0
  last = {}
  for _, f in tl:
    assert f in oc.REQUESTS and f.startswith("AE")
    cpid = f[2:4]
    assert cpid not in FORBIDDEN_CPIDS or f in ("AE740808", "AE740000"), f   # 74: the lower DRL bit only
    assert len(f) == (8 if cpid == "74" else 14), f
    last[cpid] = f
  assert all(set(f[4:]) == {"0"} for f in last.values()), last   # the show itself lets every lamp go again
  assert len(last) >= 10                                           # many lamps, each on its own


def test_show_plays_parked_then_hands_everything_back_and_turns_itself_off(tmp_path):
  r = show_rig(tmp_path)
  r.step(1.0, model(), car(**P))
  run_for(r, 25.0, model(), car(**P))
  assert ae(r) == show_frames() + [oc.END_CONTROL]
  assert r.params.v["ObdLightShow"] is False and not r.turn_held and not os.path.exists(r.show_path)
  assert json.load(open(tmp_path / "status.json"))["show"] is False
  run_for(r, 5.0, model(), car(**P))
  assert len(ae(r)) == len(show_frames()) + 1   # once per ask


def test_show_timing_follows_the_timeline(tmp_path):
  r = show_rig(tmp_path)
  r.step(1.0, model(), car(**P))
  t0, sent = None, []
  for _ in range(450):
    n = len(r.sent)
    r.step(0.05, model(), car(**P))
    for p in ae(r, n):
      t0 = r.t if t0 is None else t0
      sent.append((r.t - t0, p))
  for (at, f), (when, p) in zip(oc.SHOW_TIMELINE, sent):
    assert p == f and when == pytest.approx(at, abs=0.06)


def test_show_never_starts_out_of_park(tmp_path):
  r = show_rig(tmp_path)
  r.step(1.0, model(), car())   # D
  run_for(r, 2.0, model(), car())
  assert ae(r) == [] and r.params.v["ObdLightShow"] is False


def test_show_waits_for_a_standstill_then_gives_up(tmp_path):
  r = show_rig(tmp_path)
  r.step(1.0, model(), car(gear="park"))
  run_for(r, oc.SHOW_START_WAIT_S - 1, model(), car(gear="park"))   # P, still rolling: waits
  assert ae(r) == [] and r.params.v["ObdLightShow"] is True
  run_for(r, 2.0, model(), car(gear="park"))
  assert ae(r) == [] and r.params.v["ObdLightShow"] is False


def test_show_waits_for_the_lever_and_the_hazards(tmp_path):
  r = show_rig(tmp_path)
  r.step(1.0, model(), car(hazard=True, **P))
  run_for(r, 2.0, model(), car(hazard=True, **P))
  assert ae(r) == []
  run_for(r, 1.0, model(), car(**P))
  assert ae(r)[:1] == show_frames()[:1]


@pytest.mark.parametrize("change", ["drive", "rolling", "hazard", "lever", "no carState", "setting off", "offroad"])
def test_show_stops_at_once_and_hands_back(tmp_path, change):
  r = show_rig(tmp_path)
  r.step(1.0, model(), car(**P))
  run_for(r, 5.0, model(), car(**P))
  assert len(ae(r)) > 5
  cs = {"drive": car(gear="drive"), "rolling": car(gear="park"), "hazard": car(hazard=True, **P),
        "lever": car(right=True, **P), "no carState": None}.get(change, car(**P))
  if change == "setting off":
    r.params.v["ObdLightShow"] = False
  if change == "offroad":
    r.params.v["IsOnroad"] = False
  n = len(r.sent)
  r.step(0.05, model(), cs)
  assert ae(r, n) == [oc.END_CONTROL]   # AE 00 first and alone
  run_for(r, 20.0, model(), car(**P))
  assert not any(p in show_frames() and p != oc.TURN_RELEASE for p in ae(r, n))
  assert r.params.v["ObdLightShow"] is False and not r.turn_held and not os.path.exists(r.show_path)


def test_show_cut_by_a_lost_link_ends_device_control_on_reconnect(tmp_path):
  r = show_rig(tmp_path)
  r.step(1.0, model(), car(**P))
  run_for(r, 3.0, model(), car(**P))
  r.raise_on.add(oc.SHOW_TIMELINE[12][1])
  run_for(r, 5.0, model(), car(**P))
  assert len(r.connects) == 2 and oc.END_CONTROL in r.sent
  assert not r.turn_held and not os.path.exists(r.show_path) and r.params.v["ObdLightShow"] is False
  n = r.sent.index(oc.END_CONTROL)
  assert not any(p in show_frames() and p != oc.TURN_RELEASE for p in ae(r, n))   # not resumed


@pytest.mark.parametrize("turn_held", [True, False])
def test_show_marker_left_by_a_crash_ends_device_control(tmp_path, turn_held):
  r = Rig(tmp_path, turn_held=turn_held, show_held=True)   # offroad, nothing wanted
  r.steps(3)
  assert ae(r)[-1] == oc.END_CONTROL and not r.turn_held and not os.path.exists(r.show_path)


def test_pocket_lamps_and_night_mode_light_again_after_the_show(tmp_path):
  r = Rig(tmp_path, IsOnroad=True, ObdPocketLight=True, ObdNightMode=True)
  r.step(1.0, model(), car(**P))
  run_for(r, 3.0, model(), car(**P))
  assert oc.POCKET_ON in r.sent and oc.NIGHT_ON in r.sent
  r.params.v["ObdLightShow"] = True
  r.step(1.0, model(), car(**P))   # settings are read once a second unless a turn lamp is in play
  run_for(r, 25.0, model(), car(**P))
  end = len(r.sent) - 1 - r.sent[::-1].index(oc.END_CONTROL)
  i = r.sent.index(show_frames()[0])
  assert r.sent[i:i + len(show_frames())] == show_frames()
  assert oc.POCKET_ON in r.sent[end:] and oc.NIGHT_ON in r.sent[end:]


def test_stop_during_the_show_hands_back_and_turns_it_off(tmp_path):
  r = show_rig(tmp_path)
  r.step(1.0, model(), car(**P))
  run_for(r, 4.0, model(), car(**P))
  r.ctl.stop()
  assert r.sent[-1] == oc.END_CONTROL and r.params.v["ObdLightShow"] is False and not r.turn_held


def test_show_needs_a_gm(tmp_path):
  r = show_rig(tmp_path, brand="HYUNDAI_IONIQ_5")
  run_for(r, 3.0, model(), car(**P))
  assert r.connects == [] and r.sent == []


# --- Codex review 3 of the light show ----------------------------------------------------------------------------------

def test_show_takes_only_fresh_carstate():
  class SM:
    def __init__(self, age):
      now = time.monotonic()
      self.recv_frame = {"modelV2": 1, "carState": 1}
      self.recv_time = {"modelV2": now, "carState": now - age}
      self.logMonoTime = {"modelV2": time.monotonic_ns(), "carState": time.monotonic_ns() - int(age * 1e9)}
      self.valid = {"modelV2": True, "carState": True}

    def __getitem__(self, k):
      return model() if k == "modelV2" else car(**P)
  assert oc.fresh_inputs(SM(0.3))[1] is not None                                    # the lane-change rule: 0.5 s
  assert oc.fresh_inputs(SM(0.3), cs_max_age=oc.SHOW_INPUT_MAX_AGE_S)[1] is None   # the show: a P read before a shift
  assert oc.fresh_inputs(SM(0.02), cs_max_age=oc.SHOW_INPUT_MAX_AGE_S)[1] is not None


def test_run_asks_for_fresh_carstate_while_a_show_is_on(tmp_path, monkeypatch):
  r = show_rig(tmp_path)
  ages = []
  monkeypatch.setattr(oc, "fresh_inputs", lambda sm, cs_max_age=oc.INPUT_MAX_AGE_S: ages.append(cs_max_age) or (None, None))

  def step(md=None, cs=None):
    r.ctl.show_on = True
    r.ctl.turn_on = True
    if len(ages) >= 2:
      r.ctl.stop_requested = True
  monkeypatch.setattr(r.ctl, "step", step)
  monkeypatch.setattr(r.ctl, "stop", lambda: None)

  class SM:
    def update(self, timeout):
      pass
  r.ctl.turn_on = True
  oc.run(r.ctl, loop_s=0.01, fast_s=0.01, make_sm=SM)
  assert ages[-1] == oc.SHOW_INPUT_MAX_AGE_S


@pytest.mark.parametrize("before", ["high beam", "lamp test", "night mode"])
def test_show_hands_back_what_cpid_02_holds_before_it_starts(tmp_path, before):
  params = {"high beam": dict(ObdHighBeamButton=True), "lamp test": dict(ObdLampTest=9),
            "night mode": dict(ObdNightMode=True)}[before]
  r = Rig(tmp_path, IsOnroad=True, **params)
  r.step(1.0, model(), car(**P))
  run_for(r, 0.5, model(), car(**P))
  if before == "high beam":
    press(r)
    while not flashes(r):
      r.step(0.05, model(), car(**P))
  assert r.ctl.turn_lit
  r.params.v["ObdLightShow"] = True
  n = len(r.sent)
  run_for(r, 1.5, model(), car(**P))
  out = ae(r, n)
  assert out[0] == oc.END_CONTROL and out[1] == show_frames()[0], out
  assert not any(p in oc.BEAM_FRAMES for p in out)


def test_show_starts_with_a_hand_back_kept_back_for_the_pocket_lamps(tmp_path):
  r = turn_rig(tmp_path, ObdPocketLight=True)
  r.step(1.0, model(), car(**P))
  run_for(r, 1.0, model(), car(**P))
  run_for(r, 0.5, model("laneChangeLeft"), car(**P))
  run_for(r, 2.0, model(), car(**P))
  assert r.ctl.bcm_owed and r.turn_held   # mask-0 hand-back only, AE 00 kept back for the pocket lamps
  r.params.v["ObdLightShow"] = True
  n = len(r.sent)
  run_for(r, 3.0, model(), car(**P))
  out = ae(r, n)
  assert oc.END_CONTROL in out and show_frames()[0] in out
  assert out.index(oc.END_CONTROL) < out.index(show_frames()[0])


def test_a_press_during_the_show_is_not_flashed_after_it(tmp_path):
  r = show_rig(tmp_path, params=dict(ObdHighBeamButton=True))
  r.step(1.0, model(), car(**P))
  run_for(r, 14.0, model(), car(**P))
  press(r)
  run_for(r, 0.2, model(), car(**P))
  n = len(r.sent)
  r.step(0.05, model(), car())   # D: the show stops
  run_for(r, 3.0, model(), car())
  assert ae(r, n)[0] == oc.END_CONTROL and not any(p in oc.BEAM_FRAMES for p in ae(r, n))
  press(r)                       # a press after the show flashes as usual
  run_for(r, 2.0, model(), car())
  assert sum(p in oc.BEAM_FRAMES for p in ae(r, n)) == oc.BEAM_FLASHES


def test_a_crash_mid_show_does_not_play_it_again(tmp_path):
  r = show_rig(tmp_path)
  r.step(1.0, model(), car(**P))
  run_for(r, 5.0, model(), car(**P))
  assert os.path.exists(r.show_path) and r.params.v["ObdLightShow"] is True
  r.ctl = oc.ObdControl(r.params, connect=r._connect, model=r._brand, now=lambda: r.t,
                        lit_path=r.lit_path, address_path=r.address_path, status_path=str(tmp_path / "status.json"),
                        turn_path=r.turn_path, beam_path=r.beam_path, show_path=r.show_path)   # no stop(): a crash
  n = len(r.sent)
  run_for(r, 25.0, model(), car(**P))
  assert ae(r, n) == [oc.END_CONTROL] and not os.path.exists(r.show_path)
  assert r.params.v["ObdLightShow"] is False


def test_a_setting_write_that_did_not_take_does_not_replay(tmp_path):
  r = show_rig(tmp_path)
  r.params.put_bool = lambda k, v: None   # the write does not go through
  r.step(1.0, model(), car(**P))
  run_for(r, 40.0, model(), car(**P))
  assert ae(r).count(show_frames()[0]) == 1
  r.params.v["ObdLightShow"] = False      # turned off and on again: plays again
  run_for(r, 1.5, model(), car(**P))
  r.params.v["ObdLightShow"] = True
  run_for(r, 3.0, model(), car(**P))
  assert ae(r).count(show_frames()[0]) == 2


@pytest.mark.parametrize("frame", [oc._off(oc.SHOW_REVERSE), oc.turn_frame(0x10)])
def test_an_unconfirmed_lamp_off_stops_the_show(tmp_path, frame):
  r = show_rig(tmp_path)
  r.answers[frame] = "refused"
  r.step(1.0, model(), car(**P))
  run_for(r, 25.0, model(), car(**P))
  out = ae(r)
  i = out.index(frame)
  assert out[i + 1] == oc.END_CONTROL and len(out) == i + 2   # nothing more of the show
  assert r.params.v["ObdLightShow"] is False and not r.turn_held


def test_an_unconfirmed_lamp_on_does_not_stop_the_show(tmp_path):
  r = show_rig(tmp_path)
  r.answers[oc.SHOW_START] = "refused"   # one lamp will not light: the rest still plays
  r.step(1.0, model(), car(**P))
  run_for(r, 25.0, model(), car(**P))
  assert ae(r) == show_frames() + [oc.END_CONTROL]


def test_an_unreadable_turn_marker_does_not_hide_the_show_marker(tmp_path):
  r = Rig(tmp_path, turn_held="garbage", show_held=True)
  r.steps(3)
  assert ae(r)[-1:] == [oc.END_CONTROL] and not os.path.exists(r.show_path)


def test_a_link_that_drops_on_every_mask_still_gets_ae00_after_a_show(tmp_path):
  r = show_rig(tmp_path)
  r.step(1.0, model(), car(**P))
  run_for(r, 3.0, model(), car(**P))
  r.raise_on.add(oc.SHOW_TIMELINE[12][1])
  while r.raise_on:
    r.step(0.05, model(), car(**P))     # the link drops on that frame
  n = len(r.sent)
  run_for(r, 5.0, model(), car(**P))
  out = ae(r, n)
  assert out == [oc.END_CONTROL]        # after the reconnect: AE 00 alone, no mask first, the show not resumed
  assert len(r.connects) == 2 and not r.turn_held


# --- reverse lamps ------------------------------------------------------------------------------------------------------

def rev_rig(tmp_path, **kw):
  params = dict(IsOnroad=True, ObdReverseLamp=True)
  params.update(kw.pop("params", {}))
  return Rig(tmp_path, **kw, **params)


def test_reverse_frames_are_allowed():
  assert oc.REVERSE_ON == "AE2AFFFFFFFFFF" and oc.REVERSE_ON in oc.REQUESTS


def test_reverse_lamps_stay_lit_while_parked(tmp_path):
  r = rev_rig(tmp_path)
  seen = []
  r.on_request[oc.REVERSE_ON] = lambda: seen.append(os.path.exists(r.show_path))
  r.step(1.0, model(), car(**P))
  run_for(r, 6.1, model(), car(**P))
  assert seen == [True]                                 # the AE 00 marker is on disk before the first ON
  assert set(ae(r)) == {oc.REVERSE_ON} and 3 <= len(ae(r)) <= 5   # resent every 2 s
  assert json.load(open(tmp_path / "status.json"))["reverse"] is True


@pytest.mark.parametrize("cs", [car(), car(gear="reverse"), car(gear="park"), None], ids=["D", "R", "rolling", "none"])
def test_reverse_lamps_light_in_any_gear_and_stay_lit(tmp_path, cs):
  r = rev_rig(tmp_path)                                  # the driver's choice: to see behind in the dark
  r.step(1.0, model(), cs)
  run_for(r, 6.1, model(), cs)
  assert set(ae(r)) == {oc.REVERSE_ON} and 2 <= len(ae(r)) <= 5 and r.ctl.rev_lit


def test_gear_changes_never_hand_the_reverse_lamps_back(tmp_path):
  r = rev_rig(tmp_path)
  r.step(1.0, model(), car(**P))
  for cs in (car(), car(gear="reverse"), None, car(**P), car()):
    run_for(r, 1.0, model(), cs)
  assert oc.END_CONTROL not in r.sent and r.ctl.rev_lit


@pytest.mark.parametrize("change", ["setting off", "offroad"])
def test_reverse_lamps_go_back_with_ae00(tmp_path, change):
  r = rev_rig(tmp_path)
  r.step(1.0, model(), car())
  run_for(r, 1.0, model(), car())
  assert r.ctl.rev_lit
  r.params.v["ObdReverseLamp" if change == "setting off" else "IsOnroad"] = False
  n = len(r.sent)
  run_for(r, 1.5, model(), car())      # settings are read once a second
  assert ae(r, n) == [oc.END_CONTROL] and not r.ctl.rev_lit and not os.path.exists(r.show_path)


def test_an_unconfirmed_reverse_hand_back_is_retried(tmp_path):
  r = rev_rig(tmp_path)
  r.step(1.0, model(), car(**P))
  run_for(r, 1.0, model(), car(**P))
  r.answers[oc.END_CONTROL] = "none"
  r.params.v["ObdReverseLamp"] = False
  while oc.END_CONTROL not in r.sent:
    r.step(0.05, model(), car())
  run_for(r, 0.5, model(), car())
  assert ae(r).count(oc.END_CONTROL) == 1 and r.ctl.rev_lit and os.path.exists(r.show_path)
  r.answers.clear()
  run_for(r, 1.0, model(), car())
  assert ae(r).count(oc.END_CONTROL) == 2 and not r.ctl.rev_lit and not os.path.exists(r.show_path)


def test_pocket_lamps_light_again_after_the_reverse_hand_back(tmp_path):
  r = rev_rig(tmp_path, params=dict(ObdPocketLight=True))
  r.step(1.0, model(), car(**P))
  run_for(r, 1.0, model(), car(**P))
  assert oc.POCKET_ON in r.sent and oc.REVERSE_ON in r.sent
  r.params.v["ObdReverseLamp"] = False
  n = len(r.sent)
  run_for(r, 2.0, model(), car(**P))
  out = ae(r, n)
  assert out[0] == oc.END_CONTROL and oc.POCKET_ON in out[1:] and oc.REVERSE_ON not in out
  assert r.lit and not os.path.exists(r.show_path)


def test_night_mode_lights_again_after_the_reverse_hand_back(tmp_path):
  r = rev_rig(tmp_path, params=dict(ObdNightMode=True))
  r.step(1.0, model(), car(**P))
  run_for(r, 1.0, model(), car(**P))
  assert oc.NIGHT_ON in r.sent and oc.REVERSE_ON in r.sent
  r.params.v["ObdReverseLamp"] = False
  n = len(r.sent)
  run_for(r, 1.0, model(), car(**P))
  out = ae(r, n)
  assert out[0] == oc.END_CONTROL and oc.NIGHT_ON in out[1:]


def test_a_night_mode_hand_back_lights_the_reverse_lamps_again(tmp_path):
  r = rev_rig(tmp_path, params=dict(ObdNightMode=True))
  r.step(1.0, model(), car(**P))
  run_for(r, 1.0, model(), car(**P))
  n = len(r.sent)
  run_for(r, 0.5, model(), car(hazard=True, **P))   # the hazards: night mode hands back with AE 00 (reverse goes too)
  run_for(r, 1.0, model(), car(hazard=True, **P))
  out = ae(r, n)
  assert oc.END_CONTROL in out and out.index(oc.REVERSE_ON) > out.index(oc.END_CONTROL)


def test_the_light_show_takes_the_reverse_lamps_back_first_and_they_return_after(tmp_path):
  r = rev_rig(tmp_path)
  r.step(1.0, model(), car(**P))
  run_for(r, 1.0, model(), car(**P))
  r.params.v["ObdLightShow"] = True
  n = len(r.sent)
  run_for(r, 1.5, model(), car(**P))
  out = ae(r, n)
  assert out[0] == oc.END_CONTROL and out[1] == show_frames()[0]
  run_for(r, 25.0, model(), car(**P))
  out = ae(r, n)
  last = len(out) - 1 - out[::-1].index(oc.END_CONTROL)
  assert oc.REVERSE_ON in out[last:] and r.ctl.rev_lit


def test_stop_hands_the_reverse_lamps_back(tmp_path):
  r = rev_rig(tmp_path)
  r.step(1.0, model(), car(**P))
  run_for(r, 1.0, model(), car(**P))
  r.ctl.stop()
  assert r.sent[-1] == oc.END_CONTROL and not os.path.exists(r.show_path)


def test_a_crash_with_the_reverse_lamps_lit_ends_device_control_on_start(tmp_path):
  r = rev_rig(tmp_path)
  r.step(1.0, model(), car(**P))
  run_for(r, 1.0, model(), car(**P))
  r.params.v["IsOnroad"] = False
  r.ctl = oc.ObdControl(r.params, connect=r._connect, model=r._brand, now=lambda: r.t,
                        lit_path=r.lit_path, address_path=r.address_path, status_path=str(tmp_path / "status.json"),
                        turn_path=r.turn_path, beam_path=r.beam_path, show_path=r.show_path)   # no stop(): a crash
  n = len(r.sent)
  r.steps(3)
  assert ae(r, n) == [oc.END_CONTROL] and not os.path.exists(r.show_path)


def test_reverse_lamps_need_a_gm(tmp_path):
  r = rev_rig(tmp_path, brand="HYUNDAI_IONIQ_5")
  run_for(r, 3.0, model(), car(**P))
  assert r.connects == [] and r.sent == []


def per_step(r, secs, cs, dt=0.05):
  out = []
  for _ in range(int(round(secs / dt))):
    n = len(r.sent)
    r.step(dt, model(), cs)
    out.append(ae(r, n))
  return out


def test_reverse_lamps_never_light_in_a_step_that_already_sent_something(tmp_path):
  r = rev_rig(tmp_path, params=dict(ObdNightMode=True))
  r.step(1.0, model(), car(**P))
  steps = per_step(r, 1.0, car(**P)) + per_step(r, 2.0, car(hazard=True, **P))   # night mode hands back with AE 00
  assert any(oc.END_CONTROL in s for s in steps) and any(oc.REVERSE_ON in s for s in steps)
  assert all(s.index(oc.REVERSE_ON) == 0 for s in steps if oc.REVERSE_ON in s)   # never in a step already taken


def test_reverse_lamps_go_back_during_a_high_beam_flash(tmp_path):
  r = rev_rig(tmp_path, params=dict(ObdHighBeamButton=True))
  r.step(1.0, model(), car(**P))
  per_step(r, 1.0, car(**P))
  assert r.ctl.rev_lit
  press(r)
  per_step(r, 0.15, car(**P))
  assert r.ctl.beam_left or r.ctl.beam_lit   # mid-flash
  r.params.v["ObdReverseLamp"] = False       # read every step while a flash is on
  steps = per_step(r, 0.3, car(**P))
  first = next(i for i, s in enumerate(steps) if oc.END_CONTROL in s)
  assert first <= 2 and not r.ctl.rev_lit   # within a couple of steps, not after the flash pair


def test_a_reverse_hand_back_is_owed_to_the_dongle_that_lit_them(tmp_path):
  r = rev_rig(tmp_path)
  r.step(1.0, model(), car(**P))
  per_step(r, 1.0, car(**P))
  assert r.ctl.rev_lit and r.ctl.rev_addr == ADDR
  r.raise_on.add(oc.END_CONTROL)   # the link drops on the hand-back
  r.params.v["ObdReverseLamp"] = False
  per_step(r, 1.1, car())
  assert not r.raise_on
  other = "AA:BB:CC:DD:EE:FF"
  oc._write_file(r.address_path, other + "\n")   # a new dongle is saved meanwhile
  r.fail_connect = {ADDR}
  per_step(r, 8.0, car())
  assert r.ctl.rev_lit and os.path.exists(r.show_path)   # only the first dongle's AE 00 clears it
  r.fail_connect = set()
  per_step(r, 8.0, car())
  assert (oc.END_CONTROL, ADDR) in r.sent_to[-20:] and not r.ctl.rev_lit and not os.path.exists(r.show_path)


def test_another_dongles_ae00_leaves_the_reverse_lamps_owed(tmp_path):
  r = rev_rig(tmp_path)
  r.step(1.0, model(), car())
  per_step(r, 1.0, car())
  r.raise_on.add(oc.END_CONTROL)
  r.params.v["ObdReverseLamp"] = False
  per_step(r, 1.1, car())                 # the hand-back through the first dongle drops the link
  other = "AA:BB:CC:DD:EE:FF"
  oc._write_file(r.lit_path, other + "\n")   # pocket lamps owed through another dongle
  r.ctl.lit, r.ctl.lit_addr = True, other
  r.fail_connect = {ADDR}
  per_step(r, 6.0, car())
  assert (oc.END_CONTROL, other) in r.sent_to                  # the pocket lamps went back through it
  assert r.ctl.rev_lit and os.path.exists(r.show_path)          # that AE 00 was not the reverse lamps' dongle


def test_a_refused_first_reverse_on_is_not_retried_after_the_setting_goes_off(tmp_path):
  r = rev_rig(tmp_path)
  r.answers[oc.REVERSE_ON] = "refused"
  r.step(1.0, model(), car())
  per_step(r, 0.2, car())
  assert ae(r) == [oc.REVERSE_ON] and r.ctl.rev_lit   # sent: AE 00 owed even though refused
  while not (r.t < r.ctl.rev_next < r.ctl.next_params):   # the retry falls due before the next settings read
    r.step(0.05, model(), car())
  assert ae(r) == [oc.REVERSE_ON]
  r.params.v["ObdReverseLamp"] = False                 # switched off now: only a read right before the retry sees it
  per_step(r, 4.0, car())
  assert ae(r) == [oc.REVERSE_ON, oc.END_CONTROL] and not r.ctl.rev_lit



def test_run_hardly_pauses_while_a_show_plays(monkeypatch):
  slept = []

  class Ctl:
    turn_on = turn_lit = turn_session = blinking = False
    show_active = True
    stop_requested = False
    link = turn_side = None

    def step(self, md, cs):
      if slept:
        self.stop_requested = True

    def stop(self):
      pass
  monkeypatch.setattr(oc.time, "sleep", slept.append)
  oc.run(Ctl(), loop_s=1.0, fast_s=0.05, make_sm=None)
  assert slept == [oc.SHOW_LOOP_S] and oc.SHOW_LOOP_S <= 0.02   # a frame each beat, not each beat + 0.05 s


def test_the_show_is_fast_and_mixes_lamps():
  tl = oc.SHOW_TIMELINE
  gaps = {round(b[0] - a[0], 3) for a, b in zip(tl, tl[1:])}
  assert gaps == {oc.SHOW_BEAT_S} and oc.SHOW_BEAT_S <= 0.2 and len(tl) >= 90   # about five frames a second
  turn = [f for _, f in tl if f.startswith("AE02")]
  assert len(set(turn)) >= 15                          # many combinations of turn lamps, high beam and rear lamps
  assert len(turn) >= 0.6 * len(tl)                    # CPID 02 changes several lamps in one frame: most of the show
  assert any(f == oc.turn_frame(0xF0, oc.SHOW_MID_REAR) for f in turn)


# --- held high beam (ObdHighBeamLamp) -------------------------------------------------------------------------------------

HB_HOLD = oc.turn_frame(0, oc.HIGH_BEAM_BIT)            # AE020000020200
HB_NIGHT = oc.turn_frame(oc.NIGHT_BITS, oc.HIGH_BEAM_BIT)


def hb_rig(tmp_path, **kw):
  params = dict(IsOnroad=True, ObdHighBeamButton=True, ObdHighBeamLamp=True)
  params.update(kw.pop("params", {}))
  return Rig(tmp_path, **kw, **params)


def test_held_high_beam_frames_are_allowed():
  assert all(f in oc.REQUESTS for f in oc.HOLD_FRAMES) and HB_HOLD in oc.REQUESTS and HB_NIGHT in oc.REQUESTS


def test_the_high_beam_is_held_and_resent(tmp_path):
  r = hb_rig(tmp_path)
  r.step(1.0, model(), car())
  run_for(r, 0.3, model(), car())
  assert ae(r) == [HB_HOLD] and r.turn_held and r.ctl.night_sent
  assert json.load(open(tmp_path / "status.json"))["high_beam"] is True
  run_for(r, 4.1, model(), car())
  assert set(ae(r)) == {HB_HOLD} and len(ae(r)) == 3   # resent every REFRESH_S


@pytest.mark.parametrize("change", ["setting off", "offroad"])
def test_the_held_high_beam_goes_back(tmp_path, change):
  r = hb_rig(tmp_path)
  r.step(1.0, model(), car())
  run_for(r, 0.3, model(), car())
  r.params.v["ObdHighBeamLamp" if change == "setting off" else "IsOnroad"] = False
  n = len(r.sent)
  run_for(r, 1.0, model(), car())
  assert ae(r, n) == [oc.TURN_RELEASE, oc.END_CONTROL] and not r.turn_held
  assert json.load(open(tmp_path / "status.json"))["high_beam"] is False


def test_the_held_high_beam_goes_back_for_the_lever_and_comes_again(tmp_path):
  r = hb_rig(tmp_path)
  r.step(1.0, model(), car())
  run_for(r, 0.3, model(), car())
  n = len(r.sent)
  run_for(r, 0.5, model(), car(left=True))
  assert ae(r, n) == [oc.TURN_RELEASE, oc.END_CONTROL]   # the lever gets CPID 02 back, as with night mode
  n = len(r.sent)
  run_for(r, 0.5, model(), car())
  assert ae(r, n) == [HB_HOLD]


def test_the_held_high_beam_rides_with_night_mode(tmp_path):
  r = hb_rig(tmp_path, params=dict(ObdNightMode=True))
  r.step(1.0, model(), car())
  run_for(r, 0.3, model(), car())
  assert ae(r) == [HB_NIGHT]


def test_a_blink_darkens_the_held_high_beam_then_holds_it_again(tmp_path):
  r = hb_rig(tmp_path)
  r.step(1.0, model(), car())
  run_for(r, 0.3, model(), car())
  n = len(r.sent)
  press(r)
  run_for(r, 1.5, model(), car())
  out = ae(r, n)
  assert out == [HB_HOLD, oc.TURN_RELEASE] * oc.BEAM_FLASHES + [HB_HOLD]   # five dark gaps, then held again
  assert r.turn_held and oc.END_CONTROL not in out and r.ctl.night_sent


def test_lane_change_flashes_keep_the_held_high_beam(tmp_path):
  r = hb_rig(tmp_path, params=dict(ObdTurnSignalHold=True))
  r.step(1.0, model(), car())
  run_for(r, 0.3, model(), car())
  n = len(r.sent)
  run_for(r, 1.0, model("laneChangeLeft"), car())
  out = ae(r, n)
  assert oc.turn_frame(0x30, oc.HIGH_BEAM_BIT) in out and HB_HOLD in out
  assert all(f[8:12] == "0202" for f in out)   # never dark between the flashes


def test_the_lamp_test_takes_the_middle_pair(tmp_path):
  r = hb_rig(tmp_path, params=dict(ObdLampTest=3))   # bit 0x04
  r.step(1.0, model(), car(**P))
  run_for(r, 0.5, model(), car(**P))
  assert oc.turn_frame(0, 0x04) in ae(r) and HB_HOLD not in ae(r)


def test_a_refused_high_beam_hold_gives_up_until_turned_off_and_on(tmp_path):
  r = hb_rig(tmp_path)
  r.answers[HB_HOLD] = "refused"
  r.step(1.0, model(), car())
  run_for(r, 5.0, model(), car())
  assert ae(r).count(HB_HOLD) == oc.TURN_END_FORCE_TRIES and r.ctl.hb_gave_up and not r.turn_held
  r.params.v["ObdHighBeamLamp"] = False
  run_for(r, 1.1, model(), car())
  r.params.v["ObdHighBeamLamp"] = True
  del r.answers[HB_HOLD]
  n = len(r.sent)
  run_for(r, 1.5, model(), car())
  assert ae(r, n) == [HB_HOLD]


def test_the_held_high_beam_needs_a_gm(tmp_path):
  r = hb_rig(tmp_path, brand="HYUNDAI_IONIQ_5")
  run_for(r, 3.0, model(), car())
  assert r.connects == [] and r.sent == []


# --- reverse blink (ObdReverseButton) --------------------------------------------------------------------------------------

def revb_rig(tmp_path, **kw):
  params = dict(IsOnroad=True, ObdReverseButton=True)
  params.update(kw.pop("params", {}))
  return Rig(tmp_path, **kw, **params)


def rev_press(r, at=None):
  oc._write_file(r.rev_blink_path, f"{r.t if at is None else at:.3f}\n")


def test_reverse_blink_frames_are_allowed():
  assert oc.REVERSE_OFF == "AE2A0000000000" and oc.REVERSE_OFF in oc.REQUESTS and oc.REV_FLASHES == 5


def test_reverse_button_alone_lights_nothing_until_a_press(tmp_path):
  r = revb_rig(tmp_path)
  r.step(1.0, model(), car())
  run_for(r, 3.0, model(), car())
  assert ae(r) == [] and r.ctl.turn_on and len(r.connects) == 1


def test_a_press_flashes_the_reverse_lamps_five_times_then_hands_back(tmp_path):
  r = revb_rig(tmp_path)
  seen = []
  r.on_request[oc.REVERSE_ON] = lambda: seen.append(os.path.exists(r.show_path))
  r.step(1.0, model(), car())
  run_for(r, 0.2, model(), car())
  rev_press(r)
  run_for(r, 2.0, model(), car())
  assert ae(r) == [oc.REVERSE_ON, oc.REVERSE_OFF] * oc.REV_FLASHES + [oc.END_CONTROL]
  assert seen[0] and not r.ctl.rev_lit and not os.path.exists(r.show_path)   # marker first, AE 00 clears it
  run_for(r, 3.0, model(), car())
  assert ae(r).count(oc.REVERSE_ON) == oc.REV_FLASHES   # one press, one burst


def test_reverse_blink_timing(tmp_path):
  r = revb_rig(tmp_path)
  r.step(1.0, model(), car())
  run_for(r, 0.2, model(), car())
  rev_press(r)
  times = []
  for _ in range(40):
    n = len(r.sent)
    r.step(0.05, model(), car())
    times += [(round(r.t, 2), p) for p in ae(r, n)]
  on = [t for t, p in times if p == oc.REVERSE_ON]
  off = [t for t, p in times if p == oc.REVERSE_OFF]
  assert len(on) == len(off) == oc.REV_FLASHES
  assert off[0] - on[0] == pytest.approx(oc.REV_ON_S, abs=0.06) and on[1] - off[0] == pytest.approx(oc.REV_OFF_S, abs=0.06)
  assert on[-1] - on[0] <= 1.0


def test_a_blink_over_held_reverse_lamps_leaves_them_held(tmp_path):
  r = revb_rig(tmp_path, params=dict(ObdReverseLamp=True))
  r.step(1.0, model(), car())
  run_for(r, 0.5, model(), car())
  assert ae(r) == [oc.REVERSE_ON]
  n = len(r.sent)
  rev_press(r)
  run_for(r, 1.5, model(), car())
  assert ae(r, n) == [oc.REVERSE_ON, oc.REVERSE_OFF] * oc.REV_FLASHES + [oc.REVERSE_ON]
  assert r.ctl.rev_lit and oc.END_CONTROL not in r.sent[n:]


@pytest.mark.parametrize("change", ["button off", "offroad"])
def test_a_reverse_blink_stops_and_hands_back(tmp_path, change):
  r = revb_rig(tmp_path)
  r.step(1.0, model(), car())
  run_for(r, 0.2, model(), car())
  rev_press(r)
  run_for(r, 0.1, model(), car())
  assert r.ctl.rev_blink_lit
  r.params.v["ObdReverseButton" if change == "button off" else "IsOnroad"] = False
  run_for(r, 2.0, model(), car())
  out = ae(r)
  assert out.count(oc.REVERSE_ON) == 1 and out[-1] == oc.END_CONTROL and not r.ctl.rev_lit
  assert not os.path.exists(r.show_path)


def test_reverse_presses_need_the_button(tmp_path):
  r = revb_rig(tmp_path, params=dict(ObdReverseButton=False, ObdTurnSignalHold=True))
  r.step(1.0, model(), car())
  rev_press(r)
  run_for(r, 3.0, model(), car())
  assert oc.REVERSE_ON not in ae(r)


def test_old_and_repeated_reverse_presses_do_nothing(tmp_path):
  r = revb_rig(tmp_path)
  rev_press(r, at=r.t - 3.0)
  r.step(1.0, model(), car())
  run_for(r, 2.0, model(), car())
  assert ae(r) == []
  rev_press(r)
  run_for(r, 0.3, model(), car())
  rev_press(r)                      # during the blink: ignored
  run_for(r, 2.5, model(), car())
  oc._write_file(r.rev_blink_path, open(r.rev_blink_path).read())   # the same press again
  run_for(r, 2.0, model(), car())
  assert ae(r).count(oc.REVERSE_ON) == oc.REV_FLASHES


def test_an_unconfirmed_reverse_blink_off_is_retried_then_handed_back(tmp_path):
  r = revb_rig(tmp_path)
  r.answers[oc.REVERSE_OFF] = "none"
  r.step(1.0, model(), car())
  run_for(r, 0.2, model(), car())
  rev_press(r)
  run_for(r, 2.0, model(), car())
  out = ae(r)
  assert out == [oc.REVERSE_ON] + [oc.REVERSE_OFF] * oc.TURN_END_FORCE_TRIES + [oc.END_CONTROL]
  assert not r.ctl.rev_lit and not r.ctl._rev_blinking()


def test_the_light_show_drops_a_reverse_press(tmp_path):
  r = show_rig(tmp_path, params=dict(ObdReverseButton=True))
  r.step(1.0, model(), car(**P))
  run_for(r, 5.0, model(), car(**P))
  rev_press(r)
  run_for(r, 1.0, model(), car(**P))
  assert oc.REVERSE_OFF not in [f for f in ae(r) if f not in oc.SHOW_FRAMES] and r.ctl.rev_press is None
  assert not r.ctl._rev_blinking()


def test_a_reverse_blink_needs_a_gm(tmp_path):
  r = revb_rig(tmp_path, brand="HYUNDAI_IONIQ_5")
  rev_press(r)
  run_for(r, 3.0, model(), car())
  assert r.connects == [] and r.sent == []


def test_stopping_mid_blink_hands_the_reverse_lamps_back(tmp_path):
  r = revb_rig(tmp_path)
  r.step(1.0, model(), car())
  run_for(r, 0.2, model(), car())
  rev_press(r)
  run_for(r, 0.1, model(), car())
  assert r.ctl.rev_blink_lit
  r.ctl.stop()
  assert ae(r)[-1] == oc.END_CONTROL and not r.ctl.rev_lit and not os.path.exists(r.show_path)


def test_run_hardly_pauses_while_a_blink_plays(monkeypatch):
  slept = []

  class Ctl:
    turn_on = turn_lit = turn_session = show_active = False
    blinking = True
    stop_requested = False
    link = turn_side = None

    def step(self, md, cs):
      if slept:
        self.stop_requested = True

    def stop(self):
      pass
  monkeypatch.setattr(oc.time, "sleep", slept.append)
  oc.run(Ctl(), loop_s=1.0, fast_s=0.05, make_sm=None)
  assert slept == [oc.SHOW_LOOP_S]


def test_blinking_reports_both_blinks(tmp_path):
  r = revb_rig(tmp_path, params=dict(ObdHighBeamButton=True))
  r.step(1.0, model(), car())
  run_for(r, 0.2, model(), car())
  assert not r.ctl.blinking
  rev_press(r)
  run_for(r, 0.1, model(), car())
  assert r.ctl.blinking and json.load(open(tmp_path / "status.json"))["reverse_blink"] is True
  run_for(r, 2.0, model(), car())
  assert not r.ctl.blinking
  press(r)
  run_for(r, 0.15, model(), car())
  assert r.ctl.blinking


# --- review fixes (Codex, 2026-12-14) ---------------------------------------------------------------------------------------

def test_a_link_lost_on_every_reverse_blink_off_still_ends_in_ae00(tmp_path):
  r = revb_rig(tmp_path)
  r.step(1.0, model(), car())
  run_for(r, 0.2, model(), car())
  rev_press(r)
  run_for(r, 0.06, model(), car())
  assert ae(r) == [oc.REVERSE_ON]
  r.raise_always.add(oc.REVERSE_OFF)
  run_for(r, 15.0, model(), car())
  out = ae(r)
  assert out.count(oc.REVERSE_OFF) == 1 and out.count(oc.REVERSE_ON) == 1   # the blink is over with the link
  assert oc.END_CONTROL in out and not r.ctl.rev_lit and not os.path.exists(r.show_path)
  assert not r.ctl._rev_blinking() and not r.ctl.blinking


def test_a_reverse_blink_cut_by_the_link_never_resumes_next_drive(tmp_path):
  r = revb_rig(tmp_path)
  r.step(1.0, model(), car())
  run_for(r, 0.2, model(), car())
  rev_press(r)
  run_for(r, 0.06, model(), car())
  r.raise_on.add(oc.REVERSE_OFF)
  r.fail_connect.add("*")
  run_for(r, 0.2, model(), car())
  r.params.v["IsOnroad"] = False
  run_for(r, 9.0, model(), car())
  r.params.v["IsOnroad"] = True
  r.fail_connect.clear()
  run_for(r, 10.0, model(), car())
  out = ae(r)
  assert out.count(oc.REVERSE_ON) == 1 and out[-1] == oc.END_CONTROL and not r.ctl.rev_lit


def test_the_reverse_hand_back_is_not_pushed_back_by_a_fast_high_beam_blink(tmp_path):
  r = Rig(tmp_path, IsOnroad=True, ObdHighBeamButton=True, ObdReverseLamp=True, ObdNightMode=True)
  r.req_s = 0.17
  r.step(1.0, model(), car())
  run_for(r, 1.0, model(), car())
  assert oc.REVERSE_ON in ae(r) and oc.NIGHT_ON in ae(r)
  press(r)
  while oc.turn_frame(oc.NIGHT_BITS, oc.HIGH_BEAM_BIT) not in ae(r):
    r.step(0.01, model(), car())
  r.params.v["ObdReverseLamp"] = False
  t0, n = r.t, len(r.sent)
  while oc.END_CONTROL not in ae(r, n) and r.t - t0 < 3.0:
    r.step(0.01, model(), car())
  assert r.t - t0 < 0.8   # not after the whole blink (about 1.8 s at this pace)
  run_for(r, 3.0, model(), car())
  assert not r.ctl.rev_lit and ae(r).count(oc.turn_frame(oc.NIGHT_BITS, oc.HIGH_BEAM_BIT)) == oc.BEAM_FLASHES


def test_two_blinks_at_once_take_turns(tmp_path):
  r = revb_rig(tmp_path, params=dict(ObdHighBeamButton=True))
  r.req_s = 0.17
  r.step(1.0, model(), car())
  run_for(r, 0.5, model(), car())
  rev_press(r)
  while oc.REVERSE_ON not in ae(r):
    r.step(0.01, model(), car())
  t_on = r.t
  press(r)
  while oc.REVERSE_OFF not in ae(r):
    r.step(0.01, model(), car())
  assert r.t - t_on < 0.6
  run_for(r, 5.0, model(), car())
  out = ae(r)
  assert out.count(oc.REVERSE_ON) == oc.REV_FLASHES and out.count(HB_HOLD) == oc.BEAM_FLASHES
  assert out[-1] == oc.END_CONTROL and not r.ctl.rev_lit and not r.turn_held


def test_a_refused_combined_frame_gives_up_the_held_beam_not_night_mode(tmp_path):
  r = hb_rig(tmp_path, params=dict(ObdNightMode=True))
  r.answers[HB_NIGHT] = "refused"
  r.step(1.0, model(), car())
  run_for(r, 5.0, model(), car())
  assert r.ctl.hb_gave_up and not r.ctl.night_gave_up
  n = len(r.sent)
  run_for(r, 5.0, model(), car())
  assert set(ae(r, n)) == {oc.NIGHT_ON}   # night mode carries on alone, the beam stays off


def test_a_quick_off_and_on_after_giving_up_lights_the_held_beam_again(tmp_path):
  r = hb_rig(tmp_path)
  r.answers[HB_HOLD] = "refused"
  r.step(1.0, model(), car())
  run_for(r, 5.0, model(), car())
  assert r.ctl.hb_gave_up
  del r.answers[HB_HOLD]
  oc._write_file(r.hb_lamp_path, f"{r.t:.3f}\n")   # carrot_server: switched off and on within one settings read
  n = len(r.sent)
  run_for(r, 2.0, model(), car())
  assert ae(r, n) == [HB_HOLD] and not r.ctl.hb_gave_up


def test_a_switch_on_from_before_giving_up_does_not_count(tmp_path):
  r = hb_rig(tmp_path)
  oc._write_file(r.hb_lamp_path, f"{r.t + 0.5:.3f}\n")
  r.answers[HB_HOLD] = "refused"
  r.step(1.0, model(), car())
  run_for(r, 5.0, model(), car())
  n = len(r.sent)
  run_for(r, 3.0, model(), car())
  assert r.ctl.hb_gave_up and ae(r, n) == []


def test_a_reverse_press_that_ages_during_the_marker_write_is_dropped(tmp_path, monkeypatch):
  r = revb_rig(tmp_path)
  r.step(1.0, model(), car())
  run_for(r, 0.2, model(), car())
  real = oc._set_marker

  def slow(path, addr):
    r.t += 2.1
    return real(path, addr)
  monkeypatch.setattr(oc, "_set_marker", slow)
  rev_press(r)
  r.step(0.05, model(), car())
  monkeypatch.setattr(oc, "_set_marker", real)
  run_for(r, 2.0, model(), car())
  assert oc.REVERSE_ON not in ae(r) and not os.path.exists(r.show_path) and not r.ctl.show_owed


def test_turned_off_during_the_marker_write_leaves_no_mark(tmp_path, monkeypatch):
  r = revb_rig(tmp_path)
  r.step(1.0, model(), car())
  run_for(r, 0.2, model(), car())
  real = oc._set_marker

  def off_meanwhile(path, addr):
    r.params.v["IsOnroad"] = False
    return real(path, addr)
  monkeypatch.setattr(oc, "_set_marker", off_meanwhile)
  rev_press(r)
  r.step(0.05, model(), car())
  monkeypatch.setattr(oc, "_set_marker", real)
  run_for(r, 2.0, model(), car())
  assert r.sent == [] or oc.REVERSE_ON not in ae(r)
  assert not os.path.exists(r.show_path) and r.ctl.state == "idle"


def test_the_held_beam_reports_lit_through_a_lane_change(tmp_path):
  r = hb_rig(tmp_path, params=dict(ObdTurnSignalHold=True))
  r.step(1.0, model(), car())
  run_for(r, 0.3, model(), car())
  seen = []
  for _ in range(20):
    r.step(0.05, model("laneChangeLeft"), car())
    seen.append(json.load(open(tmp_path / "status.json"))["high_beam"])
  assert all(seen)


# --- review fixes, second round (Codex, 2026-12-14) -------------------------------------------------------------------

def test_turning_the_car_off_hands_the_turn_lamps_back_before_a_waiting_reverse_edge(tmp_path):
  r = revb_rig(tmp_path, params=dict(ObdHighBeamButton=True, ObdHighBeamLamp=True))
  r.req_s = 0.17
  r.step(1.0, model(), car())
  run_for(r, 1.0, model(), car())
  assert HB_HOLD in ae(r)
  rev_press(r)
  while oc.REVERSE_ON not in ae(r):
    r.step(0.01, model(), car())
  r.ctl.rev_waited = True   # the steady frame took the step the reverse OFF was due in
  r.params.v["IsOnroad"] = False
  r.ctl.next_params = 0.0
  r.raise_always.add(oc.REVERSE_OFF)
  n = len(r.sent)
  r.step(0.5, model(), car())
  assert ae(r, n)[:1] == [oc.TURN_RELEASE]   # the held high beam goes back first, as without the reverse lamps


def test_leaving_p_ends_the_lamp_test_before_a_waiting_reverse_edge(tmp_path):
  r = revb_rig(tmp_path, params=dict(ObdLampTest=1))
  r.req_s = 0.17
  parked = car(gear="park", standstill=True)
  r.step(1.0, model(), parked)
  run_for(r, 1.0, model(), parked)
  assert any(p.startswith("AE02") and p != oc.TURN_RELEASE for p in ae(r))
  rev_press(r)
  while oc.REVERSE_ON not in ae(r):
    r.step(0.01, model(), parked)
  r.ctl.rev_waited = True
  n = len(r.sent)
  r.step(0.5, model(), car(gear="drive"))
  assert ae(r, n)[:1] != [oc.REVERSE_OFF]


def test_a_held_beam_switched_on_over_a_dead_link_is_cancelled(tmp_path):
  r = hb_rig(tmp_path, params=dict(ObdHighBeamLamp=False))
  r.step(1.0, model(), car())
  run_for(r, 1.0, model(), car())
  assert r.ctl.link is not None and HB_HOLD not in ae(r)
  r.params.v["ObdHighBeamLamp"] = True
  oc._write_file(r.hb_lamp_path, f"{r.t:.3f}\n")   # carrot_server: switched on while the status still said connected
  r.raise_always.add(HB_HOLD)
  r.ctl.next_params = 0.0
  run_for(r, 0.5, model(), car())
  assert r.params.v["ObdHighBeamLamp"] is False   # never lit: the switch-on is dropped, the web shows it off
  r.raise_always.clear()
  n = len(r.sent)
  run_for(r, 60.0, model(), car())
  assert HB_HOLD not in ae(r, n)


def test_a_held_beam_switched_on_with_no_link_is_cancelled(tmp_path):
  r = hb_rig(tmp_path, params=dict(ObdHighBeamLamp=False))
  r.step(1.0, model(), car())
  run_for(r, 1.0, model(), car())
  r.fail_connect.add("*")
  r.ctl._fail(r.t, "link lost")
  r.params.v["ObdHighBeamLamp"] = True
  oc._write_file(r.hb_lamp_path, f"{r.t:.3f}\n")
  r.ctl.next_params = 0.0
  run_for(r, 3.0, model(), car())
  r.fail_connect.clear()
  run_for(r, 30.0, model(), car())
  assert r.params.v["ObdHighBeamLamp"] is False and HB_HOLD not in ae(r)


def test_a_held_beam_switched_on_while_connecting_lights_once_connected(tmp_path):
  r = hb_rig(tmp_path, params=dict(ObdHighBeamLamp=False))
  r.step(1.0, model(), car())
  run_for(r, 1.0, model(), car())
  r.ctl._fail(r.t, "link lost")
  r.ctl.next_connect = r.t + 0.5   # back within a moment
  r.params.v["ObdHighBeamLamp"] = True
  oc._write_file(r.hb_lamp_path, f"{r.t:.3f}\n")
  r.ctl.next_params = 0.0
  run_for(r, 3.0, model(), car())
  assert r.params.v["ObdHighBeamLamp"] is True and HB_HOLD in ae(r)


def test_a_held_beam_that_lit_once_lights_again_after_a_lost_link(tmp_path):
  r = hb_rig(tmp_path)
  oc._write_file(r.hb_lamp_path, f"{r.t + 1.0:.3f}\n")
  r.step(1.0, model(), car())
  run_for(r, 1.0, model(), car())
  assert ae(r).count(HB_HOLD) == 1
  r.ctl._fail(r.t, "link lost")
  n = len(r.sent)
  run_for(r, 5.0, model(), car())
  assert r.params.v["ObdHighBeamLamp"] is True and HB_HOLD in ae(r, n)


def test_a_reverse_press_waiting_for_its_first_flash_gets_a_turn_beside_a_high_beam_blink(tmp_path):
  r = revb_rig(tmp_path, params=dict(ObdHighBeamButton=True, ObdHighBeamLamp=True))
  r.req_s = 0.17
  r.step(1.0, model(), car())
  run_for(r, 1.0, model(), car())
  n = len(r.sent)
  press(r)
  rev_press(r)
  run_for(r, 5.0, model(), car())
  out = ae(r, n)
  assert out.count(oc.REVERSE_ON) == oc.REV_FLASHES and out.count(oc.TURN_RELEASE) == oc.BEAM_FLASHES
  assert out.index(oc.REVERSE_ON) < [i for i, p in enumerate(out) if p == oc.TURN_RELEASE][-1]   # taking turns


def test_the_status_tells_the_hud_when_the_held_turn_lamps_are_lit(tmp_path):
  r = turn_rig(tmp_path)
  r.step(1.0)
  seen = []
  for _ in range(30):
    r.step(0.05, model("laneChangeLeft"), car())
    with open(r.ctl.status_path) as f:
      status = json.load(f)
    seen.append((status["turn"], status["flash"]))
  assert ("left", True) in seen and ("left", False) in seen and set(seen) <= {("left", True), ("left", False), (None, False)}
  r.step(0.05, model(), car())
  with open(r.ctl.status_path) as f:
    assert json.load(f)["flash"] is False


# --- master switch (ObdControl) ---------------------------------------------------------------------------------------
ALL_ON = {"IsOnroad": True, "ObdPocketLight": True, "ObdTurnSignalHold": True, "ObdHighBeamButton": True,
          "ObdReverseButton": True}


def test_master_switch_off_never_connects_whatever_else_is_on(tmp_path):
  r = Rig(tmp_path, ObdControl=False, ObdNightMode=True, ObdReverseLamp=True, ObdHighBeamLamp=True, **ALL_ON)
  oc._write_file(r.beam_path, f"{r.t + 1:.3f}\n")      # presses waiting are not acted on either
  oc._write_file(r.rev_blink_path, f"{r.t + 1:.3f}\n")
  for _ in range(10):
    r.step(1.0, model(desire="laneChangeLeft"), car())
  assert r.connects == [] and r.sent == [] and r.ctl.state == "idle" and not r.ctl.turn_on


def test_master_switch_off_hands_the_lamps_back_then_lets_the_dongle_go(tmp_path):
  r = Rig(tmp_path, **ALL_ON)
  for _ in range(3):
    r.step(1.0, model(), car())
  assert oc.POCKET_ON in r.sent and r.lit and not r.links[-1].closed
  r.params.v["ObdControl"] = False
  n = len(r.sent)
  for _ in range(5):
    r.step(1.0, model(), car())
  assert r.sent[n:] == [oc.POCKET_OFF, oc.END_CONTROL]
  assert not r.lit and all(link.closed for link in r.links) and r.ctl.state == "idle"
  connects = len(r.connects)
  for _ in range(30):
    r.step(1.0, model(desire="laneChangeLeft"), car())
  assert len(r.connects) == connects and len(r.sent) == n + 2
  assert json.loads(open(r.ctl.status_path).read())["connected"] is False


def test_master_switch_back_on_lights_again_with_the_other_settings_as_they_were(tmp_path):
  r = Rig(tmp_path, ObdControl=False, **ALL_ON)
  r.steps(3)
  assert r.sent == []
  r.params.v["ObdControl"] = True
  r.steps(2)
  assert r.sent[:1] == [oc.POCKET_ON] and len(r.connects) == 1 and r.lit


def test_master_switch_reads_as_on_when_params_does_not_know_it():
  class Old:
    def get_bool(self, k):
      raise KeyError(k)   # UnknownKeyName on a build deployed without the Params rebuild
  assert oc.control_on(Old()) and not oc.control_on(FakeParams(ObdControl=False)) and oc.control_on(FakeParams())


# --- hazard button (ObdTurnButtons + ObdHazardLamp) ---

def hazard_rig(tmp_path, **params):
  p = dict(IsOnroad=True, ObdTurnButtons=True, ObdHazardLamp=True)
  p.update(params)
  return Rig(tmp_path, **p)


def test_hazard_frame_is_all_four_turn_lamps_and_allowed():
  assert oc.TURN_ON["hazard"] == oc.turn_frame(0xF0) and oc.TURN_ON["hazard"] in oc.REQUESTS
  assert oc.turn_frame(0xF0, oc.HIGH_BEAM_BIT) in oc.REQUESTS   # with the held high beam


def test_hazard_flashes_all_four_at_the_flasher_rhythm(tmp_path):
  r = hazard_rig(tmp_path)
  r.step(1.0)
  run_for(r, 3.0, model(), car())
  turn = [p for p in r.sent if p.startswith("AE02")]
  assert turn[:6] == [oc.TURN_ON["hazard"], oc.TURN_RELEASE] * 3
  assert 3 <= turn.count(oc.TURN_ON["hazard"]) <= 5   # ~0.75 s a flash
  assert r.turn_when_sent[0] == (oc.TURN_ON["hazard"], ADDR)   # marked before the first ON
  st = json.load(open(r.ctl.status_path))
  assert st["turn"] == "hazard"


def status_at_each_request(r):
  """What the status file (the cluster) said the moment each request went out."""
  told = []
  ask = FakeLink._request

  def request(link, payload):
    with open(r.ctl.status_path) as f:
      s = json.load(f)
    told.append((payload, s["turn"], s["flash"]))
    return ask(link, payload)
  return told, request


@pytest.mark.parametrize("side", list(oc.SIDE_BITS))
def test_the_cluster_is_told_of_an_edge_before_the_lamps_not_after_the_answer(tmp_path, monkeypatch, side):
  r = Rig(tmp_path, IsOnroad=True)
  r.req_s = 0.17
  told, request = status_at_each_request(r)
  monkeypatch.setattr(FakeLink, "_request", lambda link, payload: request(link, payload))
  r.step(1.0)
  r.ask_check(side)
  run_for(r, 8.0, model(), car(gear="park", standstill=True))
  ons = [t for t in told if t[0] == oc.TURN_ON[side]]
  offs = [b for a, b in zip(told, told[1:]) if a[0] == oc.TURN_ON[side] and b[0].startswith("AE02")]
  assert len(ons) == len(offs) == oc.CHECK_FLASHES and r.check_answer() == "ok"
  assert all(t[1:] == (side, True) for t in ons) and all(t[1:] == (side, False) for t in offs)


@pytest.mark.parametrize("cs", [car(), car(left=True)])
def test_the_cluster_goes_dark_with_the_lamps_at_the_end_of_a_hold(tmp_path, monkeypatch, cs):
  r = turn_rig(tmp_path)
  told, request = status_at_each_request(r)
  monkeypatch.setattr(FakeLink, "_request", lambda link, payload: request(link, payload))
  r.step(1.0)
  while not r.ctl.flash_lit:
    r.step(0.05, model("laneChangeLeft"), car())
  told.clear()
  let_go(r, cs)
  assert told[0] == (oc.TURN_RELEASE, None, False)   # told before the request, not after its answer


def test_an_off_the_bcm_refuses_reads_as_lit_again(tmp_path):
  r = turn_rig(tmp_path)
  r.step(1.0)
  while not r.ctl.flash_lit:
    r.step(0.05, model("laneChangeLeft"), car())
  off = oc.turn_frame(0)
  r.answers[off] = "7F AE 31"
  n = len(r.sent)
  while off not in r.sent[n:]:
    r.step(0.05, model("laneChangeLeft"), car())
  with open(r.ctl.status_path) as f:
    assert json.load(f)["flash"] is True and r.ctl.flash_edge is None


def test_a_dropped_link_leaves_no_edge_behind(tmp_path):
  r = turn_rig(tmp_path)
  r.step(1.0)
  r.raise_on.add(oc.TURN_ON["left"])
  for _ in range(6):
    r.step(0.05, model("laneChangeLeft"), car())
  assert r.ctl.flash_edge is None and r.ctl.link is None


@pytest.mark.parametrize("params", [dict(ObdPocketLight=True), dict(ObdReverseLamp=True)])
def test_lamps_already_lit_are_not_resent_between_the_hazard_flashes(tmp_path, params):
  """12/23 in the car: the pocket lamps' 2 s resend held a hazard flash lit 0.6 s. TesterPresent keeps them meanwhile."""
  r = Rig(tmp_path, IsOnroad=True, ObdTurnButtons=True, **params)
  held = oc.POCKET_ON if "ObdPocketLight" in params else oc.REVERSE_ON
  r.req_s = 0.17
  cs = car(gear="park", standstill=True)
  run_for(r, 5.0, model(), cs)
  assert held in r.sent
  r.params.v["ObdHazardLamp"] = True
  while not r.ctl.flash_lit:
    r.step(0.05, model(), cs)
  start, n, when = r.t, len(r.sent), []
  while r.t < start + 25:
    k = len(r.sent)
    r.step(0.05, model(), cs)
    when += [r.t - start for p in r.sent[k:] if p == held]
  assert when[0] > 5 and 2 <= len(when) <= 3 and min(b - a for a, b in zip(when, when[1:])) > 8
  assert r.sent[n:].count(oc.TESTER_PRESENT) >= 8   # ... which goes on all along
  r.params.v["ObdHazardLamp"] = False
  k = len(r.sent)
  run_for(r, 4.0, model(), cs)
  assert r.sent[k:].count(held) >= 1   # and the 2 s pace is back


ONE_TOUCH_S = 2.27   # the lever's three flashes in the car: 0x140 read on for 2.25-2.28 s (12/23, four lane changes)


def drive_like_the_car(r, seconds, md, cs):
  """run()'s own pace: every step starts where the last one's request and pause ended. md / cs: functions of the time."""
  t0 = r.t
  while r.t - t0 < seconds:
    c = r.ctl
    edge = c.turn_next - r.t if c.turn_side is not None else 0.0
    pause = oc.SHOW_LOOP_S if c.blinking or c.hurry else oc.FAST_LOOP_S
    dt = min(pause, edge) if edge > 0 else pause
    r.step(dt, md(r.t + dt - t0), cs(r.t + dt - t0))


def requests_with_times(monkeypatch):
  out, ask, cmd = [], FakeLink._request, FakeLink.cmd

  def request(link, payload):
    out.append((link.rig.t, payload))
    return ask(link, payload)

  def command(link, text, wait=2.0):
    out.append((link.rig.t, text))
    link.rig.t += link.rig.req_s
    return cmd(link, text, wait)
  monkeypatch.setattr(FakeLink, "_request", request)
  monkeypatch.setattr(FakeLink, "cmd", command)
  return out


@pytest.mark.parametrize("params", [{}, {"ObdPocketLight": True}])
def test_the_held_flash_follows_a_one_touch_signal_without_a_gap(tmp_path, monkeypatch, params):
  """12/23 on the road: the lamps stayed dark 0.4-0.8 s between the lever's last flash and the first held one. Whatever
  the pocket lamps' resend and TesterPresent are up to when the lever is touched, the first ON goes out at once."""
  out = requests_with_times(monkeypatch)
  for k in range(24):
    (tmp_path / str(k)).mkdir()
    r = turn_rig(tmp_path / str(k), params=params)
    r.req_s = 0.17
    r.step(1.0)
    out.clear()
    start = 4.0 + k * 0.0917
    off = r.t + start + ONE_TOUCH_S
    on = lambda t: start <= t < start + ONE_TOUCH_S   # noqa: E731, B023
    change = lambda t: start + 0.1 <= t < start + ONE_TOUCH_S + 3.0   # noqa: E731, B023
    drive_like_the_car(r, start + ONE_TOUCH_S + 5.0, lambda t: model("laneChangeLeft" if change(t) else "none"), lambda t: car(left=on(t)))
    ons = [t for t, p in out if p == oc.TURN_ON["left"]]
    assert 0 <= ons[0] - off <= 0.03, k
    assert all(0.70 <= b - a <= 0.80 for a, b in zip(ons, ons[1:])) and len(ons) in (4, 5), (k, ons)
    # every flash is lit the same time, the last one too: the change ends in the middle of some of them
    lit = [min(t for t, p in out if t > a and p in (oc.TURN_RELEASE, oc.END_CONTROL)) - a for a in ons]
    assert all(0.39 <= x <= 0.45 for x in lit), (k, lit)
    if params:   # the pocket lamps stay ours: the BCM lets go ~5 s after the last TesterPresent
      testers = [t for t, p in out if p == oc.TESTER_PRESENT]
      assert max(b - a for a, b in zip(testers, testers[1:])) <= 4.0, k
      assert r.lit and r.sent.count(oc.POCKET_ON) >= 2


@pytest.mark.parametrize("cancel", [0.9, 1.3, 2.1, 2.4])
def test_a_change_let_go_of_under_the_lever_flashes_on_without_a_gap(tmp_path, monkeypatch, cancel):
  """The hand ends the change while the lever's three flashes still run (12/25 on the road: after 0.7-2.0 s). The held
  flash takes over at once, the board stays told (armed), and both go out once the car is across."""
  out = requests_with_times(monkeypatch)
  r = turn_rig(tmp_path)
  r.req_s = 0.17
  r.step(1.0)
  start, across = 4.0, 8.4
  off, armed = r.t + start + ONE_TOUCH_S, []

  def md(t):
    near = 1.7 if t < start else 1.7 - 0.35 * (t - start) if t < across else 3.3 - 0.35 * (t - across)
    armed.append((t, r.ctl.armed))
    return model("laneChangeLeft" if start + 0.1 <= t < start + cancel else "none", lines=(near, LANE - near))
  drive_like_the_car(r, 14.0, md, lambda t: car(left=start <= t < start + ONE_TOUCH_S))
  ons = [t for t, p in out if p == oc.TURN_ON["left"]]
  assert 0 <= ons[0] - off <= 0.03 and all(0.70 <= b - a <= 0.80 for a, b in zip(ons, ons[1:])) and len(ons) in (3, 4)
  assert all(a == "left" for t, a in armed if start + 0.2 < t < start + ONE_TOUCH_S)
  assert r.sent[-1] == oc.END_CONTROL and not r.turn_held and r.ctl.turn_side is None


@pytest.mark.parametrize("params", [{}, {"ObdPocketLight": True}])
def test_the_held_flash_keeps_the_beat_of_a_latched_lever(tmp_path, monkeypatch, params):
  """The lever let go anywhere in the stock flasher's 0.75 s beat: the held flash goes on in that beat. 12/23 on the road
  11 of 14 went off in the dark phase, where lighting at once shows as a 0.1 s gap."""
  out = requests_with_times(monkeypatch)
  for k in range(30):
    (tmp_path / str(k)).mkdir()
    r = turn_rig(tmp_path / str(k), params=params)
    r.req_s = 0.17
    r.step(1.0)
    start, held = 4.0 + k * 0.0917, 4.5 + k * 0.05   # let go at every phase of two beats
    begin, off = r.t + start, r.t + start + held
    out.clear()
    drive_like_the_car(r, start + held + 3.0, lambda t: model("laneChangeLeft" if t >= start + 0.1 else "none"),   # noqa: B023
                       lambda t: car(left=start <= t < start + held))   # noqa: B023
    ons = [t for t, p in out if p == oc.TURN_ON["left"]]
    late = (off - begin) % oc.LEVER_BEAT_S
    slack = 0.20   # the lever coming on may be seen that late: one request (ATRV, the pocket lamps' resend) was under way
    beats = [abs((x - begin + 0.375) % oc.LEVER_BEAT_S - 0.375) for x in ons[:1]]
    if oc.LEVER_BEAT_LATE_S + slack < late < oc.LEVER_BEAT_S - slack:
      assert ons[0] >= off - 0.001 and beats[0] <= slack + 0.02, (k, late, beats)
    assert 0 <= ons[0] - off <= oc.LEVER_BEAT_S, k
    assert all(0.70 <= b - a <= 0.80 for a, b in zip(ons, ons[1:])), (k, ons)
    if params:
      testers = [t for t, p in out if p == oc.TESTER_PRESENT]
      assert max(b - a for a, b in zip(testers, testers[1:])) <= 4.0, k


def test_the_cluster_is_told_that_a_flash_is_about_to_follow_the_lever(tmp_path):
  from openpilot.selfdrive.carrot.cluster.cluster_obd_turn import ObdTurnReader
  r = turn_rig(tmp_path)
  cluster = ObdTurnReader(r.ctl.status_path, mono=lambda: r.t, read_s=0)
  r.step(1.0, model(), car())
  assert cluster.read() == (None, False) and not cluster.armed
  r.step(0.05, model("laneChangeLeft"), car(left=True))
  assert cluster.read() == (None, False) and cluster.armed   # nothing shown yet: the car's own signal is on
  r.step(0.05, model("laneChangeLeft"), car(right=True))
  assert cluster.read() == (None, False) and not cluster.armed   # the lever is on for the other side
  r.step(0.05, model("laneChangeLeft"), car(left=True, right=True, hazard=True))
  assert cluster.read() == (None, False) and not cluster.armed
  r.t += 3.0
  assert cluster.read() == (None, False) and not cluster.armed


def test_every_hold_leaves_one_line_about_its_rhythm(tmp_path, monkeypatch):
  lines = []
  monkeypatch.setattr(oc.cloudlog, "info", lines.append)
  r = turn_rig(tmp_path)
  r.req_s = 0.17
  r.step(1.0)
  for _ in range(2):
    run_for(r, oc.ONE_TOUCH_S[0] + 0.07, model("laneChangeRight"), car(right=True), dt=0.01)
    drive_like_the_car(r, 2.0, lambda t: model("laneChangeRight"), lambda t: car())
    let_go(r)
  held = [x for x in lines if "held right" in x]
  assert len(held) == 2 and all("first flash 0.00 s after the lever, edges up to 0.0" in x and "slowest answer 0.17 s" in x for x in held)


def test_a_marker_written_for_a_change_that_never_came_is_cleared_on_exit(tmp_path):
  r = turn_rig(tmp_path)
  r.step(1.0)
  r.step(0.05, model("laneChangeLeft"), car(left=True))
  assert r.turn_marker() == ADDR
  r.ctl.stop()
  assert not r.turn_held and r.sent == []


def test_tester_present_goes_early_in_the_lit_phase(tmp_path):
  r = turn_rig(tmp_path)
  r.step(1.0)
  while not r.ctl.flash_lit:
    r.step(0.05, model("laneChangeLeft"), car())
  assert not r.ctl.hurry   # not due yet
  r.ctl.next_tester = r.t
  assert not r.ctl.hurry   # a lane change's flash puts it off a while: most are over by then
  r.ctl.next_tester = r.t - oc.TESTER_FLASH_S
  assert r.ctl.hurry
  r.ctl.flash_lit = False
  assert not r.ctl.hurry   # the dark phase is too short for it


def test_run_hurries_only_for_a_tester_present_that_is_due(monkeypatch):
  slept, hurry = [], [False, True, False]

  class Ctl:
    turn_on = turn_lit = turn_session = True
    show_active = blinking = stop_requested = hurry = False
    link, turn_side, turn_next = None, "hazard", 10.3

    def now(self):
      return 10.0

    def step(self, md, cs):
      if hurry:
        self.hurry = hurry.pop(0)
      else:
        self.stop_requested = True

    def stop(self):
      pass
  monkeypatch.setattr(oc.time, "sleep", slept.append)
  oc.run(Ctl(), loop_s=1.0, fast_s=0.05, make_sm=None)
  assert slept == [0.05, oc.SHOW_LOOP_S, 0.05]


def test_run_sends_each_edge_when_it_is_due(monkeypatch):
  """The loop looks every 0.05 s; an edge due sooner is not put off to the next look, and one overdue does not spin."""
  slept, due = [], [0.40, 0.03, 0.0, -0.2]

  class Ctl:
    turn_on = turn_lit = turn_session = True
    show_active = blinking = False
    stop_requested = False
    link, turn_side, turn_next, hurry = None, "left", 0.0, False

    def now(self):
      return 10.0

    def step(self, md, cs):
      if due:
        self.turn_next = 10.0 + due.pop(0)
      else:
        self.stop_requested = True

    def stop(self):
      pass
  monkeypatch.setattr(oc.time, "sleep", slept.append)
  oc.run(Ctl(), loop_s=1.0, fast_s=0.05, make_sm=None)
  assert slept == pytest.approx([0.05, 0.03, 0.05, 0.05])


@pytest.mark.parametrize("check", [False, True])
@pytest.mark.parametrize("side", list(oc.SIDE_BITS))
def test_every_flash_reaches_the_cluster_too(tmp_path, side, check):
  """The owner's rule (AGENTS.md): the exterior lamps and the car's cluster always flash together."""
  from openpilot.selfdrive.carrot.b1_alerts import SIDES, SignalSender
  from openpilot.selfdrive.carrot.cluster.cluster_obd_turn import ObdTurnReader
  r = hazard_rig(tmp_path) if side == "hazard" else Rig(tmp_path, IsOnroad=True, ObdTurnSignalHold=True)
  md = model() if side == "hazard" else model("laneChange" + side.capitalize())
  cs = car()
  if check:   # the settings page's test: no lane change, no hazard switch
    r, md, cs = Rig(tmp_path, IsOnroad=True), model(), car(gear="park", standstill=True)
    r.ask_check(side)
  board, shown, seen, late = SignalSender(), (0, 0), [], 0
  cluster = ObdTurnReader(r.ctl.status_path, mono=lambda: r.t, sides=tuple(SIDES))
  r.step(1.0)
  for n in range(100):
    if n == 80:   # the end of the flash: both go out
      r.params.v["ObdHazardLamp"], md = False, model()
    r.step(0.05, md, cs)
    os.utime(r.ctl.status_path, ns=(n * 50_000_000,) * 2)   # the steps run faster than the file clock ticks
    if (message := board.update(r.t, *cluster.read())) is not None:
      shown = message[1][0], message[1][1]
    lamps = [p for p in r.sent if p.startswith("AE02")]
    lit = bool(lamps) and lamps[-1] == oc.TURN_ON[side]
    # the status file is read at most every 0.05 s, so an edge may show one step (0.05 s) later, never more
    late = 0 if bool(shown[1]) == lit else late + 1
    assert late <= 1 and (not shown[1] or shown[0] == SIDES[side]), n
    seen.append(shown)
  assert sum(b[1] > a[1] for a, b in zip(seen, seen[1:])) >= 4 and seen[-1] == (0, 0)
  assert not check or r.check_answer() == "ok"


def beats(r):
  """(side, when the lamps go on, lit now) as the status file tells it now."""
  with open(r.ctl.status_path) as f:
    st = json.load(f)
  return st["turn"], st.get("beat"), st["flash"]


def test_the_lamps_keep_one_beat_and_tell_it(tmp_path):
  """The Carrot-B1 board flashes the cluster by itself on this beat, so an edge that goes out a little late must not push
  the later ones back."""
  r = turn_rig(tmp_path)
  r.step(1.0)
  md, cs, on = model("laneChangeLeft"), car(), []
  for _ in range(900):
    was = r.sent.count(oc.TURN_ON["left"])
    r.step(0.013, md, cs)   # never on the dot: up to 13 ms late every time
    if r.sent.count(oc.TURN_ON["left"]) > was:
      on.append(r.t)
      side, beat, lit = beats(r)
      assert side == "left" and lit and 0 <= r.t - beat <= 0.014
  assert len(on) >= 14 and all(abs(t - on[0] - k * 0.75) <= 0.014 for k, t in enumerate(on))


def test_an_edge_far_too_late_starts_the_beat_anew(tmp_path):
  r = turn_rig(tmp_path)
  r.step(1.0)
  md, cs = model("laneChangeLeft"), car()
  while not r.ctl.flash_lit:
    r.step(0.01, md, cs)
  on = beats(r)[1]
  r.step(0.40 + 0.25, md, cs)   # the OFF 0.25 s late
  side, beat, lit = beats(r)
  assert (side, lit) == ("left", False) and beat == pytest.approx(r.t + oc.BLINK_OFF_S, abs=0.002) and beat - on > 0.99
  while not r.ctl.flash_lit:
    r.step(0.01, md, cs)
  assert beats(r)[1] == pytest.approx(beat, abs=0.002)


@pytest.mark.parametrize("on", [True, False])
def test_a_lamp_request_the_bcm_does_not_take_ends_the_beat(tmp_path, on):
  """The cluster must not go on flashing by itself with lamps that may not."""
  r = turn_rig(tmp_path)
  r.step(1.0)
  md, cs = model("laneChangeLeft"), car()
  while not r.ctl.flash_lit:
    r.step(0.01, md, cs)
  assert beats(r)[1] is not None
  if on:
    while r.ctl.flash_lit:
      r.step(0.01, md, cs)
  request, r.ctl._request = r.ctl._request, lambda *_: "none"
  for _ in range(45):
    r.step(0.01, md, cs)
  assert beats(r)[:2] == ("left", None)
  r.ctl._request = request
  for _ in range(150):
    r.step(0.01, md, cs)
  assert beats(r)[1] is not None and r.t - 0.75 <= beats(r)[1] <= r.t + 0.36


@pytest.mark.parametrize("left_s, flashes", [(0.3, 0), (0.1, 0), (0.07, 1), (0.02, 1)])
def test_a_hold_that_ends_right_before_a_flash_has_that_one_whole(tmp_path, left_s, flashes):
  """The board flashes the cluster by itself: told of the end only as the next flash starts, it would show a mere blip."""
  r = turn_rig(tmp_path)
  r.step(1.0)
  md, cs = model("laneChangeLeft"), car()
  while not r.ctl.flash_lit:
    r.step(0.01, md, cs)
  while r.ctl.flash_lit or r.ctl.turn_next - r.t > left_s:
    r.step(0.01, md, cs)
  was, on = r.sent.count(oc.TURN_ON["left"]), r.ctl.turn_next
  for _ in range(100):
    r.step(0.01, model(), car())
    if r.ctl.turn_side is None:
      break
  assert r.sent.count(oc.TURN_ON["left"]) - was == flashes and beats(r)[0] is None
  assert r.t - on == pytest.approx(0.40, abs=0.021) if flashes else r.t < on
  assert not r.ctl.last_flash and r.ctl.turn_side is None


@pytest.mark.parametrize("cs", [car(right=True), car(hazard=True), None])
def test_the_driver_never_waits_for_that_flash(tmp_path, cs):
  r = turn_rig(tmp_path)
  r.step(1.0)
  md = model("laneChangeLeft")
  while not r.ctl.flash_lit:
    r.step(0.01, md, car())
  while r.ctl.flash_lit or r.ctl.turn_next - r.t > 0.07:
    r.step(0.01, md, car())
  was = r.sent.count(oc.TURN_ON["left"])
  r.step(0.01, model(), car())
  assert r.ctl.last_flash
  for _ in range(50):
    r.step(0.01, model(), cs)
  assert r.sent.count(oc.TURN_ON["left"]) == was and r.ctl.turn_side is None


def test_no_beat_is_told_before_a_flash_that_may_not_come(tmp_path, monkeypatch):
  """The board starts by itself on a beat: with the marker not written no lamp lights, so it must hear none."""
  r = turn_rig(tmp_path)
  r.step(1.0)
  real, ok = oc._set_marker, [False]
  monkeypatch.setattr(oc, "_set_marker", lambda path, addr: (ok[0] or path != r.turn_path) and real(path, addr))
  md, cs = model("laneChangeLeft"), car()
  for _ in range(150):
    r.step(0.01, md, cs)
    assert beats(r) == ("left", None, False)
  assert not r.sent
  ok[0] = True
  while not r.ctl.flash_lit:   # the marker is on disk, the first ON goes next step: a hold called off here lit nothing
    assert beats(r)[1] is None
    r.step(0.01, md, cs)
  assert beats(r) == ("left", pytest.approx(r.t, abs=0.002), True)


def test_the_beat_is_told_ahead_when_the_lever_hands_over(tmp_path):
  r = turn_rig(tmp_path)
  r.step(1.0)
  for _ in range(130):
    r.step(0.01, model(hold="left"), car(left=True))
  assert r.ctl.turn_ready
  ahead = 0
  while not r.ctl.flash_lit:
    r.step(0.01, model("laneChangeLeft"), car())
    ahead += not r.ctl.flash_lit and beats(r)[1] is not None
  assert ahead >= 5


@pytest.mark.parametrize("frame", ["on", "off"])
def test_a_link_lost_mid_flash_ends_the_beat(tmp_path, frame):
  r = turn_rig(tmp_path)
  r.step(1.0)
  md, cs = model("laneChangeLeft"), car()
  while r.sent.count(oc.TURN_ON["left"]) < 2:
    r.step(0.01, md, cs)
  r.raise_on.add(oc.TURN_ON["left"] if frame == "on" else oc.TURN_RELEASE)
  r.ctl.next_connect = 0.0
  while r.ctl.link is not None:
    r.step(0.01, md, cs)
  assert beats(r)[1] is None
  r.fail_connect.add("*")
  for _ in range(200):
    r.step(0.01, md, cs)
    assert beats(r)[1] is None
  r.fail_connect.clear()
  run_for(r, oc.TURN_RECONNECT_S + 2, md, cs)
  assert beats(r)[1] is not None and r.t - 0.75 <= beats(r)[1] <= r.t + 0.36


@pytest.mark.parametrize("off", [None, "TraversePassNudge", "LaneChangeBsmAbort", "ObdTurnSignalHold", "ObdControl"])
def test_a_pass_proposal_taken_back_lights_no_more(tmp_path, off):
  """A lane change that is over has its next flash when that is under 0.08 s away; a proposal taken back never does."""
  r = turn_rig(tmp_path, params=dict(TraversePassNudge=True, LaneChangeBsmAbort=True))
  r.step(1.0, model(), car())
  md = model(hold="left")
  md.meta.passSignalStartMonoTime = int(r.t * 1e9)
  while not r.ctl.flash_lit:
    r.step(0.01, md, car())
  assert r.ctl.pass_signal and r.ctl.pass_ack
  while r.ctl.flash_lit or r.ctl.turn_next - r.t > 0.07:
    r.step(0.01, md, car())
  was = r.sent.count(oc.TURN_ON["left"])
  if off:
    r.params.v[off] = False
  for _ in range(100):
    r.step(0.01, md if off else model(), car())
  assert r.sent.count(oc.TURN_ON["left"]) == was and r.ctl.turn_side is None and beats(r)[1] is None
  if off is None:   # the next plain lane change has its last flash again
    while not r.ctl.flash_lit:
      r.step(0.01, model("laneChangeLeft"), car())
    while r.ctl.flash_lit or r.ctl.turn_next - r.t > 0.07:
      r.step(0.01, model("laneChangeLeft"), car())
    was = r.sent.count(oc.TURN_ON["left"])
    run_for(r, 1.0, model(), car(), dt=0.01)
    assert r.sent.count(oc.TURN_ON["left"]) == was + 1


def test_the_board_may_go_on_by_itself_only_with_the_dongle_ready(tmp_path):
  def told(r):
    with open(r.ctl.status_path) as f:
      st = json.load(f)
    return st.get("armed"), st.get("take")
  r = turn_rig(tmp_path)
  r.step(1.0)
  for _ in range(10):
    r.step(0.05, model(hold="left"), car(left=True))
  assert told(r) == ("left", True)
  r.step(0.05, model(), car())
  assert told(r) == (None, None)
  for _ in range(4):
    r.step(0.05, model(hold="left"), car(left=True))
  r.ctl._close()
  r.ctl.next_connect = 1e9
  r.step(0.05, model(hold="left"), car(left=True))
  assert told(r) == ("left", False)


P = dict(gear="park", standstill=True)


@pytest.mark.parametrize("side", list(oc.SIDE_BITS))
def test_signal_check_flashes_four_times_and_hands_the_lamps_back(tmp_path, side):
  r = Rig(tmp_path, IsOnroad=True)   # no other OBD setting is on: the test alone brings the link up
  r.step(1.0)
  assert not r.connects
  r.ask_check(side)
  run_for(r, 8.0, model(), car(**P))
  assert r.sent.count(oc.TURN_ON[side]) == oc.CHECK_FLASHES and r.check_answer() == "ok"
  assert r.sent[-1] == oc.END_CONTROL and not r.turn_held and r.ctl.link is None
  assert r.turn_when_sent[0] == (oc.TURN_ON[side], ADDR)   # marked before the first ON
  os.unlink(r.check_result_path)
  run_for(r, 8.0, model(), car(**P))
  assert r.check_answer() is None and r.sent.count(oc.TURN_ON[side]) == oc.CHECK_FLASHES   # one press, one test


@pytest.mark.parametrize("params, brand, cs, answer", [
  (dict(IsOnroad=False), oc.TRAVERSE, car(**P), "ignition"),
  (dict(IsOnroad=True, ObdControl=False), oc.TRAVERSE, car(**P), "obd_off"),
  (dict(IsOnroad=True), "HYUNDAI_IONIQ_5", car(**P), "unsupported"),
  (dict(IsOnroad=True), oc.TRAVERSE, car(), "not_parked"),
  (dict(IsOnroad=True), oc.TRAVERSE, car(standstill=True), "not_parked"),
  (dict(IsOnroad=True), oc.TRAVERSE, car(left=True, **P), "driver"),
  (dict(IsOnroad=True), oc.TRAVERSE, car(hazard=True, **P), "driver"),
  (dict(IsOnroad=True, ObdTurnButtons=True, ObdHazardLamp=True), oc.TRAVERSE, car(**P), "busy"),
  (dict(IsOnroad=True), oc.TRAVERSE, None, "failed"), (dict(IsOnroad=True), oc.TRAVERSE, car(lamps=False, **P), "failed")])
def test_signal_check_refusals(tmp_path, params, brand, cs, answer):
  r = Rig(tmp_path, brand=brand, **params)
  r.ask_check("left")
  run_for(r, oc.CHECK_WAIT_S + 2, model(), cs)
  assert r.check_answer() == answer and oc.TURN_ON["left"] not in r.sent


def test_signal_check_without_the_dongle(tmp_path):
  r = Rig(tmp_path, IsOnroad=True)
  r.fail_connect.add("*")
  r.ask_check("right")
  run_for(r, oc.CHECK_WAIT_S + 2, model(), car(**P))
  assert r.check_answer() == "no_dongle" and not r.sent


def test_signal_check_does_not_wait_for_the_retry_time(tmp_path):
  r = Rig(tmp_path, IsOnroad=True, ObdTurnButtons=True)
  r.fail_connect.add("*")
  r.step(1.0, model(), car(**P))
  r.fail_connect.clear()
  r.ask_check("left")
  run_for(r, 1.0, model(), car(**P))
  assert oc.TURN_ON["left"] in r.sent


@pytest.mark.parametrize("cs, answer", [(car(), "not_parked"), (car(right=True, **P), "driver")])
def test_signal_check_gives_way_at_once(tmp_path, cs, answer):
  r = Rig(tmp_path, IsOnroad=True)
  r.ask_check("left")
  run_for(r, 1.0, model(), car(**P))
  lit = r.sent.count(oc.TURN_ON["left"])
  run_for(r, 5.0, model(), cs)
  assert 0 < lit < oc.CHECK_FLASHES and r.sent.count(oc.TURN_ON["left"]) == lit and r.check_answer() == answer
  assert r.sent[-1] == oc.END_CONTROL and not r.turn_held


def test_signal_check_says_when_the_car_refuses(tmp_path):
  r = Rig(tmp_path, IsOnroad=True)
  r.answers[oc.TURN_ON["left"]] = "NODATA"
  r.ask_check("left")
  run_for(r, 12.0, model(), car(**P))
  assert r.check_answer() == "failed" and not r.turn_held


def test_an_old_signal_check_does_nothing(tmp_path):
  r = Rig(tmp_path, IsOnroad=True)
  r.ask_check("left", age=oc.CHECK_WAIT_S + 1)
  run_for(r, 3.0, model(), car(**P))
  assert not r.connects and r.check_answer() is None


def test_manager_runs_obd_control_for_a_signal_check(tmp_path, monkeypatch):
  import openpilot.system.manager.process_config as pc
  gm, path = NS(carFingerprint=oc.TRAVERSE), tmp_path / "check"
  monkeypatch.setattr(oc, "signal_check", lambda ask=oc.signal_check: ask(str(path)))
  for name in ("LIT_PATH", "TURN_PATH", "SHOW_PATH"):
    monkeypatch.setattr(oc, name, str(tmp_path / name))
  assert not pc.obd_control(True, FakeParams(), gm)
  path.write_text(json.dumps({"id": "c", "side": "left", "at": time.monotonic()}))
  assert pc.obd_control(True, FakeParams(), gm) and not pc.obd_control(False, FakeParams(), gm)
  assert not pc.obd_control(True, FakeParams(ObdControl=False), gm)


def test_hazard_needs_the_button_setting(tmp_path):
  r = hazard_rig(tmp_path, ObdTurnButtons=False)
  r.step(1.0)
  run_for(r, 2.0, model(), car())
  assert not [p for p in r.sent if p.startswith("AE")]


def test_hazard_needs_a_gm(tmp_path):
  r = hazard_rig(tmp_path, brand="HYUNDAI_IONIQ_5")
  r.step(1.0)
  run_for(r, 2.0, model(), car())
  assert not [p for p in r.sent if p.startswith("AE")]


@pytest.mark.parametrize("change", ["ObdHazardLamp", "ObdTurnButtons", "IsOnroad"])
def test_hazard_switched_off_hands_back_and_ends_control(tmp_path, change):
  r = hazard_rig(tmp_path)
  r.step(1.0)
  run_for(r, 0.2, model(), car())
  assert r.ctl.turn_lit
  r.params.v[change] = False
  run_for(r, 1.0, model(), car())
  assert r.sent[-2:] == [oc.TURN_RELEASE, oc.END_CONTROL] and not r.turn_held
  n = len(r.sent)
  run_for(r, 2.0, model(), car())
  assert len([p for p in r.sent[n:] if p.startswith("AE02")]) == 0


@pytest.mark.parametrize("driver", [dict(left=True), dict(right=True), dict(hazard=True)])
def test_lever_or_car_hazards_take_the_lamps_then_it_flashes_again(tmp_path, driver):
  r = hazard_rig(tmp_path)
  r.step(1.0)
  run_for(r, 0.2, model(), car())
  run_for(r, 1.0, model(), car(**driver))
  assert r.sent[-2:] == [oc.TURN_RELEASE, oc.END_CONTROL] and not r.turn_held
  n = len(r.sent)
  run_for(r, 1.0, model(), car(**driver))
  assert not [p for p in r.sent[n:] if p.startswith("AE")]
  run_for(r, 1.0, model(), car())
  assert oc.TURN_ON["hazard"] in r.sent[n:]


def test_hazard_wins_over_a_lane_change_hold(tmp_path):
  r = hazard_rig(tmp_path, ObdTurnSignalHold=True)
  r.step(1.0)
  run_for(r, 2.0, model("laneChangeLeft"), car())
  turn = [p for p in r.sent if p.startswith("AE02")]
  assert oc.TURN_ON["left"] not in turn and oc.TURN_ON["hazard"] in turn
  r.params.v["ObdHazardLamp"] = False   # off mid-change: the lane-change side takes over
  n = len(r.sent)
  run_for(r, 1.5, model("laneChangeLeft"), car())
  assert oc.TURN_ON["left"] in r.sent[n:] and oc.TURN_ON["hazard"] not in r.sent[n:]


def test_hazard_with_night_mode_goes_fully_dark_between_flashes(tmp_path):
  r = hazard_rig(tmp_path, ObdNightMode=True)
  r.step(1.0)
  run_for(r, 2.0, model(), car(gear="drive"))
  turn = [p for p in r.sent if p.startswith("AE02")]
  assert oc.TURN_ON["hazard"] in turn
  i = turn.index(oc.TURN_ON["hazard"])
  assert turn[i + 1] == oc.TURN_RELEASE   # 0x50 & ~0xF0: nothing held in the OFF


def test_manager_runs_it_for_the_turn_buttons(tmp_path, monkeypatch):
  from types import SimpleNamespace
  pytest.importorskip("openpilot.common.params_pyx")   # native Params: runs on the device
  from openpilot.system.manager import process_config as pc
  monkeypatch.setattr(oc, "LIT_PATH", str(tmp_path / "pocket_lit"))
  monkeypatch.setattr(oc, "TURN_PATH", str(tmp_path / "turn_held"))
  monkeypatch.setattr(oc, "SHOW_PATH", str(tmp_path / "light_show"))
  gm, other = SimpleNamespace(carFingerprint=oc.TRAVERSE), SimpleNamespace(carFingerprint="HYUNDAI_IONIQ_5")
  assert pc.obd_control(True, FakeParams(ObdTurnButtons=True), gm)
  assert not pc.obd_control(True, FakeParams(ObdTurnButtons=True), other)
  assert pc.obd_control(True, FakeParams(ObdTurnButtons=True), SimpleNamespace(carFingerprint="CHEVROLET_MALIBU_ASCM"))
  assert not pc.obd_control(False, FakeParams(ObdTurnButtons=True), gm)
  assert not pc.obd_control(True, FakeParams(ObdTurnButtons=True, ObdControl=False), gm)


def test_turn_on_answer_is_reported_for_the_web_lane_change_button(tmp_path):
  r = turn_rig(tmp_path)
  r.step(1.0)
  run_for(r, 0.5, model(hold="left"), car())
  st = json.load(open(r.ctl.status_path))
  assert st["turn"] == "left" and st["turn_ack"] == "left"
  sent_at = st["turn_ack_mono"]
  assert 100.0 < sent_at <= r.t and sent_at <= st["mono"]
  r.answers[oc.TURN_ON["left"]] = "refused"   # the BCM says no: no answered turn-on to show any more
  run_for(r, 1.0, model(hold="left"), car())
  st = json.load(open(r.ctl.status_path))
  assert st["turn"] == "left" and st["turn_ack"] is None
  r.answers.pop(oc.TURN_ON["left"])
  run_for(r, 1.0, model(hold="right"), car())   # another side: only its own answer counts
  st = json.load(open(r.ctl.status_path))
  assert st["turn"] == "right" and st["turn_ack"] == "right" and st["turn_ack_mono"] > sent_at


def test_hazard_answer_shows_only_when_the_bcm_took_it(tmp_path):
  r = hazard_rig(tmp_path)
  r.answers[oc.TURN_ON["hazard"]] = "refused"
  r.step(1.0)
  run_for(r, 1.0, model(), car())
  st = json.load(open(r.ctl.status_path))
  assert st["turn"] == "hazard" and st["turn_ack"] is None
  r.answers.pop(oc.TURN_ON["hazard"])
  run_for(r, 1.0, model(), car())
  assert json.load(open(r.ctl.status_path))["turn_ack"] == "hazard"


def test_turn_buttons_alone_keep_the_dongle_connected(tmp_path):
  # the hazard switch-on needs a connected dongle (carrot_server checks it): the button setting alone must connect it
  r = Rig(tmp_path, IsOnroad=True, ObdTurnButtons=True)
  r.steps(3)
  assert r.connects == [ADDR] and json.load(open(r.ctl.status_path))["connected"]
  assert not [p for p in r.sent if p.startswith("AE")]   # nothing lit by it


@pytest.mark.parametrize("change", ["ObdTurnButtons", "ObdControl"])
def test_hidden_buttons_clear_the_hazard_switch(tmp_path, change):
  r = hazard_rig(tmp_path)
  r.step(1.0)
  run_for(r, 0.5, model(), car())
  r.params.v[change] = False
  run_for(r, 2.0, model(), car())
  assert r.params.v["ObdHazardLamp"] is False   # showing the buttons again must not light the hazards by itself
  r.params.v[change] = True
  n = len(r.sent)
  run_for(r, 2.0, model(), car())
  assert oc.TURN_ON["hazard"] not in r.sent[n:]


@pytest.mark.parametrize("req_s", [0.0, 0.16, 0.17, 0.18])   # 0.17 s: one request's round trip over Bluetooth
def test_other_lamps_go_out_between_the_hazard_flashes(tmp_path, req_s):
  r = hazard_rig(tmp_path, ObdPocketLight=True)
  r.req_s = req_s
  r.step(1.0)
  run_for(r, 3.0, model(), car())
  assert oc.POCKET_ON in r.sent and oc.TURN_ON["hazard"] in r.sent
  r.params.v["ObdPocketLight"] = False   # switched off while the hazards flash: the OFF must not wait for their end
  n = len(r.sent)
  run_for(r, 5.0, model(), car())
  assert oc.POCKET_OFF in r.sent[n:]
  assert r.sent[n:].count(oc.TURN_ON["hazard"]) >= 5   # and the hazards kept flashing
  r.params.v["ObdReverseLamp"] = True
  n = len(r.sent)
  run_for(r, 5.0, model(), car())
  assert oc.REVERSE_ON in r.sent[n:]
  assert r.sent[n:].count(oc.TURN_ON["hazard"]) >= 5


def test_hazard_rhythm_holds_with_the_bluetooth_round_trip_and_other_lamps(tmp_path):
  r = hazard_rig(tmp_path, ObdPocketLight=True)
  r.req_s = 0.17
  r.step(1.0)
  run_for(r, 3.0, model(), car())
  r.params.v["ObdPocketLight"] = False
  r.params.v["ObdReverseLamp"] = True
  ons = []
  for _ in range(int(10.0 / 0.05)):
    n = len(r.sent)
    t0 = r.t
    r.step(0.05, model(), car())
    if oc.TURN_ON["hazard"] in r.sent[n:]:
      ons.append(t0)
  gaps = [b - a for a, b in zip(ons, ons[1:])]
  assert len(ons) >= 11 and max(gaps) <= oc.BLINK_ON_S + oc.BLINK_OFF_S + 0.12, gaps   # a flash at most ~0.1 s late
  assert oc.POCKET_OFF in r.sent and oc.REVERSE_ON in r.sent


def test_manager_check_survives_params_without_the_new_keys(tmp_path):
  class Old(FakeParams):
    def get_bool(self, k):
      if k in ("ObdTurnButtons", "ObdHazardLamp"):
        raise KeyError(k)   # UnknownKeyName on a build deployed without the Params rebuild
      return super().get_bool(k)
  assert not oc._param_bool(Old(), "ObdTurnButtons") and oc._param_bool(Old(ObdPocketLight=True), "ObdPocketLight")
  r = Rig(tmp_path, IsOnroad=True, ObdPocketLight=True)
  r.ctl.params = Old(IsOnroad=True, ObdPocketLight=True)
  r.steps(3)
  assert oc.POCKET_ON in r.sent   # the other lamps keep working


# --- windows, sunroof, horn (the phone app, through b1_remote) ------------------------------------------------------------
WINDOW, WINDOW_OFF = "AE3B0F02020202", "AE3B0000000000"
HORN, HORN_OFF = "AE10FFFFFFFFFF", "AE100000000000"


def body_rig(tmp_path, **params):
  r = Rig(tmp_path, IsOnroad=True, **(params or {"ObdPocketLight": True}))
  r.steps(3)
  roof = oc.ROOF_READ
  for link in r.links:
    cmd = link.cmd
    link.cmd = lambda text, wait=2.0, cmd=cmd: cmd(text, wait) and (["6290E005"] if text == roof else ["7E"])
  r.sent.clear()
  return r


def run_body(r, seconds, dt=0.05, cs=None, md=None):
  for _ in range(int(seconds / dt)):
    r.step(dt, md, cs)


def test_a_window_is_held_and_let_go_with_the_pocket_lamps_kept(tmp_path):
  r = body_rig(tmp_path)
  r.ask_body("WINDOW_CLOSE")
  r.step(.05)
  assert r.sent.count(WINDOW) == 1 and r.body_answer() == {"id": "a", "state": "sending", "roof": None}
  assert open(r.show_path).read().strip() == ADDR                       # a crash from here on ends in AE 00
  run_body(r, 6.3)
  assert WINDOW_OFF not in r.sent and oc.END_CONTROL not in r.sent and oc.POCKET_OFF not in r.sent
  assert r.sent.count(oc.TESTER_PRESENT) >= 3
  run_body(r, 1)
  tail = r.sent[r.sent.index(WINDOW_OFF):]
  assert tail[:3] == [WINDOW_OFF, oc.ROOF_READ, oc.END_CONTROL] and oc.POCKET_ON in tail[3:]   # the lamps are lit again
  assert r.body_answer() == {"id": "a", "state": "ok", "roof": 5} and not os.path.exists(r.show_path)
  run_body(r, 15)
  assert r.sent.count(WINDOW) == 1 and r.sent.count(oc.END_CONTROL) == 1


def waited_rig(tmp_path, command="WINDOW_CLOSE", **params):
  """In P with the pocket lamps lit, one command done and its AE 00 waiting."""
  r = turn_rig(tmp_path, params=dict(ObdPocketLight=True, **params))
  r.step(1.0)
  run_for(r, 1.0, model(), car(**P))
  r.ask_body(command)
  run_for(r, 12.0, model(), car(**P))
  assert r.body_answer()["state"] == "ok"
  return r


@pytest.mark.parametrize("command", list(oc.MOVES))
def test_a_command_from_the_phone_does_not_blink_the_pocket_lamps(tmp_path, command):
  r = waited_rig(tmp_path, command)
  frame = oc.MOVES[command][0]
  assert r.sent.count(frame) == 1 and r.sent.count(oc._off(frame)) == 1
  assert oc.END_CONTROL not in r.sent and r.ctl.state == "on" and r.ctl.show_owed   # still owed, on disk
  r.ask_body("PANIC", "b")   # the next command does not wait for it
  run_for(r, 3.0, model(), car(**P))
  assert r.body_answer() == {"id": "b", "state": "ok", "roof": None} and oc.END_CONTROL not in r.sent
  r.params.v["ObdPocketLight"] = False
  run_for(r, 3.0, model(), car(**P))
  assert oc.END_CONTROL in r.sent and not r.ctl.show_owed and r.ctl.body_addr is None


def test_the_end_of_control_after_a_window_goes_when_the_car_leaves_park(tmp_path):
  r = waited_rig(tmp_path)
  n = len(r.sent)
  run_for(r, 1.0, model(), car(gear="reverse", standstill=True))
  assert ae(r, n).count(oc.END_CONTROL) == 1 and oc.POCKET_ON in r.sent[n:] and r.ctl.body_addr is None


def test_a_window_the_bcm_does_not_let_go_by_its_mask_gets_end_of_control(tmp_path):
  r = turn_rig(tmp_path, params=dict(ObdPocketLight=True))
  r.step(1.0)
  run_for(r, 1.0, model(), car(**P))
  r.answers[oc._off(oc.MOVES["PANIC"][0])] = "refused"
  r.ask_body("PANIC")
  run_for(r, 5.0, model(), car(**P))
  assert r.sent.count(oc.END_CONTROL) == 1 and r.ctl.body_addr is None and r.ctl.state == "on"


def test_the_lever_and_a_lost_link_after_a_window(tmp_path):
  r = waited_rig(tmp_path)
  n = len(r.sent)
  run_for(r, 1.0, model(), car(left=True, **P))
  assert oc.END_CONTROL not in r.sent[n:]
  r.raise_on.add(oc.POCKET_ON)   # the link drops on a resend: after the reconnect nothing is taken for granted
  run_for(r, 40.0, model(), car(**P))
  assert len(r.links) > 1 and r.sent[n:].count(oc.END_CONTROL) == 1 and r.ctl.body_addr is None


def test_the_light_show_starts_after_a_window(tmp_path):
  r = waited_rig(tmp_path)
  n = len(r.sent)
  r.params.v["ObdLightShow"] = True
  run_for(r, 6.0, model(), car(**P))
  assert r.ctl.show_active and ae(r, n)[0] == oc.END_CONTROL   # everything goes back first


def test_the_horn_is_short(tmp_path):
  r = body_rig(tmp_path)
  r.ask_body("PANIC")
  r.step(.05)
  start = r.t
  while HORN_OFF not in r.sent:
    r.step(.05)
  assert HORN in r.sent and .5 < r.t - start < .8


@pytest.mark.parametrize("answer, state", [("refused", "refused"), ("none", "unknown"), ("bus", "unknown")])
def test_an_answer_other_than_yes_is_not_sent_again(tmp_path, answer, state):
  r = body_rig(tmp_path)
  r.answers[WINDOW] = answer
  r.ask_body("WINDOW_CLOSE")
  run_body(r, 3)
  assert r.sent.count(WINDOW) == 1 and r.body_answer()["state"] == state and oc.END_CONTROL in r.sent


def test_a_pending_answer_counts_as_taken(tmp_path):
  r = body_rig(tmp_path)
  r.answers[WINDOW] = "busy"
  r.ask_body("WINDOW_CLOSE")
  run_body(r, 8)
  assert r.sent.count(WINDOW) == 1 and WINDOW_OFF in r.sent and r.body_answer()["state"] == "ok"


def test_late_unknown_or_old_requests_send_nothing(tmp_path):
  r = body_rig(tmp_path)
  r.ask_body("WINDOW_CLOSE", wait=-.1)
  run_body(r, 2)
  r.ask_body("AE15FFFFFFFFFF", "b")
  run_body(r, 2)
  oc._write_file(r.body_path, "{")
  run_body(r, 2)
  assert not any(s[2:4] in ("3B", "15") for s in r.sent) and r.body_answer() is None
  r.ask_body("WINDOW_CLOSE", "c")
  again = oc.ObdControl(r.params, connect=r._connect, model=r._brand, now=lambda: r.t, lit_path=r.lit_path,
                        address_path=r.address_path, status_path=str(tmp_path / "status2.json"), turn_path=r.turn_path,
                        show_path=r.show_path, body_path=r.body_path, body_result_path=r.body_result_path)
  for _ in range(20):                                                   # asked before a restart: it may have gone out
    r.t += .1
    again.step(None, None)
  assert WINDOW not in r.sent


def test_a_lost_link_says_unknown_and_ends_in_ae00(tmp_path):
  r = body_rig(tmp_path)
  r.ask_body("PANIC")
  r.raise_always.add(HORN_OFF)
  run_body(r, 1)
  assert r.body_answer()["state"] == "unknown" and os.path.exists(r.show_path)
  n = len(r.sent)
  run_body(r, 4)
  assert oc.END_CONTROL in r.sent[n:] and r.sent.count(HORN) == 1 and not os.path.exists(r.show_path)


def test_an_end_the_bcm_refuses_becomes_ae00(tmp_path):
  r = body_rig(tmp_path)
  r.answers[HORN_OFF] = "refused"
  r.ask_body("PANIC")
  run_body(r, 3)
  assert r.sent.count(HORN_OFF) == oc.TURN_END_FORCE_TRIES and oc.END_CONTROL in r.sent and r.body_answer()["state"] == "ok"


def test_ignition_off_does_not_stop_a_window_half_way(tmp_path):
  r = body_rig(tmp_path)
  r.ask_body("WINDOW_CLOSE")
  run_body(r, 2)
  r.params.v["IsOnroad"] = False
  run_body(r, 4)
  assert oc.END_CONTROL not in r.sent and oc.POCKET_OFF not in r.sent
  run_body(r, 6)
  assert r.sent.index(WINDOW_OFF) < r.sent.index(oc.POCKET_OFF) and r.body_answer()["state"] == "ok"
  assert not r.lit and not os.path.exists(r.show_path) and r.links[-1].closed


def test_stop_lets_it_go(tmp_path):
  r = body_rig(tmp_path)
  r.ask_body("PANIC")
  r.step(.05)
  r.ctl.stop()
  assert r.sent[-1] == oc.END_CONTROL and not os.path.exists(r.show_path) and r.body_answer()["state"] == "unknown"
  assert json.load(open(tmp_path / "status.json"))["stopped"] is True


def test_sunroof_position_only_reads(tmp_path):
  r = body_rig(tmp_path)
  r.ask_body("ROOF")
  r.step(.05)
  assert r.sent == [oc.ROOF_READ] and r.body_answer() == {"id": "a", "state": "ok", "roof": 5}


def test_body_frames_are_the_three_outputs_and_their_mask_0():
  assert {f[2:4] for f in oc.BODY_FRAMES} == {"3B", "4C", "10"} and len(oc.BODY_FRAMES) == 9


def hold_rig(tmp_path):
  r = body_rig(tmp_path, ObdPocketLight=True, ObdTurnSignalHold=True)
  run_body(r, 2, md=model(), cs=car())
  r.sent.clear()
  return r


def test_a_window_waits_for_a_lane_change_flash(tmp_path):
  r = hold_rig(tmp_path)
  run_body(r, 2, md=model("laneChangeLeft"), cs=car())
  assert oc.TURN_ON["left"] in r.sent
  r.ask_body("WINDOW_CLOSE")
  run_body(r, 3, md=model("laneChangeLeft"), cs=car())
  assert WINDOW not in r.sent
  run_body(r, 3, md=model(), cs=car())
  assert r.sent.count(WINDOW) == 1


@pytest.mark.parametrize("pocket", [True, False])
def test_a_lane_change_flashes_on_while_a_window_moves(tmp_path, pocket):
  r = hold_rig(tmp_path)
  r.params.v["ObdPocketLight"] = pocket
  run_body(r, 2, md=model(), cs=car())
  r.sent.clear()
  r.ask_body("WINDOW_CLOSE")
  run_body(r, 1, md=model(), cs=car())
  run_body(r, 3, md=model("laneChangeLeft"), cs=car())
  assert r.sent.count(WINDOW) == 1 and r.sent.count(oc.TURN_ON["left"]) >= 3
  run_body(r, 2, md=model(), cs=car())
  assert oc.TURN_RELEASE in r.sent and oc.END_CONTROL not in r.sent       # the end of the change does not stop the window
  run_body(r, 4, md=model(), cs=car())
  assert r.sent.index(WINDOW_OFF) < r.sent.index(oc.END_CONTROL) and r.body_answer()["state"] == "ok"
  assert not r.turn_held and not os.path.exists(r.show_path)


def test_a_window_that_ends_during_a_flash_is_let_go_then_and_ae00_waits(tmp_path):
  r = hold_rig(tmp_path)
  r.ask_body("WINDOW_CLOSE")
  run_body(r, 5, md=model(), cs=car())
  run_body(r, 4, md=model("laneChangeLeft"), cs=car())
  assert WINDOW_OFF in r.sent and oc.END_CONTROL not in r.sent
  run_body(r, 3, md=model(), cs=car())
  assert oc.END_CONTROL in r.sent and r.body_answer()["state"] == "ok"


def test_the_web_hazards_do_not_keep_the_horn_waiting(tmp_path):
  r = body_rig(tmp_path, ObdPocketLight=True, ObdTurnButtons=True, ObdHazardLamp=True)
  run_body(r, 2, md=model(), cs=car())
  assert oc.TURN_ON["hazard"] in r.sent
  r.ask_body("PANIC")
  run_body(r, 4, md=model(), cs=car())
  assert r.sent.count(HORN) == 1 and HORN_OFF in r.sent and r.body_answer()["state"] == "ok"


def test_b1_remote_and_this_process_understand_each_other(tmp_path, monkeypatch):
  import asyncio
  from openpilot.selfdrive.carrot import b1_remote as b1
  r = body_rig(tmp_path)
  r.ctl.now = time.monotonic
  r.ctl.next_params = r.ctl.next_refresh = r.ctl.next_tester = 0.0
  for name, path in (("LAMPS", "status.json"), ("LAMPS_ASK", "body"), ("LAMPS_ANSWER", "body_result")):
    monkeypatch.setattr(b1, name, str(tmp_path / path))
  stop = threading.Event()

  def loop():
    while not stop.is_set():
      r.ctl.step()
      time.sleep(.05)
  t = threading.Thread(target=loop)
  t.start()
  try:
    time.sleep(1.2)
    assert b1.lamps_state() == "linked"
    remote = b1.Remote(lambda s: None, cloud=object(), dongle=None, home=tmp_path)
    remote.onroad = True
    assert asyncio.run(remote.outcome("PANIC")) == ("done", "경적을 울렸습니다")
    assert r.sent.count(HORN) == 1 and HORN_OFF in r.sent and remote.car.dongle["sunroof"] == 5
    r.answers[WINDOW] = "refused"
    assert asyncio.run(remote.outcome("WINDOW_CLOSE"))[0] == "failed" and r.sent.count(WINDOW) == 1
  finally:
    stop.set()
    t.join()
  r.ctl.stop()
  assert b1.lamps_state() is None
