import json
import os
import time
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.navdy import bridge
from openpilot.selfdrive.navdy.tests.test_bridge import Messages


def run_selection(monkeypatch, tmp_path, *, modes, cable=True, peer=True, jetson=False, fault=None, duration=12,
                  phone=lambda now: True, module=lambda now: True, sources=lambda now: 0, started=lambda now: None,
                  kept_link=None):
  from openpilot import cereal
  state = NS(now=100., connects=[], closes=[], sent=[], statuses=[], probes=[], failures=0, phone_links=[], ambients=[], records=[])
  sm = Messages()
  sm.data['wideRoadCameraState'] = NS(exposureValPercent=12.5, frameId=480)
  feedback = tmp_path / 'feedback.json'
  config = tmp_path / 'bluetooth.json'
  original_config = json.dumps({'enabled': peer, 'peer': '54:ED:A3:00:48:23', 'bluetooth_only': True})
  config.write_text(original_config)
  monkeypatch.setattr(bridge.time, 'monotonic', lambda: state.now)
  monkeypatch.setattr(bridge.time, 'monotonic_ns', lambda: round(state.now * 1e9))
  monkeypatch.setattr(bridge.time, 'sleep', lambda seconds: setattr(state, 'now', round(state.now + seconds, 9)))
  # The settings, and the /dev/shm files: what carrot_serv started with, and the bridge's kept link
  from openpilot.selfdrive.navdy import policy
  monkeypatch.setattr(policy, 'read_transport_mode', lambda params=None: modes(state.now))
  monkeypatch.setattr(policy, 'read_navigation_source', lambda params=None: sources(state.now))
  monkeypatch.setattr(policy, 'read_started_source', lambda path=None: started(state.now))
  monkeypatch.setattr(policy, 'KEPT_LINK_PATH', tmp_path / 'kept-link')
  monkeypatch.setattr(bridge, 'link_policy', policy.link_policy)   # the real one (conftest stubs it)
  if kept_link is not None:
    (tmp_path / 'kept-link').write_text(kept_link)
  monkeypatch.setattr(bridge, 'migrate_legacy_phone_direct', lambda: False)   # policy tests below
  monkeypatch.setattr(bridge, 'read_ambient_module', lambda: module(state.now))
  monkeypatch.setattr(bridge, 'read_override', lambda: None)
  monkeypatch.setattr(bridge, 'DoorMonitor', lambda camera=None: NS(camera_error='', start=lambda: None, close=lambda: None,
                                                      door_open=False, gm=True, error=''))
  monkeypatch.setattr(bridge, 'jetson_candidates', lambda: ['192.0.2.1'] if jetson else [])

  def update(_):
    sm.recv_time = dict.fromkeys(bridge.SERVICES, state.now)
    sm.logMonoTime = dict.fromkeys(bridge.SERVICES, round(state.now * 1e9))
  sm.update = update
  monkeypatch.setattr(cereal, 'messaging', NS(SubMaster=lambda _: sm), raising=False)

  class Link:
    def __init__(self, kind):
      self.kind = kind
      self.peer = '54:ED:A3:00:48:23'
    def connect(self):
      state.connects.append((state.now, self.kind))
      if self.kind == 'usb' and not cable:
        raise ConnectionError('No USB cable')
      if fault == 'connect':
        raise ConnectionError('Test connect failure')
    def exchange(self, payload):
      if fault == 'once' and state.failures == 0:
        state.failures += 1
        raise ConnectionError('Test cable loss')
      state.sent.append((state.now, self.kind, payload))
      return {'navigationFeedback': {'fixture': self.kind}}
    def exchange_batch(self, payload, *, captured_ns):
      assert captured_ns == round(state.now * 1e9)
      return [(self.exchange(payload), state.now, 0.)]
    def close(self):
      state.closes.append((state.now, self.kind))

  monkeypatch.setattr(bridge, 'AdbTransport', lambda: Link('usb'))
  monkeypatch.setattr(bridge, 'BluetoothTransport', lambda _: Link('bluetooth'))
  monkeypatch.setattr(bridge, 'SshTransport', lambda _: Link('jetson'))
  class PhoneLink:
    """The phone link thread, reduced to whether the phone is up now; its HUD answers like the others."""
    def __init__(self, hud, log=None):
      self.hud = NS(ack=lambda payload: (state.sent.append((state.now, 'phone', payload)),
                                         {'navigationFeedback': {'fixture': 'phone'}})[1],
                    camera_limit=lambda: 80)
      self.started = self.closed = False
      state.phone_links.append(self)
    def start(self):
      self.started = True
    def connected(self):
      return not self.closed and phone(state.now)
    def status(self):
      return {'connected': self.connected()}
    def close(self):
      self.closed = True

  monkeypatch.setattr(bridge, 'PhoneLink', PhoneLink)

  class AmbientDirect:
    """The module thread, reduced to what the bridge hands it."""
    def __init__(self, log=None):
      self.updates, self.started, self.closed, self.wait, self.log = [], False, None, None, log
      self.exposures = []
      state.ambients.append(self)
    def alive(self):
      return self.closed is None
    def start(self):
      self.started = True
    def update(self, payload, *, dark, camera_limit, exposure=None, frame=None):
      assert self.closed is None, 'no update after close'
      self.updates.append((state.now, payload, dark, camera_limit))
      self.exposures.append((exposure, frame))
    def status(self):
      return {'state': 'connected'} if self.closed is None else {'state': 'stopped', 'shutdownOff': 'unconfirmed'}
    def close(self, wait=None, hurry=False):
      self.hurry = getattr(self, 'hurry', False) or hurry
      if self.closed is None:
        self.closed, self.wait = state.now, wait
        self.log('ambient_link_dropped', reason='ambient_nack', shutdownOff='unconfirmed')   # what the worker logs

  monkeypatch.setattr(bridge, 'AmbientDirect', AmbientDirect)

  class Diagnostics(bridge.LinkDiagnostics):
    def record(self, kind, **fields):
      state.records.append((kind, fields))
      return super().record(kind, **fields)
  monkeypatch.setattr(bridge, 'LinkDiagnostics', Diagnostics)
  monkeypatch.setattr(bridge, 'UsbProbe', lambda _: NS(poll=lambda now: state.probes.append(now), close=lambda: None))
  original_write = bridge.atomic_json

  def write(path, value):
    if path.name == 'status.json':
      state.statuses.append(value)
      if not value['connected']:
        assert not feedback.exists(), 'Transport change/failure must clear stale navigation'
    original_write(path, value)
  monkeypatch.setattr(bridge, 'atomic_json', write)
  bridge.run(feedback=feedback, status=tmp_path / 'status.json', bluetooth_config=config, duration=duration)
  assert config.read_text() == original_config
  assert not feedback.exists()
  return state


@pytest.mark.parametrize('mode,expected', [(0, 'bluetooth'), (1, 'usb'), (2, 'bluetooth')])
def test_selected_transport_owns_every_sent_frame(monkeypatch, tmp_path, mode, expected):
  state = run_selection(monkeypatch, tmp_path, modes=lambda _: mode)
  assert {kind for _, kind, _ in state.sent} == {expected}
  assert len(state.sent) == 60
  assert not state.probes
  assert not state.ambients, 'with a HUD the HUD drives the ambient lights; the comma never opens the module'


@pytest.mark.parametrize('peer,jetson,expected', [(True, False, None), (False, False, None), (True, True, 'jetson')])
def test_wired_missing_cable_never_uses_bluetooth(monkeypatch, tmp_path, peer, jetson, expected):
  state = run_selection(monkeypatch, tmp_path, modes=lambda _: 1, cable=False, peer=peer, jetson=jetson)
  assert 'bluetooth' not in [kind for _, kind in state.connects]
  assert {kind for _, kind, _ in state.sent} == ({expected} if expected else set())
  statuses = state.statuses[:-1]
  assert all(s['transportPolicy'] == 'usb_only' for s in statuses)
  if expected is None:
    assert all(not s['connected'] for s in statuses)
    assert 'wired mode' in statuses[-1]['reason']


def test_wireless_missing_peer_never_uses_available_cable_or_jetson(monkeypatch, tmp_path):
  state = run_selection(monkeypatch, tmp_path, modes=lambda _: 2, peer=False, jetson=True)
  assert not state.connects and not state.sent and not state.probes


def test_bidirectional_live_switch_closes_old_link_and_clears_feedback(monkeypatch, tmp_path):
  state = run_selection(monkeypatch, tmp_path, modes=lambda now: 2 if now < 105 or now >= 110 else 1)
  assert [kind for _, kind in state.connects] == ['bluetooth', 'usb', 'bluetooth']
  assert [kind for _, kind in state.closes] == ['bluetooth', 'usb', 'bluetooth']
  assert all(kind == ('usb' if 105 <= at < 110 else 'bluetooth') for at, kind, _ in state.sent)
  assert [s['transportPolicy'] for s in state.statuses if s.get('reason') == 'connection_mode_changed'] == [
    'usb_only', 'bluetooth_only']


def test_wired_cable_error_retries_only_wired(monkeypatch, tmp_path):
  state = run_selection(monkeypatch, tmp_path, modes=lambda _: 1, fault='once')
  assert [kind for _, kind in state.connects] == ['usb', 'usb']
  assert any(s.get('retryInSeconds') == 2 for s in state.statuses)
  assert state.sent


def test_switch_during_failed_connect_backoff_is_not_delayed_by_old_policy(monkeypatch, tmp_path):
  state = run_selection(monkeypatch, tmp_path, modes=lambda now: 2 if now < 105 else 1, fault='connect')
  assert next(at for at, kind in state.connects if kind == 'usb') == pytest.approx(105.)


def test_corrupt_mode_cannot_fall_back_or_leave_old_feedback(monkeypatch, tmp_path):
  def mode(now):
    if now >= 105:
      raise ValueError('Invalid test mode')
    return 1
  state = run_selection(monkeypatch, tmp_path, modes=mode)
  assert [kind for _, kind in state.connects] == ['usb']
  assert all(at < 105 for at, _, _ in state.sent)
  assert state.statuses[-2]['transportPolicy'] == 'invalid'


def test_phone_direct_mode_talks_only_to_the_phone(monkeypatch, tmp_path):
  state = run_selection(monkeypatch, tmp_path, modes=lambda _: 3, jetson=True)
  assert {kind for _, kind, _ in state.sent} == {'phone'} and len(state.sent) == 60
  assert not state.connects and not state.probes, 'no cable, Navdy peer or Jetson attempt without a HUD'
  assert all('ambientOverride' not in payload for _, _, payload in state.sent), 'the lights are the comma\'s now'
  [link] = state.phone_links
  assert link.started and link.closed, 'the bridge owns and closes the phone link'
  assert {s['transportPolicy'] for s in state.statuses if 'transportPolicy' in s} == {'phone_direct'}


@pytest.mark.parametrize('mode', [0, 1, 2])
def test_bluetooth_navigation_input_talks_only_to_the_phone_whatever_the_navdy_mode(monkeypatch, tmp_path, mode):
  """2026-12-11: phone direct is the Bluetooth navigation input (CarrotNaviSource 2); the Navdy connection mode is the
  HUD's and no longer chooses it."""
  state = run_selection(monkeypatch, tmp_path, modes=lambda _: mode, sources=lambda _: 2, jetson=True)
  assert {kind for _, kind, _ in state.sent} == {'phone'} and len(state.sent) == 60
  assert not state.connects and not state.probes
  assert {s['transportPolicy'] for s in state.statuses if 'transportPolicy' in s} == {'phone_direct'}


def test_leaving_the_bluetooth_input_goes_back_to_the_navdy_mode(monkeypatch, tmp_path):
  state = run_selection(monkeypatch, tmp_path, modes=lambda _: 1, sources=lambda now: 2 if now < 105 else 1)
  [link] = state.phone_links
  assert link.closed
  assert {kind for at, kind, _ in state.sent if at >= 106} == {'usb'}


@pytest.mark.parametrize('started,sources,kept,expected', [
  # carrot_serv started with network: the bridge follows the saved input, back to the HUD after 0 -> 2 -> 0
  (0, lambda now: 0 if now < 104 else 2 if now < 107 else 0, None, 'usb'),
  (None, lambda now: 2 if now < 104 else 0, None, 'usb'),   # carrot_serv not telling: the saved input, as before
  # carrot_serv started with Bluetooth or Navdy HUD and network is saved: the link it reads stays until the restart
  (2, lambda now: 2 if now < 107 else 0, None, 'phone'),
  (1, lambda now: 1 if now < 104 else 2 if now < 112 else 0, None, 'phone'),   # the last choice, Bluetooth, stays
  (1, lambda now: 2 if now < 104 else 1 if now < 112 else 0, None, 'usb'),
  (1, lambda now: 1 if now < 104 else 2 if now < 107 else 0, None, 'phone'),   # kept at the first check
  (2, lambda now: 0, None, 'phone'),   # this process restarted after network was saved: carrot_serv's input
  (1, lambda now: 0, 'phone_direct', 'phone'),   # ... or the link it kept in /dev/shm
  # Navdy HUD <-> Bluetooth switches at once, whatever carrot_serv started with
  (2, lambda now: 2 if now < 104 else 1, None, 'usb'), (0, lambda now: 1 if now < 104 else 2, None, 'phone'),
])
def test_the_bridge_links_what_carrot_serv_reads_until_the_restart(monkeypatch, tmp_path, started, sources, kept,
                                                                   expected):
  """Network <-> the others needs a comma restart for carrot_serv; until then the bridge keeps the link it reads,
  however the input was saved (settings, backup, profile, reset) and whether engaged or not (Codex review 2026-12-11)."""
  state = run_selection(monkeypatch, tmp_path, modes=lambda _: 1, sources=sources, started=lambda _: started,
                        kept_link=kept, duration=20)
  assert {kind for at, kind, _ in state.sent if at >= 116} == {expected}, 'the 5 s check after the last save'


@pytest.mark.parametrize('modes,sources,expected', [
  # a restored backup brings network and USB: the wireless HUD stays
  (lambda now: 2 if now < 107 else 1, lambda now: 1 if now < 107 else 0, 'bluetooth'),
  # old mode 3 not moved yet, network saved, then moved to (0, 0): the phone stays
  (lambda now: 3 if now < 112 else 0, lambda now: 1 if now < 107 else 0, 'phone'),
  # USB saved on its own, then network: the USB link chosen last stays
  (lambda now: 2 if now < 109.5 else 1, lambda now: 1 if now < 111 else 0, 'usb'),
])
def test_the_kept_link_survives_a_new_connection_mode_until_the_restart(monkeypatch, tmp_path, modes, sources, expected):
  """Codex review 2026-12-11: the connection mode read afresh under network changed the link carrot_serv reads. A
  restore writes both under the params lock the bridge reads them under, so no check sees half of one."""
  state = run_selection(monkeypatch, tmp_path, modes=modes, sources=sources, started=lambda _: 1, duration=20)
  assert {kind for at, kind, _ in state.sent if at >= 116} == {expected}
  assert (tmp_path / 'kept-link').read_text() == {'bluetooth': 'bluetooth_only', 'phone': 'phone_direct',
                                                   'usb': 'usb_only'}[expected]


def test_a_damaged_navdy_mode_does_not_touch_the_bluetooth_input(monkeypatch, tmp_path):
  def modes(_):
    raise ValueError('NavdyConnectionMode must be 0, 1, 2 or 3')
  state = run_selection(monkeypatch, tmp_path, modes=modes, sources=lambda _: 2)
  assert {kind for _, kind, _ in state.sent} == {'phone'} and len(state.sent) == 60
  assert {s['transportPolicy'] for s in state.statuses if 'transportPolicy' in s} == {'phone_direct'}


def test_phone_direct_waits_quietly_for_the_phone_and_clears_feedback(monkeypatch, tmp_path):
  state = run_selection(monkeypatch, tmp_path, modes=lambda _: 3, phone=lambda now: not 104 <= now < 107)
  assert state.sent and all(not 104 <= at < 107 for at, _, _ in state.sent)
  waiting = [s for s in state.statuses if s.get('reason') == 'phone_link_waiting']
  assert waiting and all(not s['connected'] and s['transport'] == 'phone' for s in waiting)
  assert len(waiting) <= 4, 'about one status a second while the phone is away'
  assert min(at for at, _, _ in state.sent if at >= 107) < 107.2, 'frames resume as soon as the phone is back'


def test_the_journal_names_the_phone_while_phone_direct_waits_for_it(monkeypatch, tmp_path):
  """On the car (12/09) mode 3 logged policy_changed and every periodic_status as 'usb' while the phone was away."""
  state = run_selection(monkeypatch, tmp_path, modes=lambda _: 3, phone=lambda now: False)
  named = [(kind, fields['transport']) for kind, fields in state.records if kind in ('policy_changed', 'periodic_status')]
  assert named and named[0][0] == 'policy_changed' and sum(kind == 'periodic_status' for kind, _ in named) >= 2
  assert {transport for _, transport in named} == {'phone'}, named


def test_switching_to_phone_direct_closes_the_open_link_under_its_own_name(monkeypatch, tmp_path):
  state = run_selection(monkeypatch, tmp_path, modes=lambda now: 1 if now < 105 else 3, phone=lambda now: False)
  after = [(kind, fields.get('transport')) for kind, fields in state.records
           if kind in ('policy_changed', 'transport_closed', 'periodic_status')]
  switch = after.index(('policy_changed', 'usb'), 1)
  assert after[switch + 1] == ('transport_closed', 'usb')
  assert {transport for kind, transport in after[switch + 2:] if kind == 'periodic_status'} == {'phone'}, after


def test_leaving_phone_direct_while_waiting_names_the_hud_link_again(monkeypatch, tmp_path):
  """Codex review 9: the first records after 3 -> 1 kept the phone's name."""
  state = run_selection(monkeypatch, tmp_path, modes=lambda now: 3 if now < 105 else 1, phone=lambda now: False)
  named = [(kind, fields.get('transport')) for kind, fields in state.records
           if kind in ('policy_changed', 'periodic_status', 'connect_attempt')]
  switch = named.index(('policy_changed', 'usb'))
  assert all(transport == 'phone' for _, transport in named[:switch]), named
  assert 'phone' not in {transport for _, transport in named[switch:]}, named
  assert ('connect_attempt', 'usb') in named[switch:]


def test_back_from_phone_direct_the_records_name_the_hud_link_from_before(monkeypatch, tmp_path):
  """Codex review 10: 2 -> 3 -> 2 with the phone away named 'usb' where the HUD link from before was Bluetooth."""
  state = run_selection(monkeypatch, tmp_path, modes=lambda now: 3 if 105 <= now < 110 else 2, phone=lambda now: False)
  named = [(kind, fields.get('transport')) for kind, fields in state.records
           if kind in ('policy_changed', 'transport_closed', 'periodic_status', 'connect_attempt')]
  changes = [i for i, (kind, _) in enumerate(named) if kind == 'policy_changed']
  assert len(changes) == 3, named
  assert named[changes[1]:changes[1] + 2] == [('policy_changed', 'bluetooth'), ('transport_closed', 'bluetooth')]
  assert {transport for kind, transport in named[changes[1] + 2:changes[2]] if kind == 'periodic_status'} <= {'phone'}
  assert set(named[changes[2]:]) <= {('policy_changed', 'bluetooth'), ('periodic_status', 'bluetooth'),
                                     ('connect_attempt', 'bluetooth')}, named


@pytest.mark.parametrize('leave', [1, 'invalid'])
def test_leaving_phone_direct_after_the_phone_linked_is_like_never_entering_it(monkeypatch, tmp_path, leave):
  """Codex review 11 asked for 'usb' here; it is what 2 -> 1 and 2 -> invalid log without phone direct in between."""
  def run(path, middle):
    def mode(now):
      if now >= 110:
        if leave == 'invalid':
          raise ValueError('Invalid test mode')
        return leave
      return middle if now >= 105 else 2
    state = run_selection(monkeypatch, path, modes=mode)
    switch = max(i for i, (kind, _) in enumerate(state.records) if kind == 'policy_changed')
    after = [(kind, fields.get('transport')) for kind, fields in state.records[switch + 1:]
             if kind in ('periodic_status', 'connect_attempt', 'retry_scheduled')]
    retry = [(s['retryInSeconds'], s['transport'], s['reason']) for s in state.statuses
             if s.get('transportPolicy') == 'invalid' and 'retryInSeconds' in s]
    return state, after, retry
  (tmp_path / 'a').mkdir()
  (tmp_path / 'b').mkdir()
  through, after, retry = run(tmp_path / 'a', 3)
  assert any(kind == 'phone' for _, kind, _ in through.sent), 'the phone linked in between'
  _, direct_after, direct_retry = run(tmp_path / 'b', 2)
  assert after == direct_after and retry == direct_retry


def test_a_config_error_after_phone_direct_backs_off_like_the_hud_modes(monkeypatch, tmp_path):
  """Codex review 9: it retried every 0.5 s like the phone link and lost its message."""
  def mode(now):
    if now >= 105:
      raise ValueError('Invalid test mode')
    return 3
  state = run_selection(monkeypatch, tmp_path, modes=mode, phone=lambda now: False)
  retries = [s for s in state.statuses if s.get('transportPolicy') == 'invalid' and 'retryInSeconds' in s]
  assert [s['retryInSeconds'] for s in retries][:2] == [2, 4], retries
  assert all(s['transport'] == 'usb' and s['reason'] == 'Invalid test mode' for s in retries), retries


def test_leaving_phone_direct_closes_the_phone_link(monkeypatch, tmp_path):
  state = run_selection(monkeypatch, tmp_path, modes=lambda now: 3 if now < 105 else 1)
  [link] = state.phone_links
  assert link.closed
  assert all(kind == ('phone' if at < 105 else 'usb') for at, kind, _ in state.sent)
  assert [kind for _, kind in state.connects] == ['usb']


def test_phone_direct_drives_the_ambient_lights_with_or_without_the_phone(monkeypatch, tmp_path):
  state = run_selection(monkeypatch, tmp_path, modes=lambda _: 3, phone=lambda now: not 104 <= now < 107)
  [ambient] = state.ambients
  assert ambient.started and ambient.closed is not None
  away = [update for update in ambient.updates if 104 <= update[0] < 107]
  assert len(away) >= 15, 'doors, ignition and the overrides need no phone'
  assert {limit for _, _, _, limit in away} == {0}, 'no camera limit without the phone'
  assert {limit for at, _, _, limit in ambient.updates if at < 103.9 or at >= 107.2} == {80}
  assert all({'onroad', 'gear', 'doorOpen', 'displayPower'} <= payload.keys() for _, payload, _, _ in ambient.updates)
  assert max(b[0] - a[0] for a, b in zip(ambient.updates, ambient.updates[1:], strict=False)) <= 0.25, 'every loop'
  assert set(ambient.exposures) == {(12.5, 480)}, 'zone 1 brightness: the road camera exposure, phone or not'
  assert any(s.get('ambientDirect') == {'state': 'connected'} for s in state.statuses)


def test_phone_direct_without_an_ambient_module_never_looks_for_one(monkeypatch, tmp_path):
  """NavdyAmbientModule off (the default; most cars have no module): no worker, no Bluetooth LE scan."""
  state = run_selection(monkeypatch, tmp_path, modes=lambda _: 3, module=lambda now: False)
  assert not state.ambients
  assert {kind for _, kind, _ in state.sent} == {'phone'}, 'the phone link is the same'
  statuses = [s for s in state.statuses if 'ambientModule' in s]
  assert statuses and all(s['ambientModule'] is False and s['ambientDirect'] is None for s in statuses)


def test_the_ambient_module_setting_takes_effect_while_running(monkeypatch, tmp_path):
  state = run_selection(monkeypatch, tmp_path, modes=lambda _: 3, module=lambda now: 105 <= now < 110)
  [ambient] = state.ambients
  assert ambient.started and 104.8 <= ambient.updates[0][0] < 105.3
  assert 109.8 <= ambient.closed < 110.3 and ambient.wait == 0, 'switched off: dark, then the module is let go'
  assert any(s.get('ambientModule') is True and s.get('ambientDirect') == {'state': 'connected'} for s in state.statuses)


def test_leaving_phone_direct_hands_the_lights_back(monkeypatch, tmp_path):
  state = run_selection(monkeypatch, tmp_path, modes=lambda now: 3 if now < 105 else 1)
  [ambient] = state.ambients
  assert 104.8 <= ambient.closed < 105.3 and all(at < 105.3 for at, _, _, _ in ambient.updates)
  assert ambient.wait == 0, 'a mode change does not hold up the bridge loop while the module lets go'
  again = run_selection(monkeypatch, tmp_path, modes=lambda now: 1 if 104 <= now < 106 else 3)
  first, second = again.ambients
  assert first.wait == 0 and second.wait is None, 'at exit close() takes its usual time'
  assert not first.hurry and not second.hurry, 'the manager stops the bridge with SIGINT: no hurry'
  dropped = [(fields.get('transport'), fields.get('shutdownOff')) for kind, fields in again.records
             if kind == 'ambient_link_dropped']
  assert dropped == [('ambient', 'unconfirmed')] * 2, 'the mode change and the bridge exit both reach the journal'
  kinds = [kind for kind, _ in again.records]
  assert kinds.index('ambient_link_dropped', kinds.index('ambient_link_dropped') + 1) < kinds.index('bridge_stopped')
  assert again.statuses[-1]['reason'] == 'bridge_stopped' and again.statuses[-1]['ambientDirect']['shutdownOff'] == 'unconfirmed'
  back = run_selection(monkeypatch, tmp_path, modes=lambda now: 1 if now < 104 else 3)
  [late] = back.ambients
  assert late.updates[0][0] >= 104 and late.closed is not None, 'opened when the mode turns to phone direct'


def test_road_camera_only_while_the_camera_state_is_fresh(monkeypatch):
  from openpilot.selfdrive.navdy.tests.test_bridge import Messages
  monkeypatch.setattr(bridge.time, 'monotonic', lambda: 100.0)
  sm = Messages()
  assert bridge.road_camera(sm) == (None, None), 'no camera state yet'
  sm.data['wideRoadCameraState'] = NS(exposureValPercent=0.6, frameId=12)
  assert bridge.road_camera(sm) == (0.6, 12)
  sm.data['wideRoadCameraState'] = NS(exposureValPercent=float('nan'), frameId=13)
  assert bridge.road_camera(sm) == (None, None)
  sm.data['wideRoadCameraState'] = NS(exposureValPercent=0.6, frameId=14)
  sm.delay('wideRoadCameraState', 1.0)
  assert bridge.road_camera(sm) == (None, None), 'camerad stopped: stale'


class FileParams:
  """Params as the policy reads them: one file per key under <params>/d. The move writes the files itself, under the
  native writer's lock, so put_int (which takes that lock too) must never be called."""
  def __init__(self, root):
    self.root = root
  def get_param_path(self, key):
    return str(self.root / key)
  def put_int(self, key, value):
    raise AssertionError('put_int under the params lock waits for this process forever')


@pytest.mark.parametrize('source,mode,after', [
  ('1', '3', ('2', '0')),   # the car's settings on 2026-12-11: Navdy input, phone direct mode
  ('0', '3', ('0', '0')),   # network input keeps its source
  ('2', '3', ('2', '0')),
  (None, '3', (None, '0')),
  ('1', '0', ('1', '0')), ('1', '2', ('1', '2')), ('2', '1', ('2', '1')), ('0', None, ('0', None)),
])
def test_old_phone_direct_mode_moves_to_the_bluetooth_input(tmp_path, source, mode, after):
  from openpilot.selfdrive.navdy import policy
  read = _settings(tmp_path / 'd', source, mode)
  params = FileParams(tmp_path / 'd')
  before = policy.transport_policy(policy.read_transport_mode(params), False, policy.read_navigation_source(params))
  assert policy.migrate_legacy_phone_direct(params) is (mode == '3')
  assert (read('CarrotNaviSource'), read('NavdyConnectionMode')) == after
  assert policy.migrate_legacy_phone_direct(params) is False   # once
  now = policy.transport_policy(policy.read_transport_mode(params), False, policy.read_navigation_source(params))
  if source not in ('0', None):
    assert now == before   # Navdy input with mode 3 was phone direct and stays it
  elif mode == '3':
    # Network input (a missing file reads 0): the phone link it kept carried guidance that input ignores
    assert (before, now) == ('phone_direct', 'usb_first')
  else:
    assert now == before
  assert not [p for p in tmp_path.iterdir() if p.name.startswith('.tmp_value_')]


def _settings(root, source, mode):
  root.mkdir(exist_ok=True)
  for key, value in (('CarrotNaviSource', source), ('NavdyConnectionMode', mode)):
    if value is not None:
      (root / key).write_text(value)
  return lambda key: (root / key).read_text() if (root / key).exists() else None


@pytest.mark.parametrize('fail_on', [1, 2])
def test_a_failed_write_leaves_phone_direct_and_the_next_check_tries_again(monkeypatch, tmp_path, fail_on):
  """Codex review 2026-12-11: a failed first write used to leave (1, 0), no phone link and no retry. A failed
  second write leaves (2, 3), which still reads as phone direct."""
  from openpilot.selfdrive.navdy import policy
  read = _settings(tmp_path / 'd', '1', '3')
  params = FileParams(tmp_path / 'd')
  write, calls = policy._write_file, []
  def failing(params, key, raw):
    calls.append(key)
    if len(calls) == fail_on:
      raise OSError('disk full')
    write(params, key, raw)
  monkeypatch.setattr(policy, '_write_file', failing)
  with pytest.raises(OSError):
    policy.migrate_legacy_phone_direct(params)
  assert (read('CarrotNaviSource'), read('NavdyConnectionMode')) == (('1', '3'), ('2', '3'))[fail_on - 1]
  assert policy.transport_policy(policy.read_transport_mode(params), False, policy.read_navigation_source(params)) == 'phone_direct'
  monkeypatch.setattr(policy, '_write_file', write)
  assert policy.migrate_legacy_phone_direct(params) is True
  assert (read('CarrotNaviSource'), read('NavdyConnectionMode')) == ('2', '0')


def test_a_write_that_does_not_stick_raises_and_is_not_written_again(monkeypatch, tmp_path):
  from openpilot.selfdrive.navdy import policy
  read = _settings(tmp_path / 'd', '1', '3')
  monkeypatch.setattr(policy, '_write_file', lambda params, key, raw: None)   # "written", nothing there
  with pytest.raises(OSError):
    policy.migrate_legacy_phone_direct(FileParams(tmp_path / 'd'))
  assert (read('CarrotNaviSource'), read('NavdyConnectionMode')) == ('1', '3')


def _native_put(root, key, value, done):
  """params.cc Params::put: temp file and fsync unlocked, then the rename under flock(<params>/.lock)."""
  import fcntl
  temp = root.parent / f'.tmp_value_web_{key}'
  temp.write_text(value)
  fd = os.open(root.parent / '.lock', os.O_CREAT | os.O_RDONLY, 0o775)
  try:
    fcntl.flock(fd, fcntl.LOCK_EX)
    os.replace(temp, root / key)
    done.append(time.monotonic())
  finally:
    os.close(fd)


def test_a_carrot_web_save_during_the_move_waits_and_wins(monkeypatch, tmp_path):
  """Codex review 2026-12-11: Carrot Web saving network between the move's read and its write was written over. The
  save now waits for the move's lock and lands after it, so network stays; the next check sees mode 0 and stops."""
  import threading
  from openpilot.selfdrive.navdy import policy
  read = _settings(tmp_path / 'd', '1', '3')
  params = FileParams(tmp_path / 'd')
  write, done, moved, web = policy._write_file, [], [], None
  def write_with_a_save_in_between(params, key, raw):
    nonlocal web
    if web is None:   # Carrot Web saves network right after the move read Navdy input
      web = threading.Thread(target=_native_put, args=(tmp_path / 'd', 'CarrotNaviSource', '0', done))
      web.start()
      time.sleep(0.2)
      assert not done, 'the save must wait for the lock'
    write(params, key, raw)
    moved.append(time.monotonic())
  monkeypatch.setattr(policy, '_write_file', write_with_a_save_in_between)
  assert policy.migrate_legacy_phone_direct(params) is True
  web.join(5)
  assert done and done[0] >= moved[-1], 'the save landed after the move'
  assert (read('CarrotNaviSource'), read('NavdyConnectionMode')) == ('0', '0')
  monkeypatch.setattr(policy, '_write_file', write)
  assert policy.migrate_legacy_phone_direct(params) is False


def test_a_carrot_web_save_before_the_lock_is_seen(tmp_path):
  from openpilot.selfdrive.navdy import policy
  read = _settings(tmp_path / 'd', '1', '3')
  _native_put(tmp_path / 'd', 'CarrotNaviSource', '0', [])
  assert policy.migrate_legacy_phone_direct(FileParams(tmp_path / 'd')) is True
  assert (read('CarrotNaviSource'), read('NavdyConnectionMode')) == ('0', '0')


def test_a_lock_held_too_long_gives_up_without_writing(tmp_path):
  import fcntl
  from openpilot.selfdrive.navdy import policy
  read = _settings(tmp_path / 'd', '1', '3')
  fd = os.open(tmp_path / '.lock', os.O_CREAT | os.O_RDONLY, 0o775)
  try:
    fcntl.flock(fd, fcntl.LOCK_EX)
    started = time.monotonic()
    with pytest.raises(OSError):   # another open of the lock file, even in this process, has to wait like Params::put
      policy.migrate_legacy_phone_direct(FileParams(tmp_path / 'd'))
    assert 0.2 <= time.monotonic() - started < 2   # a quarter second: the bridge loop must not stall
  finally:
    os.close(fd)
  assert (read('CarrotNaviSource'), read('NavdyConnectionMode')) == ('1', '3')


@pytest.mark.parametrize('raw', ['x', '7', '2' * 20, '2' + ' ' * 16 + 'x'])
def test_a_damaged_input_leaves_the_old_mode_alone(tmp_path, raw):
  from openpilot.selfdrive.navdy import policy
  read = _settings(tmp_path / 'd', raw, '3')
  with pytest.raises(ValueError):
    policy.migrate_legacy_phone_direct(FileParams(tmp_path / 'd'))
  assert (read('CarrotNaviSource'), read('NavdyConnectionMode')) == (raw, '3')


@pytest.mark.parametrize('raw,expected', [(b'0', 0), (b'1', 1), (b'2', 2), (b'2\n', 2), (b'3', 0), (b'', 0),
                                          (b'x', 0), (b'2' * 20, 0)])
def test_a_damaged_navigation_input_never_stops_the_navdy_link(tmp_path, raw, expected):
  from openpilot.selfdrive.navdy import policy
  (tmp_path / 'CarrotNaviSource').write_bytes(raw)
  assert policy.read_navigation_source(FileParams(tmp_path)) == expected
  assert policy.read_navigation_source(FileParams(tmp_path / 'missing')) == 0


@pytest.mark.parametrize('mode,source,expected', [
  (0, 0, 'usb_first'), (1, 0, 'usb_only'), (2, 0, 'bluetooth_only'), (3, 0, 'phone_direct'),
  (0, 1, 'usb_first'), (1, 1, 'usb_only'), (2, 1, 'bluetooth_only'), (3, 1, 'phone_direct'),
  (0, 2, 'phone_direct'), (1, 2, 'phone_direct'), (2, 2, 'phone_direct'), (3, 2, 'phone_direct'),
])
def test_the_bluetooth_input_or_the_old_mode_is_phone_direct(mode, source, expected):
  from openpilot.selfdrive.navdy import policy
  assert policy.transport_policy(mode, False, source) == expected


@pytest.mark.parametrize('mode', [None, 4, '1'])
def test_the_bluetooth_input_needs_no_valid_navdy_mode(mode):
  from openpilot.selfdrive.navdy import policy
  assert policy.transport_policy(mode, False, 2) == 'phone_direct'
  with pytest.raises(ValueError):
    policy.transport_policy(mode, False, 1)


@pytest.mark.parametrize('saved,started,kept,mode,expected', [
  (0, None, None, 1, 'usb_only'), (0, 0, 'phone_direct', 1, 'usb_only'),   # carrot_serv on network: the saved input
  (1, 2, 'phone_direct', 2, 'bluetooth_only'), (2, 1, 'usb_only', 1, 'phone_direct'),   # Navdy HUD <-> Bluetooth
  (1, 1, 'bluetooth_only', 1, 'usb_only'),                    # the connection mode follows at once under Navdy input
  (0, 2, None, 1, 'phone_direct'), (0, 1, None, 2, 'bluetooth_only'),   # network saved, nothing kept: carrot_serv's
  (0, 1, 'phone_direct', 0, 'phone_direct'), (0, 2, 'usb_only', 0, 'usb_only'),   # network saved: the kept link
  (0, 1, 'damaged', 2, 'bluetooth_only'),
])
def test_the_link_waits_for_carrot_serv_only_under_network(tmp_path, saved, started, kept, mode, expected):
  from openpilot.selfdrive.navdy import policy
  _settings(tmp_path / 'd', str(saved), str(mode))
  paths = {'started_path': tmp_path / 'started', 'kept_path': tmp_path / 'kept'}
  if started is not None:
    paths['started_path'].write_text(str(started))
  if kept is not None:
    paths['kept_path'].write_text(kept)
  assert policy.link_policy(False, FileParams(tmp_path / 'd'), **paths)[0] == expected


def test_only_the_bridge_keeps_a_link_and_only_under_navdy_input(tmp_path):
  from openpilot.selfdrive.navdy import policy
  read = _settings(tmp_path / 'd', '2', '1')
  params, kept = FileParams(tmp_path / 'd'), tmp_path / 'kept'
  paths = {'started_path': tmp_path / 'started', 'kept_path': kept}
  policy.publish_started_source(2, paths['started_path'])
  assert policy.link_policy(False, params, **paths) == ('phone_direct', 1, '') and not kept.exists()   # not the bridge
  assert policy.link_policy(False, params, keep=True, **paths)[0] == 'phone_direct'
  assert kept.read_text() == 'phone_direct'
  (tmp_path / 'd' / 'CarrotNaviSource').write_text('1')
  assert policy.link_policy(False, params, keep=True, **paths)[0] == 'usb_only' and kept.read_text() == 'usb_only'
  (tmp_path / 'd' / 'CarrotNaviSource').write_text('0')
  (tmp_path / 'd' / 'NavdyConnectionMode').write_text('2')
  assert policy.link_policy(False, params, keep=True, **paths)[0] == 'usb_only', 'held: the kept link'
  assert kept.read_text() == 'usb_only', 'held: never kept again'
  policy.publish_started_source(0, paths['started_path'])   # carrot_serv restarted on network
  assert policy.link_policy(False, params, keep=True, **paths)[0] == 'bluetooth_only'
  assert kept.read_text() == 'usb_only', 'network saved: nothing kept'
  (tmp_path / 'd' / 'NavdyConnectionMode').write_text('x')
  assert policy.link_policy(False, params, **paths) == ('invalid', None, 'NavdyConnectionMode must be 0, 1, 2 or 3')
  assert read('CarrotNaviSource') == '0'


def test_the_web_map_follows_what_carrot_serv_reads(tmp_path):
  from openpilot.selfdrive.navdy import policy
  _settings(tmp_path / 'd', '0', '0')
  params, started = FileParams(tmp_path / 'd'), tmp_path / 'started'
  assert policy.guidance_source(params, started_path=started) == 0   # before carrot_serv says: the saved input
  policy.publish_started_source(2, started)
  assert policy.guidance_source(params, started_path=started) == 2 and started.read_text() == '2'
  policy.publish_started_source(7, started)   # anything else carrot_serv reads is network
  assert policy.guidance_source(params, started_path=started) == 0 and started.read_text() == '0'
  (tmp_path / 'd' / 'CarrotNaviSource').write_text('1')
  for damaged in (b'x', b'2' + b' ' * 32 + b'x', b''):
    started.write_bytes(damaged)
    assert policy.guidance_source(params, started_path=started) == 1
  policy.publish_started_source(2, tmp_path / 'missing' / 'started')   # never raises
  assert not [p for p in tmp_path.iterdir() if p.name.startswith('.')]


def test_the_bridge_reads_the_input_and_mode_together_under_the_params_lock(tmp_path):
  """A restore (or the move of the old phone direct setting) writes both under the native writer's lock: the bridge
  never reads the input from before it and the mode from after (Codex review 2026-12-11)."""
  import fcntl
  import threading
  from openpilot.selfdrive.navdy import policy
  _settings(tmp_path / 'd', '1', '2')
  paths = {'started_path': tmp_path / 'started', 'kept_path': tmp_path / 'kept'}
  result = []
  lock = os.open(tmp_path / '.lock', os.O_CREAT | os.O_RDONLY, 0o775)
  try:
    fcntl.flock(lock, fcntl.LOCK_EX)   # a restore of network and USB, half written
    (tmp_path / 'd' / 'NavdyConnectionMode').write_text('1')
    check = threading.Thread(target=lambda: result.append(policy.link_policy(False, FileParams(tmp_path / 'd'), keep=True,
                                                                             **paths)))
    check.start()
    time.sleep(0.2)
    assert not result, 'the check waits for the restore'
    (tmp_path / 'd' / 'CarrotNaviSource').write_text('0')
  finally:
    os.close(lock)
  check.join(5)
  assert result == [('usb_only', 1, '')] and not paths['kept_path'].exists(), 'both restored values, network: none kept'


@pytest.mark.parametrize('mode,told', [('3', '2'), ('0', '1'), ('x', '1'), (None, '1')])
def test_carrot_serv_started_on_the_old_phone_direct_setting_is_told_as_bluetooth(tmp_path, mode, told):
  from openpilot.selfdrive.navdy import policy
  _settings(tmp_path / 'd', '1', mode)
  policy.publish_started_source(1, tmp_path / 'started', FileParams(tmp_path / 'd'))
  assert (tmp_path / 'started').read_text() == told
  policy.publish_started_source(0, tmp_path / 'started', FileParams(tmp_path / 'd'))
  assert (tmp_path / 'started').read_text() == '0'


def test_a_check_while_a_write_holds_the_lock_too_long_keeps_the_previous_link(tmp_path):
  """Codex review 2026-12-11: a check that gave up on the lock read half a restore unlocked and remembered it."""
  import fcntl
  from openpilot.selfdrive.navdy import policy
  _settings(tmp_path / 'd', '1', '1')   # half a restore: input still Navdy HUD, mode already USB
  paths = {'started_path': tmp_path / 'started', 'kept_path': tmp_path / 'kept'}
  policy.publish_started_source(2, paths['started_path'])
  paths['kept_path'].write_text('phone_direct')
  lock = os.open(tmp_path / '.lock', os.O_CREAT | os.O_RDONLY, 0o775)
  try:
    fcntl.flock(lock, fcntl.LOCK_EX)
    params = FileParams(tmp_path / 'd')
    assert policy.link_policy(False, params, keep=True, previous='phone_direct', **paths) == ('phone_direct', None, '')
    assert policy.link_policy(False, params, keep=True, **paths)[0] == 'usb_only', 'no previous link: read unlocked'
    assert paths['kept_path'].read_text() == 'phone_direct', 'never kept from a read that could be half a write'
  finally:
    os.close(lock)
  assert policy.link_policy(False, FileParams(tmp_path / 'd'), keep=True, previous='phone_direct', **paths)[0] == 'usb_only'
  assert paths['kept_path'].read_text() == 'usb_only'


@pytest.mark.parametrize('started,saved,mode,told', [
  (1, '2', '0', '2'),   # the move finished between carrot_serv reading (1, 3) and this
  (1, '1', '3', '2'), (2, '1', '0', '1'), (1, '1', '0', '1'),
  (1, '0', '0', '1'), (1, '0', '3', '2'),   # network saved since: carrot_serv's own input
  (0, '2', '0', '0'),   # carrot_serv on network: network, whatever is saved now
])
def test_the_started_input_is_told_from_the_settings_as_they_are_now(tmp_path, started, saved, mode, told):
  from openpilot.selfdrive.navdy import policy
  _settings(tmp_path / 'd', saved, mode)
  policy.publish_started_source(started, tmp_path / 'started', FileParams(tmp_path / 'd'))
  assert (tmp_path / 'started').read_text() == told


@pytest.mark.parametrize('now', [('0', '0'), ('2', '0'), ('1', '3')])
def test_carrot_serv_read_on_the_old_phone_direct_setting_is_bluetooth_whatever_came_after(tmp_path, now):
  """Codex review 2026-12-11: carrot_serv read (1, 3), then the move and a network save both landed before this; the
  pair carrot_serv read itself says phone direct."""
  from openpilot.selfdrive.navdy import policy
  _settings(tmp_path / 'd', *now)
  policy.publish_started_source(1, tmp_path / 'started', FileParams(tmp_path / 'd'), mode=3)
  assert (tmp_path / 'started').read_text() == '2'


@pytest.mark.parametrize('saved,mode,pair', [
  ('1', '3', (1, 3)), ('2', '0', (2, 0)), ('0', '1', (0, 1)),
  ('x', '3', (0, 3)), ('1', 'x', (1, None)), ('7', '0', (0, 0)), (None, None, (0, 0)),
])
def test_carrot_serv_starts_with_the_pair_read_from_the_files_never_raising(tmp_path, saved, mode, pair):
  from openpilot.selfdrive.navdy import policy
  (tmp_path / 'd').mkdir()
  for key, value in (('CarrotNaviSource', saved), ('NavdyConnectionMode', mode)):
    if value is not None:
      (tmp_path / 'd' / key).write_text(value)
  assert policy.read_navigation_pair(FileParams(tmp_path / 'd')) == pair
  assert policy.read_navigation_pair(object()) == (0, None), 'not even a params without paths raises'


def test_carrot_serv_reads_the_pair_wholly_before_or_after_the_move(tmp_path):
  import fcntl
  import threading
  from openpilot.selfdrive.navdy import policy
  _settings(tmp_path / 'd', '1', '3')
  lock = os.open(tmp_path / '.lock', os.O_CREAT | os.O_RDONLY, 0o775)
  fcntl.flock(lock, fcntl.LOCK_EX)   # the move holds the lock across its two writes
  got = []
  reader = threading.Thread(target=lambda: got.append(policy.read_navigation_pair(FileParams(tmp_path / 'd'))))
  reader.start()
  time.sleep(0.05)
  (tmp_path / 'd' / 'CarrotNaviSource').write_text('2')   # half the move
  time.sleep(0.05)
  (tmp_path / 'd' / 'NavdyConnectionMode').write_text('0')
  os.close(lock)
  reader.join()
  assert got == [(2, 0)]


@pytest.mark.parametrize('value,expected', [(2, 2), (b'1', 1), ('0', 0), (None, 0), (b'x', 0), ('', 0), (b'\xff', 0)])
def test_stored_int_never_raises_on_a_damaged_value(value, expected):
  from openpilot.selfdrive.navdy.policy import stored_int
  assert stored_int(value) == expected


def test_nothing_reads_the_navigation_pair_with_the_native_get_int():
  """Codex review 2026-12-11: the native get_int ends the process on a damaged value (std::stoi, no except +)."""
  from pathlib import Path
  root = Path(__file__).resolve().parents[3]
  for path in ('selfdrive/carrot/carrot_man.py', 'selfdrive/carrot/carrot_serv.py'):
    source = (root / path).read_text()
    for key in ('CarrotNaviSource', 'NavdyConnectionMode'):
      assert f'get_int("{key}")' not in source and f"get_int('{key}')" not in source, (path, key)


def test_carrot_serv_waits_longer_than_the_bridge_for_the_lock(tmp_path):
  import fcntl
  import threading
  from openpilot.selfdrive.navdy import policy
  _settings(tmp_path / 'd', '1', '3')
  lock = os.open(tmp_path / '.lock', os.O_CREAT | os.O_RDONLY, 0o775)
  fcntl.flock(lock, fcntl.LOCK_EX)
  got = []
  reader = threading.Thread(target=lambda: got.append(policy.read_navigation_pair(FileParams(tmp_path / 'd'))))
  reader.start()
  time.sleep(0.5)   # past the bridge's quarter second: a slow move must still be read whole
  (tmp_path / 'd' / 'CarrotNaviSource').write_text('2')
  (tmp_path / 'd' / 'NavdyConnectionMode').write_text('0')
  os.close(lock)
  reader.join()
  assert got == [(2, 0)]


def test_a_system_stop_hurries_every_ambient_worker(monkeypatch, tmp_path):
  monkeypatch.setattr(bridge.SYSTEM_STOP, 'is_set', lambda: True)   # systemd's SIGTERM at a reboot
  state = run_selection(monkeypatch, tmp_path, modes=lambda now: 1 if 104 <= now < 106 else 3)
  first, second = state.ambients
  assert first.hurry and second.hurry, 'both start on their OFF and Disconnect at once and share the second'
