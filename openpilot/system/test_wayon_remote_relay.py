import base64
from collections import deque
import json
import queue
import socket
import threading
import time
from contextlib import suppress
from types import SimpleNamespace

import pytest
from websocket import ABNF, WebSocketTimeoutException

from openpilot.system import wayon_remote_relay as relay


@pytest.fixture(autouse=True)
def ambient_wake_file(monkeypatch, tmp_path):
  from openpilot.system.wayon_ambient_delivery import notify_ambient_command
  monkeypatch.setattr(relay, "notify_ambient_command", lambda: notify_ambient_command(tmp_path / "wake"))


def test_ambient_notification_and_reconnect_wake_uploader(monkeypatch):
  wakes = []
  monkeypatch.setattr(relay, "notify_ambient_command", lambda: wakes.append(True))
  websocket = FakeWebSocket([
    (ABNF.OPCODE_TEXT, relay.AMBIENT_NOTIFY_MESSAGE),
    (ABNF.OPCODE_CLOSE, b""),
  ])
  relay.RelayChannel("ssh", "https://wayon.test", "token").relay_connected(websocket)
  assert len(wakes) == 2


def test_vehicle_command_goes_to_the_board_owner_once_and_only_on_the_ssh_channel(monkeypatch):
  order = {"id": "00000000-0000-4000-8000-000000000001", "command": "DOOR_LOCK"}
  text = "wayon-vehicle-command-v1." + base64.urlsafe_b64encode(json.dumps(order).encode()).decode().rstrip("=")
  given = []
  monkeypatch.setattr(relay.b1_remote, "hand_over", lambda *a: given.append(a) or False)   # nobody there: carry on
  for kind in ("ssh", "live"):
    websocket = FakeWebSocket([
      (ABNF.OPCODE_TEXT, text.encode()),
      (ABNF.OPCODE_TEXT, b"wayon-vehicle-command-v1.broken"),
      (ABNF.OPCODE_CLOSE, b""),
    ])
    relay.RelayChannel(kind, "https://wayon.test", "token").relay_connected(websocket)
  assert given == [("DOOR_LOCK", order["id"])]


class FakeWebSocket:
  def __init__(self, events):
    self.events = deque(events)
    self.timeout = None
    self.pings = []

  def settimeout(self, timeout):
    self.timeout = timeout

  def recv_data(self, control_frame=False):
    event = self.events.popleft()
    if isinstance(event, Exception):
      raise event
    return event

  def ping(self, payload):
    self.pings.append(payload)


class FakeParams:
  def __init__(self, keys=""):
    self.values = {"GithubSshKeys": keys} if keys else {}

  def get(self, key):
    return self.values.get(key)

  def put(self, key, value, block=False):
    self.values[key] = value

  def remove(self, key):
    self.values.pop(key, None)


class FakeTimer:
  instances = []

  def __init__(self, delay, callback, args=()):
    self.delay = delay
    self.callback = callback
    self.args = args
    self.daemon = False
    self.started = False
    self.__class__.instances.append(self)

  def start(self):
    self.started = True

  def fire(self):
    self.callback(*self.args)


def authorization_command(public_key, authorization_id="0123456789abcdef0123456789abcdef", ttl=90):
  payload = json.dumps({
    "publicKey": public_key,
    "authorizationId": authorization_id,
    "ttlSeconds": ttl,
  }).encode()
  encoded = base64.urlsafe_b64encode(payload).decode().rstrip("=")
  return relay.SSH_AUTHORIZE_PREFIX + encoded


def test_idle_timeout_keeps_relay_connected_until_pong():
  websocket = FakeWebSocket([
    WebSocketTimeoutException("idle"),
    (ABNF.OPCODE_PONG, b"wayon-ssh"),
    (ABNF.OPCODE_CLOSE, b""),
  ])

  relay.RelayChannel("ssh", "https://wayon.test", "token").relay_connected(websocket)

  assert websocket.timeout == relay.HEARTBEAT_INTERVAL_SECONDS
  assert websocket.pings == [b"wayon-ssh"]


def test_idle_relay_does_not_reconnect_without_an_io_failure():
  websocket = FakeWebSocket([
    WebSocketTimeoutException("idle"),
    WebSocketTimeoutException("idle"),
    (ABNF.OPCODE_CLOSE, b""),
  ])

  relay.RelayChannel("live", "https://wayon.test", "token").relay_connected(websocket)

  assert websocket.pings == [b"wayon-live", b"wayon-live"]


def test_failed_heartbeat_reconnects_relay():
  websocket = FakeWebSocket([WebSocketTimeoutException("idle")])

  def fail_ping(payload):
    raise OSError("network down")

  websocket.ping = fail_ping

  with pytest.raises(OSError):
    relay.RelayChannel("ssh", "https://wayon.test", "token").relay_connected(websocket)


def test_only_an_address_the_comma_no_longer_has_is_gone():
  with socket.create_server(("127.0.0.1", 0)) as server, socket.create_connection(server.getsockname()) as link:
    assert not relay.address_gone(link)
  assert not relay.address_gone(link)                                       # closed: nothing to say about its network
  for family, address in ((socket.AF_INET, ("192.0.2.7", 50000)), (socket.AF_INET6, ("2001:db8::7", 50000, 0, 0))):
    assert relay.address_gone(SimpleNamespace(family=family, getsockname=lambda address=address: address))


def test_a_connection_whose_network_went_away_is_made_again_at_once(monkeypatch):
  """A real socket: the reader sits in recv() and nothing arrives, as after the comma went from Wi-Fi to LTE."""
  import hashlib
  accepted, ended = queue.Queue(), []
  gone = threading.Event()

  def serve(server):
    while True:
      try:
        link, _ = server.accept()
      except OSError:
        return
      head = b""
      while b"\r\n\r\n" not in head:
        head += link.recv(4096)
      key = next(line.split(b": ")[1] for line in head.split(b"\r\n") if line.lower().startswith(b"sec-websocket-key"))
      digest = base64.b64encode(hashlib.sha1(key + b"258EAFA5-E914-47DA-95CA-C5AB0DC85B11").digest())
      link.sendall(b"HTTP/1.1 101 x\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Accept: " + digest + b"\r\n\r\n")
      accepted.put(link)

  class Stop(BaseException):
    pass

  def sleep(_seconds):
    ended.append(time.monotonic())
    gone.clear()
    if len(ended) == 2:
      raise Stop

  monkeypatch.setattr(relay, "LINK_CHECK_SECONDS", .05)
  monkeypatch.setattr(relay, "address_gone", lambda _sock: gone.is_set())
  monkeypatch.setattr(relay, "time", SimpleNamespace(sleep=sleep))
  with socket.create_server(("127.0.0.1", 0)) as server:
    threading.Thread(target=serve, args=(server,), daemon=True).start()
    channel = relay.RelayChannel("ssh", f"http://127.0.0.1:{server.getsockname()[1]}", "token")

    def run():
      with suppress(Stop):
        channel.run()

    thread = threading.Thread(target=run, daemon=True)
    thread.start()
    first = accepted.get(timeout=5)
    time.sleep(.3)
    assert not ended                                                        # a quiet connection is left alone
    lost = time.monotonic()
    gone.set()
    second = accepted.get(timeout=5)
    assert ended[0] - lost < 1
    second.close()                                                          # an ordinary end still connects again
    thread.join(5)
    assert not thread.is_alive() and len(ended) == 2
    first.close()
  assert not [t for t in threading.enumerate() if t.name == "wayon-ssh-link" and not t.join(1) and t.is_alive()]


def test_wayon_session_key_is_added_then_removed_without_touching_user_key():
  FakeTimer.instances.clear()
  user_key = f"ssh-ed25519 {base64.b64encode(bytes(range(48))).decode()} owner"
  session_key = f"ssh-rsa {base64.b64encode(bytes(range(96))).decode()} hylink-android"
  params = FakeParams(user_key + "\n")
  authorizer = relay.TemporarySshAuthorizer(params, FakeTimer)

  assert authorizer.authorize(authorization_command(session_key))
  lines = params.values["GithubSshKeys"].splitlines()
  assert lines[0] == user_key
  assert lines[1].endswith("wayon-session-0123456789abcdef0123456789abcdef")
  assert FakeTimer.instances[0].delay == 90
  assert FakeTimer.instances[0].daemon
  assert FakeTimer.instances[0].started

  FakeTimer.instances[0].fire()
  assert params.values["GithubSshKeys"].splitlines() == [user_key]


@pytest.mark.parametrize("command", [
  "wayon-ssh-authorize-v1.invalid",
  authorization_command("ssh-rsa not-base64"),
  authorization_command(f"ssh-rsa {base64.b64encode(bytes(range(96))).decode()}", ttl=121),
])
def test_invalid_wayon_session_key_is_rejected(command):
  params = FakeParams()
  assert not relay.TemporarySshAuthorizer(params, FakeTimer).authorize(command)
  assert "GithubSshKeys" not in params.values


def test_relay_installs_authorization_before_opening_local(monkeypatch):
  session_key = f"ssh-rsa {base64.b64encode(bytes(range(96))).decode()} hylink-android"
  params = FakeParams()
  authorizer = relay.TemporarySshAuthorizer(params, FakeTimer)
  opened = []
  websocket = FakeWebSocket([
    (ABNF.OPCODE_TEXT, authorization_command(session_key).encode()),
    (ABNF.OPCODE_TEXT, b"wayon-peer-open"),
    (ABNF.OPCODE_CLOSE, b""),
  ])
  channel = relay.RelayChannel("ssh", "https://wayon.test", "token", authorizer, allow_ssh=True)
  monkeypatch.setattr(channel, "open_local", lambda ws: opened.append(ws))

  channel.relay_connected(websocket)

  assert "wayon-session-" in params.values["GithubSshKeys"]
  assert opened == [websocket]


def test_viewer_relay_cannot_enable_or_authorize_ssh(monkeypatch):
  params = FakeParams()
  authorizer = relay.TemporarySshAuthorizer(params, FakeTimer)
  key = f"ssh-rsa {base64.b64encode(bytes(range(96))).decode()} viewer"
  ws = FakeWebSocket([(ABNF.OPCODE_TEXT, authorization_command(key).encode()),
                     (ABNF.OPCODE_TEXT, b"wayon-peer-open"), (ABNF.OPCODE_CLOSE, b"")])
  def forbidden(*args, **kwargs):
    raise AssertionError("viewer attempted SSH side effect")
  monkeypatch.setattr(relay.subprocess, "run", forbidden)
  monkeypatch.setattr(relay.socket, "create_connection", forbidden)
  channel = relay.RelayChannel("ssh", "https://wayon.test", "token", authorizer)
  channel.relay_connected(ws)
  assert not params.values
  assert channel.local is None


def test_old_forwarder_does_not_close_replacement_session():
  channel = relay.RelayChannel("live", "https://wayon.test", "token")
  old, peer = socket.socketpair()
  new, other = socket.socketpair()
  try:
    channel.local = new
    channel.close_local(expected=old)
    assert channel.local is new
    other.sendall(b"x")
    assert new.recv(1) == b"x"
  finally:
    channel.close_local()
    old.close()
    peer.close()
    other.close()


class ClosingWebSocket:
  def __init__(self):
    self.closed = []
    self.sent = []

  def send(self, data, opcode):
    self.sent.append(data)

  def close(self, **kwargs):
    self.closed.append(kwargs)


@pytest.fixture
def delayed_forwarders(monkeypatch):
  forwarders = []
  class DelayedThread:
    def __init__(self, target, **kwargs):
      forwarders.append(target)
    def start(self):
      pass
  monkeypatch.setattr(relay.threading, "Thread", DelayedThread)
  return forwarders


def test_local_eof_closes_live_cloud_session_and_rejects_late_peer_open(monkeypatch, delayed_forwarders):
  channel = relay.RelayChannel("live", "https://wayon.test", "token")
  websocket = ClosingWebSocket()
  local, peer = socket.socketpair()
  monkeypatch.setattr(relay.socket, "create_connection", lambda *a, **kw: local)
  channel.open_local(websocket)
  peer.sendall(b"WLV1-test")
  peer.close()
  delayed_forwarders[0]()
  assert websocket.sent == [b"WLV1-test"]
  assert websocket.closed == [{"timeout": 1}]
  assert channel.local is None
  replacement, other = socket.socketpair()
  monkeypatch.setattr(relay.socket, "create_connection", lambda *a, **kw: replacement)
  try:
    with pytest.raises(relay.WebSocketException, match="session ended"):
      channel.open_local(websocket)
    assert replacement.fileno() == -1
    fresh = ClosingWebSocket()
    next_local, next_peer = socket.socketpair()
    monkeypatch.setattr(relay.socket, "create_connection", lambda *a, **kw: next_local)
    channel.open_local(fresh)
    assert channel.local is next_local
    channel.close_local()
    next_peer.close()
    delayed_forwarders[-1]()
    assert not fresh.closed
  finally:
    other.close()


def test_ten_replacements_and_explicit_close_never_retire_new_session(monkeypatch, delayed_forwarders):
  channel = relay.RelayChannel("live", "https://wayon.test", "token")
  websocket = ClosingWebSocket()
  peers = []
  try:
    for _ in range(10):
      local, peer = socket.socketpair()
      peers.append(peer)
      monkeypatch.setattr(relay.socket, "create_connection", lambda *a, **kw: local)
      channel.open_local(websocket)
      if len(delayed_forwarders) > 1:
        delayed_forwarders[-2]()
      assert channel.local is local
      assert channel.retiring_websocket is None
      assert not websocket.closed
    channel.close_local()
    delayed_forwarders[-1]()
    assert not websocket.closed
  finally:
    channel.close_local()
    for peer in peers:
      peer.close()
