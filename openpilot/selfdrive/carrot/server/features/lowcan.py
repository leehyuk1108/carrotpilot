"""당근웹 설정 → 외부 연결 기기: Carrot-B1 보드(차의 저속 CAN에 물린 ESP32)를 이 콤마에 등록하고 상태를 보여 준다.

로컬 접속에서, GM 차에서만 바꿀 수 있다. 차 문이나 시동 명령은 여기에 두지 않는다. 당근웹은 로그인이 없어서 같은 와이파이의
누구나 열 수 있기 때문이다. 같은 까닭으로 보드의 등록 창을 여는 명령도 두지 않는다(맥 앱 Carrot CAN에서 연다).

보드는 b1_alerts가 쥐고 있고, 그 프로그램은 키 파일이 있을 때만 돈다. 그래서 등록은 키가 없을 때만 한다.
해제하면 키를 key.last로 옮겨 둔다. 보드는 그 키를 계속 기억하므로 같은 보드는 등록 창 없이 다시 붙일 수 있다.

보드 펌웨어는 콤마 저장소에 같이 들어 있고 b1_alerts가 세워 둔 동안 저절로 올린다(b1_update). 여기서는 어디까지 됐는지 보여 주고
지금 하라고 부탁만 한다. 화면에서 파일을 받지는 않는다.
"""
import asyncio
from contextlib import suppress
import json
import os
import time
import uuid

from aiohttp import web

from openpilot.selfdrive.carrot import b1_alerts as b1
from openpilot.selfdrive.carrot import obd_control as oc
from openpilot.selfdrive.carrot.b1_can import Board
from openpilot.selfdrive.carrot.b1_remote import SOCKET
from openpilot.selfdrive.carrot.bluetooth.model import atomic_json, read_json

from . import bluetooth

SCAN_S, RESULT_TTL, REGISTER_S, ANSWER_S = 8, 90, 80, 20   # 화면은 90초까지 기다린다
FOUND = web.AppKey("lowcan_found", dict)
TESTING = web.AppKey("lowcan_testing", asyncio.Lock)
LAMPS_S = oc.CHECK_WAIT_S + oc.CHECK_MAX_S + 5   # 바깥 등의 답을 기다리는 시간


class Rejected(Exception):
  pass


def saved_key(name="key"):
  try:
    key = bytes.fromhex((b1.HOME / name).read_text().strip())
    return key if len(key) == 32 else None
  except (OSError, ValueError):
    return None


def save_key(key, name="key"):
  b1.HOME.mkdir(parents=True, exist_ok=True)
  fd = os.open(b1.HOME / (name + ".new"), os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
  with os.fdopen(fd, "w") as f:
    f.write(key.hex())
    f.flush()
    os.fsync(f.fileno())
  os.replace(b1.HOME / (name + ".new"), b1.HOME / name)


def context(params):
  bt, supported, onroad, engaged = bluetooth.runtime(), False, False, False
  if params is not None:
    model = params.get("CarName")
    supported = oc.is_gm(model.decode("utf-8", errors="replace") if isinstance(model, bytes) else model)
    onroad, engaged = params.get_bool("IsOnroad"), params.get_bool("IsEngaged")
  return {"supported": supported, "started": onroad, "stationary": not onroad or (bt["stationary"] and not engaged)}


def board_state():
  """b1_alerts가 알린 것. 오래된 소식은 버린다. 쉬는 동안에는 새로 쓰지 않으므로 그만큼 더 믿는다."""
  told = read_json(b1.STATUS, {})
  told = told if isinstance(told, dict) else {}
  age = time.monotonic() - told["mono"] if type(told.get("mono")) in (int, float) else -1
  state = told.get("state")
  if state not in ("connected", "searching", "wrong key", "resting", "old firmware"):
    return "starting", {}
  if not 0 <= age < (6 if state in ("connected", "searching") else b1.PARKED_PAUSE_S + 10):
    return "starting", {}
  return state.replace(" ", "_"), told


def response(data, status=200):
  return web.json_response(data, status=status, headers={"Cache-Control": "no-store"})


async def status(request):
  registered, state, told = saved_key() is not None, "unregistered", {}
  if registered:
    state, told = board_state()
  ctx = context(request.app["params"])
  if not ctx["supported"]:
    state = "unsupported"
  return response({"ok": True, **ctx, "registered": registered, "state": state, "firmware": told.get("firmware"),
                   "latest": told.get("latest"), "update": told.get("update"),
                   "address": (told.get("address") or b1.saved_address(b1.HOME)) if registered else None})


async def answers(key, address):
  """그 키로 붙어 본다. 보드의 펌웨어 이름, 보드가 키를 모르면 None."""
  result = asyncio.get_running_loop().create_future()

  def say(value):
    if not result.done():
      result.set_result(value)
  board = Board(key, on_status=lambda s: say(s.firmware), on_state=lambda s: say(None) if s == "wrong key" else None,
                stream=False, address=address)
  task = asyncio.create_task(board.run())
  try:
    return await asyncio.wait_for(result, ANSWER_S)
  finally:
    task.cancel()
    with suppress(asyncio.CancelledError, Exception):
      await task


async def register_board(address):
  """등록하고 펌웨어 이름을 돌려준다. 키는 보드가 그 키로 답한 뒤에만 저장한다."""
  lock = b1.Lock(b1.HOME)
  b1.HOME.mkdir(parents=True, exist_ok=True)
  for _ in range(10):   # 막 해제했으면 b1_alerts가 보드를 놓는 중이다
    if lock.take():
      break
    await asyncio.sleep(1)
  else:
    raise Rejected("busy")
  try:
    async with asyncio.timeout(REGISTER_S - 10):
      key = saved_key("key.last")
      firmware = await answers(key, address) if key else None
      if firmware is None:
        key = await Board(b"", address=address).enroll()
        # 보드가 이미 새 키로 바꿨는데 확인만 놓칠 수 있다. 다음 시도가 이 키부터 써 보게 남긴다.
        save_key(key, "key.last")
        firmware = await answers(key, address)
      if firmware is None:
        raise Rejected("closed")
      atomic_json(b1.HOME / "board.json", {"address": address})
      save_key(key)
      return firmware
  except (TimeoutError, asyncio.TimeoutError, ConnectionError) as exc:
    raise Rejected("unreachable") from exc
  except OSError:
    raise
  except Rejected:
    raise
  except Exception as exc:   # BlueZ가 짝짓기나 쓰기를 거절했다
    raise Rejected("unreachable") from exc
  finally:
    lock.free()


def forget():
  os.replace(b1.HOME / "key", b1.HOME / "key.last")
  (b1.HOME / "board.json").unlink(missing_ok=True)


async def ask(message, wait=6):
  """b1_alerts에 부탁하고 한 단어 답을 받는다."""
  try:
    async with asyncio.timeout(wait):
      reader, writer = await asyncio.open_unix_connection(SOCKET)
      try:
        writer.write((json.dumps(message) + "\n").encode())
        await writer.drain()
        return json.loads(await reader.readline())["answer"]
      finally:
        writer.close()
  except (OSError, TimeoutError, ValueError, KeyError, TypeError):
    return "offline"


async def lamps(ident):
  """obd_control이 바깥 등 시험을 어떻게 끝냈는지."""
  until = time.monotonic() + LAMPS_S
  while time.monotonic() < until:
    told = read_json(oc.CHECK_RESULT_PATH, {})
    if isinstance(told, dict) and told.get("id") == ident:
      return told.get("state")
    await asyncio.sleep(.1)
  return "failed"


async def signal_test(params, side):
  """바깥 깜빡이(OBD 동글)와 계기판(보드)을 함께 켜 본다. 둘 다 됐으면 돌아오고, 아니면 어디가 안 됐는지 던진다."""
  if side not in oc.SIDE_BITS:
    raise Rejected("invalid")
  if not params.get_bool("IsOnroad"):
    raise Rejected("ignition")
  if not oc.control_on(params):
    raise Rejected("obd_off")
  if oc.saved_address(oc.ADDRESS_PATH) is None:
    raise Rejected("obd_unregistered")
  ident = uuid.uuid4().hex
  cluster = asyncio.create_task(ask({"ask": "signal", "side": side}, LAMPS_S + 6))
  try:
    await asyncio.sleep(.2)   # b1_alerts가 먼저 지켜보기 시작하게
    atomic_json(oc.CHECK_PATH, {"id": ident, "side": side, "at": time.monotonic()})
    outside = await lamps(ident)
    if outside != "ok":
      raise Rejected(outside if outside in ("ignition", "obd_off", "unsupported", "not_parked", "driver", "no_dongle") else
                     "lamps_busy" if outside == "busy" else "lamps_failed")
    try:
      inside = await asyncio.wait_for(cluster, 5)
    except (asyncio.TimeoutError, TimeoutError):
      inside = "failed"
    if inside != "ok":
      raise Rejected("cluster_" + (inside if inside in ("offline", "old") else "failed"))
  finally:
    cluster.cancel()
    for path in (oc.CHECK_PATH, oc.CHECK_RESULT_PATH):
      with suppress(OSError):
        os.unlink(path)


async def mutate(request):
  bluetooth.guard(request, stationary=False)
  app, operation = request.app, request.match_info["operation"]
  if request.content_length is None or request.content_length > 1024:
    return response({"ok": False, "error": "invalid"}, 400)
  try:
    body = json.loads(await request.read())
    if not isinstance(body, dict):
      raise ValueError
    ctx = context(app["params"])
    if not ctx["supported"]:
      raise Rejected("unsupported")
    if operation in ("find", "signal", "update"):
      if saved_key() is None:
        raise Rejected("changed")
      if operation == "update":
        if (answer := await ask({"ask": "update"})) != "ok":
          raise Rejected(answer if answer in ("offline", "latest", "driving", "busy") else "offline")
        return response({"ok": True})
      if operation == "find":
        if await ask({"ask": "find"}) != "ok":
          raise Rejected("offline")
        return response({"ok": True})
      if app[TESTING].locked():
        raise Rejected("lamps_busy")
      async with app[TESTING]:
        await signal_test(app["params"], body.get("side"))
      return response({"ok": True})
    if not ctx["stationary"]:
      raise Rejected("stationary")
    if (saved_key() is not None) != (operation == "forget"):
      raise Rejected("changed")
    if operation == "forget":
      forget()
      return response({"ok": True})
    if app[bluetooth.LOCK].locked():
      raise Rejected("busy")
    async with app[bluetooth.LOCK]:
      found = app[FOUND]
      if operation == "scan":
        found.clear()
        try:
          devices = await asyncio.wait_for(Board(b"").look(SCAN_S), SCAN_S + 10)
        except Exception as exc:
          raise Rejected("bluetooth") from exc
        found.update({d["address"]: time.monotonic() + RESULT_TTL for d in devices})
        return response({"ok": True, "devices": devices})
      address = body.get("address")
      if not isinstance(address, str) or time.monotonic() >= found.get(address, 0):
        raise Rejected("expired")
      firmware = await register_board(address)
      found.clear()
      return response({"ok": True, "firmware": firmware, "old": not b1.new_enough(firmware)})
  except (ValueError, TypeError):
    return response({"ok": False, "error": "invalid"}, 400)
  except Rejected as exc:
    return response({"ok": False, "error": str(exc)}, 409)
  except OSError:
    return response({"ok": False, "error": "storage"}, 500)


def register(app):
  app[FOUND] = {}
  app[TESTING] = asyncio.Lock()
  app.router.add_get("/api/lowcan/board", status)
  app.router.add_post("/api/lowcan/board/{operation:scan|register|forget|find|signal|update}", mutate)
