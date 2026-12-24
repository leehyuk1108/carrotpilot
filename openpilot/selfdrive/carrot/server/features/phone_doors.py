"""웹설정 → 도구 → 블루투스의 "근접도어 폰으로 쓰기": 가까이 오면 문을 열고 멀어지면 잠글 폰을 이 콤마에 등록한다.

등록된 폰은 차 열쇠와 같다. 웹설정은 로그인이 없어서 같은 와이파이의 누구나 열 수 있으므로, 시동을 켜고 P에 세워 둔 동안에만
등록을 받는다. 그때는 차 키를 가진 사람이 차에 있다. 원격 접속으로는 아예 닿지 않는다(remote_gate의 목록에 없다).
문을 여닫는 명령은 여기에 없다. 문은 phone_doors.monitor가 폰을 직접 확인하고 움직인다.

폰은 한 대만 쓴다. 다른 폰을 켜면 그 폰으로 바뀐다. 콤마와 짝지은 폰만 되고, 그 짝으로 암호화한 연결이 되는지와 폰 앱이 걸음을
알려 주는지까지 본 다음에 적는다. 앱이 없으면 집 안에서 신호가 튈 때도 문이 열릴 수 있어 받지 않는다.
"""
import asyncio
import json


from openpilot.selfdrive.carrot.bluetooth.model import address
from openpilot.selfdrive.carrot.phone_doors import motion, settings
from openpilot.selfdrive.carrot.phone_doors.monitor import CONNECT_NOT_READY, LINK_ERROR, secure_sample, standing

from . import bluetooth, lowcan
from .lowcan import Rejected, response

TRIES, PAUSE_S, SNAPSHOT_S = 4, 1.0, 5


async def phones(app):
  """콤마와 짝지은 폰의 주소."""
  try:
    seen = await asyncio.wait_for(app[bluetooth.CLIENT].snapshot(), SNAPSHOT_S)
  except Exception as exc:
    raise Rejected("bluetooth") from exc
  return {d["address"].upper() for d in seen["devices"] if d.get("address") and d.get("phone") and d.get("bonded")}


async def status(request):
  ctx, phone, state = lowcan.context(request.app["params"]), settings.registered(), "unregistered"
  if phone:
    state = {"received": "near", "not_seen": "away", "park_required": "driving"}.get(settings.live(), "starting")
  return response({"ok": True, **ctx, "board": lowcan.saved_key() is not None, "parked": standing(), "address": phone, "state": state})


async def prove(phone):
  """이 폰이 지금 곁에 있고, 짝지은 그 폰이 맞고, 앱이 답하는가."""
  value = LINK_ERROR
  for attempt in range(TRIES):
    if attempt:
      await asyncio.sleep(PAUSE_S)
    value = await secure_sample(phone, standing)
    if type(value) is int:
      break
    if not standing():
      raise Rejected("ignition")
  else:
    raise Rejected("unreachable" if value is None or value is CONNECT_NOT_READY else "insecure")
  for attempt in range(TRIES):
    if attempt:
      await asyncio.sleep(PAUSE_S)
    levels = await motion.ask(phone)
    if levels:
      return
  raise Rejected("app")


async def mutate(request):
  bluetooth.guard(request, stationary=False)
  app, operation = request.app, request.match_info["operation"]
  if request.content_length is None or request.content_length > 1024:
    return response({"ok": False, "error": "invalid"}, 400)
  try:
    body = json.loads(await request.read())
    if not isinstance(body, dict):
      raise ValueError
    if operation == "forget":   # 열쇠를 거두는 일은 언제든 된다
      settings.forget()
      return response({"ok": True})
    if not lowcan.context(app["params"])["supported"]:
      raise Rejected("unsupported")
    if lowcan.saved_key() is None:
      raise Rejected("board")
    phone, before = address(body.get("address")), settings.registered()
    if phone == before:   # 다시 적으면 앱에서 고른 감도가 처음으로 돌아간다
      return response({"ok": True})
    if not standing():
      raise Rejected("ignition")
    if app[bluetooth.LOCK].locked():
      raise Rejected("busy")
    async with app[bluetooth.LOCK]:
      if phone not in await phones(app):
        raise Rejected("expired")
      await prove(phone)
      if not standing() or settings.registered() != before:
        raise Rejected("changed")
      settings.register(phone)
      return response({"ok": True})
  except (ValueError, TypeError):
    return response({"ok": False, "error": "invalid"}, 400)
  except Rejected as exc:
    return response({"ok": False, "error": str(exc)}, 409)
  except OSError:
    return response({"ok": False, "error": "storage"}, 500)


def register(app):
  app.router.add_get("/api/phone-doors", status)
  app.router.add_post("/api/phone-doors/{operation:register|forget}", mutate)
