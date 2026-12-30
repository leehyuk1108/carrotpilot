"""USB Orin V3 model choices. No Jetlink, GPU or network imports in the web server.

Catalog from ssikssik/ssikssik-jetson@25132c858564ec0ea91409ad7f0582acbb7db1d4,
models.json, plus two. "Springbok NOO v8" is the r2 file of ssikssik/ssikssik-pilot@a928fd0eb68192d1a2baf641e21e0eb8f78e1bd4.
"Impala (12/17)" is from comma's own published models: the last Impala they put out as an ONNX. The
Impala merged into openpilot (7b28765f) has other output heads and exists only compiled for an eGPU.
The browser cannot submit a URL or a path.
"export": the path in comma's own published models. A file is downloaded from the
private mirror, from comma or from our own published files, never from another person's server.
"server" rows are not published by comma, so only the private mirror has them, and our own published
files ("release") for the navigation models: most commas cannot reach the mirror.
"unavailable" rows have no file anywhere (2026-12-23). Both still work on a Jetson
that already has the engine.
"""
from contextlib import contextmanager
import json
import os
from pathlib import Path
import re
import secrets
import tempfile
import time

from openpilot.common import jetlink_status

ROOT = Path('/data/models/hl-jetlink-v3')
FILES = Path('/data/media/0/models/hl-jetlink-v3')  # what was downloaded
WORK = Path('/dev/shm/hl-jetson-models.json')  # what the builder does now (modeld/jetlink/builder.py)
RENEW = Path('/dev/shm/hl-jetson-renew.json')
MIRROR = Path('/data/hl-jetson/v3/mirror')
MODELS = {m['sha']: m for m in json.loads(Path(__file__).with_suffix('.json').read_text())}


def compatible(peer, mode='usb'):
  if not isinstance(peer, dict) or mode not in ('usb', 'host'):
    return False
  version = peer.get('ssikssik_n16', peer.get('ssik_n16'))
  return (type(version) is int and version == 1 and type(peer.get('protocol')) is int and peer['protocol'] == 3
          and peer.get('carrot_host') in (None, 'jetson') and 'carrot_n16_overlay' not in peer
          and peer.get('backend') == 'trt' and isinstance(peer.get('device'), str) and 'orin' in peer['device'].lower()
          and 'loaded' in peer)


def parked():
  from openpilot.system.manager.parked import read_state, WEB_STALE_S
  state = read_state(max_age=WEB_STALE_S)
  return bool(state and state.get('allowed') is True and not state.get('compile_now')
              and (state.get('parked') is True or (state.get('started') is False and state.get('ignition') is False)))


def compiling():
  """The manager has stopped the models to compile one, or does not say."""
  from openpilot.system.manager.parked import read_state, WEB_STALE_S
  state = read_state(max_age=WEB_STALE_S)
  return state is None or bool(state.get('compile_now'))


def at_hand(sha, there=None):
  """May the Jetson change to this model now: in park, or also in a drive to one that it only has to load. The internal model drives
  meanwhile, and modeld lets go of the present one only once openpilot can no longer engage (modeld.LiveSwitch). there: what the Jetson
  is known to have, held() if nobody else knows."""
  return parked() or (sha in (held() if there is None else there) and not compiling())


def ignition_off():
  """True with the ignition off, None if the manager does not know or does not say, or no panda says so now."""
  from openpilot.system.manager.parked import read_state, WEB_STALE_S
  state = read_state(max_age=WEB_STALE_S)
  if state is None:
    return None
  off = state.get('started') is False and state.get('ignition') is False
  return None if off and not (state.get('allowed') is True and state.get('ignition_heard') is True) else off


def read(slot):
  try:
    value = json.loads((ROOT / slot).read_text())
    if (isinstance(value, dict) and isinstance(value.get('id'), str) and re.fullmatch('[0-9a-f]{32}', value['id'])
        and isinstance(value.get('sha'), str) and value['sha'] in MODELS):
      return value
  except (OSError, ValueError):
    pass
  return None


def _json(path):
  try:
    value = json.loads(path.read_text())
    return value if isinstance(value, dict) else {}
  except (OSError, ValueError):
    return {}


def save(slot, value):
  ROOT.mkdir(parents=True, exist_ok=True)
  with tempfile.NamedTemporaryFile('w', dir=ROOT, delete=False) as f:
    try:
      json.dump(value, f)
      f.flush()
      os.fsync(f.fileno())
      os.replace(f.name, ROOT / slot)
    finally:
      Path(f.name).unlink(missing_ok=True)


@contextmanager
def _queue_lock():
  import fcntl
  ROOT.mkdir(parents=True, exist_ok=True)
  with (ROOT / 'queue.lock').open('a') as f:
    fcntl.flock(f, fcntl.LOCK_EX)
    yield


def schedule(sha):
  """The model that is in use takes back what was chosen instead of it: nothing has to change then."""
  if sha is not None and not (isinstance(sha, str) and sha in MODELS):
    raise ValueError('Unknown Jetson model')
  link = jetlink_status._snapshot()[2]
  with _queue_lock():
    approved = read('approved')
    if sha is None:
      (ROOT / 'requested').unlink(missing_ok=True)
    elif approved and approved['sha'] == sha and link.get('state') == 'ready' and link.get('sha256') == sha:
      save('requested', {'id': approved['id'], 'sha': sha})
    else:
      save('requested', {'id': secrets.token_hex(16), 'sha': sha})


def approve(request, fingerprint, there=None):
  # A cancellation or a newer choice wins even at the end of warm-up.
  with _queue_lock():
    if request != read('requested') or not at_hand(request['sha'], there):
      return False
    save('approved', {**request, 'contract': fingerprint})
    return True


def ahead():
  """Models to have ready on the Jetson before they are chosen, in order: {sha: the step that failed, or ''}."""
  return {sha: str(stage) for sha, stage in _json(ROOT / 'ahead').items() if sha in MODELS}


def set_ahead(sha, stage=''):
  """stage: None takes it off the list. A model on the list keeps its place."""
  if sha not in MODELS:
    raise ValueError('Unknown Jetson model')
  with _queue_lock():
    rows = ahead()
    if stage is None:
      rows.pop(sha, None)
    else:
      rows[sha] = stage
    if rows:
      save('ahead', rows)
    else:
      (ROOT / 'ahead').unlink(missing_ok=True)


def work():
  """What the builder does now. It says so every second."""
  value = _json(WORK)
  updated = value.get('updated')
  return value if type(updated) in (int, float) and 0 <= time.monotonic() - updated < 5 and value.get('sha') in MODELS else {}


def connected():
  """A V3 Jetson is on the cable and its model server answers."""
  _, _, link, _ = jetlink_status._snapshot()
  return link.get('state') in ('loading', 'ready') and compatible(link.get('peer'), link.get('transport'))


def held():
  """Engines on the Jetson that was connected last. Changing to one of them takes seconds."""
  shas = _json(ROOT / 'held').get('shas')
  return [sha for sha in shas if isinstance(sha, str) and sha in MODELS] if isinstance(shas, list) else []


def set_held(shas, more=False):
  """The server lists them whenever it connects. The builder adds one more."""
  with _queue_lock():
    before = held()
    after = [sha for sha in dict.fromkeys([*(before if more else []), *shas]) if isinstance(sha, str) and sha in MODELS]
    if after != before:
      save('held', {'shas': after})


def renewals():
  """Engines on the Jetson that cannot forget a lane change, because they are from before 2026-12-30 or its server built them itself:
  {sha: what came of building it anew, '' before that}. jetlinkd finds out with each one that it loads, so nothing keeps this for longer
  than the comma runs."""
  return {sha: str(stage) for sha, stage in _json(RENEW).items() if sha in MODELS}


def set_renewal(sha, stage):
  """stage: None takes it off the list."""
  with _queue_lock():
    rows = renewals()
    if rows.get(sha) != stage:
      rows.pop(sha, None)
      temporary = RENEW.with_suffix('.tmp')
      temporary.write_text(json.dumps({**rows, **({} if stage is None else {sha: stage})}))
      temporary.replace(RENEW)


def forgetting_wanted():
  """Whether the driver has turned on what turns a lane change back: LaneChangeBsmAbort, or AutoTurnControl 4 before posts."""
  from openpilot.common.params import Params, UnknownKeyName
  try:
    params = Params()
    return params.get_bool('LaneChangeBsmAbort') or params.get_int('AutoTurnControl') == 4
  except UnknownKeyName:  # until the comma has restarted after an update
    return False


def jobs():
  """(model, request) of everything that the Jetson lacks: the driver's choice first, then the list, whose request is None. And then
  the engines that it has, but from before."""
  there, request = held(), selection()[1]
  rows = [(request['sha'], request)] if request else []
  rows += [(sha, None) for sha, stage in ahead().items() if not stage and not (request and request['sha'] == sha)]
  rows = [row for row in rows if row[0] not in there]
  old = [(sha, None) for sha, stage in renewals().items() if not stage and sha in there]
  return rows + old if old and forgetting_wanted() else rows


def next_job(later=()):
  """The first one with something to do now: to download it, or in park to build it. Only a connected Jetson can say that it
  lacks the choice, so nothing is downloaded for it before that. later: those of the list that others go before."""
  online, there = connected(), held()
  near = online and parked()
  for sha, request in jobs():
    if request is None and sha in later:
      continue
    if near if sha in there or (FILES / (sha + '.onnx')).is_file() else (online or request is None):
      return sha, request
  return None, None


def builder_wanted():
  """Asked by the manager twice a second. A download for a Jetson that went off is still finished."""
  if next_job()[0]:
    return True
  now = work()
  return now.get('stage') in ('download', 'mirror') and any(sha == now['sha'] for sha, _ in jobs())


@contextmanager
def download_lock(check):
  """One download at a time, jetlinkd's or the builder's. What an interrupted one left is removed."""
  import fcntl
  import shutil
  FILES.mkdir(parents=True, exist_ok=True)
  with (FILES / '.lock').open('a') as f:
    while True:
      try:
        fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
        break
      except BlockingIOError:
        check()
        time.sleep(.5)
    for left in FILES.glob('tmp*'):
      if left.is_dir():
        shutil.rmtree(left, ignore_errors=True)
    yield


def selection():
  request, approved = read('requested'), read('approved')
  if not request or (approved and request['id'] == approved['id'] and request['sha'] == approved['sha']):
    return approved, None, None
  failed = read('failed')
  if failed and failed['id'] == request['id']:
    return approved, None, failed
  return approved, request, None


def missing(model):
  """No file to download: it is gone, or only the private mirror has it and this comma is not enrolled there."""
  return bool(model.get('unavailable') or (model.get('server') and not model.get('release') and not MIRROR.is_file()))


def obtainable(sha):
  """False for a model without a file to download, unless the Jetson still has its engine."""
  return not missing(MODELS.get(sha, {})) or sha in held()


def web_status():
  approved, pending, failed = selection()
  _, _, link, model = jetlink_status._snapshot()
  v3 = link.get('state') in ('loading', 'ready') and compatible(link.get('peer'), link.get('transport'))
  napping = (link.get('preparation') or {}).get('stage') in ('nap', 'wake')  # A request wakes it (jetson_nap.py).
  ready = link.get('sha256') if v3 and link.get('state') == 'ready' else None
  active = ready if ready and model.get('active') is True and model.get('sha256') == ready else None
  setup = link.get('preparation') if v3 and link.get('state') == 'loading' else None
  # A warm engine can already be resident while the comma still needs its
  # first choice. A peer's loaded SHA alone never proves driving inference.
  loaded = link['peer'].get('loaded') if isinstance(setup, dict) and setup.get('stage') == 'waiting' else ready
  if not isinstance(loaded, str) or loaded not in MODELS:
    loaded = None
  cached = held()
  if ready in MODELS and ready not in cached:
    cached.append(ready)
  timing = link.get('timings')
  gpu_ms = timing[0] / 1000 if active and isinstance(timing, list) and timing and type(timing[0]) is int else None
  models = [{**{k: m[k] for k in ('sha', 'name', 'size', 'nav')}, **({'unavailable': True} if missing(m) else {})} for m in MODELS.values()]
  return {'models': models, 'compatible': v3 or napping, 'approved': (approved or {}).get('sha'),
          'pending': (pending or {}).get('sha'), 'failed': (failed or {}).get('sha'), 'failure': (failed or {}).get('stage'),
          'loaded': loaded, 'ready': ready, 'active': active, 'gpu_ms': gpu_ms, 'cached': cached,
          'stage': (setup or {}).get('stage'), 'fraction': (setup or {}).get('fraction'),
          'ahead': [{'sha': sha, 'failed': stage, 'here': (FILES / (sha + '.onnx')).is_file()} for sha, stage in ahead().items() if sha not in cached],
          'work': {key: value for key, value in work().items() if key in ('sha', 'stage', 'fraction')} or None}
