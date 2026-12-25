"""USB Orin V3 model choices. No Jetlink, GPU or network imports in the web server.

Catalog from ssikssik/ssikssik-jetson@25132c858564ec0ea91409ad7f0582acbb7db1d4,
models.json, plus "Impala (12/17)" from comma's own published models: the last Impala they put out as an ONNX. The
Impala merged into openpilot (7b28765f) has other output heads and exists only compiled for an eGPU.
The browser cannot submit a URL or a path.
"export": the path in comma's own published models. A file is downloaded from the
private mirror or from comma, never from another person's server.
"server" rows are not published by comma, so only the private mirror has them.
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

from openpilot.common import jetlink_status

ROOT = Path('/data/models/hl-jetlink-v3')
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


def read(slot):
  try:
    value = json.loads((ROOT / slot).read_text())
    if (isinstance(value, dict) and isinstance(value.get('id'), str) and re.fullmatch('[0-9a-f]{32}', value['id'])
        and isinstance(value.get('sha'), str) and value['sha'] in MODELS):
      return value
  except (OSError, ValueError):
    pass
  return None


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
  if sha is not None and not (isinstance(sha, str) and sha in MODELS):
    raise ValueError('Unknown Jetson model')
  with _queue_lock():
    if sha is None:
      (ROOT / 'requested').unlink(missing_ok=True)
    else:
      save('requested', {'id': secrets.token_hex(16), 'sha': sha})


def approve(request, fingerprint):
  # A cancellation or a newer choice wins even at the end of warm-up.
  with _queue_lock():
    if request != read('requested') or not parked():
      return False
    save('approved', {**request, 'contract': fingerprint})
    return True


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
  return bool(model.get('unavailable') or (model.get('server') and not MIRROR.is_file()))


def obtainable(sha):
  """False for a model without a file to download, unless the connected Jetson still has its engine."""
  return not missing(MODELS.get(sha, {})) or sha in web_status()['cached']


def web_status():
  approved, pending, failed = selection()
  _, _, link, model = jetlink_status._snapshot()
  v3 = link.get('state') in ('loading', 'ready') and compatible(link.get('peer'), link.get('transport'))
  ready = link.get('sha256') if v3 and link.get('state') == 'ready' else None
  active = ready if ready and model.get('active') is True and model.get('sha256') == ready else None
  setup = link.get('preparation') if v3 and link.get('state') == 'loading' else None
  # A warm engine can already be resident while the comma still needs its
  # first choice. A peer's loaded SHA alone never proves driving inference.
  loaded = link['peer'].get('loaded') if isinstance(setup, dict) and setup.get('stage') == 'waiting' else ready
  if not isinstance(loaded, str) or loaded not in MODELS:
    loaded = None
  held = link['peer'].get('cached_models') if v3 else None
  cached = [sha for sha in (held if isinstance(held, list) else []) if isinstance(sha, str) and sha in MODELS]
  if ready in MODELS and ready not in cached:
    cached.append(ready)
  timing = link.get('timings')
  gpu_ms = timing[0] / 1000 if active and isinstance(timing, list) and timing and type(timing[0]) is int else None
  models = [{**{k: m[k] for k in ('sha', 'name', 'size', 'nav')}, **({'unavailable': True} if missing(m) else {})} for m in MODELS.values()]
  return {'models': models, 'compatible': v3, 'approved': (approved or {}).get('sha'),
          'pending': (pending or {}).get('sha'), 'failed': (failed or {}).get('sha'), 'failure': (failed or {}).get('stage'),
          'loaded': loaded, 'ready': ready, 'active': active, 'gpu_ms': gpu_ms, 'cached': cached,
          'stage': (setup or {}).get('stage'), 'fraction': (setup or {}).get('fraction')}
