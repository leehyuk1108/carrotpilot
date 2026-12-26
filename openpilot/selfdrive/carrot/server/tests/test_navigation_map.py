import asyncio
import base64
import hashlib
from contextlib import asynccontextmanager
import importlib.util
import json
import os
from pathlib import Path
import sys
import time
from types import SimpleNamespace as NS

import pytest
from aiohttp import web
from aiohttp.test_utils import TestClient, TestServer, make_mocked_request

from openpilot.selfdrive.navigation.tests.test_map_client import setup as setup


@pytest.fixture
def feature(monkeypatch, tmp_path):
  name = 'openpilot.selfdrive.carrot.server.features.navigation_test'
  spec = importlib.util.spec_from_file_location(name, Path(__file__).parents[1] / 'features/navigation.py')
  module = importlib.util.module_from_spec(spec)
  monkeypatch.setitem(sys.modules, name, module)
  spec.loader.exec_module(module)
  values = {}
  monkeypatch.setattr(module, 'get_param_value', lambda key, default: values.get(key, default))
  module.values = values
  for key, filename in [('PREVIEW_PATH', 'map.png'), ('STATUS_PATH', 'status.json'), ('WEB_DEMAND_PATH', 'web-demand')]:
    monkeypatch.setattr(module.nav_preview, key, tmp_path / filename)
  monkeypatch.setattr(module, 'MODEL_STATUS_PATH', tmp_path / 'model.json')
  # Not the running carrot_serv's input on a comma: the saved one (tests below set it)
  from openpilot.selfdrive.navdy import policy
  monkeypatch.setattr(policy, 'STARTED_SOURCE_PATH', tmp_path / 'carrot-navigation-input')
  return module


@asynccontextmanager
async def client_for(feature, http=None):
  app = web.Application()
  if http is not None:
    app['http'] = http
  feature.register(app)
  async with TestClient(TestServer(app)) as client:
    yield client


@pytest.mark.parametrize('headers', [{'Origin': 'http://example.invalid'}, {'Origin': 'null'},
                                    {'Sec-Fetch-Site': 'cross-site'}, {'Sec-Fetch-Site': 'same-site'}])
def test_rejects_cross_origin_operations(feature, headers):
  async def run():
    async with client_for(feature) as client:
      for path in ('status', 'map.png', 'road-map'):
        assert (await client.get('/api/navigation/' + path, headers=headers)).status == 403
      assert feature.values == {}
  asyncio.run(run())


PNG = base64.b64decode('iVBORw0KGgoAAAANSUhEUgAAAAEAAAABCAQAAAC1HAwCAAAAC0lEQVR42mP8/x8AAwMCAO+aMZkAAAAASUVORK5CYII=')


def provenance(source='network-v2', route_id='123', *, now=None):
  now = time.monotonic() if now is None else now
  return {'source': source, 'route_id': route_id, 'updated': now, 'route_expires': now + 3., 'context_expires': now + 2.}


def write_preview(feature, reason='ready', **changes):
  feature.nav_preview.PREVIEW_PATH.write_bytes(PNG)
  metadata = {'reason': reason, 'provenance': provenance(), 'updated': time.monotonic(),
              'rendered_at': time.monotonic(), 'png_sha256': hashlib.sha256(PNG).hexdigest()}
  metadata.update(changes)
  feature.nav_preview.STATUS_PATH.write_text(json.dumps(metadata))


def write_model(feature, **changes):
  value = {'updated': time.monotonic(), 'active': True, 'nav_model': True, 'nav_input_supported': True,
           'nav_route_available': True, 'nav_tbt_available': True, 'nav_map_available': True, 'nav_input_reason': 'ready',
           'nav_provenance': provenance()}
  value.update(changes)
  feature.MODEL_STATUS_PATH.write_text(json.dumps(value))


def test_live_n16_status_and_real_png_without_parameter_writes(feature):
  write_preview(feature)
  write_model(feature)
  async def run():
    async with client_for(feature) as client:
      status = await (await client.get('/api/navigation/status')).json()
      assert status['map_ready'] and status['map_status_fresh']
      assert status['model_input_ready'] and status['model_status_fresh'] and status['model_active']
      assert status['pipeline_status'] == status['reason'] == 'ready'
      assert status['navigation_source'] == 'network' and status['source_scope'] == 'configured'
      response = await client.get('/api/navigation/map.png')
      assert response.status == 200 and await response.read() == PNG
      assert response.headers['Content-Type'] == 'image/png'
      assert response.headers['X-Nav-Map-Status'] == 'ready'
      assert response.headers['Cache-Control'] == 'no-store'
      assert response.headers['X-Content-Type-Options'] == 'nosniff'
      assert feature.nav_preview.WEB_DEMAND_PATH.exists()
      assert feature.values == {}
  asyncio.run(run())


@pytest.mark.parametrize('changes,reason', [
  ({'active': False}, 'model_inactive'), ({'active': 'true'}, 'model_inactive'),
  ({'nav_model': False}, 'unsupported_model'), ({'nav_model': 1}, 'unsupported_model'),
  ({'nav_input_supported': False}, 'unsupported_model'), ({'nav_input_supported': None}, 'unsupported_model'),
  ({'nav_route_available': False}, 'route_unavailable'), ({'nav_route_available': 1}, 'route_unavailable'),
  ({'nav_tbt_available': False}, 'tbt_unavailable'), ({'nav_tbt_available': 'true'}, 'tbt_unavailable'),
  ({'nav_map_available': False}, 'map_not_yet_available'), ({'nav_map_available': None}, 'map_not_yet_available'),
  ({'nav_input_reason': 'context_expired'}, 'context_expired'),
  ({'nav_input_reason': 'ready?access_token=sk.secret'}, 'navigation_unavailable'),
  ({'nav_input_reason': []}, 'navigation_unavailable'),
])
def test_model_requires_all_live_input_flags_not_a_preview_or_selection(feature, changes, reason):
  write_preview(feature)
  write_model(feature, **changes)
  feature.values['JetlinkModel'] = 'N16'
  status = feature.navigation_status('network')
  assert status['map_ready']
  assert not status['model_input_ready']
  assert status['pipeline_status'] == reason
  assert 'sk.secret' not in json.dumps(status)


@pytest.mark.parametrize('updated', [None, True, '100', 0, -1, float('nan'), float('inf'), 10**400, 'stale', 'future'])
def test_model_status_requires_recent_monotonic_timestamp(feature, updated):
  if updated == 'stale':
    updated = time.monotonic() - 2.5
  elif updated == 'future':
    updated = time.monotonic() + 10
  write_model(feature, updated=updated)
  status = feature.navigation_status('network')
  assert not status['model_status_fresh'] and not status['model_input_ready']
  assert not status['model_active'] and not status['nav_route_available']


def test_model_freshness_boundary_and_independence_from_preview(feature, monkeypatch):
  monkeypatch.setattr(feature.time, 'monotonic', lambda: 102.499)
  write_preview(feature)
  feature.nav_preview.PREVIEW_PATH.unlink()
  write_model(feature, updated=100)
  assert feature.navigation_status('network')['model_input_ready']
  assert not feature.navigation_status('network')['map_ready']
  monkeypatch.setattr(feature.time, 'monotonic', lambda: 102.5)
  status = feature.navigation_status('network')
  assert not status['model_input_ready'] and status['reason'] == 'model_status_stale'


@pytest.mark.parametrize('payload', ['{', '[]', 'null', 'true', '"secret"', 'x' * 65537])
def test_malformed_or_oversized_model_status_is_redacted(feature, payload):
  feature.MODEL_STATUS_PATH.write_text(payload)
  status = feature.navigation_status('network')
  assert status['reason'] == 'model_status_unavailable'
  assert not status['model_input_ready']
  assert 'secret' not in json.dumps(status)


@pytest.mark.parametrize('reason', ['idle', 'route', 'position', 'instruction', 'tiles', 'route_position',
                                   'context_changed', 'slow', 'secret\r\naccess_token=sk.secret', {'secret': 'value'}])
def test_nonready_preview_returns_reason_without_placeholder_png(feature, reason):
  write_preview(feature, reason)
  async def run():
    async with client_for(feature) as client:
      status = await (await client.get('/api/navigation/status')).json()
      assert not status['map_ready'] and not status['model_input_ready']
      response = await client.get('/api/navigation/map.png')
      assert response.status == 204 and not await response.read()
      expected = reason if isinstance(reason, str) and reason in feature.MAP_REASONS else 'unavailable'
      assert status['map_reason'] == response.headers['X-Nav-Map-Status'] == expected
      assert 'secret' not in str(response.headers) + json.dumps(status)
  asyncio.run(run())


@pytest.mark.parametrize('filename', ['PREVIEW_PATH', 'STATUS_PATH'])
@pytest.mark.parametrize('condition', ['missing', 'stale', 'future'])
def test_preview_needs_both_fresh_image_and_fresh_reason(feature, filename, condition):
  write_preview(feature)
  path = getattr(feature.nav_preview, filename)
  if condition == 'missing':
    path.unlink()
  else:
    stamp = time.time() + (60 if condition == 'future' else -3)  # noqa: TID251 - filesystem mtime
    os.utime(path, (stamp, stamp))
  async def run():
    async with client_for(feature) as client:
      status = await (await client.get('/api/navigation/status')).json()
      assert not status['map_ready'] and not status['map_status_fresh']
      response = await client.get('/api/navigation/map.png')
      assert response.status == 204
      assert response.headers['X-Nav-Map-Status'] == ('waiting' if condition == 'missing' else 'stale')
  asyncio.run(run())


@pytest.mark.parametrize('payload', [b'', b'<html>secret</html>', b'\x89PNG\r\n\x1a\n' + b'x' * 1048576])
def test_corrupt_or_oversized_image_is_not_served(feature, payload):
  write_preview(feature)
  feature.nav_preview.PREVIEW_PATH.write_bytes(payload)
  async def run():
    async with client_for(feature) as client:
      response = await client.get('/api/navigation/map.png')
      assert response.status == 204 and not await response.read()
      assert response.headers['X-Nav-Map-Status'] == 'unavailable'
  asyncio.run(run())


@pytest.mark.parametrize('source,reason', [(1, 'provenance_unverified'), ('invalid', 'source_unavailable')])
def test_readonly_preview_allowed_but_previous_network_route_cannot_authorize_navdy(feature, source, reason):
  write_preview(feature)
  write_model(feature)
  feature.values['CarrotNaviSource'] = source
  async def run():
    async with client_for(feature) as client:
      status = await (await client.get('/api/navigation/status')).json()
      assert not status['model_input_ready'] and not status['map_ready']
      response = await client.get('/api/navigation/map.png')
      assert response.status == 204 and response.headers['X-Nav-Map-Status'] == reason
      assert feature.nav_preview.WEB_DEMAND_PATH.exists()
      assert feature.values == {'CarrotNaviSource': source}
  asyncio.run(run())


def test_the_map_is_shown_when_the_request_for_it_cannot_be_kept(feature, monkeypatch):
  write_preview(feature)
  monkeypatch.setattr(feature.nav_preview, 'WEB_DEMAND_PATH', feature.nav_preview.PREVIEW_PATH / 'not-a-directory')
  async def run():
    async with client_for(feature) as client:
      status = await (await client.get('/api/navigation/status')).json()
      assert status['map_ready'] and not status['model_input_ready']
      assert (await client.get('/api/navigation/map.png')).status == 200
      assert feature.values == {}
  asyncio.run(run())


@pytest.mark.parametrize('source,configured', [('navdy', 1), ('navdy', 2), ('network-v1', 0), ('network-v2', 0)])
def test_matching_selected_route_can_show_map_and_model(feature, source, configured):
  route = provenance(source, '18446744073709551615')
  write_preview(feature, provenance=route)
  write_model(feature, nav_provenance=route)
  feature.values['CarrotNaviSource'] = configured
  async def run():
    async with client_for(feature) as client:
      status = await (await client.get('/api/navigation/status')).json()
      assert status['model_input_ready'] and status['map_ready']
      assert 0 < status['map_provenance_valid_for_ms'] <= 2000
      assert status['model_provenance_verified'] and status['map_provenance_verified']
      assert status['model_navigation_source'] == status['map_navigation_source'] == source
      assert status['model_route_id'] == status['map_route_id'] == route['route_id']
      response = await client.get('/api/navigation/map.png')
      assert response.status == 200 and await response.read() == PNG
      assert response.headers['X-Nav-Map-Source'] == source
      assert response.headers['X-Nav-Map-Route'] == route['route_id']
  asyncio.run(run())


@pytest.mark.parametrize('model_state,reason', [('missing', 'model_status_missing'), ('inactive', 'model_inactive'),
                                              ('stale', 'model_status_stale'), ('unsupported', 'unsupported_model')])
def test_navdy_preview_does_not_promote_a_missing_or_off_jetson(feature, model_state, reason):
  feature.values['CarrotNaviSource'] = 1
  write_preview(feature, provenance=provenance('navdy'))
  if model_state != 'missing':
    changes = {'inactive': {'active': False}, 'stale': {'updated': time.monotonic() - 3.},
               'unsupported': {'nav_model': False}}[model_state]
    write_model(feature, nav_provenance=provenance('network-v2'), **changes)
  status = feature.navigation_status('navdy')
  assert status['map_ready']
  assert status['pipeline_status'] == reason and not status['model_input_ready']
  assert not status['nav_route_available'] and not status['nav_tbt_available'] and not status['nav_map_available']


@pytest.mark.parametrize('preview_state', ['missing', 'stale', 'legacy', 'no_gps'])
@pytest.mark.parametrize('model_state', ['missing', 'live'])
def test_offroad_missing_model_and_unproven_preview_do_not_claim_live_navdy_input(feature, preview_state, model_state):
  feature.values['CarrotNaviSource'] = 1
  if preview_state != 'missing':
    write_preview(feature, reason='position' if preview_state == 'no_gps' else 'ready',
                  provenance={} if preview_state == 'no_gps' else provenance('navdy'))
    if preview_state == 'stale':
      stamp = time.time() - 3.  # noqa: TID251 - filesystem mtime
      os.utime(feature.nav_preview.STATUS_PATH, (stamp, stamp))
    elif preview_state == 'legacy':
      feature.nav_preview.STATUS_PATH.write_text('{"reason":"ready"}')
  if model_state == 'live':
    write_model(feature, nav_provenance=provenance('navdy'))
  before = feature.MODEL_STATUS_PATH.read_bytes() if feature.MODEL_STATUS_PATH.exists() else None
  status = feature.navigation_status('navdy')
  assert not status['model_input_ready'] and not status['map_ready']
  assert not status['nav_map_available'] and not status['model_input_valid_for_ms']
  assert status['pipeline_status'] == ('model_status_missing' if model_state == 'missing' else 'provenance_unverified')
  assert status['model_status_fresh'] == (model_state == 'live')
  assert (feature.MODEL_STATUS_PATH.read_bytes() if feature.MODEL_STATUS_PATH.exists() else None) == before


def test_model_with_no_png_still_requires_matching_current_context(feature):
  write_preview(feature, provenance=provenance('navdy'))
  write_model(feature, nav_provenance=provenance('navdy'))
  feature.nav_preview.PREVIEW_PATH.unlink()
  status = feature.navigation_status('navdy')
  assert status['model_input_ready'] and not status['map_ready']
  assert 0 < status['model_input_valid_for_ms'] <= 2000
  feature.nav_preview.STATUS_PATH.unlink()
  assert not feature.navigation_status('navdy')['model_input_ready']


def test_real_map_input_and_preview_writer_metadata_roundtrip_for_full_navdy_route(feature, setup):
  _, context, _, model, reader = setup
  context['navRoute'].navigationSource = context['navInstructionCarrot'].navigationSource = 'navdy'
  context['navRoute'].coordinates *= 2823
  feature.values['CarrotNaviSource'] = 1
  inputs = reader.update(model)
  feature.nav_preview.write_preview(inputs['nav_map'][0, 0].astype('uint8'), feature.nav_preview.PREVIEW_PATH,
                                    provenance=feature.nav_preview.diagnostic_provenance(context, 10.), rendered_at=9.8)
  write_model(feature, **reader.status)
  status = feature.navigation_status('navdy')
  assert status['map_ready'] and status['model_input_ready']
  assert status['model_route_id'] == '123' and status['model_navigation_source'] == 'navdy'
  assert status['model_input_valid_for_ms'] in (1999, 2000)
  model.active = False
  reader.update(model)
  write_model(feature, **reader.status, active=False)
  status = feature.navigation_status('navdy')
  assert status['map_ready'] and not status['model_input_ready'] and status['pipeline_status'] == 'model_inactive'


@pytest.mark.parametrize('field,value', [
  ('source', 'network-v2'), ('source', ''), ('source', ['navdy']), ('source', 'access_token=secret'),
  ('route_id', '124'), ('route_id', 123), ('route_id', True), ('route_id', '0'), ('route_id', '0123'),
  ('route_id', '18446744073709551616'), ('route_id', '1' * 100), ('route_id', '\u0661'),
  ('updated', 'stale'), ('updated', 'future'), ('updated', float('nan')), ('updated', 10**400),
  ('route_expires', 0), ('route_expires', float('inf')), ('context_expires', 0), ('context_expires', float('inf')),
])
def test_navdy_model_must_match_current_renderer_context_without_renewing_deadlines(feature, field, value):
  write_preview(feature, provenance=provenance('navdy'))
  model_context = provenance('navdy')
  if value == 'stale':
    value = time.monotonic() - 3.
  elif value == 'future':
    value = time.monotonic() + 1.
  model_context[field] = value
  write_model(feature, nav_provenance=model_context)
  status = feature.navigation_status('navdy')
  assert status['map_ready'] and not status['model_input_ready']
  assert not status['model_provenance_verified'] and not status['nav_map_available']
  assert 'secret' not in json.dumps(status)


@pytest.mark.parametrize('source', ['network', 'navdy'])
@pytest.mark.parametrize('legacy', ['preview', 'model', 'both'])
def test_unproven_legacy_metadata_never_authorizes_current_inputs(feature, source, legacy):
  actual = 'navdy' if source == 'navdy' else 'network-v2'
  write_preview(feature, provenance=provenance(actual))
  write_model(feature, nav_provenance=provenance(actual))
  if legacy in ('preview', 'both'):
    feature.nav_preview.STATUS_PATH.write_text(json.dumps({'reason': 'ready'}))
  if legacy in ('model', 'both'):
    write_model(feature, nav_provenance=None)
  status = feature.navigation_status(source)
  assert not status['model_input_ready'] and not status['nav_route_available']
  assert status['map_ready'] == (legacy == 'model')


@pytest.mark.parametrize('condition', ['source', 'generation', 'expired', 'future', 'render_old', 'hash'])
def test_current_navdy_preview_provenance_is_bounded_and_bound_to_png(feature, condition):
  feature.values['CarrotNaviSource'] = 1
  current = provenance('navdy')
  changes = {'provenance': current}
  if condition == 'source':
    current['source'] = 'network-v2'
  elif condition == 'generation':
    current['route_id'] = ''
  elif condition == 'expired':
    current['context_expires'] = current['updated']  # it had run out when this was written
  elif condition == 'future':
    current['updated'] += 10.
  elif condition == 'render_old':
    changes['rendered_at'] = time.monotonic() - 2.
  else:
    changes['png_sha256'] = '0' * 64
  write_preview(feature, **changes)
  async def run():
    async with client_for(feature) as client:
      assert not (await (await client.get('/api/navigation/status')).json())['map_ready']
      assert (await client.get('/api/navigation/map.png')).status == 204
  asyncio.run(run())


@pytest.mark.parametrize('change', ['source', 'generation', 'png', 'legacy', 'cancel'])
def test_preview_rechecks_source_route_and_bytes_after_read(feature, monkeypatch, change):
  cancelled = change == 'cancel'
  feature.values['CarrotNaviSource'] = 1
  write_preview(feature, provenance=provenance('navdy'))
  read = feature.read_bounded
  def replace_after_read(path, limit):
    result = read(path, limit)
    if path == feature.nav_preview.PREVIEW_PATH:
      if change == 'source':
        feature.values['CarrotNaviSource'] = 0
      elif change == 'legacy':
        feature.nav_preview.STATUS_PATH.write_text('{"reason":"ready"}')
      else:
        write_preview(feature, reason='route' if cancelled else 'ready',
                      provenance={} if cancelled else provenance('navdy', '124' if change == 'generation' else '123'),
                      png_sha256='0' * 64 if change == 'png' else hashlib.sha256(PNG).hexdigest())
    return result
  monkeypatch.setattr(feature, 'read_bounded', replace_after_read)
  async def run():
    async with client_for(feature) as client:
      response = await client.get('/api/navigation/map.png')
      headers = response.headers
      assert response.status == 204 and headers['X-Nav-Map-Status'] == ('route' if cancelled else 'context_changed')
      # whose route it is now: the page tells another one from a gap by this
      assert headers['X-Nav-Map-Input'] == ('network' if change == 'source' else 'navdy')
      assert headers.get('X-Nav-Map-Route') == {'generation': '124', 'png': '123'}.get(change)
  asyncio.run(run())


def test_a_map_that_is_not_drawn_says_whose_route_it_is(feature):
  feature.values['CarrotNaviSource'] = 1
  async def run():
    async with client_for(feature) as client:
      for reason, value, expected in (('instruction', {**provenance('navdy'), 'context_expires': 0.}, ('navdy', '123')), ('route', {}, (None, None))):
        write_preview(feature, reason=reason, provenance=value)
        headers = (await client.get('/api/navigation/map.png')).headers
        assert headers['X-Nav-Map-Status'] == reason and headers['X-Nav-Map-Input'] == 'navdy'
        assert (headers.get('X-Nav-Map-Source'), headers.get('X-Nav-Map-Route')) == expected
  asyncio.run(run())


def test_guidance_that_runs_out_until_the_next_report_does_not_blink(feature, monkeypatch):
  """The phone guides once a second, the model reports once a second: a report of guidance that was 1.9 s old when it was
  written says so for 0.1 s only, and the next report is up to a second away."""
  feature.values['CarrotNaviSource'] = 1
  old = {**provenance('navdy', now=100.), 'route_expires': 100.3, 'context_expires': 100.1}
  write_preview(feature, provenance=old, updated=100., rendered_at=99.95)
  write_model(feature, updated=100., nav_provenance=old)
  for now, model, shown in ((100.05, True, True), (101., True, True), (101.94, True, True), (101.99, True, False), (102., False, False), (102.5, False, False)):
    monkeypatch.setattr(feature.time, 'monotonic', lambda now=now: now)
    status = feature.navigation_status('navdy')
    assert (status['model_input_ready'], status['map_ready']) == (model, shown), now
    assert (status['model_input_valid_for_ms'] > 0) == model


@pytest.mark.parametrize('expiry', ['route_expires', 'context_expires'])
@pytest.mark.parametrize('file', ['model', 'preview'])
def test_guidance_must_last_until_the_file_is_written(feature, monkeypatch, expiry, file):
  """The model writes what it saw a frame before, the renderer saves the picture first."""
  feature.values['CarrotNaviSource'] = 1
  good = provenance('navdy', now=30.)
  short = {**good, 'context_expires': 30.01, 'route_expires': 30.01 if expiry == 'route_expires' else 33.}
  write_preview(feature, provenance=short if file == 'preview' else good, updated=30.04, rendered_at=30.)
  write_model(feature, updated=30.04, nav_provenance=short if file == 'model' else good)
  monkeypatch.setattr(feature.time, 'monotonic', lambda: 30.1)
  status = feature.navigation_status('navdy')
  assert not status['model_input_ready'] and not status['model_input_valid_for_ms']
  assert status['map_ready'] == (file == 'model')


@pytest.mark.parametrize('model,preview_reason,reason', [
  (provenance('navdy', '124'), 'ready', 'route_changed'),
  (provenance('navdy', '123'), 'route', 'route_unavailable'),
  (provenance('navdy', '123'), 'instruction', 'provenance_unverified'),
])
def test_another_route_is_told_from_a_gap(feature, model, preview_reason, reason):
  now = time.monotonic()
  model = {**model, 'updated': now, 'route_expires': now + 3., 'context_expires': now + 2.}
  write_preview(feature, reason=preview_reason, provenance=provenance('navdy') if preview_reason == 'ready' else {})
  write_model(feature, nav_provenance=model)
  status = feature.navigation_status('navdy')
  assert status['pipeline_status'] == reason and not status['model_input_ready']
  assert not status['model_provenance_verified'] and not status['nav_route_available']


@pytest.mark.parametrize('changes,route', [
  ({}, '124'), ({'nav_model': False}, ''), ({'active': False}, ''), ({'nav_input_supported': False}, ''), ({'updated': 1.}, ''),
  ({'nav_provenance': {**provenance('network-v2', '124')}}, ''), ({'nav_provenance': {}}, ''),
])
def test_model_names_its_route_while_the_renderer_is_silent(feature, changes, route):
  """It verifies nothing: the page only takes another route's map away with it."""
  feature.values['CarrotNaviSource'] = 1
  write_preview(feature, provenance=provenance('navdy'))
  feature.nav_preview.STATUS_PATH.unlink()
  write_model(feature, **{'nav_provenance': provenance('navdy', '124'), **changes})
  status = feature.navigation_status('navdy')
  assert status['model_named_route_id'] == route and status['model_named_source'] == ('navdy' if route else '')
  assert not status['model_input_ready'] and not status['model_provenance_verified'] and not status['model_route_id']
  assert not status['map_ready'] and not status['nav_route_available']


@pytest.mark.parametrize('settles', [True, False])
def test_a_picture_read_while_it_is_replaced_is_read_again(feature, monkeypatch, settles):
  write_preview(feature, png_sha256='0' * 64)  # the new picture beside the status of the last one
  reads = []
  async def wait(_seconds):
    reads.append(1)
    if settles:
      write_preview(feature)
  monkeypatch.setattr(feature.asyncio, 'sleep', wait)
  request = make_mocked_request('GET', '/api/navigation/map.png')
  monkeypatch.setattr(feature, 'same_origin', lambda _request: None)
  coroutine = feature.preview(request)
  with pytest.raises(StopIteration) as done:
    while True:
      coroutine.send(None)
  response = done.value.value
  assert (response.status, len(reads)) == ((200, 1) if settles else (204, feature.PREVIEW_READS - 1))


def test_status_reads_one_setting_and_does_not_forward_private_model_fields(feature, monkeypatch):
  write_model(feature, error='sk.secret', access_token='sk.secret', model='sk.secret')
  def read(key, default):
    assert key == 'CarrotNaviSource'
    return feature.values.get(key, default)
  monkeypatch.setattr(feature, 'get_param_value', read)
  async def run():
    async with client_for(feature) as client:
      response = await client.get('/api/navigation/status')
      assert 'sk.secret' not in await response.text()
  asyncio.run(run())


def test_the_map_follows_what_carrot_serv_reads_until_its_restart(feature, tmp_path):
  """Codex review 2026-12-11: network <-> the others applies at carrot_serv's restart, so the map shows that input."""
  started = tmp_path / 'carrot-navigation-input'
  feature.values['CarrotNaviSource'] = 0
  assert feature.navigation_source() == 'network'   # before carrot_serv says: the saved input
  started.write_text('2')
  assert feature.navigation_source() == 'navdy'
  feature.values['CarrotNaviSource'] = 2
  started.write_text('0')
  assert feature.navigation_source() == 'network'


class FakeRoadMap:
  def __init__(self):
    self.calls = []

  def status(self):
    return {'state': 'missing', 'calls': len(self.calls)}

  def ask(self, line, drives, seen):
    self.calls.append(('ask', line, drives, seen))
    return seen[1] != 'other'

  def cancel(self):
    self.calls.append(('cancel',))


def test_road_map_requests(feature, monkeypatch):
  fake = FakeRoadMap()
  monkeypatch.setattr(feature, 'ROAD_MAP', fake)
  url = '/api/navigation/road-map'
  async def run():
    async with client_for(feature) as client:
      page = {'Origin': str(client.make_url('/')).rstrip('/')}
      response = await client.get(url)
      assert (await response.json())['state'] == 'missing' and response.headers['Cache-Control'] == 'no-store'
      wish = {'line': 'mobile', 'drives': False, 'version': '2026-12-22', 'installed': None, 'file': None, 'job': 'a-0'}
      assert (await client.post(url, json=wish, headers=page)).status == 200
      response = await client.post(url, json={**wish, 'installed': 'other', 'file': '1-2-3'}, headers=page)
      assert response.status == 409 and (await response.json())['state'] == 'missing'  # not what the page showed
      assert (await client.delete(url, headers=page)).status == 200
      assert fake.calls == [('ask', 'mobile', False, ('2026-12-22', None, None, 'a-0')),
                            ('ask', 'mobile', False, ('2026-12-22', 'other', '1-2-3', 'a-0')), ('cancel',)]
      assert (await client.post(url, headers=page)).status == 400
      wrong = [json.dumps({**wish, **change}) for change in ({'drives': 1}, {'line': 'any'}, {'line': []}, {'line': None})]
      for body in ('[]', 'null', '{', '{"line": "mobile"}', json.dumps({k: v for k, v in wish.items() if k != 'job'}), *wrong):
        assert (await client.post(url, data=body, headers={'Content-Type': 'application/json', **page})).status == 400, body
      for headers in ({'Origin': 'https://elsewhere.example'}, {**page, 'Sec-Fetch-Site': 'cross-site'}):
        for method in ('GET', 'POST', 'DELETE'):
          assert (await client.request(method, url, headers=headers)).status == 403
      # A write says where it comes from, and comes neither through a tunnel nor under another name (Codex review R09)
      for headers in ({}, {**page, 'X-Forwarded-For': '1.2.3.4'}, {**page, 'Host': 'comma.example'}):
        for method in ('POST', 'DELETE'):
          assert (await client.request(method, url, headers=headers)).status == 403, headers
      assert (await client.get(url)).status == 200
      assert len(fake.calls) == 3

      def unreadable():
        raise OSError('Input/output error')
      fake.status = unreadable
      assert (await client.get(url)).status == 503
  asyncio.run(run())


def test_road_map_comes_by_itself_only_for_a_navigation_model_in_korea(monkeypatch, tmp_path):
  from openpilot.selfdrive.carrot.server.services import road_map
  models = road_map.jetson_models
  nav, other = (next(sha for sha, m in models.MODELS.items() if bool(m['nav']) is wanted) for wanted in (True, False))
  values, chosen = {'LanguageSetting': 'main_ko'}, {}
  monkeypatch.setattr(road_map, 'get_param_value', lambda key, default: values.get(key, default))
  monkeypatch.setattr(models, 'read', lambda slot: chosen.get(slot))
  status, demand = tmp_path / 'model.json', road_map.jetlink_map_demand
  monkeypatch.setattr(road_map, 'jetlink_map_demand', lambda: demand(status, now=100.))
  assert not road_map.automatic()
  chosen['approved'] = {'sha': other}
  assert not road_map.automatic()
  chosen['requested'] = {'sha': nav}
  assert road_map.automatic()
  values['LanguageSetting'] = 'en'  # the default, which many keep
  assert not road_map.automatic()
  for source in (1, '2'):
    values['CarrotNaviSource'] = source
    assert road_map.automatic()
  values['CarrotNaviSource'] = 0
  assert not road_map.automatic()
  chosen.clear()
  values.update(LanguageSetting='main_ko', UsbGpuHardwareSeen=True)
  assert road_map.automatic()
  values['UsbGpuHardwareSeen'] = False
  for text, wanted in (('[]', False), ('{"nav_model": true}', False), ('{"nav_model": true, "active": true, "updated": 99}', True),
                       ('{"nav_model": true, "active": false, "updated": 99}', False), ('{"nav_model": true, "active": true, "updated": 90}', False)):
    status.write_text(text)
    assert road_map.automatic() is wanted, text  # the file of a model that ran once is no reason (R08)


def test_the_page_asks_for_the_map_only_where_it_helps(monkeypatch):
  from openpilot.selfdrive.carrot.server.services import road_map
  values = {'LanguageSetting': 'main_ko'}
  monkeypatch.setattr(road_map, 'get_param_value', lambda key, default: values.get(key, default))
  for have, wanted in ((None, True), ('broken', True), ('ready', False), ('older', False), ('other', False), ('unchecked', False)):
    monkeypatch.setattr(road_map, 'ROAD_MAP', NS(installed=lambda have=have: have))
    assert road_map.missing() is wanted, have
  monkeypatch.setattr(road_map, 'ROAD_MAP', NS(installed=lambda: None))
  values['LanguageSetting'] = 'en'
  assert not road_map.missing()  # the file has no other country
  values['CarrotNaviSource'] = 2
  assert road_map.missing()


@pytest.mark.parametrize('kind, metered, expected', [
  ('wifi', 'no', 'wifi'), ('wifi', 'no (guessed)', 'guessed'), ('wifi', 'not known', 'metered'),
  ('wifi', 'yes (guessed)', 'metered'), ('wifi', 'unknown', 'metered'), ('wifi', '', 'metered'),
  ('ethernet', 'no', 'metered'), ('ethernet', 'yes', 'metered'), ('gsm', 'no', 'mobile'), ('ppp', '', 'mobile'), ('', '', 'mobile')])
def test_only_a_wifi_known_to_be_free_is_one(kind, metered, expected):
  from openpilot.selfdrive.carrot.server.services import road_map
  answers = {'ip': '[{"dev": "x0"}]', 'GENERAL.TYPE': kind, 'GENERAL.METERED': metered}
  assert road_map.network(lambda *args, timeout: answers[args[0] if args[0] == 'ip' else args[2]]) == expected
  assert road_map.network(lambda *args, timeout: '[]') == 'none'


def test_the_way_to_the_internet_is_read_without_a_program(tmp_path):
  from openpilot.selfdrive.carrot.server.services import road_map
  table = tmp_path / 'route'
  assert road_map.route(table) is None
  table.write_text("""Iface Destination Gateway Flags RefCnt Use Metric Mask MTU Window IRTT
ppp0 00000000 0100000A 0003 0 0 700 00000000 0 0 0
wlan0 00000000 0100A8C0 0003 0 0 600 00000000 0 0 0
wlan0 0000A8C0 00000000 0001 0 0 600 00FFFFFF 0 0 0
""")
  assert road_map.route(table) == ('wlan0', '0100A8C0')
  table.write_text(table.read_text().replace('wlan0 00000000 0100A8C0', 'wlan0 0000FEA9 0100A8C0'))
  assert road_map.route(table) == ('ppp0', '0100000A')
