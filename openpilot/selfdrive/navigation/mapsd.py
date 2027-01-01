#!/usr/bin/env python3
"""Carrot's shared CPU map renderer; model, Web and USB reuse the same image."""
import os
import time
import zlib

import numpy as np

from openpilot.selfdrive.navigation.helpers import ParkedPosition
from openpilot.selfdrive.navigation.jetlink_demand import jetlink_map_demand, jetlink_uses_passed
from openpilot.selfdrive.navigation.local_roads import KOREA_ROADS, local_roads
from openpilot.selfdrive.navigation.pmtiles import PMTiles
from openpilot.selfdrive.navigation.preview import diagnostic_provenance, write_preview, preview_fresh, WEB_DEMAND_MAX_AGE, WEB_DEMAND_PATH
from openpilot.selfdrive.navigation.renderer import SIZE, MapRenderer, Position
from openpilot.selfdrive.navigation.route import RouteTracker, route_coordinates
from openpilot.selfdrive.navigation.provenance import VEHICLE_NAVI_SOURCE, context_ready, passed_instruction, route_point_limit
from openpilot.selfdrive.navigation.map_frame import write_frame
from openpilot.selfdrive.navigation.vehicle_navi_route import VehicleNaviRouteSynthesizer


def render_interval(cpu_seconds):
  # At most 10 Hz / approximately 10% of one CPU. A >40 ms render can cause
  # the model's unchanged 500 ms freshness gate to reject the map.
  return max(.1, cpu_seconds * 10)


def road_file():
  """Tells a new local road map (navigation/road_map.py) from the last one without reading it."""
  try:
    st = os.stat(KOREA_ROADS)
  except OSError:
    return None
  return st.st_ino, st.st_size, st.st_mtime_ns


def driven(sm, now, elapsed):
  """Meters since the last turn of the loop, from the wheels: the GPS may be gone."""
  if not sm.valid['carState'] or not 0 <= now - sm.recv_time['carState'] < 1.:
    return 0.
  return sm['carState'].vEgo * min(elapsed, 1.)


def main():
  from openpilot.selfdrive.navigation.tiles import RemoteTiles
  import openpilot.cereal.messaging as messaging
  from openpilot.common.params import Params
  from msgq.visionipc import VisionIpcServer, VisionStreamType
  from openpilot.common.realtime import Ratekeeper
  from openpilot.common.runtime_diagnostics import RuntimeDiagnostics
  from openpilot.common.swaglog import cloudlog

  # Auxiliary work shares only the little cores. Never compete at FIFO priority
  # with camera/control, radar, driving model or DM on cores 4..7.
  if hasattr(os, 'sched_setaffinity'):
    os.sched_setscheduler(0, os.SCHED_OTHER, os.sched_param(0))
    allowed = os.sched_getaffinity(0) & {0, 1, 2, 3}
    if allowed:
      os.sched_setaffinity(0, allowed)
    os.nice(15)
  sm = messaging.SubMaster(['carrotMan', 'gpsLocation', 'gpsLocationExternal', 'navRoute', 'navInstructionCarrot', 'carState'])
  position = ParkedPosition()
  server = VisionIpcServer('mapsd')
  server.create_buffers_with_sizes(VisionStreamType.VISION_STREAM_MAP, 4, SIZE, SIZE, SIZE * SIZE, SIZE, SIZE * SIZE)
  server.start_listener()
  params = Params()
  demand_checked, demand = 0., False
  archive_created = 0.
  diagnostics = RuntimeDiagnostics('mapsd', cloudlog.event, interval=5.)
  rk = Ratekeeper(10., print_delay_threshold=None)
  route, tracker, archive, renderer = np.empty((0, 2)), None, None, None
  synthesizer = VehicleNaviRouteSynthesizer()
  vnavi_route_drive = False
  retry_at = next_render = next_preview = 0.
  local, local_after = False, 0.
  kept = False  # a PassedInstruction was used, and the map has not been drawn for another one since
  roads = road_file()
  was_ready = False
  route_id = 0
  route_source = ''
  moved_at = None

  def passed(now):
    """The PassedInstruction, for the model that uses it. Asked each time: after a switch the next one must not get such a map."""
    instruction = passed_instruction(sm, now)
    return instruction if instruction is not None and jetlink_uses_passed(now=now) else None

  image = np.zeros((SIZE, SIZE), np.uint8)
  try:
    while True:
      sm.update(0)
      now = time.monotonic()
      current_source = getattr(sm['navRoute'], 'navigationSource', '') if sm.valid['navRoute'] else ''
      if sm['navRoute'].carrotRouteId != route_id or current_source != route_source:
        route_id = sm['navRoute'].carrotRouteId
        route_source = current_source
        synthesizer.reset()
        if route_source == VEHICLE_NAVI_SOURCE:
          route = np.empty((0, 2))
          tracker = None
        else:
          route = route_coordinates(sm['navRoute']) if sm.valid['navRoute'] else np.empty((0, 2))
          tracker = RouteTracker(route) if (route_id and 2 <= len(route) <= route_point_limit(route_source)
                                           and np.isfinite(route).all()) else None
        next_render = 0.
      step_driven = driven(sm, now, now - moved_at) if moved_at is not None else 0.
      if tracker is not None and moved_at is not None:
        tracker.travel(step_driven)
      moved_at = now
      gps = position.update(sm)
      guided = context_ready(sm, now)
      passed_inst = None if guided else passed(now)
      fresh_tbt = guided or passed_inst is not None
      kept |= fresh_tbt and not guided
      # Navigation without usable position/instruction immediately publishes black.
      if now >= demand_checked:
        demand = (params.get_bool('UsbGpuActive') or jetlink_map_demand(now=now) or
                  params.get_int('ClusterHudScreenMode') == 7 or preview_fresh(WEB_DEMAND_PATH, WEB_DEMAND_MAX_AGE))
        vnavi_route_drive = params.get_bool('VNaviRouteDrive')
        file = road_file()
        if file != roads:
          roads, local_after = file, 0.
          renew = True
        else:
          renew = archive is not None and now - archive_created >= 3600
        if renew:
          if archive is not None:
            archive.close()
          archive = renderer = None
          synthesizer.reset()
          retry_at = next_render = 0.
        demand_checked = now + 1.
      stock_mode = bool(vnavi_route_drive and route_id and route_source == VEHICLE_NAVI_SOURCE and tracker is None)
      if not stock_mode:
        synthesizer.reset()
      ready = demand and (tracker is not None or stock_mode) and gps is not None and fresh_tbt
      if ready and guided and kept:
        next_render, kept = 0., False  # the next model must not wait for its map longer than without that instruction
      if now >= next_render or (was_ready and not ready):
        started, cpu_started = time.monotonic(), time.process_time()
        rendered_context = diagnostic_provenance(sm, started, passed(started))
        image.fill(0)
        valid = False
        rendered_points = len(route)
        reason = ('idle' if not demand else 'route' if (tracker is None and not stock_mode)
                  else 'position' if gps is None else 'instruction' if not fresh_tbt else 'tiles')
        try:
          if ready and now >= retry_at:
            if renderer is None:
              archive = local_roads(gps.latitude, gps.longitude) if now >= local_after else None
              local = archive is not None
              if archive is None:
                archive = PMTiles(RemoteTiles())
              archive_created = now
              renderer = MapRenderer(archive)
            if tracker is not None:
              pose = tracker.update_pose(gps.longitude, gps.latitude, gps.speed * (now - gps.time), fix=gps.fix_time)
              render_route = route
            else:
              active_inst = sm['navInstructionCarrot'] if guided else passed(started)
              synthesized = synthesizer.synthesize(gps, active_inst, renderer, now=started, driven_m=step_driven)
              if synthesized is not None:
                render_route, pose = synthesized
                rendered_points = len(render_route)
              else:
                render_route, pose = None, None
            # Fetch only the current view; do not prefetch a whole country/route.
            if pose is not None and render_route is not None:
              lon, lat, bearing = pose
              result = renderer.render(Position(lat, lon, bearing), render_route)
            else:
              result = None
            valid = result is not None and result.valid
            reason = ('ready' if valid
                      else 'tiles' if (tracker is None and pose is None and synthesizer.last_failure == 'tiles')
                      else 'route_match' if (tracker is None and pose is None)
                      else 'route_position' if pose is None else 'tiles')
            if valid:
              image = result.image
            elif local and result is not None and not result.complete:
              raise EOFError('The local road file does not cover this area')
        except (OSError, ValueError, RuntimeError, EOFError, zlib.error):
          cloudlog.warning('mapsd: map unavailable; retry in 30 seconds')
          if archive is not None:
            archive.close()
          archive = renderer = None
          if local:
            local, local_after = False, time.monotonic() + 600.  # The hosted map right away, the local file later.
          else:
            retry_at = time.monotonic() + 30.
        finished = time.monotonic()
        # A tile request may outlive route cancellation or source replacement.
        sm.update(0)
        now = time.monotonic()
        if not (context_ready(sm, now) or passed(now) is not None) or sm['navRoute'].carrotRouteId != route_id:
          image.fill(0)
          valid = False
          reason = 'context_changed' if sm['navRoute'].carrotRouteId else 'route'
        if finished - started >= .5:
          image.fill(0)
          valid = False
          reason = 'slow'
        cpu = time.process_time() - cpu_started
        next_render = finished + (render_interval(cpu) if valid else max(1., render_interval(cpu)))
        # Timestamp at render START prevents a slow tile request looking fresh.
        server.send(VisionStreamType.VISION_STREAM_MAP, image.tobytes(), rk.frame,
                    route_id if valid else 0, int(started * 1e9))
        try:
          write_frame(image, route_id if valid else 0, int(started * 1e9))
        except OSError:
          cloudlog.warning('mapsd: model snapshot unavailable')
        if finished >= next_preview:
          now = time.monotonic()
          current_context = diagnostic_provenance(sm, now, passed(now))
          same_context = all(rendered_context.get(key) == current_context.get(key) for key in ('source', 'route_id'))
          # A route that was cancelled meanwhile is over, not between two messages: say so.
          write_preview(image, reason=reason if same_context else 'context_changed' if sm['navRoute'].carrotRouteId else 'route',
                        provenance=current_context, rendered_at=started)
          next_preview = finished + .5
        diagnostics.record(render_ms=(finished - started) * 1000, cpu_ms=cpu * 1000,
                           context={'map_valid': valid, 'route_points': rendered_points, 'interval': render_interval(cpu),
                                    'parked_position_hold': position.held, 'stock_navi_route': stock_mode})
      was_ready = ready
      rk.keep_time()
  finally:
    if archive is not None:
      archive.close()


if __name__ == '__main__':
  main()
