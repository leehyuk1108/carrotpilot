#!/usr/bin/env python3
"""Parked/synthetic USB round-trip benchmark; never starts vehicle controls.

It talks to jetlinkd exactly as modeld does, so the same command compares both USB wirings. "link" is everything
but the server's own time: local IPC, both USB directions and scheduling. A camera frame allows 50 ms in total,
and the camera warp in modeld comes on top of the round trip measured here.
"""
import argparse
import json
from pathlib import Path
import time

import numpy as np

from openpilot.selfdrive.modeld.jetlink.link import STATUS, Client, SPEC


def session():
  """The link that is really in use. The saved wiring may already be the next start's."""
  value = json.loads(STATUS.read_text())
  return value['transport'], value['sha256']


def main():
  p = argparse.ArgumentParser(description=__doc__)
  p.add_argument('--frames', type=int, default=1200)
  p.add_argument('--rate', type=float, default=20)
  p.add_argument('--output', type=Path, required=True)
  args = p.parse_args()
  if args.output.exists() or args.output.with_suffix('.npz').exists():
    p.error(f'{args.output} already holds a measurement')
  before = session()
  client = Client(timeout=3)
  spec = client.spec
  packed = np.zeros(spec.packed_nelem, np.float32)
  warped = np.resize(np.arange(256, dtype=np.uint8), spec.warped_nbytes).reshape(spec.warped_shape)
  durations, server = [], []
  start = time.monotonic()
  try:
    for i in range(args.frames):
      t0 = time.monotonic()
      result = client.infer(warped, packed, i, reset=(i == 0))
      durations.append((time.monotonic() - t0) * 1000)
      server.append(client.timings)
      if not client.orin_v3:  # V3 keeps the recurrent state on the server.
        packed[-SPEC.feat_dim:] = result[SPEC.output_slices['hidden_state']]
      time.sleep(max(0, t0 + 1 / args.rate - time.monotonic()))
  finally:
    client.close()
  if session() != before or before[1] != spec.sha256:
    raise SystemExit('The link or the model changed during the measurement')
  a = np.array(durations)
  link = a - np.array(server)[:, 2] / 1000
  record = dict(model=spec.sha256, transport=before[0], frames=len(a), seconds=time.monotonic()-start,
                scope='C4 local IPC + USB round trip + Jetson inference; synthetic prewarped input; no camera warp',
                mean_ms=float(a.mean()), p95_ms=float(np.percentile(a, 95)), p99_ms=float(np.percentile(a, 99)),
                link_mean_ms=float(link.mean()), link_p95_ms=float(np.percentile(link, 95)),
                max_ms=float(a.max()), over_50ms=int((a > 50).sum()), server_mean_us=np.mean(server, axis=0).tolist())
  args.output.write_text(json.dumps(record, indent=2))
  np.savez_compressed(args.output.with_suffix('.npz'), durations=durations, server=server)
  print(json.dumps(record))


if __name__ == '__main__':
  main()
