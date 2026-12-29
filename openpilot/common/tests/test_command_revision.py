"""CommandRevision asked by two threads, as Tuning does (the kernel's side is a pipe here)."""
import os
import struct
import threading
from pathlib import Path

import pytest

from openpilot.common.command_revision import CommandRevision

OVERFLOW, MOVED_TO = 0x4000, 0x080


def event(mask, name=b''):
  name = name and name.ljust(16, b'\0')
  return struct.pack('iIII', 1, mask, 0, len(name)) + name


@pytest.fixture
def watched():
  revision = CommandRevision(Path('/nowhere/a'))
  fd, kernel = os.pipe()
  os.set_blocking(fd, False)
  revision.fd = fd
  yield revision, kernel
  os.close(fd)
  os.close(kernel)


def test_counts_what_it_watches(watched):
  revision, kernel = watched
  assert revision.current() == 0
  os.write(kernel, event(MOVED_TO, b'b'))
  assert revision.current() == 0
  os.write(kernel, event(MOVED_TO, b'a'))
  assert revision.current() == 1


def test_lost_by_the_other_thread_in_between(watched):
  """One finds the queue overflown and gives up, the other is already past the first look."""
  revision, kernel = watched

  class Lock:
    def __init__(self):
      self.lock = threading.Lock()

    def locked(self):
      return self.lock.locked()

    def release(self):
      self.lock.release()

    def acquire(self, blocking):
      revision.lock = self.lock
      assert revision.current() is None   # the other one
      os.write(kernel, event(MOVED_TO, b'a'))
      return self.lock.acquire(blocking)
  revision.lock = Lock()
  os.write(kernel, event(OVERFLOW))
  assert revision.current() is None
  assert revision.current() is None
