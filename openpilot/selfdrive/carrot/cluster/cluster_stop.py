"""Ending the HUD from outside, with its panel dark.

Restarting the comma or turning it off stops comma.service: its tmux session is killed, which reaches this process as a hangup
(SIGHUP), and systemd sends SIGTERM. Either can come first (both seen on a comma three, 2026-12-27), and SIGKILL follows about
1 s later. The default SIGHUP action ended the HUD on the spot, without the brightness-off of its cleanup, so a panel that still
has power could stay lit.
"""
from __future__ import annotations

import signal
import threading

SIGHUP = getattr(signal, "SIGHUP", None)   # not on Windows


class StopSignals:
    def __init__(self) -> None:
        self.requested = False
        self._hangup = False
        self._previous: dict[int, object] = {}

    def install(self) -> None:
        if threading.current_thread() is not threading.main_thread():
            return
        for signum in (signal.SIGTERM, SIGHUP):
            # nohup ignores the hangup on purpose; leave that alone
            if signum is not None and signal.getsignal(signum) is not signal.SIG_IGN:
                self._previous[signum] = signal.signal(signum, self._request)

    def _request(self, signum: int, _frame: object) -> None:
        self.requested = True
        self._hangup = self._hangup or signum == SIGHUP
        try:
            print(f"Received signal {signum}; shutting down cluster HUD", flush=True)
        except (OSError, RuntimeError):
            pass   # the terminal is gone after a hangup, or the signal came in the middle of another print

    def restore(self) -> None:
        while self._previous:
            signum, handler = self._previous.popitem()
            signal.signal(signum, handler)

    def finish(self) -> None:
        """After the cleanup: a hangup still ends the process, or cluster_autorun would start the HUD again without a manager."""
        if self._hangup:
            signal.raise_signal(SIGHUP)


def darken(display) -> None:
    """Backlight off before the rest of the cleanup, which takes about half of the second there is."""
    if display is None:
        return
    try:
        display.set_brightness(0)
    except Exception:
        pass   # the display's own close() tries once more and reports it
