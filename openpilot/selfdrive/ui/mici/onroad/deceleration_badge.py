"""C4 badges for speed-target progress and navigation-conditioned steering."""
import pyray as rl

from openpilot.selfdrive.carrot.carrot_man_input import get_carrot_man
from openpilot.selfdrive.carrot.deceleration_display import DecelerationState, badge_pick
from openpilot.selfdrive.carrot.noo_display import NooState
from openpilot.system.ui.lib.text_measure import measure_text_cached


def selected_deceleration(sm, started_frame: int) -> DecelerationState | None:
  def fresh(service):
    return sm.valid[service] and sm.alive[service] and sm.recv_frame[service] > 0 and sm.recv_frame[service] >= started_frame

  if not all(fresh(service) for service in ('carState', 'selfdriveState', 'carControl', 'longitudinalPlan')):
    return None
  # without a fresh carrotMan only the E2E badge can show (deceleration_display.badge_pick)
  carrot = get_carrot_man(sm) if fresh('carrotMan') else None
  pick = badge_pick(sm['carState'], sm['selfdriveState'], sm['carControl'], sm['longitudinalPlan'], carrot)
  return pick.state if pick is not None else None


class _StatusBadge:
  WIDTH = 76
  HEIGHT = 26
  INSET = 136
  PERIOD = 1.0
  GREEN = (32, 216, 106, 255)
  ORANGE = (255, 149, 0, 255)
  WHITE = (255, 255, 255, 255)

  def _draw_label(self, rect, font, label, color, *, right=False):
    x = rect.width - self.INSET - self.WIDTH if right else self.INSET
    self._draw_pill(rl.Rectangle(rect.x + x, rect.y + rect.height - 78, self.WIDTH, self.HEIGHT), font, label, color)

  @staticmethod
  def _draw_pill(box, font, label, color):
    rl.draw_rectangle_rounded(box, 0.3, 6, rl.Color(*color))
    size = 18
    measured = measure_text_cached(font, label, size)
    size *= min(1, (box.width - 16) / max(1, measured.x))
    measured = measure_text_cached(font, label, size)
    color = rl.Color(8, 24, 14, 255)
    rl.draw_text_ex(font, label, rl.Vector2(box.x + (box.width - measured.x) / 2,
                                          box.y + (box.height - measured.y) / 2), size, 0, color)


class DecelerationBadge(_StatusBadge):
  def __init__(self):
    self.reset()

  def reset(self):
    self._active_state = None
    self._active_since = 0.0

  def draw(self, rect: rl.Rectangle, font, state: DecelerationState | None, now: float):
    if state is None:
      self.reset()
      return
    label, phase, source = state
    active_state = (source, phase)
    if active_state != self._active_state or now < self._active_since:
      self._active_state = active_state
      self._active_since = now
    # Live curve geometry can alternate at entry/exit. Confirm green briefly;
    # invalid/overridden/disengaged inputs still clear it immediately.
    if phase == 'complete' and source in ('route', 'vturn') and now - self._active_since < 0.3:
      phase = 'decelerating'
    color = self.GREEN if phase == 'complete' else self.WHITE
    if phase == 'decelerating' and (now - self._active_since) % self.PERIOD < 0.6:
      color = self.ORANGE
    self._draw_label(rect, font, label, color)


class NooBadge(_StatusBadge):
  def __init__(self):
    self._state = NooState()

  def reset(self):
    self._state.reset()

  def draw(self, rect: rl.Rectangle, font, meta, moving: bool, now: float):
    color = self._state.update(meta, moving, now)
    if color is not None:
      self._draw_label(rect, font, 'NOO', color, right=True)

  def draw_at(self, box: rl.Rectangle, font, meta, moving: bool, now: float):
    """The same badge in a place of its own (the Carrot layout)."""
    color = self._state.update(meta, moving, now)
    if color is not None:
      # The rim of the badge beside it (jetlink_badge.py): white is lost in a bright sky without
      rl.draw_rectangle_rounded(rl.Rectangle(box.x - 2, box.y - 2, box.width + 4, box.height + 4), 0.3, 6, rl.Color(0, 0, 0, 120))
      self._draw_pill(box, font, 'NOO', color)
