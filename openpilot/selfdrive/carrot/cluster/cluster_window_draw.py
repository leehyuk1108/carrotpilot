"""Draws the window on the side of the turn signal (cluster_window.py)."""
from __future__ import annotations

import math
import time

import pyray as rl

import cluster_layout2 as L2
import cluster_layout3 as L3
import cluster_reverse as RV
import cluster_window as W
from cluster_ar_draw import CameraPicture

SETTINGS_S, RETRY_S, BROKEN_S = 0.5, 10.0, 30.0
RED = (255, 69, 58, 255)
# Each point's place in the camera's picture, cluster_window.Sight.at; its round corners; and the light of the comma's infrared lamp taken
# away, which looks purple: more of red and of blue than of green. A red light has no blue.
FRAGMENT = """
#ifdef GL_ES
precision highp float;
#endif
varying vec2 fragTexCoord;
varying vec4 fragColor;
uniform sampler2D texture0;
uniform sampler2D texture1;
uniform sampler2D texture2;
uniform vec4 span;
uniform vec4 lens;
uniform vec4 turn;
uniform vec4 look;
void main() {
    vec2 p = span.xy + fragTexCoord * span.zw;
    vec2 aside = vec2(p.x * turn.x + turn.y, p.y);
    float r = max(length(aside), 0.0001);
    float angle = atan(r, turn.x - p.x * turn.y);
    vec2 at = lens.zw + lens.xy * aside * (angle * (1.0 - turn.z * angle * angle) / r);
    float y = 1.164383 * (texture2D(texture0, at).r - 0.062745);
    float u = texture2D(texture1, at).r - 0.501961;
    float v = texture2D(texture2, at).r - 0.501961;
    vec3 rgb = clamp(vec3(y + 1.596027 * v, y - 0.391762 * u - 0.812968 * v, y + 2.017232 * u), 0.0, 1.0);
    float lamp = max(0.0, min(rgb.r, rgb.b) - rgb.g);
    rgb = pow(clamp((rgb - vec3(lamp, 0.0, lamp)) * look.w, 0.0, 1.0), vec3(0.75));
    rgb *= step(0.0, min(min(at.x, at.y), min(1.0 - at.x, 1.0 - at.y)));
    vec2 out_by = max(abs(fragTexCoord - 0.5) * look.xy - look.xy * 0.5 + look.z, 0.0);
    gl_FragColor = vec4(rgb, fragColor.a * clamp(0.5 + look.z - length(out_by), 0.0, 1.0));
}
"""


class WindowPicture(CameraPicture):
  def _make_shader(self) -> None:
    super()._make_shader(FRAGMENT, ("texture1", "texture2", "span", "lens", "turn", "look"))

  def show(self, picture, place, alpha: float) -> None:
    """picture: the one last prepared, tools/jetlink/hud_window.py's Window"""
    x, y, width, height = place
    left, top, wide, high = picture.crop
    seen, (focal, bend) = W.sight(picture.corners, picture.whole), W.lens_of(picture.whole)
    values = {"span": (seen.left, seen.top, seen.wide, seen.high), "turn": (math.cos(seen.turn), math.sin(seen.turn), bend, 0.0),
              "lens": (focal / wide, focal / high, (picture.whole[0] * 0.5 - left) / wide, (picture.whole[1] * 0.5 - top) / high),
              "look": (width, height, W.RADIUS, 255.0 / max(90.0, picture.light))}
    rl.begin_shader_mode(self.shader)
    try:
      for name, texture in zip(("texture1", "texture2"), self.textures[1:], strict=True):
        rl.set_shader_value_texture(self.shader, self.places[name], texture)
      for name, four in values.items():
        held = rl.ffi.new("float[4]", four)     # by name: pyray keeps only its address
        rl.set_shader_value(self.shader, self.places[name], held, rl.ShaderUniformDataType.SHADER_UNIFORM_VEC4)
      rl.draw_texture_pro(self.textures[0], rl.Rectangle(0.0, 0.0, wide, high), rl.Rectangle(x, y, width, height), rl.Vector2(0.0, 0.0),
                          0.0, rl.Color(255, 255, 255, int(255 * alpha)))
    finally:
      rl.end_shader_mode()


class Shown:
  """What the window view keeps between frames."""
  def __init__(self) -> None:
    from openpilot.common.params import Params
    self.params, self.on, self.area, self.read = Params(), False, None, -1e9
    self.view, self.picture = W.WindowView(), WindowPicture()
    self.video = self.frame = None
    self.retry = self.broken = 0.0
    self.lamp = None, -1e9

  def _side(self, state, clock: float):
    """(the side whose window is wanted, whether none is from now on). The lamp says it. A lane change goes on after its own is off, but
    not against the other one, nor while that is between two flashes."""
    if state.hazard_lights or (state.left_signal and state.right_signal) or RV.reversing(state):
      return None, True
    if state.left_signal or state.right_signal:
      self.lamp = "left" if state.left_signal else "right", clock
      return self.lamp[0], False
    side = L3.signal_side(state)
    return (None if side != self.lamp[0] and clock - self.lamp[1] < W.HOLD_S else side), False

  def update(self, state, now: float, fits: bool) -> None:
    clock = time.monotonic()
    if clock - self.read >= SETTINGS_S:
      self.read = clock
      try:
        self.on, self.area = self.params.get_bool(W.ON_PARAM), W.read_area(self.params.get(W.AREA_PARAM))
      except Exception:      # not built since these settings are there
        self.on = False
    wanted = self.on and fits and state.onroad
    if self.video is not None and (self.video.failed or not wanted):
      if self.video.failed:
        self.retry = clock + RETRY_S
      self.video.close()
      self.video = None
    if wanted and self.video is None and clock >= self.retry:
      try:
        self.video = W.open_video()
      except OSError as exc:
        self.retry = clock + RETRY_S
        print(f"No window picture: {exc!r}", flush=True)
    side, ends = self._side(state, clock) if wanted else (None, True)
    frame = self.video.latest() if self.video is not None else None
    fresh = frame is not None and frame.side == (side or self.view.side) and clock - frame.taken < W.STALE_S
    if fresh and frame is not self.frame:
      fresh = self._prepared(frame, clock)
    beside = L2.beside_us(state)
    danger = {"left": state.left_blindspot or beside[0], "right": state.right_blindspot or beside[1]}.get(side or self.view.side, False)
    self.view.update(now, side, fresh, bool(state.safety_sign_type is not None and L3.safety_sign(state) is not None), danger, ends)
    if self.video is not None:
      self.video.look(self.view.side, self.area)

  def _prepared(self, frame, clock: float) -> bool:
    """On the graphics card, ready to be drawn"""
    if clock < self.broken:
      return False
    try:
      self.picture.prepare(frame)
    except Exception as exc:
      print(f"No window picture: {exc!r}", flush=True)
      self.picture.close()
      self.frame, self.broken = None, clock + BROKEN_S
      return False
    self.frame = frame
    return True

  def close(self) -> None:
    if self.video is not None:
      self.video.close()
      self.video = None
    self.picture.close()


class WindowDrawMixin:
  def _window_begin(self, state, fits: bool) -> None:
    """fits: the layout has a place for it. Every frame, before anything is drawn"""
    if W.open_video is None:
      return
    self._draw_ambient_step("window.begin", lambda: self._window().update(state, self._l2_now(), fits))

  def _window(self) -> Shown:
    if "_window_shown" not in self.__dict__:
      self.__dict__["_window_shown"] = Shown()
    return self.__dict__["_window_shown"]

  def _window_close(self) -> None:
    shown = self.__dict__.pop("_window_shown", None)
    if shown is not None:
      shown.close()

  def _l2_window(self, _state, _palette) -> None:
    self._draw_window(2)

  def _l3_window(self, _state, _view) -> None:
    self._draw_window(3)

  def _draw_window(self, layout: int) -> None:
    shown = self.__dict__.get("_window_shown")
    if shown is None or shown.frame is None or shown.view.shown <= 0.0 or shown.frame.side != shown.view.side:
      return
    view, frame = shown.view, shown.frame
    alpha = float(L3.smoothstep(view.shown))
    x, y, width, height = W.place(view.side, W.sight(frame.corners, frame.whole).aspect, layout, float(L3.smoothstep(view.sign)))
    x += (1.0 - alpha) * (-W.SLIDE if view.side == "left" else W.SLIDE)
    shown.picture.show(frame, (x, y, width, height), alpha)
    danger = float(L3.smoothstep(view.danger))
    line = tuple(int(a + (b - a) * danger) for a, b in zip((255, 255, 255), RED[:3], strict=True))
    self._l3_soft_rounded(x, y, width, height, W.RADIUS, line=(*line, int(255 * alpha * (0.22 + 0.78 * danger))), line_w=2.0 + 4.0 * danger)
