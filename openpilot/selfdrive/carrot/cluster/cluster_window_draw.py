"""Draws the window on the side of the turn signal (cluster_window.py)."""
from __future__ import annotations

import math
import time

import pyray as rl

import cluster_layout3 as L3
import cluster_reverse as RV
import cluster_window as W
from cluster_config import CLUSTER_SCREEN_MODE_NAVI
from cluster_ar_draw import CameraPicture

SETTINGS_S, RETRY_S, BROKEN_S = 0.5, 10.0, 30.0
SPEED_CY, SPEED_SIZE = 46.0, 78.0       # px: above the left window that hides the speed, half as large as that
HUD_SPEED_W = 168.0                      # px: the small speed's card on the screens with the road or the map of display mode 1
SPEED_GAP, SIGN_PAD = 20.0, 12.0        # after the traffic light's card; around the limit sign over the window
# Each point's place in the camera's picture is cluster_window.Sight.at. The light of the comma's infrared lamp, and what of the sun's the camera
# sees as such, looks purple: more of red and of blue than of green. It is taken away, a red light has no blue. What is left has hardly any
# colour but that of lamps, goes from the panel's dark to a white that does not dazzle, and is dark outside of the glass.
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
uniform vec4 lean;
uniform vec4 card;
uniform vec4 grain;
uniform vec4 fill;
uniform vec4 edge[4];
void main() {
    vec2 p = span.xy + fragTexCoord * span.zw;
    p = vec2(p.x * lean.x - p.y * lean.y, p.x * lean.y + p.y * lean.x);
    vec2 aside = vec2(p.x * turn.x + turn.y, p.y);
    float r = max(length(aside), 0.0001);
    float angle = atan(r, turn.x - p.x * turn.y);
    vec2 at = lens.zw + lens.xy * aside * (angle * (1.0 - turn.z * angle * angle) / r);
    vec2 d = grain.xy;
    float y = texture2D(texture0, at).r;
    float around = 0.25 * (texture2D(texture0, at + d).r + texture2D(texture0, at - d).r
                         + texture2D(texture0, at + vec2(d.x, -d.y)).r + texture2D(texture0, at + vec2(-d.x, d.y)).r);
    y = 1.164383 * (mix(y, around, 0.8 * grain.z) - 0.062745);
    vec2 e = d * 3.0;
    float u = 0.25 * (texture2D(texture1, at + e).r + texture2D(texture1, at - e).r
                    + texture2D(texture1, at + vec2(e.x, -e.y)).r + texture2D(texture1, at + vec2(-e.x, e.y)).r) - 0.501961;
    float v = 0.25 * (texture2D(texture2, at + e).r + texture2D(texture2, at - e).r
                    + texture2D(texture2, at + vec2(e.x, -e.y)).r + texture2D(texture2, at + vec2(-e.x, e.y)).r) - 0.501961;
    vec3 rgb = clamp(vec3(y + 1.596027 * v, y - 0.391762 * u - 0.812968 * v, y + 2.017232 * u), 0.0, 1.0);
    float lamp = max(0.0, min(rgb.r, rgb.b) - rgb.g);
    float indoors = grain.z * smoothstep(0.15, 0.45, lamp / max(max(rgb.r, rgb.b), 0.05));
    rgb = (rgb - vec3(lamp, 0.0, lamp)) * turn.w * (1.0 - 0.6 * indoors);
    float light = dot(rgb, vec3(0.25, 0.62, 0.13));
    float colour = max(rgb.r, max(rgb.g, rgb.b)) - min(rgb.r, min(rgb.g, rgb.b));
    float dark = 0.05 + 0.035 * grain.z;
    float tone = pow(clamp((light - dark) / (1.0 - dark), 0.0, 1.0), 0.75);
    tone = mix(tone, smoothstep(0.0, 1.0, tone), 0.5);
    vec2 px = fragTexCoord * card.xy;
    float glass = 1.0;
    for (int i = 0; i < 4; i++) glass *= smoothstep(-16.0, 6.0, dot(edge[i].xy, px) + edge[i].z);
    glass *= step(0.0, min(min(at.x, at.y), min(1.0 - at.x, 1.0 - at.y)));
    vec3 seen = mix(fill.rgb, vec3(0.80, 0.835, 0.89), tone)
              + (rgb - light) * mix(0.08, 0.62, smoothstep(0.30, 0.75, colour) * (1.0 - indoors));
    vec2 q = abs(px - card.xy * 0.5) - card.xy * 0.5 + card.z;
    float off = length(max(q, 0.0)) + min(max(q.x, q.y), 0.0) - card.z;
    float inside = clamp(0.5 - off, 0.0, 1.0);
    vec3 shown = mix(fill.rgb, seen, mix(0.10, 1.0, glass));
    gl_FragColor = vec4(shown, fragColor.a * inside);
}
"""
DARKEST = 65.0                           # its brightest parts are not made brighter than from this: what is left is noise
AROUND = 1.0                             # px drawn around it, for its edge to be smooth


class WindowPicture(CameraPicture):
  def _make_shader(self) -> None:
    super()._make_shader(FRAGMENT, ("texture1", "texture2", "span", "lens", "turn", "lean", "card", "grain", "fill", "edge"))

  def warm(self) -> None:
    """Making the shader takes 30 ms on a Jetson: not when the first picture is to be shown"""
    if self.shader is None:
      self._make_shader()

  def show(self, picture, place, alpha: float) -> None:
    """picture: the one last prepared, tools/jetlink/hud_window.py's Window"""
    x, y, width, height = place
    left, top, wide, high = picture.crop
    seen, (focal, bend) = W.sight(picture.corners, picture.whole), W.lens_of(picture.whole)
    gain = 255.0 / max(DARKEST, picture.light)
    values = {"span": (seen.left, seen.top, seen.wide, seen.high), "turn": (math.cos(seen.turn), math.sin(seen.turn), bend, gain),
              "lean": (math.cos(seen.lean), math.sin(seen.lean), 0.0, 0.0),
              "lens": (focal / wide, focal / high, (picture.whole[0] * 0.5 - left) / wide, (picture.whole[1] * 0.5 - top) / high),
              "card": (width, height, W.RADIUS, 0.0), "grain": (1.3 / wide, 1.3 / high, min(1.0, max(0.0, (gain - 1.1) / 1.0)), 0.0),
              "fill": [c / 255.0 for c in L3.CARD_FILL],
              "edge": [v for one in W.glass(picture.corners, picture.whole, seen, width, height) for v in (*one, 0.0)]}
    rl.begin_shader_mode(self.shader)
    try:
      for name, texture in zip(("texture1", "texture2"), self.textures[1:], strict=True):
        rl.set_shader_value_texture(self.shader, self.places[name], texture)
      for name, numbers in values.items():
        held = rl.ffi.new("float[]", numbers)     # by name: pyray keeps only its address
        rl.set_shader_value_v(self.shader, self.places[name], held, rl.ShaderUniformDataType.SHADER_UNIFORM_VEC4, len(numbers) // 4)
      across, down = AROUND * wide / width, AROUND * high / height
      rl.draw_texture_pro(self.textures[0], rl.Rectangle(-across, -down, wide + 2.0 * across, high + 2.0 * down),
                          rl.Rectangle(x - AROUND, y - AROUND, width + 2.0 * AROUND, height + 2.0 * AROUND), rl.Vector2(0.0, 0.0),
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
    self.lamp, self.against = (None, -1e9), None

  def _side(self, state, clock: float):
    """(the side whose window is wanted, whether none is from now on). The lamp says it. A lane change goes on after its own is off, until
    the car is over, but not once the other one was on in the midst of it, nor while that is between two flashes."""
    if state.hazard_lights or (state.left_signal and state.right_signal) or RV.reversing(state):
      return None, True
    goes = state.lane_change if state.lane_change in W.SIDES and state.lane_change_phase != "recentering" else None
    if state.left_signal or state.right_signal:
      self.lamp = "left" if state.left_signal else "right", clock
      self.against = goes if goes != self.lamp[0] else None
      return self.lamp[0], False
    if goes != self.against:
      self.against = None
    held = goes != self.lamp[0] and clock - self.lamp[1] < W.HOLD_S
    return (None if held or goes == self.against else goes), False

  def update(self, state, now: float) -> None:
    clock = time.monotonic()
    if clock - self.read >= SETTINGS_S:
      self.read = clock
      try:
        self.on, self.area = self.params.get_bool(W.ON_PARAM), W.read_area(self.params.get(W.AREA_PARAM))
      except Exception:      # not built since these settings are there
        self.on = False
    wanted = self.on and state.onroad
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
      else:
        try:
          self.picture.warm()
        except Exception as exc:      # tried again with the first picture
          print(f"No window shader yet: {exc!r}", flush=True)
    side, ends = self._side(state, clock) if wanted else (None, True)
    frame = self.video.latest() if self.video is not None else None
    leaves = self.view.leaves(side)          # what is there now is drawn until it is gone, the other side's asked for meanwhile
    fresh = not leaves and frame is not None and frame.side == (side or self.view.side) and clock - frame.taken < W.STALE_S
    if fresh and frame is not self.frame:
      fresh = self._prepared(frame, clock)
    self.view.update(now, side, fresh, ends)
    if self.video is not None:
      self.video.look(side if leaves else self.view.side, self.area)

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
  def _window_begin(self, state) -> None:
    """Every frame, before anything is drawn"""
    if W.open_video is None:
      return
    self._draw_ambient_step("window.begin", lambda: self._window().update(state, self._l2_now()))

  def _window(self) -> Shown:
    if "_window_shown" not in self.__dict__:
      self.__dict__["_window_shown"] = Shown()
    return self.__dict__["_window_shown"]

  def _window_close(self) -> None:
    shown = self.__dict__.pop("_window_shown", None)
    if shown is not None:
      shown.close()

  def _l3_window(self, _state, _view) -> None:
    self._draw_window()

  def _l2_window(self, state, pal) -> None:
    self._draw_window()
    alpha = self._window_there("left")
    if alpha > 0.0:
      self._l2_text(self._l2_speed(state), L3.LEFT_CX, SPEED_CY, SPEED_SIZE, L3.with_alpha(pal.fg, alpha), "light", anchor="center", spacing=-2.0)

  def _ambient_window(self, state) -> None:
    self._draw_window()
    self._window_speed(self._ambient_speed_text(state), "medium", L3.LEFT_CX)

  def _hud_window(self, state) -> None:
    """Over the screens of display mode 1 with the road or the map"""
    if not self._window_there("left") and not self._window_there("right"):
      return
    rl.rl_push_matrix()
    rl.rl_scalef(self.width / 1920.0, self.height / 480.0, 1.0)
    try:
      self._draw_window()
      mode = self._effective_screen_mode(state)
      if mode == CLUSTER_SCREEN_MODE_NAVI or self._driving_hud_offset_design_x(mode) <= 0.0:       # else the speed is not under it
        left, wide = W.OUTER + W.WIDE - HUD_SPEED_W, HUD_SPEED_W     # beside the clock and the lamps, or the turn, on a card: over any map
        self._l3_soft_rounded(left, W.OUTER * 0.5, wide, W.TOP - W.OUTER, W.RADIUS, fill=L3.with_alpha(L3.CARD_FILL, self._window_there("left")))
        self._window_speed(self._hud_speed_text(state), "bold", left + wide * 0.5)
    finally:
      rl.rl_pop_matrix()

  def _window_speed(self, text: str, weight: str, x: float) -> None:
    alpha = self._window_there("left")
    if alpha > 0.0:
      self._l3_text(text, x, SPEED_CY, SPEED_SIZE, L3.with_alpha(L3.WHITE, alpha), weight)

  def _window_there(self, side: str) -> float:
    """0..1: how much of that side's window is on the panel"""
    shown = self.__dict__.get("_window_shown")
    if shown is None or shown.frame is None or shown.view.shown <= 0.0 or not side == shown.view.side == shown.frame.side:
      return 0.0
    reverse = self.__dict__.get("_rv_view")      # the road may stay in R, but no window over it
    return float(L3.smoothstep(shown.view.shown)) * (reverse.driving if reverse is not None else 1.0)

  def _l3_small_speed(self, state, view) -> None:
    """The speed, or the auto hold's lamp for its 0, above the left window that hides them (user, 2026-12-29)"""
    alpha = self._window_there("left")
    if alpha <= 0.0:
      return
    metric = bool(getattr(self, "is_metric", True))
    text, x = L3.speed_text(state, metric), L3.LEFT_CX
    signal = state.nav_signal
    if signal is not None and signal.lamp in L3.SIGNAL_SLOT and signal.remaining(view.t) and not self._ffsd_drives(view.t):      # it hangs there
      wide = SPEED_SIZE * L3.HOLD_H * L3.HOLD_ASPECT if view.hold is not None else self._l3_measure(text, SPEED_SIZE, "regular", -0.04)[0]
      x = L3.SIGNAL_X + L3.SIGNAL_W + SPEED_GAP + wide * 0.5
    self._l3_speed_at(state, view, x, SPEED_CY, SPEED_SIZE, alpha)

  def _l3_sign_card(self, cx: float, top: float, bottom: float, width: float, alpha: float) -> None:
    """The limit sign stays where it is, over the left window: on a card, for its distance to be read"""
    alpha *= self._window_there("left")
    if alpha > 0.0:
      wide = width + 2.0 * SIGN_PAD
      self._l3_soft_rounded(cx - wide * 0.5, top - SIGN_PAD, wide, bottom - top + 2.0 * SIGN_PAD, W.RADIUS, fill=L3.with_alpha(L3.CARD_FILL, alpha))

  def _draw_window(self) -> None:
    shown = self.__dict__.get("_window_shown")
    alpha = self._window_there(shown.view.side) if shown is not None and shown.view.side is not None else 0.0
    if alpha <= 0.0:
      return
    side, frame = shown.view.side, shown.frame
    x, y, width, height = W.place(side)
    shown.picture.show(frame, (x, y, width, height), alpha)
    self._l3_soft_rounded(x, y, width, height, W.RADIUS, line=L3.with_alpha(L3.CARD_LINE, alpha), line_w=1.5)
