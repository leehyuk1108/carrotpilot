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
L2_ALERT_H, CLEAR = 84.0, 10.0          # the highest banner of layout 2; px between cards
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
uniform vec4 card;
uniform vec4 grain;
uniform vec4 fill;
uniform vec4 warm;
uniform vec4 edge[4];
void main() {
    vec2 p = span.xy + fragTexCoord * span.zw;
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
    float glow = clamp(1.0 - max(off, 0.0) / card.w, 0.0, 1.0);
    glow = warm.a * 0.50 * glow * glow * smoothstep(0.30, 1.0, px.y / card.y);
    float whole = inside + (1.0 - inside) * glow;
    gl_FragColor = vec4((shown * inside + warm.rgb * (1.0 - inside) * glow) / max(whole, 0.001), fragColor.a * whole);
}
"""
GLOW = 46.0                              # px around it that the light under it reaches


class WindowPicture(CameraPicture):
  def _make_shader(self) -> None:
    super()._make_shader(FRAGMENT, ("texture1", "texture2", "span", "lens", "turn", "card", "grain", "fill", "warm", "edge"))

  def show(self, picture, place, alpha: float, warm, danger: float) -> None:
    """picture: the one last prepared, tools/jetlink/hud_window.py's Window"""
    x, y, width, height = place
    left, top, wide, high = picture.crop
    seen, (focal, bend) = W.sight(picture.corners, picture.whole).narrower(width / height), W.lens_of(picture.whole)
    gain = 255.0 / max(90.0, picture.light)
    values = {"span": (seen.left, seen.top, seen.wide, seen.high), "turn": (math.cos(seen.turn), math.sin(seen.turn), bend, gain),
              "lens": (focal / wide, focal / high, (picture.whole[0] * 0.5 - left) / wide, (picture.whole[1] * 0.5 - top) / high),
              "card": (width, height, W.RADIUS, GLOW), "grain": (1.3 / wide, 1.3 / high, min(1.0, max(0.0, (gain - 1.1) / 1.0)), 0.0),
              "fill": [c / 255.0 for c in L3.CARD_FILL], "warm": (*(c / 255.0 for c in warm[:3]), danger),
              "edge": [v for one in W.glass(picture.corners, picture.whole, seen, width, height) for v in (*one, 0.0)]}
    rl.begin_shader_mode(self.shader)
    try:
      for name, texture in zip(("texture1", "texture2"), self.textures[1:], strict=True):
        rl.set_shader_value_texture(self.shader, self.places[name], texture)
      for name, numbers in values.items():
        held = rl.ffi.new("float[]", numbers)     # by name: pyray keeps only its address
        rl.set_shader_value_v(self.shader, self.places[name], held, rl.ShaderUniformDataType.SHADER_UNIFORM_VEC4, len(numbers) // 4)
      across, down = GLOW * wide / width, GLOW * high / height
      rl.draw_texture_pro(self.textures[0], rl.Rectangle(-across, -down, wide + 2.0 * across, high + 2.0 * down),
                          rl.Rectangle(x - GLOW, y - GLOW, width + 2.0 * GLOW, height + 2.0 * GLOW), rl.Vector2(0.0, 0.0),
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
    scene = self._l2_view
    alert = float(L3.smoothstep(scene.alert_opacity)) if scene.alert is not None else 0.0
    self._draw_window(2, W.TOP + (L2.ALERT_TOP_Y + L2_ALERT_H + CLEAR - W.TOP) * alert)

  def _l3_window(self, _state, view) -> None:
    self._draw_window(3, self._window_top(view), W.BOTTOM + (L3.CONTENT_Y + L3.ROUTE_Y - CLEAR - W.BOTTOM) * float(L3.smoothstep(view.nav)))

  def _window_top(self, view) -> float:
    """Under the turn card, the shift light and an alert's banner, when they are there"""
    after = view.guidance is not None and L2.next_turn(view.guidance) is not None
    under = L3.CONTENT_Y + L3.TBT_Y + L3.TBT_H + (L3.NEXT_TAB_H if after else 0.0)
    top = W.TOP + max(0.0, under + CLEAR - W.TOP) * float(L3.smoothstep(view.nav))
    if view.shift > 0:
      top += max(0.0, L3.CONTENT_Y + L3.shift_cy(view.nav, after) + L3.SHIFT_H * 0.5 + CLEAR - top) * float(L3.smoothstep(view.shift_alpha))
    scene = self._l2_view
    if scene.alert is not None:
      banner = L3.alert_top(L3.DESIGN_W, view.nav, after)
      banner -= (banner - L3.ALERT_AR_Y) * self._ar_amount() * (1.0 - view.nav)
      big = int(getattr(scene.alert, "size", 1) or 1) >= 2
      top += max(0.0, banner + L3.ALERT_H[(big, True)] + CLEAR - top) * float(L3.smoothstep(scene.alert_opacity))
    return top

  def _draw_window(self, layout: int, top: float, bottom: float = W.BOTTOM) -> None:
    shown = self.__dict__.get("_window_shown")
    if shown is None or shown.frame is None or shown.view.shown <= 0.0 or shown.frame.side != shown.view.side:
      return
    view, frame = shown.view, shown.frame
    alpha = float(L3.smoothstep(view.shown))
    x, y, width, height = W.place(view.side, W.sight(frame.corners, frame.whole).aspect, layout, float(L3.smoothstep(view.sign)), top, bottom)
    x += (1.0 - alpha) * (-W.SLIDE if view.side == "left" else W.SLIDE)
    danger, warm = float(L3.smoothstep(view.danger)), L2.layout2_palette(True).bsm
    shown.picture.show(frame, (x, y, width, height), alpha, warm, danger)
    line = tuple(int(a + (b - a) * danger) for a, b in zip(L3.CARD_LINE, (*warm[:3], 130), strict=True))
    self._l3_soft_rounded(x, y, width, height, W.RADIUS, line=L3.with_alpha(line, alpha), line_w=1.5)
