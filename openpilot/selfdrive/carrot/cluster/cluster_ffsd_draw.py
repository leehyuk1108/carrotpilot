"""ClusterHudDisplayMode 5, the HLV cluster: layout 3 with a road in its middle that is seen by a camera which stands where it is
best by itself (cluster_ffsd_camera.py). It is also what mode 4 (HLV + AR) shows while there is no picture, and in R.

A mixin of the renderer beside cluster_road_draw, which draws the road for either; our car is a model here (cluster_ffsd_ego.py).
"""
from __future__ import annotations

import math
from dataclasses import replace

import numpy as np
import pyray as rl

try:
  import cluster_ar as AR
  import cluster_ffsd_ego as EGO
  import cluster_layout2 as L2
  import cluster_layout3 as L3
  import cluster_ffsd_scene as SC
  import cluster_reverse as RV
  import cluster_road as R
  from cluster_config import CLUSTER_DISPLAY_MODE_LAYOUT3
  from cluster_ffsd_camera import AutoView, Pose, bend_turn, least, mix
  from cluster_ffsd_road import BUMPER_M
  from cluster_ffsd_signal import CY as LIGHT_CY, NavLight
  from cluster_reverse_draw import half_degrees
  from cluster_road_draw import CLAY_LENGTH_M, ClayModels, draw_deep, upload
except ModuleNotFoundError:
  from openpilot.selfdrive.carrot.cluster import cluster_ar as AR
  from openpilot.selfdrive.carrot.cluster import cluster_ffsd_ego as EGO
  from openpilot.selfdrive.carrot.cluster import cluster_layout2 as L2
  from openpilot.selfdrive.carrot.cluster import cluster_layout3 as L3
  from openpilot.selfdrive.carrot.cluster import cluster_ffsd_scene as SC
  from openpilot.selfdrive.carrot.cluster import cluster_reverse as RV
  from openpilot.selfdrive.carrot.cluster import cluster_road as R
  from openpilot.selfdrive.carrot.cluster.cluster_config import CLUSTER_DISPLAY_MODE_LAYOUT3
  from openpilot.selfdrive.carrot.cluster.cluster_ffsd_camera import AutoView, Pose, bend_turn, least, mix
  from openpilot.selfdrive.carrot.cluster.cluster_ffsd_road import BUMPER_M
  from openpilot.selfdrive.carrot.cluster.cluster_ffsd_signal import CY as LIGHT_CY, NavLight
  from openpilot.selfdrive.carrot.cluster.cluster_reverse_draw import half_degrees
  from openpilot.selfdrive.carrot.cluster.cluster_road_draw import CLAY_LENGTH_M, ClayModels, draw_deep, upload

# where our rear bumper and the horizon are on the panel: without navigation, and with its arrows of the lanes at the top and its
# arrival card at the bottom
BUMPER_Y, HORIZON_Y = (408.0, 370.0), (46.0, 70.0)
HORIZON_UP, HORIZON_DOWN = (16.0, 2.0), 14.0       # what the speed makes of that, at most
# at a stop: from high up, some 18 m of the road ahead of our car on the panel
OVER = Pose(0.14, math.radians(50.0), 0.0)
OVER_NAV = Pose(0.22, math.radians(47.0), 0.0)
# in R: from right above our car, as big as on the other modes' screen for it (cluster_reverse)
TOP = Pose(0.36, math.radians(101.0), 0.0, math.radians(15.0))
TOP_CLEAR = 0.55               # by so much of the way there the road and who is on it are gone: only our car, and what reversing needs
TOP_GLOW_RX = 330.0            # the light on the ground must not reach the field's sides
SENSOR_UP_M = 0.55             # the sensors are in the bumper
FIELD_SIDE_X = R.SIGHT_LEFT - 4.0, R.SIGHT_RIGHT + 4.0       # what is beside the field goes out alone there
TURN_DARK_Y, LANES_DARK_Y = (98.0, 138.0), (58.0, 86.0)      # _ffsd_behind_turn: the road, and then what stands on it
WHOLE_TOP_Y, WHOLE_TOP_LANES_Y, WHOLE_SIDE = 12.0, 88.0, 110.0  # a car that is to be seen whole is below that, and so far from the field's sides
FIELD_EDGE = 4.0               # what the soft edges of lines need beside the field
FIELD_FADE = 190.0             # over so many pixels at its sides everything on the road goes over into the dark beside it
CROSS_M, CROSS_Y = 60.0, (70.0, 128.0)       # the middle of a junction that is nearer than that is no higher on the panel then, if that will do
BEND_AT_M, BEND_FULL_M = 30.0, 5.0     # as far to the side as this there: all of what the camera turns for a bend
KIND_SCALE = {"moto": 1.15, "ped": 1.25}       # as big as they are they would hardly be seen; cars are as our own is
SHADE_TURN = math.radians(1.5)         # our car is lit anew when it is seen from this much elsewhere (without its pictures)
LAMP_OVER_M = 0.003                    # a lamp's light lies just over the lamp
TAIL_LEVEL = {"traverse": 0.55, "bolt": 0.9, "elantra": 0.5}       # the tail lamps of the light they brake with; a Bolt and an Elantra have them apart
# the lamps in front for what the car reports (_l2_exterior_lamps): the running lights, the low beam and the high beam
FRONT_LIGHT = (0.0, 0.0, 0.0), (0.9, 0.0, 0.0), (1.0, 1.0, 0.0), (1.0, 1.0, 1.0)


def field_sides() -> list[tuple]:
  """The dark that lies over both sides of the field, for rl.draw_rectangle_gradient_h."""
  xs = np.round(np.linspace(-FIELD_EDGE, FIELD_FADE, 13)).astype(int).tolist()
  paint = [rl.Color(*L3.BG[:3], round(255.0 * float(1.0 - R.smooth(x, 0.0, FIELD_FADE)))) for x in xs]
  out, left, right, tall = [], round(R.SIGHT_LEFT), round(R.SIGHT_RIGHT), math.ceil(R.PANEL_H)
  for a, b, one, other in zip(xs[:-1], xs[1:], paint[:-1], paint[1:], strict=True):
    out += [(left + a, 0, b - a, tall, one, other), (right - b, 0, b - a, tall, other, one)]
  return out


FIELD_SIDES = field_sides()


def body(car: SC.Seen, look: R.Look) -> tuple[float, float, float, float]:
  """His scale, half his width, his length and his height as he is drawn."""
  kind = max(car.kinds, key=lambda item: item[1])[0]
  scale = KIND_SCALE.get(kind, look.car_scale)
  width, height = L2.KIND_SIZE_M.get(kind, L2.KIND_SIZE_M["car"])
  return scale, width * 0.5 * scale, CLAY_LENGTH_M[kind] * scale, height * scale


def corners(car: SC.Seen, look: R.Look) -> np.ndarray:
  """The eight of the box around him, ahead, right and up."""
  _scale, half, length, height = body(car, look)
  way = -1.0 if car.ahead < 0.0 else 1.0               # he is put by his end that is nearer to us
  along, across = np.array((car.ahead, car.right)) * way * length, np.array((-car.right, car.ahead)) * half
  ground = [(car.x + t * along[0] + s * across[0], car.y + t * along[1] + s * across[1]) for t in (0.0, 1.0) for s in (-1.0, 1.0)]
  return np.array([(*place, up) for up in (0.0, height) for place in ground])


def road_width(ground) -> float | None:
  """Of our side of the road when the message counts its lanes, else between the edges that the model sees."""
  told = ground.message
  if ground.amount > 0.0 and told is not None and told.lane_count > 0 and told.lane_width > 0.0:
    return told.lane_count * told.lane_width
  if ground.known > 0.5 and all(ground.kerb_told):
    left, right = (float(np.interp(10.0, np.maximum.accumulate(ground.q[:, 0]), side)) for side in ground.beside_now()[:2])
    return right - left
  return None


def road_bend(ground) -> float:
  """-1 left .. 1 right: the way that we drive."""
  return max(-1.0, min(1.0, float(ground.route.beside(BEND_AT_M)) / BEND_FULL_M)) if ground.route.told is not None else 0.0


def picture(path):
  """A texture that stays sharp and quiet at every size. Some builds of raylib read no JPEG; Pillow does."""
  image = rl.load_image(str(path)) if path.suffix != ".jpg" else None
  if image is None or not rl.is_image_valid(image):
    from PIL import Image
    with Image.open(path) as source:
      width, height, data = *source.size, source.convert("RGB").tobytes()
    held = rl.ffi.from_buffer("unsigned char[]", data)
    texture = rl.load_texture_from_image(rl.Image(rl.ffi.cast("void *", held), width, height, 1, rl.PixelFormat.PIXELFORMAT_UNCOMPRESSED_R8G8B8))
  else:
    texture = rl.load_texture_from_image(image)
    rl.unload_image(image)
  if not rl.is_texture_valid(texture):
    raise RuntimeError(f"no texture for {path.name}")
  held = rl.ffi.new("Texture2D *", texture)
  rl.gen_texture_mipmaps(held)
  rl.set_texture_filter(held[0], rl.TextureFilter.TEXTURE_FILTER_TRILINEAR)
  rl.set_texture_filter(held[0], rl.TextureFilter.TEXTURE_FILTER_ANISOTROPIC_8X)
  rl.set_texture_wrap(held[0], rl.TextureWrap.TEXTURE_WRAP_CLAMP)
  return held[0]


class SkinnedEgo:
  """Our car with its pictures. What shines on it is worked out by the GPU."""

  def __init__(self, model: EGO.Model) -> None:
    self.held, self.pictures, self.shader = [], [], None
    self.parts, self.quick, self.rolling = model.parts, model.quick, EGO.Rolling()
    try:
      for path in (model.skin, model.glow):
        self.pictures.append(picture(path))
      self.shader = skin_shader()
      self.places = {name: rl.get_shader_location(self.shader, name) for name in ("eye", "level", "over", "quick", "front")}
      if min(self.places.values()) < 0:
        raise RuntimeError("no shader for our car")
      self.material = rl.load_material_default()
      self.material.shader = self.shader
      for part in model.parts:
        gloss = np.full((len(part.points), 4), 255, np.uint8)
        gloss[:, 0] = np.round(part.gloss * 255.0)
        self.held.append(upload(part.points, gloss, part.faces, normals=part.normals, places=part.places))
    except Exception:
      self.close()
      raise

  def _set(self, name: str, *values: float) -> None:
    kinds = rl.ShaderUniformDataType
    kind = {1: kinds.SHADER_UNIFORM_FLOAT, 3: kinds.SHADER_UNIFORM_VEC3, 4: kinds.SHADER_UNIFORM_VEC4}[len(values)]
    held = rl.ffi.new("float[]", values)          # by name: pyray keeps only its address
    rl.set_shader_value(self.shader, self.places[name], held, kind)

  def roll(self, speed: float, dt: float) -> None:
    radius = max((part.radius for part in self.parts), default=0.0)
    if radius > 0.0:
      self.rolling.step(speed, dt, radius)

  def draw(self, eye: R.Sight, lamps, front, steering: float = 0.0) -> None:
    """lamps: _l2_ego_lamp_levels(); front: one of FRONT_LIGHT."""
    scale = eye.look.ego_scale
    ex, ey, ez = eye.eye
    self._set("eye", ey / scale, ez / scale, (ex - R.EGO_MIDDLE_M) / scale)
    self._set("quick", 0.0, 1.0, 0.0, 0.0)
    where = eye.matrix(R.EGO_MIDDLE_M, 0.0, 0.0, 1.0, scale)
    whole = rl.Matrix(*where)
    skin, glow = self.pictures
    for held, part in zip(self.held, self.parts, strict=True):
      lamp, matrix = part.lamp, whole
      level = EGO.NIGHT if lamp is None else front[0] and 1.0 if lamp == EGO.HEAD else float(lamps[lamp]) if lamp < len(lamps) else 0.0
      if level <= 0.004:
        continue
      if self.quick is not None:
        self._set("quick", self.rolling.blur if part.hub is not None else 0.0, *self.quick)
      if part.hub is not None:
        matrix = rl.Matrix(*(np.reshape(where, (4, 4)) @ self.rolling.matrix(part, steering)).ravel().tolist())
      self._set("level", level)
      self._set("over", 0.0 if lamp is None else LAMP_OVER_M)
      self._set("front", *(front if lamp == EGO.HEAD else FRONT_LIGHT[0]))
      self.material.maps[0].texture = skin if lamp is None else glow
      if lamp is None:
        draw_deep([(held[0], self.material)], matrix, False)
        continue
      rl.begin_blend_mode(rl.BlendMode.BLEND_ADDITIVE)
      try:
        draw_deep([(held[0], self.material)], matrix, False)
      finally:
        rl.end_blend_mode()

  def close(self) -> None:
    for held in self.held:
      rl.unload_mesh(held[0])
    for texture in self.pictures:
      rl.unload_texture(texture)
    if self.shader is not None:
      rl.unload_shader(self.shader)
    material = self.__dict__.pop("material", None)
    if material is not None:
      rl.mem_free(material.maps)
    self.held, self.pictures, self.shader = [], [], None


def skin_shader():
  try:
    from cluster_renderer import RAYLIB_DESKTOP_CORE_GL_VERSIONS, desktop_core_glsl
  except ModuleNotFoundError:
    from openpilot.selfdrive.carrot.cluster.cluster_renderer import RAYLIB_DESKTOP_CORE_GL_VERSIONS, desktop_core_glsl
  vertex, fragment = EGO.SKIN_VERTEX, EGO.SKIN_FRAGMENT
  if rl.rl_get_version() in RAYLIB_DESKTOP_CORE_GL_VERSIONS:
    vertex, fragment = desktop_core_glsl(vertex, vertex=True), desktop_core_glsl(fragment, vertex=False)
  shader = rl.load_shader_from_memory(vertex, fragment)
  if not rl.is_shader_valid(shader):
    raise RuntimeError("no shader for our car")
  return shader


class PaintedEgo:
  """Our car from an older file, without pictures. The light on it is worked out here, anew when it is seen from elsewhere or a lamp changes."""

  def __init__(self, model: EGO.Model) -> None:
    self.parts = model.parts
    self.held, self.material = [], rl.load_material_default()
    self.eye: np.ndarray | None = None
    self.levels: list[float] = []

  def roll(self, _speed: float, _dt: float) -> None:
    pass

  def draw(self, eye: R.Sight, lamps, _front, _steering: float = 0.0) -> None:
    scale = eye.look.ego_scale
    ex, ey, ez = eye.eye
    at = np.array([ey, ez, ex - R.EGO_MIDDLE_M]) / scale
    way = at / np.linalg.norm(at)
    levels = [0.0 if part.lamp is None else round(float(lamps[part.lamp]), 2) for part in self.parts]
    turned = self.eye is None or float(way @ self.eye) < math.cos(SHADE_TURN)
    for i, part in enumerate(self.parts):
      if turned or levels[i] != self.levels[i]:
        paint = EGO.shade(part, at, levels[i])
        if i >= len(self.held):
          self.held.append(upload(part.points, paint, part.faces, True))
        else:
          rl.update_mesh_buffer(self.held[i][0], 3, rl.ffi.cast("void *", paint.ctypes.data), paint.nbytes, 0)
    if turned:
      self.eye = way
    self.levels = levels
    draw_deep([(held[0], self.material) for held in self.held], rl.Matrix(*eye.matrix(R.EGO_MIDDLE_M, 0.0, 0.0, 1.0, scale)), False)

  def close(self) -> None:
    for held in self.held:
      rl.unload_mesh(held[0])
    self.held = []
    rl.unload_material(self.material)


class FfsdDrawMixin:
  display_layout = 0

  @property
  def ffsd_possible(self) -> bool:
    """In mode 5, on the display host"""
    return self.ffsd_mode and not self.ar_mode and AR.open_video is not None

  @property
  def ffsd_mode(self) -> bool:
    """Layout 3 has this road: ClusterHudDisplayMode 5, and 4 under its picture."""
    return self.display_layout == CLUSTER_DISPLAY_MODE_LAYOUT3

  def _ffsd_anew(self) -> None:
    """The road begins anew, and is tried even if it could not be drawn before."""
    for name in ("_ffsd_view", "_ffsd_held", "_ffsd_light", "_road_off_until"):
      self.__dict__.pop(name, None)

  def _ffsd_drives(self, now: float) -> bool:
    """Whether the road is drawn here, and not layout 2's because something is wrong with this one."""
    return self.ffsd_mode and now >= self.__dict__.get("_road_off_until", -math.inf)

  def _ffsd_lights(self, now: float) -> bool:
    """Whether the navigation's traffic light hangs over that road: mode 4 has its turn there."""
    return self._ffsd_drives(now) and not self.ar_mode

  def _ffsd_scene(self, state, view: L3.Layout3View) -> None:
    """The road, and nothing of it beside the middle field: a car next to ours is as wide as the fade at the field's sides."""
    sx, sy = self._l3_scale
    scene, now = self._ffsd_now(), self._l2_now()
    scene.update(state, now)
    eye = self._ffsd_eye(state, view, scene)
    rl.begin_scissor_mode(int((R.SIGHT_LEFT - FIELD_EDGE) * sx), 0, int((R.SIGHT_RIGHT - R.SIGHT_LEFT + 2.0 * FIELD_EDGE) * sx), int(math.ceil(R.PANEL_H * sy)))
    try:
      self._ffsd_road(state, eye, scene)
    finally:
      rl.end_scissor_mode()

  def _ffsd_now(self) -> SC.Scene:
    scene = self.__dict__.get("_ffsd_held")
    if scene is None:
      scene = self.__dict__["_ffsd_held"] = SC.Scene()
    return scene

  def _ffsd_eye(self, state, view: L3.Layout3View, scene: SC.Scene) -> R.Sight:
    camera = self.__dict__.get("_ffsd_view")
    if camera is None:
      camera = self.__dict__["_ffsd_view"] = AutoView()
    ground, nav = scene.ground, L3.smoothstep(view.nav)
    over = mix(OVER, OVER_NAV, nav)
    bumper = BUMPER_Y[0] + (BUMPER_Y[1] - BUMPER_Y[0]) * nav
    cross = ground.crossing() if ground.amount > 0.0 else None
    see = R.to_see(over, bumper, cross, CROSS_Y[0] + (CROSS_Y[1] - CROSS_Y[0]) * nav) - over.ln if cross is not None and cross < CROSS_M else -math.inf
    route = ground.route
    turn = bend_turn(route.at, route.length if route.known(scene.motion.t) else 0.0, abs(scene.motion.speed), ground.changes)
    horizon, up = (v[0] + (v[1] - v[0]) * nav for v in (HORIZON_Y, HORIZON_UP))
    pitch, *pitches = (R.pitch_for(bumper, y) for y in (horizon, horizon + HORIZON_DOWN, horizon - up))
    base = Pose(0.0, pitch, 0.0)

    def room() -> float:
      """How much further away the camera has to be for all of those to be seen who come before us."""
      whole = [corners(car, R.FFSD) for car in scene.before]
      if not whole:
        return 0.0
      places, row = np.concatenate(whole), self.__dict__.get("_l3_lane_row")
      top = WHOLE_TOP_LANES_Y if row is not None and row.alpha > 0.0 or self._ffsd_light_above() > 0.0 else WHOLE_TOP_Y
      return least(lambda much: R.spare(camera.pose(base, over, pitches, much), bumper, places, top, WHOLE_SIDE))
    reverse, (left, right) = self.__dict__.get("_rv_view"), L2.turn_signals(state)
    camera.update(self._l2_now(), state.speed_kph if state.speed_known else None, road_width(ground), road_bend(ground), see, turn,
                  reverse is not None and reverse.shown, room, int(right) - int(left))
    pose = camera.pose(base, over, pitches)
    pose, up = Pose(pose.ln, pose.pitch, pose.yaw + scene.sway.value), self._ffsd_up()
    if up <= 0.0:
      return R.Sight(pose, bumper)
    return R.Sight(R.upright(pose, TOP, up), bumper + (RV.BUMPER_Y - bumper) * up)

  def _ffsd_up(self) -> float:
    """How far the camera is to right above our car, 0..1."""
    camera = self.__dict__.get("_ffsd_view")
    up = max(0.0, min(1.0, camera.back.value)) if camera is not None and camera.back is not None else 0.0
    return up if up > 1e-3 else 0.0

  def _ffsd_reverse_steps(self, state, view: L3.Layout3View, screen: RV.ReverseView) -> None:
    """Into R the same camera rises over our car. The road goes out meanwhile, as what is beside it, and gives its place to what reversing needs."""
    left, right = RV.MOVE_Y * (1.0 - screen.driving), RV.MOVE_X * (1.0 - screen.driving)
    aside = 0.0 if self.ar_mode else right                                 # mode 4 has the turn at the top centre
    self._ar_leave(screen.driving)
    a, before = screen.driving, view
    view = replace(view, nav=view.nav * a, sign_alpha=view.sign_alpha * a, shift_alpha=view.shift_alpha * a)
    self._l3_steps(("bsd", "scene"), state, view)
    if screen.driving > 0.0:
      self._rv_moved(0.0, left, lambda: self._l3_steps(("cruise", "pedals", "wheel"), state, view))
      self._rv_moved(right, 0.0, lambda: self._l3_steps(("music",), state, before))         # (as large as with the turn over it)
    dark = L3.with_alpha(L3.BG, 1.0 - screen.driving)
    self._l2_rect(0.0, 0.0, FIELD_SIDE_X[0], L3.PANEL_H, dark)
    self._l2_rect(FIELD_SIDE_X[1], 0.0, L3.DESIGN_W - FIELD_SIDE_X[1], L3.PANEL_H, dark)
    self._l3_speed(state, view)
    self._l3_steps(("window", "sign", "clock"), state, view)
    self._rv_moved(aside, 0.0, lambda: self._l3_steps(("turn",), state, view))
    self._l3_steps(("route", "curtain", "small_speed"), state, view)
    above = screen.shown or screen.progress > RV.DRIVING_OUT                # our car is where they are
    self._l3_steps(("lanes",), state, replace(view, guidance=None) if above else view)
    self._l3_steps(("shift",), state, view)
    if screen.alpha > 0.0:
      self._draw_ambient_step("l3.reverse", lambda: self._rv_words(state, screen, RV.MOVE_X * (1.0 - screen.alpha), RV.MOVE_Y * (1.0 - screen.alpha)))
    self._l3_steps(("arrows", "nav_signal", "alert"), state, view)

  def _ffsd_road(self, state, eye: R.Sight, scene: SC.Scene) -> None:
    """The whole drawn road, in panel coordinates."""
    canvas, up = self._road_canvas_held(), self._ffsd_up()
    seen = 1.0 - L3.smoothstep(min(1.0, up / TOP_CLEAR))
    if seen > 0.0:
      self._ffsd_ground(canvas, state, eye, scene)
    if up > 0.0:
      self._ffsd_under(canvas, eye, up, seen, state)
    self._ffsd_behind_turn(canvas, eye, TURN_DARK_Y)
    self._ffsd_things(canvas, eye, state, scene, seen)
    self._ffsd_behind_turn(canvas, eye, LANES_DARK_Y)

  def _ffsd_ground(self, canvas, state, eye: R.Sight, scene: SC.Scene) -> None:
    """What lies on the ground: the light, the lines and the paint, and our way."""
    on = self._l2_exterior_lamps(state)
    if on >= 2:
      canvas.grid(*R.beams(eye, on))
    lit = SC.lane_light(scene, eye, self._l2_now())
    if lit is not None:
      canvas.grid(*lit)
    for surface in SC.road_lines(scene, eye):
      canvas.strips(*surface)
    painted = SC.marks(scene, eye)
    if painted is not None:
      canvas.grid(*painted[:2])
    way = SC.route(scene, eye, self._l2_view.path_opacity, self._road_way_paint(state))
    if way is not None:
      canvas.strips(*way)
      if painted is not None and painted[2].any():          # a little of the paint under it is seen through it
        canvas.grid(painted[0][painted[2]], painted[1][painted[2]] * (1.0, 1.0, 1.0, R.MARK_UNDER))

  def _ffsd_nav_light(self, state, view: L3.Layout3View) -> None:
    light = self.__dict__.setdefault("_ffsd_light", NavLight())
    row, reverse = self.__dict__.get("_l3_lane_row"), self.__dict__.get("_rv_view")
    light.update(state.nav_signal, view.t, row is not None and row.alpha > 0.0, reverse is not None and (reverse.shown or reverse.progress > RV.DRIVING_OUT))
    if light.alpha > 0.0:
      wide = L3.SIGNAL_W if light.seconds is not None else L3.SIGNAL_LAMPS_W
      self._l3_signal_pill(light.lamp, light.seconds, light.x - wide * 0.5, LIGHT_CY, L3.smoothstep(light.alpha))

  def _ffsd_light_above(self) -> float:
    light = self.__dict__.get("_ffsd_light")
    return light.over_road if light is not None and not self.ar_mode else 0.0

  def _ffsd_under(self, canvas, eye: R.Sight, up: float, seen: float, state) -> None:
    """Into R: so much of the ground is still seen, and where our rear will go lies on it."""
    if 0.0 < seen < 1.0:
      rows, cols = np.meshgrid((0.0, R.PANEL_H), (eye.left - FIELD_EDGE, eye.right + FIELD_EDGE), indexing="ij")
      canvas.grid(np.stack([cols, rows], axis=-1), R.rgba(L3.BG[:3], np.full((2, 2), 1.0 - seen)))
    canvas.glow(RV.CAR_CX, RV.GROUND_CY, TOP_GLOW_RX, RV.GROUND_RY, RV.GROUND_STOPS, up)
    steer = self._rv_view.steer_deg
    if steer is not None:
      self._ffsd_strips(canvas, eye, RV.guide_strips(half_degrees(steer), RV.top_car(state), up), 0.0)

  @staticmethod
  def _ffsd_strips(canvas, eye: R.Sight, strips, height: float) -> None:
    """What the screen of the other modes has around the car from above, there where it is on the road."""
    points = np.array([(a, b) for a, b, _one, _other in strips], float).transpose(0, 2, 1, 3)
    colors = np.array([(one, other) for _a, _b, one, other in strips], float).transpose(0, 2, 1, 3)
    ahead, right = RV.on_road(points, R.EGO_LENGTH_M)
    canvas.grid(eye.project(R.REAR_M + ahead, right, height), colors)

  def _ffsd_behind_turn(self, canvas, eye: R.Sight, rows: tuple[float, float]) -> None:
    """At a stop, seen from above, the road would run on behind the row of lanes: it goes over into the dark below them, and who stands on
    it right there."""
    view = self.__dict__.get("_road_l3_view")
    far = float(eye.project(R.FAR_M, 0.0)[1])
    a = L3.smoothstep(view.nav) * (1.0 - float(R.smooth(far, 50.0, 90.0))) if view is not None and view.guidance is not None else 0.0
    if a > 0.0:
      y = np.linspace(*rows, 6)
      dark = a * (1.0 - R.smooth(y, *rows))
      points = np.stack(np.meshgrid([eye.left - FIELD_EDGE, eye.right + FIELD_EDGE], np.concatenate([[0.0], y])), axis=-1)
      canvas.grid(points, R.rgba(L3.BG[:3], np.repeat(np.concatenate([[a], dark])[:, None], 2, axis=1)))
      canvas.draw()

  def _ffsd_things(self, canvas, eye: R.Sight, state, scene: SC.Scene, seen: float) -> None:
    """What stands on the road, the furthest first. seen: how much of all but our car there is."""
    ground, look = scene.ground, eye.look
    things, shadows, glows, fast = [], [], [], []
    x, y = np.array([(car.x, car.y) for car in scene.cars], float).reshape(-1, 2).T
    nears = (eye.side_fade(eye.project(x, y)[..., 0]) * eye.far_fade(x) ** 0.5 * seen).tolist() if len(x) else ()
    for car, near in zip(scene.cars, nears, strict=True):
      if car.alpha * near <= 0.004:
        continue
      _scale, half, length, _height = body(car, look)
      way = -1.0 if car.ahead < 0.0 else 1.0               # he is put by his end that is nearer to us
      middle = (car.x + car.ahead * way * length * 0.5, car.y + car.right * way * length * 0.5, car.right, car.ahead, half, length * 0.5)
      shadows.append((*middle, car.alpha * near))
      if car.glow > 0.0:
        glows.append((*middle, car.alpha * near * car.glow))
      fast.append((car, half, length, car.alpha * near))
      things.append((car.x, "car", (car, near)))
    if glows:
      canvas.grid(*R.shadow_rings(eye, glows, 0.62, L2.layout2_palette(True).bsm[:3], 1.75))
    ego_middle = ((R.REAR_M + BUMPER_M) * 0.5, 0.0, 0.0, 1.0, 0.98 * look.ego_scale, (BUMPER_M - R.REAR_M) * 0.5)
    canvas.grid(*R.shadow_rings(eye, [*shadows, (*ego_middle, 1.0)], R.SHADOW))
    trails = SC.trails(eye, fast, look.car)
    if trails is not None:
      canvas.grid(*trails)
    things.append((R.REAR_M, "ego", None))
    posts = ground.posts
    if posts is not None and ground.amount > 0.0:
      place, alpha = R.post_order(eye, ground)
      alpha = alpha * seen
      some = np.flatnonzero(alpha > 0.01)
      some = some[np.argsort(-place[some, 0], kind="stable")]
      if len(some):
        # their feet's shadows, then the posts themselves in runs between what else stands on the road
        canvas.add(R.post_shadows(eye, place[some], alpha[some]))
        where = place[some, 0]
        points, colors = R.post_shapes(eye, place[some], posts.height[some], posts.striped[some], alpha[some])
        others = sorted((x for x, _name, _thing in things), reverse=True)
        ends = [int(np.searchsorted(-where, -x)) for x in others]
        first = 0
        for x, end in zip([*others, -1e3], [*ends, len(some)], strict=True):
          if end > first:
            things.append((max(float(where[end - 1]), x + 1e-3), "posts", (points[first:end], colors[first:end])))
          first = max(first, end)
    clay = self.__dict__.get("_road_clay")
    if clay is None:
      clay = self.__dict__["_road_clay"] = ClayModels()
    canvas.draw()
    rl.rl_draw_render_batch_active()
    for _x, name, thing in sorted(things, key=lambda item: -item[0]):
      if name == "car":
        self._ffsd_other(clay, eye, *thing)
      elif name == "posts":
        canvas.grid(*thing)
        canvas.draw()
      else:
        self._ffsd_ego(eye, state, clay, scene)
    reverse, up = self.__dict__.get("_rv_view"), self._ffsd_up()
    if up > 0.0 and reverse is not None and reverse.rear is not None:
      self._ffsd_strips(canvas, eye, RV.sensor_strips(reverse.zones, up * reverse.rear_alpha), SENSOR_UP_M)
      canvas.draw()
    for side in FIELD_SIDES:
      rl.draw_rectangle_gradient_h(*side)

  def _ffsd_other(self, clay: ClayModels, eye: R.Sight, car: SC.Seen, near: float) -> None:
    """One road user. While we learn that he is something else than we thought, the one goes over into the other."""
    # towards the dark around the road it gets dark, not transparent: one would see into it
    color = [v * near for v in (eye.look.lead if car.lead else eye.look.car)]
    alpha = car.alpha * min(1.0, near * 5.0)
    most = max(share for _kind, share in car.kinds)
    for kind, share in sorted(car.kinds, key=lambda item: -item[1]):
      if share > 0.004:
        clay.draw(eye, kind, car.x, car.y, car.right, car.ahead, color, alpha * (1.0 if share == most and most > 0.5 else share * 2.0 if share < 0.5 else 1.0),
                  car.ahead < 0.0, KIND_SCALE.get(kind, eye.look.car_scale))

  def _ffsd_ego(self, eye, state, clay, scene: SC.Scene) -> None:
    model = self._ffsd_model(state.ego_model)
    lamps = self._l2_ego_lamp_levels(state, self._l2_view, TAIL_LEVEL[state.ego_model] if model is not None else None)
    if model is None:
      self._road_clay_ego(eye, clay, lamps)
    else:
      model.roll(scene.motion.speed, scene.dt)
      model.draw(eye, lamps, FRONT_LIGHT[min(3, max(0, self._l2_exterior_lamps(state)))], state.steering_angle_deg or 0.0)

  def _ffsd_model(self, name: str) -> SkinnedEgo | PaintedEgo | None:
    """None: there is none of this car, or its file cannot be read."""
    if self.__dict__.get("_ffsd_car_name") != name:
      before = self.__dict__.pop("_ffsd_car", None)
      if before is not None:
        before.close()
      self.__dict__.update(_ffsd_car=None, _ffsd_car_name=name)
      if name in EGO.MESHES:
        try:
          model = EGO.read(EGO.MESHES[name])
          self.__dict__["_ffsd_car"] = PaintedEgo(model) if model.skin is None else SkinnedEgo(model)
        except Exception as exc:
          print(f"HLV cluster: our car's model is unavailable: {exc}", flush=True)
    return self.__dict__["_ffsd_car"]

  def _ffsd_close(self) -> None:
    self.__dict__.pop("_ffsd_held", None)
    self.__dict__.pop("_ffsd_car_name", None)
    model = self.__dict__.pop("_ffsd_car", None)
    if model is not None:
      model.close()
