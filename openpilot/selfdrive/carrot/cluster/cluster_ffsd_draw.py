"""ClusterHudDisplayMode 5, the HLV cluster: the custom cluster (layout 3) as it is, but for the drawn road in its middle, which
is seen by a camera that stands where it is best by itself (cluster_ffsd_camera.py).

A mixin of the renderer beside cluster_road_draw, which draws the road for either; our car is a model here (cluster_ffsd_ego.py).
"""
from __future__ import annotations

import math

import numpy as np
import pyray as rl

try:
  import cluster_ffsd_ego as EGO
  import cluster_layout2 as L2
  import cluster_layout3 as L3
  import cluster_ffsd_scene as SC
  import cluster_layout2_draw as L2D
  import cluster_road as R
  from cluster_ffsd_camera import AutoView, Pose, bend_turn, mix
  from cluster_ffsd_road import BUMPER_M
  from cluster_road_draw import CLAY_LENGTH_M, ClayModels, draw_deep, upload
except ModuleNotFoundError:
  from openpilot.selfdrive.carrot.cluster import cluster_ffsd_ego as EGO
  from openpilot.selfdrive.carrot.cluster import cluster_layout2 as L2
  from openpilot.selfdrive.carrot.cluster import cluster_layout3 as L3
  from openpilot.selfdrive.carrot.cluster import cluster_ffsd_scene as SC
  from openpilot.selfdrive.carrot.cluster import cluster_layout2_draw as L2D
  from openpilot.selfdrive.carrot.cluster import cluster_road as R
  from openpilot.selfdrive.carrot.cluster.cluster_ffsd_camera import AutoView, Pose, bend_turn, mix
  from openpilot.selfdrive.carrot.cluster.cluster_ffsd_road import BUMPER_M
  from openpilot.selfdrive.carrot.cluster.cluster_road_draw import CLAY_LENGTH_M, ClayModels, draw_deep, upload

# where our rear bumper and the horizon are on the panel: without navigation, and with its arrows of the lanes at the top and its
# arrival card at the bottom
BUMPER_Y, HORIZON_Y = (408.0, 370.0), (46.0, 70.0)
HORIZON_UP, HORIZON_DOWN = (16.0, 2.0), 14.0       # what the speed makes of that, at most
# at a stop: from high up, some 18 m of the road ahead of our car on the panel
OVER = Pose(0.14, math.radians(50.0), 0.0)
OVER_NAV = Pose(0.22, math.radians(47.0), 0.0)
TURN_DARK_Y = 98.0, 138.0      # _ffsd_behind_turn
FIELD_EDGE = 4.0               # what the soft edges of lines need beside the field
FIELD_FADE = 56.0              # over so many pixels at its sides everything on the road goes over into the dark beside it
CROSS_M, CROSS_Y = 60.0, (70.0, 128.0)       # the middle of a junction that is nearer than that is no higher on the panel then, if that will do
BEND_AT_M, BEND_FULL_M = 30.0, 5.0     # as far to the side as this there: all of what the camera turns for a bend
KIND_SCALE = {"moto": 1.15, "ped": 1.25}       # as big as they are they would hardly be seen; cars are as our own is
SHADE_TURN = math.radians(1.5)         # our car is lit anew when it is seen from this much elsewhere (without its pictures)
LAMP_OVER_M, HEAD_LEVEL = 0.003, 0.9   # a lamp's light lies just over the lamp; the headlamps are not looked into


def field_sides() -> list[tuple]:
  """The dark that lies over both sides of the field, for rl.draw_rectangle_gradient_h."""
  xs = np.round(np.linspace(-FIELD_EDGE, FIELD_FADE, 7)).astype(int).tolist()
  paint = [rl.Color(*L3.BG[:3], round(255.0 * float(1.0 - R.smooth(x, 0.0, FIELD_FADE)))) for x in xs]
  out, left, right, tall = [], round(R.LEFT), round(R.RIGHT), math.ceil(R.PANEL_H)
  for a, b, one, other in zip(xs[:-1], xs[1:], paint[:-1], paint[1:], strict=True):
    out += [(left + a, 0, b - a, tall, one, other), (right - b, 0, b - a, tall, other, one)]
  return out


FIELD_SIDES = field_sides()


def road_width(ground) -> float | None:
  """Of our side of the road when the message counts its lanes, else between the edges that the model sees."""
  told = ground.message
  if ground.amount > 0.0 and told is not None and told.lane_count > 0 and told.lane_width > 0.0:
    return told.lane_count * told.lane_width
  if ground.known > 0.5 and all(ground.kerb_told):
    left, right = (float(np.interp(10.0, np.maximum.accumulate(ground.q[:, 0]), side)) for side in ground.beside_now()[:2])
    return right - left
  return None


def road_bend(state, ground) -> float:
  """-1 left .. 1 right: the turn signal, else the way that we drive."""
  left, right = L2.turn_signals(state)
  if left != right:
    return 1.0 if right else -1.0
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
      self.places = {name: rl.get_shader_location(self.shader, name) for name in ("eye", "level", "over", "quick")}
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

  def draw(self, eye: R.Sight, lamps, head: float, steering: float = 0.0) -> None:
    scale = eye.look.ego_scale
    ex, ey, ez = eye.eye
    self._set("eye", ey / scale, ez / scale, (ex - R.EGO_MIDDLE_M) / scale)
    self._set("quick", 0.0, 1.0, 0.0, 0.0)
    where = eye.matrix(R.EGO_MIDDLE_M, 0.0, 0.0, 1.0, scale)
    whole = rl.Matrix(*where)
    skin, glow = self.pictures
    for held, part in zip(self.held, self.parts, strict=True):
      lamp, matrix = part.lamp, whole
      level = EGO.NIGHT if lamp is None else head if lamp == EGO.HEAD else float(lamps[lamp]) if lamp < len(lamps) else 0.0
      if level <= 0.004:
        continue
      if self.quick is not None:
        self._set("quick", self.rolling.blur if part.hub is not None else 0.0, *self.quick)
      if part.hub is not None:
        matrix = rl.Matrix(*(np.reshape(where, (4, 4)) @ self.rolling.matrix(part, steering)).ravel().tolist())
      self._set("level", level)
      self._set("over", 0.0 if lamp is None else LAMP_OVER_M)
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

  def draw(self, eye: R.Sight, lamps, _head: float, _steering: float = 0.0) -> None:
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
  ffsd_mode = False      # ClusterHudDisplayMode 5; display_layout is then layout 3

  def set_ffsd_mode(self, on: bool) -> None:
    if on != self.ffsd_mode:
      self.ffsd_mode = on
      # either road begins anew, and is tried even if the other one could not be drawn; what is known of the light (_road_signal_rule) stays
      for name in ("_ffsd_view", "_ffsd_held", "_road_marks", "_road_last", "_road_path_end", "_road_off_until"):
        self.__dict__.pop(name, None)

  def _ffsd_drives(self, now: float) -> bool:
    """Whether the road is drawn here, and not layout 2's because something is wrong with this one."""
    return self.ffsd_mode and now >= self.__dict__.get("_road_off_until", -math.inf)

  def _ffsd_scene(self, state, view: L3.Layout3View) -> None:
    """The road, and nothing of it beside the middle field: a car next to ours is as wide as the fade at the field's sides."""
    sx, sy = self._l3_scale
    scene, now = self._ffsd_now(), self._l2_now()
    scene.update(state, now)
    eye = self._ffsd_eye(state, view, scene)
    rl.begin_scissor_mode(int((R.LEFT - FIELD_EDGE) * sx), 0, int((R.RIGHT - R.LEFT + 2.0 * FIELD_EDGE) * sx), int(math.ceil(R.PANEL_H * sy)))
    try:
      self._ffsd_road(state, eye, scene)
    finally:
      rl.end_scissor_mode()

  def _ffsd_now(self) -> SC.Scene:
    scene = self.__dict__.get("_ffsd_held")
    if scene is None:
      scene = self.__dict__["_ffsd_held"] = SC.Scene(self._road_signal_rule())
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
    camera.update(self._l2_now(), state.speed_kph if state.speed_known else None, road_width(ground), road_bend(state, ground), see, turn)
    horizon, up = (v[0] + (v[1] - v[0]) * nav for v in (HORIZON_Y, HORIZON_UP))
    pitch, least, most = (R.pitch_for(bumper, y) for y in (horizon, horizon + HORIZON_DOWN, horizon - up))
    pose = camera.pose(Pose(0.0, pitch, 0.0), over, (least, most))
    return R.Sight(Pose(pose.ln, pose.pitch, pose.yaw + scene.sway.value), bumper)

  def _ffsd_road(self, state, eye: R.Sight, scene: SC.Scene) -> None:
    """The whole drawn road, in panel coordinates."""
    canvas, ground = self._road_canvas_held(), scene.ground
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
    self._ffsd_things(canvas, eye, state, scene)
    self._ffsd_behind_turn(canvas, eye)

  def _ffsd_behind_turn(self, canvas, eye: R.Sight) -> None:
    """At a stop, seen from above, the road would run on behind the turn and the row of lanes: it goes over into the dark below them."""
    view = self.__dict__.get("_road_l3_view")
    far = float(eye.project(R.FAR_M, 0.0)[1])
    a = L3.smoothstep(view.nav) * (1.0 - float(R.smooth(far, 50.0, 90.0))) if view is not None and view.guidance is not None else 0.0
    if a > 0.0:
      y = np.linspace(*TURN_DARK_Y, 6)
      dark = a * (1.0 - R.smooth(y, *TURN_DARK_Y))
      points = np.stack(np.meshgrid([eye.left - FIELD_EDGE, eye.right + FIELD_EDGE], np.concatenate([[0.0], y])), axis=-1)
      canvas.grid(points, R.rgba(L3.BG[:3], np.repeat(np.concatenate([[a], dark])[:, None], 2, axis=1)))
      canvas.draw()

  def _ffsd_things(self, canvas, eye: R.Sight, state, scene: SC.Scene) -> None:
    """What stands on the road, the furthest first."""
    ground, look = scene.ground, eye.look
    things, shadows, glows, fast = [], [], [], []
    x, y = np.array([(car.x, car.y) for car in scene.cars], float).reshape(-1, 2).T
    nears = (eye.side_fade(eye.project(x, y)[..., 0]) * eye.far_fade(x) ** 0.5).tolist() if len(x) else ()
    for car, near in zip(scene.cars, nears, strict=True):
      if car.alpha * near <= 0.004:
        continue
      kind = max(car.kinds, key=lambda item: item[1])[0]
      scale = KIND_SCALE.get(kind, look.car_scale)
      half, length = L2.KIND_SIZE_M.get(kind, L2.KIND_SIZE_M["car"])[0] * 0.5 * scale, CLAY_LENGTH_M[kind] * scale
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
    light = scene.light
    if light is not None:
      things.append((light.forward, "light", light))
    posts = ground.posts
    if posts is not None and ground.amount > 0.0:
      place, alpha = R.post_order(eye, ground)
      seen = np.flatnonzero(alpha > 0.01)
      seen = seen[np.argsort(-place[seen, 0], kind="stable")]
      if len(seen):
        # their feet's shadows, then the posts themselves in runs between what else stands on the road
        canvas.add(R.post_shadows(eye, place[seen], alpha[seen]))
        where = place[seen, 0]
        points, colors = R.post_shapes(eye, place[seen], posts.height[seen], posts.striped[seen], alpha[seen])
        others = sorted((x for x, _name, _thing in things), reverse=True)
        ends = [int(np.searchsorted(-where, -x)) for x in others]
        first = 0
        for x, end in zip([*others, -1e3], [*ends, len(seen)], strict=True):
          if end > first:
            things.append((max(float(where[end - 1]), x + 1e-3), "posts", (points[first:end], colors[first:end])))
          first = max(first, end)
    clay = self.__dict__.get("_road_clay")
    if clay is None:
      clay = self.__dict__["_road_clay"] = ClayModels()
    lamps, on = self._l2_ego_lamp_levels(state, self._l2_view), self._l2_exterior_lamps(state)
    spill = L2D.EGO_LAMP_SPILL * max(lamps[0], lamps[2])
    if spill > 0.0:                   # the red of our lamps on the road
      k = float(eye.metre(R.REAR_M)) * look.ego_scale
      canvas.glow(R.CENTER_X, eye.bumper + k * 0.11, k * 1.3, float(eye.project(R.REAR_M - 0.9, 0.0)[1]) - eye.bumper,
                  ((0.0, (*L2D.TAIL_LIGHT[:3], int(255 * spill))), (1.0, (*L2D.TAIL_LIGHT[:3], 0))))
    if on >= 2:
      canvas.grid(*R.corner_lights(eye, on))
    canvas.draw()
    rl.rl_draw_render_batch_active()
    for _x, name, thing in sorted(things, key=lambda item: -item[0]):
      if name == "car":
        self._ffsd_other(clay, eye, *thing)
      elif name == "light":
        self._road_light(canvas, eye, thing, self._l2_view)
      elif name == "posts":
        canvas.grid(*thing)
        canvas.draw()
      else:
        self._ffsd_ego(eye, state, clay, lamps, scene)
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

  def _ffsd_ego(self, eye, state, clay, lamps, scene: SC.Scene) -> None:
    model = self._ffsd_model(state.ego_model)
    if model is None:
      self._road_clay_ego(eye, clay, lamps)
    else:
      model.roll(scene.motion.speed, scene.dt)
      model.draw(eye, lamps, HEAD_LEVEL if self._l2_exterior_lamps(state) >= 2 else 0.0, state.steering_angle_deg or 0.0)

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
