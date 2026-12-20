"""The same pyray calls, without pyray's per-call Python work, for the cluster HUD process.

pyray wraps every raylib function in Python that walks its arguments looking for pointers and strings, and builds
every struct (rl.Color(...), rl.Vector2(...), ...) by walking the struct's fields again. The HUD makes thousands of
these calls a frame: on a comma 4 that was ~10% of its frame time (2026-12-21). install() swaps in, on the pyray
module itself, calls that give the same results:
- a function none of whose arguments is a pointer, and that returns no string, is pyray's wrapper with nothing to
  convert: the raw cffi function is the same call;
- DrawTextEx and MeasureTextEx take one string (pyray encodes a str as UTF-8, a bytes passes): the same encoding,
  then the raw function;
- a struct with no pointer field is ffi.new of its fields: pyray's constructor does the same (zip drops extra values,
  None fails the same way).
Everything else keeps pyray's own wrapper. install() is idempotent and only ever runs in the HUD's own process.
"""
from __future__ import annotations

from inspect import getmembers

_installed: set[int] = set()

_STRING_FUNCTIONS = ("DrawTextEx", "MeasureTextEx")


def _struct_constructor(ffi, name):
  ptr = ffi.typeof(f"struct {name} *")
  count = len(ffi.typeof(f"struct {name}").fields)
  new = ffi.new

  def make(*args):
    return new(ptr, args if len(args) <= count else args[:count])[0]

  make.__name__ = make.__qualname__ = name
  return make


def _string_function(raw, index):
  def call(*args):
    text = args[index]
    try:
      text = text.encode("utf-8")
    except AttributeError:
      return raw(*args)
    return raw(*args[:index], text, *args[index + 1:])

  call.__name__ = raw.__name__ if hasattr(raw, "__name__") else "call"
  return call


def install(rl) -> int:
  """Replace pyray's qualifying wrappers and struct constructors on rl (the pyray module). Returns how many."""
  if id(rl) in _installed:
    return 0
  ffi, lib = getattr(rl, "ffi", None), getattr(rl, "rl", None)
  underscore = getattr(rl, "_underscore", None)
  if ffi is None or lib is None or underscore is None:
    return 0
  swapped = 0
  for name, raw in getmembers(lib):
    try:
      kind = ffi.typeof(raw)
    except TypeError:
      continue
    if kind.kind != "function":
      continue
    pyname = underscore(name)
    current = getattr(rl, pyname, None)
    if getattr(current, "__name__", None) != "wrapped_func":
      continue   # not pyray's generic wrapper (pyray overrides some on purpose): leave it
    if kind.result.kind == "pointer":
      continue
    pointers = [i for i, arg in enumerate(kind.args) if arg.kind == "pointer"]
    if not pointers:
      setattr(rl, pyname, raw)
      swapped += 1
    elif name in _STRING_FUNCTIONS and len(pointers) == 1 and kind.args[pointers[0]].cname == "char *":
      setattr(rl, pyname, _string_function(raw, pointers[0]))
      swapped += 1
  for name in ffi.list_types()[0]:
    try:
      struct = ffi.typeof(f"struct {name}")
      if struct.kind != "struct":
        continue
      ffi.sizeof(struct)   # an opaque struct raises here; asking it for .fields aborts the process (cffi assert)
    except (TypeError, ValueError, ffi.error):
      continue
    if not struct.fields:
      continue
    if any(field.type.kind != "primitive" for _, field in struct.fields):
      continue   # a pointer, array or nested struct field: pyray's constructor handles those
    current = getattr(rl, name, None)
    if getattr(current, "__name__", None) != "func":
      continue
    setattr(rl, name, _struct_constructor(ffi, name))
    swapped += 1
  _installed.add(id(rl))
  return swapped
