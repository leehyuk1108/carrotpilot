"""Static Wanted Sans cuts for the external HUD layout 3, from the variable font Carrot Web already bundles.

  python3 make_static_cuts.py ../../../carrot/web/assets/fonts/WantedSansVariable.woff2 .   (needs fonttools, brotli)

Regular keeps every glyph (music titles and artists can be Korean); Medium, Bold and SemiBold-Tnum only draw numbers
and units, so they keep Latin. Digits are remapped to their tabular (tnum) forms so speeds and distances do not jitter.
The font has no Reserved Font Name (OFL.txt), so the cuts keep the Wanted Sans name.
"""
import sys
from fontTools.ttLib import TTFont
from fontTools.varLib import instancer
from fontTools import subset

src, out = sys.argv[1], sys.argv[2]
LATIN = list(range(0x20, 0x7F)) + [0xA0, 0xB7, 0x2013, 0x2014, 0x2019, 0x201C, 0x201D, 0x2026]


def tnum_map(font):
  gsub = font["GSUB"].table
  lookups = set()
  for rec in gsub.FeatureList.FeatureRecord:
    if rec.FeatureTag == "tnum":
      lookups.update(rec.Feature.LookupListIndex)
  mapping = {}
  for i in lookups:
    lookup = gsub.LookupList.Lookup[i]
    for st in lookup.SubTable:
      st = getattr(st, "ExtSubTable", st)
      mapping.update(getattr(st, "mapping", {}) or {})
  return mapping


# SemiBold itself is already bundled (fonts/wanted/WantedSans-SemiBold.ttf, proportional digits, for text);
# SemiBold-Tnum is its Latin cut with tabular digits for the changing distance readout.
for name, wght, full in (("Regular", 400, True), ("Medium", 500, False), ("Bold", 700, False), ("SemiBold-Tnum", 600, False)):
  font = instancer.instantiateVariableFont(TTFont(src), {"wght": wght})
  font.flavor = None
  mapping = tnum_map(font)
  changed = 0
  for table in font["cmap"].tables:
    for cp in range(0x30, 0x3A):
      glyph = table.cmap.get(cp)
      if glyph in mapping:
        table.cmap[cp] = mapping[glyph]
        changed += 1
  for rec in font["name"].names:
    if rec.nameID in (1, 2, 4, 6, 16, 17):
      rec.string = {1: "Wanted Sans", 2: name, 4: f"Wanted Sans {name}", 6: f"WantedSans-{name}",
                    16: "Wanted Sans", 17: name}[rec.nameID]
  font["OS/2"].usWeightClass = wght
  if not full:
    opts = subset.Options()
    opts.layout_features = ["*"]
    opts.name_IDs = ["*"]
    opts.notdef_outline = True
    sub = subset.Subsetter(opts)
    sub.populate(unicodes=LATIN)
    sub.subset(font)
  font.save(f"{out}/WantedSans-{name}.ttf")
  print(name, wght, "tnum digits", changed, "glyphs", len(font.getGlyphOrder()))
