// Renders one SF Symbol, white with its own cut-outs, centred in a square PNG.
// Run on a Mac: swiftc -O export_sf_symbol.swift -o /tmp/export_sf_symbol && /tmp/export_sf_symbol <name> <px> <out.png>
// Monochrome rendering recoloured white with source-atop (as export_pretty_icons.swift); the HUD tints it.
import AppKit
let args = CommandLine.arguments
let name = args[1], px = CGFloat(Double(args[2])!), out = args[3]
let cfg = NSImage.SymbolConfiguration(pointSize: px * 0.80, weight: .regular)
guard let sym = NSImage(systemSymbolName: name, accessibilityDescription: nil)?.withSymbolConfiguration(cfg) else { fatalError("no symbol \(name)") }
let rep = NSBitmapImageRep(bitmapDataPlanes: nil, pixelsWide: Int(px), pixelsHigh: Int(px), bitsPerSample: 8, samplesPerPixel: 4, hasAlpha: true, isPlanar: false, colorSpaceName: .deviceRGB, bytesPerRow: 0, bitsPerPixel: 0)!
NSGraphicsContext.saveGraphicsState()
NSGraphicsContext.current = NSGraphicsContext(bitmapImageRep: rep)
let s = sym.size, k = min(px / s.width, px / s.height) * 0.96
let w = s.width * k, h = s.height * k
let r = NSRect(x: (px - w) / 2, y: (px - h) / 2, width: w, height: h)
sym.draw(in: r)
NSColor.white.set(); r.fill(using: .sourceAtop)
NSGraphicsContext.restoreGraphicsState()
try! rep.representation(using: .png, properties: [:])!.write(to: URL(fileURLWithPath: out))
print(name, s.width, s.height, "->", out)
