import CoreGraphics
import CoreText
// Optional non-browser preview. Replays the canvas command dumps from replay5_check.swift.
// swift tools/replay5_check.swift results/v5/replay
// swift tools/replay5_render.swift results/v5/replay
// The resulting 1920 x 960 PNGs depict only the main scene. Font rasterization
// and text outlines can differ from a browser. UI, legends and charts are excluded.
import Foundation
import ImageIO

typealias Row = [Any]
typealias Obj = [String: Any]
let space = CGColorSpaceCreateDeviceRGB()
func color(_ input: Any) -> CGColor {
  let e = input as! String
  var v: [CGFloat] = []
  if e.hasPrefix("#") {
    let digits = String(e.dropFirst())
    for j in stride(from: 0, to: digits.count, by: 2) {
      v.append(CGFloat(Int(digits.dropFirst(j).prefix(2), radix: 16)!) / 255)
    }
  } else {
    let nums = e.split(separator: "(")[1].dropLast().split(separator: ",")
    for i in nums.indices { v.append(CGFloat(Double(nums[i])!) / (i < 3 ? 255 : 1)) }
  }
  return CGColor(red: v[0], green: v[1], blue: v[2], alpha: v.count > 3 ? v[3] : 1)
}
func f(_ value: Any) -> CGFloat { (value as! NSNumber).doubleValue }
guard CommandLine.arguments.count == 2 else {
  FileHandle.standardError.write(Data("Provide the replay5_check.swift output directory.\n".utf8))
  exit(2)
}
let dir = URL(fileURLWithPath: CommandLine.arguments[1], isDirectory: true)
for view in ["chase", "orbit", "map"] {
  let stage =
    try JSONSerialization.jsonObject(
      with: Data(contentsOf: dir.appendingPathComponent(view + ".json"))) as! [Row]
  let c = CGContext(
    data: nil, width: 1920, height: 960, bitsPerComponent: 8, bytesPerRow: 0, space: space,
    bitmapInfo: CGImageAlphaInfo.premultipliedLast.rawValue)!
  c.translateBy(x: 0, y: 960)
  c.scaleBy(x: 2, y: -2)
  c.setLineCap(.round)
  c.setLineJoin(.round)
  for op in stage {
    let method = op[0] as! String
    if method == "rect" {
      let a = (op[1] as! Row).map(f)
      let rect = CGRect(x: a[0], y: a[1], width: a[2], height: a[3])
      if let grad = op[2] as? Obj {
        let line = (grad["line"] as! Row).map(f)
        let stops = grad["stops"] as! [Row]
        let colors = stops.map { color($0[1]) }
        let pos = stops.map { f($0[0]) }
        let g = CGGradient(colorsSpace: space, colors: colors as CFArray, locations: pos)!
        c.saveGState()
        c.clip(to: rect)
        c.drawLinearGradient(
          g, start: CGPoint(x: line[0], y: line[1]), end: CGPoint(x: line[2], y: line[3]),
          options: [])
        c.restoreGState()
      } else {
        c.setFillColor(color(op[2]))
        c.fill(rect)
      }
    } else if method == "text" {
      let name = op[1] as! String
      let font = CTFontCreateWithName("HelveticaNeue-Bold" as CFString, 11, nil)
      let attrs =
        [
          NSAttributedString.Key(kCTFontAttributeName as String): font,
          NSAttributedString.Key(kCTForegroundColorAttributeName as String): color(op[4]),
        ] as [NSAttributedString.Key: Any]
      let text = CTLineCreateWithAttributedString(
        NSAttributedString(string: name, attributes: attrs))
      c.saveGState()
      c.translateBy(x: f(op[2]), y: f(op[3]))
      c.scaleBy(x: 1, y: -1)
      c.textPosition = CGPoint(
        x: (op[5] as! String) == "center"
          ? -CTLineGetTypographicBounds(text, nil, nil, nil) / 2 : 0, y: 0)
      CTLineDraw(text, c)
      c.restoreGState()
    } else {
      c.beginPath()
      for p in op[1] as! [Row] {
        switch p[0] as! String {
        case "move": c.move(to: CGPoint(x: f(p[1]), y: f(p[2])))
        case "line": c.addLine(to: CGPoint(x: f(p[1]), y: f(p[2])))
        case "arc":
          c.addArc(
            center: CGPoint(x: f(p[1]), y: f(p[2])), radius: f(p[3]), startAngle: f(p[4]),
            endAngle: f(p[5]), clockwise: false)
        default: c.closePath()
        }
      }
      if method == "fill" {
        c.setFillColor(color(op[2]))
        c.fillPath()
      } else {
        c.setStrokeColor(color(op[2]))
        c.setLineWidth(f(op[3]))
        c.setLineDash(phase: 0, lengths: (op[4] as! Row).map(f))
        c.strokePath()
      }
    }
  }
  let image = c.makeImage()!
  let path = dir.appendingPathComponent(view + ".png")
  let dest = CGImageDestinationCreateWithURL(path as CFURL, "public.png" as CFString, 1, nil)!
  CGImageDestinationAddImage(dest, image, nil)
  guard CGImageDestinationFinalize(dest) else { fatalError("Failed to save scene") }
  print(path.path)
}
