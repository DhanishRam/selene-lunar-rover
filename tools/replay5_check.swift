// From the clone root: swift tools/replay5_check.swift
// Pass an optional directory to dump the canvas commands of the three camera views.
import Foundation
import JavaScriptCore

func fail(_ msg: String) -> Never {
  FileHandle.standardError.write(Data((msg + "\n").utf8))
  exit(1)
}

let js = JSContext()!
js.exceptionHandler = { _, error in
  fail((error?.toString() ?? "JS Error") + "\n" + (error?.forProperty("stack")?.toString() ?? ""))
}
let html = try String(contentsOfFile: "docs/selene5.html", encoding: .utf8)
let checks = try String(contentsOfFile: "tools/replay5_check.js", encoding: .utf8)
js.setObject(html, forKeyedSubscript: "inputHTML" as NSString)
if CommandLine.arguments.count == 2 {
  let dir = URL(fileURLWithPath: CommandLine.arguments[1], isDirectory: true)
  try FileManager.default.createDirectory(at: dir, withIntermediateDirectories: true)
  let save: @convention(block) (String, String) -> Void = { name, commands in
    guard ["map", "orbit", "chase"].contains(name) else { fail("Unknown view") }
    do {
      try commands.write(
        to: dir.appendingPathComponent(name + ".json"), atomically: true, encoding: .utf8)
    } catch { fail(error.localizedDescription) }
  }
  js.setObject(save, forKeyedSubscript: "saveStage" as NSString)
}
guard let result = js.evaluateScript(checks)?.toString(), result.contains("Replay checks passed")
else { fail("Replay checks did not finish") }
print(result)
