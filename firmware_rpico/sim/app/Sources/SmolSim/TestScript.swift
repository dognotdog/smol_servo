import AppKit
import Foundation

/// Test script (environment SMOL_SIM_TEST=file): UI actions, one per line, and window snapshots (PNG).
/// Lines: cmd TEXT | cmd_paused TEXT | run | pause | step N | period | step_us X | run_to_ms X | wait_paused [s] | wait_idle [s] | sleep S |
///        view_us A B | cursor_us T | follow 0/1 | adc_field N | snapshot FILE | log FILE | quit |
///        scenario NAME | wait_scenario [s] | edge | edge_back | sample | filter TEXT
@MainActor
enum TestScript {
    static func runIfRequested(_ model: SimModel) {
        guard let path = ProcessInfo.processInfo.environment["SMOL_SIM_TEST"],
              let text = try? String(contentsOfFile: path, encoding: .utf8) else { return }
        Task { @MainActor in
            try? await Task.sleep(for: .milliseconds(800))
            for raw in text.split(separator: "\n") {
                let line = raw.trimmingCharacters(in: .whitespaces)
                if line.isEmpty || line.hasPrefix("#") { continue }
                let parts = line.split(separator: " ", maxSplits: 1).map(String.init)
                let arg = parts.count > 1 ? parts[1] : ""
                let nums = arg.split(separator: " ").compactMap { Double($0) }
                print("test: \(line)")
                switch parts[0] {
                case "cmd": model.send(arg)
                case "cmd_paused": model.pauseAtStart = true; model.send(arg); model.pauseAtStart = false
                case "run": model.run()
                case "pause": model.pause()
                case "step": model.stepEvents(Int(nums.first ?? 1))
                case "period": model.stepPeriod()
                case "step_us": model.stepUs = nums.first ?? 100; model.stepTime()
                case "run_to_ms": model.runToMs = nums.first ?? 1; model.runTo()
                case "wait_paused": await waitFor(nums.first ?? 60) { model.isPaused }
                case "wait_idle": await waitFor(nums.first ?? 60) { !model.busy && model.queued == 0 }
                case "sleep": try? await Task.sleep(for: .milliseconds(Int((nums.first ?? 1) * 1000)))
                case "view_us":
                    if nums.count == 2 { model.follow = false; model.viewT0 = nums[0] * 150; model.viewT1 = nums[1] * 150 }
                case "cursor_us": model.cursorT = (nums.first ?? 0) * 150
                case "follow": model.follow = (nums.first ?? 1) != 0
                case "adc_field": model.adcField = Int32(nums.first ?? 6)
                case "snapshot": snapshot(arg)
                case "log": try? model.logStore.lines.map(\.text).joined(separator: "\n").write(toFile: arg, atomically: true, encoding: .utf8)
                case "print":
                    print(String(format: "test: t %.4f us, paused %d, busy %d '%@', events %llu, wraps %llu, last %@", model.simT / 150, model.isPaused ? 1 : 0, model.busy ? 1 : 0, model.runningCommand, model.nEvents, model.nWrap, model.lastEvent))
                    print(model.readoutText())
                case "load": model.load()
                case "scenario":
                    // the file name (without .scn) or the #@name
                    if let sc = model.scenarios.first(where: { (($0.file as NSString).lastPathComponent as NSString).deletingPathExtension == arg || $0.name == arg }) {
                        model.runScenario(sc.id)
                    } else { print("test: no scenario \(arg)") }
                case "wait_scenario":
                    await waitFor(nums.first ?? 120) { model.scenarioDone }
                case "edge": model.jumpEdge(forward: true)
                case "edge_back": model.jumpEdge(forward: false)
                case "sample": model.jumpSample(forward: true)
                case "filter": model.logFilter = arg
                case "view": model.mainView = arg == "model" ? 1 : 0
                case "gates_overlay": model.gatesOverlay = (nums.first ?? 1) != 0
                case "collapse":
                    // collapse ID (u, i, iw, e, gates, adc, cc, iwrap), or collapse (expand all)
                    if arg.isEmpty { model.collapsedLanes = [] } else { model.collapsedLanes.insert(arg) }
                case "block": model.selectedBlock = arg
                case "param":
                    // param NAME VALUE, or param NAME (revert)
                    let w = arg.split(separator: " ").map(String.init)
                    if w.count >= 2 { model.applyParam(w[0], w[1]) } else if w.count == 1 { model.revertParam(w[0]) }
                    print("test: overrides \(model.overrides.replacingOccurrences(of: "\n", with: "; ")), pending \(model.pendingReset.sorted()), msg \(model.paramMessage ?? "-")")
                case "sense": model.setSenseMode(Int(nums.first ?? -1))
                case "print_param":
                    print("test: \(arg) now \(model.paramText(arg))")
                case "abort": model.abortCommand()
                case "quit": NSApp.terminate(nil)
                default: print("test: unknown line \(line)")
                }
                model.poll()
                try? await Task.sleep(for: .milliseconds(100))
            }
        }
    }

    private static func waitFor(_ seconds: Double, _ cond: () -> Bool) async {
        let end = Date().addingTimeInterval(seconds)
        while Date() < end {
            try? await Task.sleep(for: .milliseconds(50))
            if cond() { return }
        }
        print("test: timeout")
    }

    static func snapshot(_ path: String) {
        guard let w = NSApp.windows.first(where: { $0.isVisible }), let v = w.contentView else { return }
        // the window as on the screen (needs the screen recording permission), else the view drawn into a bitmap
        let p = Process()
        p.executableURL = URL(fileURLWithPath: "/usr/sbin/screencapture")
        p.arguments = ["-x", "-o", "-l\(w.windowNumber)", path]
        try? FileManager.default.removeItem(atPath: path)
        if (try? p.run()) != nil {
            p.waitUntilExit()
            if p.terminationStatus == 0, FileManager.default.fileExists(atPath: path) { return }
        }
        v.layoutSubtreeIfNeeded()
        v.display()
        guard let rep = v.bitmapImageRepForCachingDisplay(in: v.bounds) else { return }
        v.cacheDisplay(in: v.bounds, to: rep)
        if let png = rep.representation(using: .png, properties: [:]) {
            try? png.write(to: URL(fileURLWithPath: path))
        }
    }
}
