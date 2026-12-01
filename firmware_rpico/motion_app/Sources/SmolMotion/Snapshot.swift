import AppKit
import SwiftUI

/// SmolMotion --snapshot <png> [moves|spline|lissajous] [boards]: run two times in the simulator (Run only, no Connect), then render the window content to a PNG (a test of the views without a screen)
enum Snapshot {
    @MainActor static func run(_ args: [String]) {
        let rest = Array(args.drop(while: { $0 != "--snapshot" }).dropFirst())
        let path = rest.first ?? "snapshot.png"
        let m = AppModel()
        // "boards" as an argument: the board view with the detected boards, no run (the ports stay closed).
        // "boards run <USB serial>": 1 axis on that board, Run two times. "boards run": the saved axes and boards. The saved profile and settings stay as they were.
        let boardView = rest.contains("boards")
        let savedProfile = m.profile, savedSettings = m.settings
        var boardRun = false
        if boardView, let i = rest.firstIndex(of: "run") {
            // "run" alone: the saved axes and boards, as in the window
            boardRun = true
            if i + 1 < rest.count {
                m.profile.axes = 1
                m.settings.boards[0] = rest[i + 1]
            }
        }
        m.settings.target = boardView ? .boards : .sim
        if rest.count > 1, let k = ProfileKind.allCases.first(where: { $0.rawValue.lowercased().hasPrefix(rest[1].lowercased()) }) { m.profile.kind = k }
        func pump(_ cond: () -> Bool) {
            while !cond() { RunLoop.main.run(until: Date().addingTimeInterval(0.02)) }
        }
        // Run without Connect, two times: the app connects, and the second run starts at a new origin (the end of the first run)
        for _ in 0..<(boardView && !boardRun ? 0 : 2) {
            m.run()
            pump { !m.busy }
            print("status: \(m.statusText)")
        }
        // an offscreen window: the AppKit views (split views, text fields) draw with cacheDisplay
        let host = NSHostingView(rootView: ContentView().environmentObject(m).frame(width: 1400, height: 900))
        let win = NSWindow(contentRect: NSRect(x: -3000, y: 0, width: 1400, height: 900), styleMask: [.borderless], backing: .buffered, defer: false)
        win.appearance = NSAppearance(named: .aqua)
        win.backgroundColor = .windowBackgroundColor
        host.wantsLayer = true
        host.layer?.backgroundColor = NSColor.windowBackgroundColor.cgColor
        win.contentView = host
        win.orderBack(nil)
        RunLoop.main.run(until: Date().addingTimeInterval(1.0))
        host.layoutSubtreeIfNeeded()
        guard let rep = host.bitmapImageRepForCachingDisplay(in: host.bounds) else { print("render failed"); exit(1) }
        host.cacheDisplay(in: host.bounds, to: rep)
        guard let png = rep.representation(using: .png, properties: [:]) else {
            print("render failed")
            exit(1)
        }
        try? png.write(to: URL(fileURLWithPath: path))
        print("wrote \(path)")
        for l in m.logLines.suffix(6) { print(l) }
        for (i, r) in m.runs.enumerated() where !r.samples.isEmpty { print("axis \(i + 1) t \(r.samples.map(\.t).min()!) .. \(r.samples.map(\.t).max()!), first \(r.samples.prefix(3).map(\.t))") }
        m.disconnect()
        m.profile = savedProfile
        m.settings = savedSettings
        exit(0)
    }
}
