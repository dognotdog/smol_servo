import AppKit
import SwiftUI

/// SmolMotion --snapshot <png> [moves|spline|lissajous]: prepare and run in the simulator, then render the window content to a PNG (a test of the views without a screen)
enum Snapshot {
    @MainActor static func run(_ args: [String]) {
        let rest = Array(args.drop(while: { $0 != "--snapshot" }).dropFirst())
        let path = rest.first ?? "snapshot.png"
        let m = AppModel()
        m.settings.target = .sim
        if rest.count > 1, let k = ProfileKind.allCases.first(where: { $0.rawValue.lowercased().hasPrefix(rest[1].lowercased()) }) { m.profile.kind = k }
        m.prepare()
        func pump(_ cond: () -> Bool) {
            while !cond() { RunLoop.main.run(until: Date().addingTimeInterval(0.02)) }
        }
        pump { !m.busy }
        if m.prepared {
            m.run()
            pump { !m.busy }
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
        exit(0)
    }
}
