import SwiftUI

@main
enum Main {
    static func main() {
        if CommandLine.arguments.contains("--sim-test") {
            SimTest.run(CommandLine.arguments)
        } else if CommandLine.arguments.contains("--snapshot") {
            MainActor.assumeIsolated { Snapshot.run(CommandLine.arguments) }
        } else {
            SmolMotionApp.main()
        }
    }
}

struct SmolMotionApp: App {
    @NSApplicationDelegateAdaptor(AppDelegate.self) var delegate
    @StateObject private var model = AppModel()

    var body: some Scene {
        WindowGroup("SmolMotion") {
            ContentView()
                .environmentObject(model)
                .frame(minWidth: 1100, minHeight: 700)
        }
    }
}

final class AppDelegate: NSObject, NSApplicationDelegate {
    func applicationDidFinishLaunching(_ notification: Notification) {
        // a bare executable (swift run) is not a foreground app without this
        NSApp.setActivationPolicy(.regular)
        NSApp.activate(ignoringOtherApps: true)
    }

    func applicationShouldTerminateAfterLastWindowClosed(_ sender: NSApplication) -> Bool { true }
}
