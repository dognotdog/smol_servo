import AppKit
import SwiftUI

final class AppDelegate: NSObject, NSApplicationDelegate {
    func applicationDidFinishLaunching(_ notification: Notification) {
        // also when the executable runs outside the app bundle
        NSApp.setActivationPolicy(.regular)
        NSApp.activate()
    }

    func applicationShouldTerminateAfterLastWindowClosed(_ sender: NSApplication) -> Bool { true }
}

@main
struct SmolSimApp: App {
    @NSApplicationDelegateAdaptor(AppDelegate.self) var delegate
    @State private var model = SimModel()

    var body: some Scene {
        Window("smol-servo simulator", id: "main") {
            ContentView(model: model)
                .frame(minWidth: 1100, minHeight: 700)
        }
        .defaultSize(width: 1500, height: 950)
        .commands {
            CommandGroup(after: .toolbar) {
                Button("Plots") { model.mainView = 0 }
                    .keyboardShortcut("1", modifiers: .command)
                Button("Model diagram") { model.mainView = 1 }
                    .keyboardShortcut("2", modifiers: .command)
                Divider()
            }
            CommandMenu("Simulation") {
                Button("Run scenario") { model.runScenario() }
                    .disabled(model.selectedScenario == nil)
                Divider()
                Button(model.isPaused ? "Continue" : "Pause") { model.toggleRun() }
                Button("Step one event") { model.stepEvents(1) }
                Button("Step one PWM period") { model.stepPeriod() }
                Button("Step 10 events") { model.stepEvents(10) }
                Button("Next gate edge") { model.jumpEdge(forward: true) }
                Button("Previous gate edge") { model.jumpEdge(forward: false) }
                Divider()
                Button("Stop command") { model.abortCommand() }
                Button("Reset with the setup") { model.load() }
            }
        }
    }
}
