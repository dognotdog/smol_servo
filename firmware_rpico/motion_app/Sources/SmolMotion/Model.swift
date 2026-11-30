import AppKit
import Foundation
import UniformTypeIdentifiers

enum Target: String, CaseIterable, Identifiable, Codable {
    case sim = "Simulation"
    case boards = "Boards"
    var id: String { rawValue }
}

/// settings of the execution targets (saved in the user defaults)
struct TargetSettings: Codable, Equatable {
    var target = Target.sim
    var leadMs = 200.0
    var logDec = 20
    // simulator: parameter files per axis (relative to firmware_rpico/sim), setup commands (the sim command syntax)
    var simConfigs = ["configs/board.cfg configs/stepper_17hs16.cfg", "configs/board.cfg configs/stepper_17hs16.cfg"]
    var simSetup = """
        start
        wait_idle
        drv_en
        dyn_set theta0_deg 0
        dyn_set j_gcm2 54
        dyn_set psi_mwb 4.5
        foc_start
        wait 300
        """
    // boards: port per axis, setup commands in text mode before the binary mode ("wait <ms>" waits in the app)
    var ports = ["", ""]
    var boardSetup = "# text mode commands before the binary mode, for example:\n# foc_start\n# wait 500"
}

struct AxisRun {
    var status = MotStatus()
    var samples: [LogSample] = []
}

final class AppModel: ObservableObject, RunnerDelegate {
    @Published var profile: Profile { didSet { if profile != oldValue { replan(); save() } } }
    @Published var settings: TargetSettings { didSet { if settings != oldValue { save() } } }
    @Published private(set) var plan = Plan()
    @Published var runs: [AxisRun] = [AxisRun(), AxisRun()]
    @Published var logLines: [String] = []
    @Published var prepared = false
    @Published var busy = false
    @Published var running = false
    @Published var ports: [(path: String, serial: String, name: String)] = []

    private let sim = SimRunner()
    private let boards = BoardRunner()

    let simDir: String
    let libPath: String

    init() {
        let d = UserDefaults.standard
        profile = (d.data(forKey: "profile").flatMap { try? JSONDecoder().decode(Profile.self, from: $0) }) ?? Profile()
        settings = (d.data(forKey: "settings").flatMap { try? JSONDecoder().decode(TargetSettings.self, from: $0) }) ?? TargetSettings()
        // the simulator directory: from the bundle (build_app.sh), else from the source path of this file
        if let s = Bundle.main.object(forInfoDictionaryKey: "SmolSimDir") as? String {
            simDir = s
        } else {
            simDir = URL(fileURLWithPath: #filePath).deletingLastPathComponent().appendingPathComponent("../../../sim").standardizedFileURL.path
        }
        let bundled = Bundle.main.bundleURL.appendingPathComponent("Contents/Frameworks/libsmol_sim_api.dylib").path
        libPath = FileManager.default.fileExists(atPath: bundled) ? bundled : simDir + "/build/libsmol_sim_api.dylib"
        sim.delegate = self
        boards.delegate = self
        replan()
        refreshPorts()
    }

    private func save() {
        let d = UserDefaults.standard
        if let p = try? JSONEncoder().encode(profile) { d.set(p, forKey: "profile") }
        if let s = try? JSONEncoder().encode(settings) { d.set(s, forKey: "settings") }
    }

    func replan() {
        plan = Planner.plan(profile)
    }

    func refreshPorts() {
        ports = BoardRunner.listPorts()
    }

    var runSettings: RunSettings {
        RunSettings(leadS: settings.leadMs * 1e-3, logDec: settings.logDec, limits: profile.limits)
    }

    // MARK: actions

    func log(_ s: String) {
        logLines.append(s)
        if logLines.count > 2000 { logLines.removeFirst(logLines.count - 2000) }
    }

    func prepare() {
        disconnect()
        busy = true
        let n = profile.axes
        let s = runSettings
        let done: (Bool) -> Void = { ok in
            DispatchQueue.main.async {
                self.busy = false
                self.prepared = ok
                self.log(ok ? "prepared: motion mode on, hold" : "prepare failed")
            }
        }
        switch settings.target {
        case .sim:
            let cfgs = (0..<n).map { settings.simConfigs[$0].split(separator: " ").map(String.init) }
            log("simulator library: \(libPath)")
            sim.prepare(libPath: libPath, simDir: simDir, configs: cfgs, setup: settings.simSetup, settings: s, done: done)
        case .boards:
            let p = Array(settings.ports.prefix(n))
            if p.contains(where: { $0.isEmpty }) {
                log("select a port for each axis")
                busy = false
                return
            }
            if Set(p).count != p.count {
                log("the axes must use different ports")
                busy = false
                return
            }
            boards.prepare(ports: p, setup: settings.boardSetup, settings: s, done: done)
        }
    }

    func reenable() {
        busy = true
        let done: (Bool) -> Void = { ok in
            DispatchQueue.main.async {
                self.busy = false
                self.prepared = ok
                self.log(ok ? "motion mode on, new origin, hold" : "enable failed")
            }
        }
        if settings.target == .sim { sim.reenable(settings: runSettings, done: done) } else { boards.reenable(settings: runSettings, done: done) }
    }

    func run() {
        guard prepared, plan.error == nil, plan.segmentCount > 0 else { return }
        runs = [AxisRun(), AxisRun()]
        running = true
        busy = true
        if settings.target == .sim { sim.run(plan, settings: runSettings) } else { boards.run(plan, settings: runSettings) }
    }

    func abort() {
        sim.abort()
        boards.abort()
    }

    func disconnect() {
        sim.close()
        boards.close()
        prepared = false
    }

    // MARK: runner callbacks (any thread)

    func runnerLog(_ s: String) {
        DispatchQueue.main.async { self.log(s) }
    }

    func runnerStatus(axis: Int, _ st: MotStatus) {
        DispatchQueue.main.async { if axis < self.runs.count { self.runs[axis].status = st } }
    }

    func runnerSamples(axis: Int, _ s: [LogSample]) {
        DispatchQueue.main.async { if axis < self.runs.count { self.runs[axis].samples.append(contentsOf: s) } }
    }

    func runnerDone(ok: Bool, _ msg: String) {
        DispatchQueue.main.async {
            self.running = false
            self.busy = false
            self.log("run: \(msg)")
            for (i, r) in self.runs.prefix(self.plan.axes).enumerated() where !r.samples.isEmpty {
                let e = r.samples.map { abs($0.err) }
                let rms = (r.samples.map { $0.err * $0.err }.reduce(0, +) / Double(r.samples.count)).squareRoot()
                self.log(String(format: "axis %d: %d log samples, following error rms %.2f counts, max %.2f counts", i + 1, r.samples.count, rms, e.max() ?? 0))
            }
            if !ok { self.log("the motion queue is in a fault state: use Enable to clear it (new origin at the current position)") }
        }
    }

    // MARK: files

    func saveProfile() {
        let p = NSSavePanel()
        p.allowedContentTypes = [.json]
        p.nameFieldStringValue = "profile.json"
        if p.runModal() == .OK, let url = p.url, let d = try? JSONEncoder().encode(profile) {
            try? d.write(to: url)
        }
    }

    func openProfile() {
        let p = NSOpenPanel()
        p.allowedContentTypes = [.json]
        if p.runModal() == .OK, let url = p.url, let d = try? Data(contentsOf: url), let pr = try? JSONDecoder().decode(Profile.self, from: d) {
            profile = pr
        }
    }

    func exportRun() {
        let p = NSSavePanel()
        p.allowedContentTypes = [.commaSeparatedText]
        p.nameFieldStringValue = "run.csv"
        guard p.runModal() == .OK, let url = p.url else { return }
        var s = "axis,t_s,ref_rev,err_counts,iq_a\n"
        for (i, r) in runs.enumerated() {
            for x in r.samples { s += "\(i + 1),\(x.t),\(x.ref),\(x.err),\(x.iq)\n" }
        }
        try? s.write(to: url, atomically: true, encoding: .utf8)
    }
}
