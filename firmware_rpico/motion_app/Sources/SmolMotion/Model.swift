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
    // boards: the USB serial number of the board per axis, setup commands in text mode before the binary mode ("wait <ms>" waits in the app)
    var boards = ["", ""]
    var boardSetup = "# text mode commands before the binary mode, for example:\n# dyn_set phases 3\n# wait 500"
    // names of the boards (USB serial number -> name)
    var boardNames: [String: String] = [:]
    // drv_en and foc_start if the FOC servo does not run
    var startFoc = true
    // all USB serial ports in the board pickers, not only the smol-servo boards
    var showAllPorts = false
    // limits from the motor parameters of the connected axes (MotorLimits.swift), with this fraction of each motor limit
    var limitsFromMotor = true
    var limitFraction = 0.5

    init() {}

    // the saved settings of an older version have fewer keys: the defaults for the missing keys
    init(from d: Decoder) throws {
        let c = try d.container(keyedBy: CodingKeys.self)
        let def = TargetSettings()
        target = (try? c.decodeIfPresent(Target.self, forKey: .target)) ?? def.target
        leadMs = (try? c.decodeIfPresent(Double.self, forKey: .leadMs)) ?? def.leadMs
        logDec = (try? c.decodeIfPresent(Int.self, forKey: .logDec)) ?? def.logDec
        simConfigs = (try? c.decodeIfPresent([String].self, forKey: .simConfigs)) ?? def.simConfigs
        simSetup = (try? c.decodeIfPresent(String.self, forKey: .simSetup)) ?? def.simSetup
        boards = (try? c.decodeIfPresent([String].self, forKey: .boards)) ?? def.boards
        boardSetup = (try? c.decodeIfPresent(String.self, forKey: .boardSetup)) ?? def.boardSetup
        boardNames = (try? c.decodeIfPresent([String: String].self, forKey: .boardNames)) ?? def.boardNames
        startFoc = (try? c.decodeIfPresent(Bool.self, forKey: .startFoc)) ?? def.startFoc
        showAllPorts = (try? c.decodeIfPresent(Bool.self, forKey: .showAllPorts)) ?? def.showAllPorts
        limitsFromMotor = (try? c.decodeIfPresent(Bool.self, forKey: .limitsFromMotor)) ?? def.limitsFromMotor
        limitFraction = (try? c.decodeIfPresent(Double.self, forKey: .limitFraction)) ?? def.limitFraction
        while simConfigs.count < 2 { simConfigs.append(def.simConfigs[0]) }
        while boards.count < 2 { boards.append("") }
    }
}

struct AxisRun {
    var status = MotStatus()
    var samples: [LogSample] = []
}

final class AppModel: ObservableObject, RunnerDelegate {
    @Published var profile: Profile { didSet { if profile != oldValue { replan(); save(); if profile.axes != oldValue.axes { autoAssign() } } } }
    @Published var settings: TargetSettings {
        didSet {
            if settings != oldValue { save() }
            if settings.limitsFromMotor != oldValue.limitsFromMotor || settings.limitFraction != oldValue.limitFraction { applyMotorLimits() }
        }
    }
    /// motor parameters of the axes from the last connection (nil: not known)
    @Published private(set) var motor: [MotorParams?] = [nil, nil]
    @Published private(set) var plan = Plan()
    @Published var runs: [AxisRun] = [AxisRun(), AxisRun()]
    @Published var logLines: [String] = []
    @Published var prepared = false
    @Published var busy = false
    @Published var running = false
    @Published var ports: [SerialPort] = []
    /// one line for the user: what the app does now, or why it stopped
    @Published var statusText = "Press Run. The app connects, starts the motion mode and runs the profile."
    @Published var statusIsError = false

    private let sim = SimRunner()
    private let boards = BoardRunner()
    /// the connection settings of the prepared connection (connectionKey at the prepare)
    private var preparedKey: String?
    private var lastRunnerLine = ""
    private var portTimer: Timer?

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
        // boards come and go (USB, power cycles of the hub port): look for them again every 1.5 s
        portTimer = Timer.scheduledTimer(withTimeInterval: 1.5, repeats: true) { [weak self] _ in self?.refreshPorts() }
    }

    private func save() {
        let d = UserDefaults.standard
        if let p = try? JSONEncoder().encode(profile) { d.set(p, forKey: "profile") }
        if let s = try? JSONEncoder().encode(settings) { d.set(s, forKey: "settings") }
    }

    func replan() {
        plan = Planner.plan(profile)
    }

    var runSettings: RunSettings {
        RunSettings(leadS: settings.leadMs * 1e-3, logDec: settings.logDec, limits: profile.limits)
    }

    // MARK: boards

    var smolBoards: [SerialPort] { ports.filter(\.isSmolBoard) }

    func refreshPorts() {
        let p = BoardDetect.ports()
        if p != ports { ports = p }
        autoAssign()
    }

    /// an axis without a board gets a detected board that no other axis uses
    func autoAssign() {
        guard !busy else { return }
        var b = settings.boards
        for a in 0..<profile.axes where b[a].isEmpty {
            if let free = smolBoards.first(where: { !b.prefix(profile.axes).contains($0.serial) }) { b[a] = free.serial }
        }
        if b != settings.boards { settings.boards = b }
    }

    func boardName(_ serial: String) -> String {
        if let n = settings.boardNames[serial], !n.isEmpty { return n }
        if let p = ports.first(where: { $0.serial == serial }), !p.isSmolBoard { return p.product.isEmpty ? p.shortPath : p.product }
        return "smol-servo " + serial.suffix(6)
    }

    func isConnected(_ serial: String) -> Bool { ports.contains { $0.serial == serial } }

    /// the ports in the board picker
    var pickerPorts: [SerialPort] { settings.showAllPorts ? ports : smolBoards }

    // MARK: state

    /// the settings that the connection uses: a change makes the next Run connect again
    var connectionKey: String {
        let n = profile.axes
        switch settings.target {
        case .sim: return "sim|\(n)|\(settings.simConfigs.prefix(n).joined(separator: "|"))|\(settings.simSetup)"
        case .boards: return "boards|\(n)|\(settings.boards.prefix(n).joined(separator: "|"))|\(settings.boardSetup)|\(settings.startFoc)"
        }
    }

    /// prepared with the current connection settings
    var isReady: Bool { prepared && preparedKey == connectionKey }

    /// prepared, but with other connection settings
    var isStale: Bool { prepared && preparedKey != connectionKey }

    func setStatus(_ s: String, error: Bool = false) {
        statusText = s
        statusIsError = error
        if error { log("error: " + s) }
    }

    // MARK: actions

    /// the log also goes to ~/Library/Logs/SmolMotion.log (with the time), for a look at it after the app closes
    private lazy var logFile: FileHandle? = {
        let url = FileManager.default.homeDirectoryForCurrentUser.appendingPathComponent("Library/Logs/SmolMotion.log")
        if !FileManager.default.fileExists(atPath: url.path) { FileManager.default.createFile(atPath: url.path, contents: nil) }
        let h = try? FileHandle(forWritingTo: url)
        _ = try? h?.seekToEnd()
        return h
    }()
    private let logTime: DateFormatter = {
        let f = DateFormatter()
        f.dateFormat = "yyyy-MM-dd HH:mm:ss.SSS"
        return f
    }()

    func log(_ s: String) {
        if let d = "\(logTime.string(from: Date())) \(s)\n".data(using: .utf8) { try? logFile?.write(contentsOf: d) }
        logLines.append(s)
        if logLines.count > 2000 { logLines.removeFirst(logLines.count - 2000) }
    }

    /// the serial port paths of the boards of the axes, or nil (status text tells why)
    private func boardPaths() -> [String]? {
        refreshPorts()
        let n = profile.axes
        let sel = Array(settings.boards.prefix(n))
        for a in 0..<n where sel[a].isEmpty {
            if smolBoards.isEmpty {
                setStatus("No smol-servo board found. Connect a board by USB, or select Simulation.", error: true)
            } else {
                setStatus("Axis \(a + 1) has no board. \(n > smolBoards.count ? "Connect one more board, or use 1 axis." : "Select a board for axis \(a + 1).")", error: true)
            }
            return nil
        }
        if n > 1, sel[0] == sel[1] {
            setStatus("Axis 1 and axis 2 use the same board (\(boardName(sel[0]))). Select a different board for axis 2.", error: true)
            return nil
        }
        var paths: [String] = []
        for a in 0..<n {
            guard let p = ports.first(where: { $0.serial == sel[a] }) else {
                setStatus("\(boardName(sel[a])) (axis \(a + 1)) is not connected. Connect it, or select a different board.", error: true)
                return nil
            }
            paths.append(p.path)
        }
        return paths
    }

    /// connect: load the simulators or open the boards, setup commands, limits, motion mode on. Then `next` (if the connection is ready).
    func prepare(then next: (() -> Void)? = nil) {
        guard !busy else { return }
        disconnect()
        let n = profile.axes
        let s = runSettings
        let key = connectionKey
        var ports: [String] = []
        if settings.target == .boards {
            guard let p = boardPaths() else { return }
            ports = p
        }
        busy = true
        lastRunnerLine = ""
        motor = [nil, nil]
        setStatus(settings.target == .sim ? "Starting the simulator…" : "Connecting to the board\(n > 1 ? "s" : "")…")
        let done: (Bool) -> Void = { ok in
            DispatchQueue.main.async {
                self.busy = false
                self.prepared = ok
                self.preparedKey = ok ? key : nil
                if ok {
                    self.log("prepared: motion mode on, hold")
                    self.applyMotorLimits()
                    self.setStatus("Ready. The motor holds its position. Press Run.")
                    next?()
                } else {
                    self.setStatus("Connection failed\(self.lastRunnerLine.isEmpty ? "" : ": " + self.lastRunnerLine)", error: true)
                }
            }
        }
        switch settings.target {
        case .sim:
            let cfgs = (0..<n).map { settings.simConfigs[$0].split(separator: " ").map(String.init) }
            log("simulator library: \(libPath)")
            sim.prepare(libPath: libPath, simDir: simDir, configs: cfgs, setup: settings.simSetup, settings: s, done: done)
        case .boards:
            boards.prepare(ports: ports, setup: settings.boardSetup, startFoc: settings.startFoc, needMotor: settings.limitsFromMotor, settings: s, done: done)
        }
    }

    /// clear a fault, set the limits, new origin at the current position. Connects first if necessary.
    func reenable(then next: (() -> Void)? = nil) {
        guard !busy else { return }
        // after a new connection: enable again, so that the firmware gets the limits from the motor (they are known only after the connection)
        guard isReady else { prepare(then: { [weak self] in self?.reenable(then: next) }); return }
        busy = true
        lastRunnerLine = ""
        let done: (Bool) -> Void = { ok in
            DispatchQueue.main.async {
                self.busy = false
                self.prepared = ok
                if !ok { self.preparedKey = nil }
                if ok {
                    self.log("motion mode on, new origin, hold")
                    if next == nil { self.setStatus("Ready. The origin is at the current position. Press Run.") }
                    next?()
                } else {
                    self.setStatus("The motion mode does not start\(self.lastRunnerLine.isEmpty ? "" : ": " + self.lastRunnerLine). Press Run to connect again.", error: true)
                }
            }
        }
        if settings.target == .sim { sim.reenable(settings: runSettings, done: done) } else { boards.reenable(settings: runSettings, done: done) }
    }

    /// run the profile. The steps that are necessary before come first: connect, clear a fault, limits, new origin at the current position.
    func run() {
        guard !busy else { return }
        if let e = plan.error { setStatus("The plan is not valid: \(e)", error: true); return }
        guard plan.segmentCount > 0 else { setStatus("The plan has no motion. Add moves or waypoints.", error: true); return }
        // the plan starts at 0: every run starts with a new origin at the current position (it also clears a fault and sets the limits)
        reenable { self.startRun() }
    }

    private func startRun() {
        guard isReady else { return }
        if let w = plan.warnings.first(where: { $0.contains("above the limit") }) {
            setStatus("The plan is above the limits: \(w). Make the profile slower, or raise the fraction of the motor limits.", error: true)
            return
        }
        runs = [AxisRun(), AxisRun()]
        running = true
        busy = true
        setStatus("Running…")
        if settings.target == .sim { sim.run(plan, settings: runSettings) } else { boards.run(plan, settings: runSettings) }
    }

    func abort() {
        sim.abort()
        boards.abort()
        if running { setStatus("Stopping…") }
    }

    func disconnect() {
        sim.close()
        boards.close()
        if prepared { log("disconnected") }
        prepared = false
        preparedKey = nil
    }

    // MARK: runner callbacks (any thread)

    func runnerLog(_ s: String) {
        DispatchQueue.main.async {
            self.log(s)
            if s.contains("error") || s.contains("ERR") || s.contains("fail") || s.contains("not ") || s.contains("no ") { self.lastRunnerLine = s }
        }
    }

    func runnerStatus(axis: Int, _ st: MotStatus) {
        DispatchQueue.main.async { if axis < self.runs.count { self.runs[axis].status = st } }
    }

    func runnerMotor(axis: Int, _ p: MotorParams) {
        DispatchQueue.main.async {
            guard axis < self.motor.count else { return }
            self.motor[axis] = p
            self.log("axis \(axis + 1): motor \(p.summary)")
        }
    }

    /// the motor limits of each axis (fraction of the motor limit, MotorLimits.swift), nil if not known
    func motorLimits(_ axis: Int) -> Limits? {
        guard axis < motor.count, let p = motor[axis] else { return nil }
        return p.limits(fraction: settings.limitFraction)
    }

    /// set the profile limits to the lowest motor limits of the axes (if "limits from the motor" is on and all axes have them)
    func applyMotorLimits() {
        guard settings.limitsFromMotor else { return }
        let ls = (0..<profile.axes).map { motorLimits($0) }
        guard !ls.isEmpty, ls.allSatisfy({ $0 != nil }) else {
            if prepared { log("limits from the motor: the motor parameters are not known for all axes, the limits stay as they are") }
            return
        }
        let l = ls.dropFirst().reduce(ls[0]!) { $0.min($1!) }.rounded
        if l != profile.limits {
            profile.limits = l
            log(String(format: "limits from the motor (%.0f %%): v %.3g rev/s, a %.3g rev/s², j %.3g rev/s³, brake %.3g rev/s²", 100 * settings.limitFraction, l.v, l.a, l.j, l.brake))
        }
    }

    func runnerSamples(axis: Int, _ s: [LogSample]) {
        DispatchQueue.main.async { if axis < self.runs.count { self.runs[axis].samples.append(contentsOf: s) } }
    }

    func runnerDone(ok: Bool, _ msg: String) {
        DispatchQueue.main.async {
            self.running = false
            self.busy = false
            self.log("run: \(msg)")
            var summary: [String] = []
            for (i, r) in self.runs.prefix(self.plan.axes).enumerated() where !r.samples.isEmpty {
                let e = r.samples.map { abs($0.err) }
                let rms = (r.samples.map { $0.err * $0.err }.reduce(0, +) / Double(r.samples.count)).squareRoot()
                self.log(String(format: "axis %d: %d log samples, following error rms %.2f counts, max %.2f counts", i + 1, r.samples.count, rms, e.max() ?? 0))
                summary.append(String(format: "axis %d error rms %.2f, max %.2f counts", i + 1, rms, e.max() ?? 0))
            }
            if ok {
                self.setStatus("Done" + (summary.isEmpty ? "." : ": " + summary.joined(separator: ", ") + "."))
            } else if msg == "aborted" {
                self.setStatus("Stopped. Press Run to start again from the current position.")
            } else {
                self.setStatus("The run stopped: \(msg). Press Run to start again from the current position.", error: true)
            }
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
