import AppKit
import CSimAPI
import Foundation
import Observation

let clockHz = 150.0e6
let pwmPeriodClocks = 2500.0

struct LogLine {
    let t: Double
    let level: Int32
    let text: String
}

/// Log lines of the session (not observed: the log view reads them when logVersion changes)
final class LogStore {
    var lines: [LogLine] = []
    func clear() { lines.removeAll() }
}

struct CfgFile: Identifiable, Hashable {
    var id: String { name }
    let name: String
    var enabled: Bool
}

/// ADC fields that the ADC lane can show
struct AdcFieldChoice: Hashable, Identifiable {
    let id: Int32
    let name: String
    let unit: String
    let scale: Double
    /// the first field (phase A) of the continuous value in the fine stream, nil: none
    let fineField: Int32?
    /// the text for the line in the lane title
    let lineName: String

    static let all: [AdcFieldChoice] = [
        .init(id: Int32(SIM_ADC_I_ERR), name: "i_est − i_true", unit: "mA", scale: 1000, fineField: Int32(SIM_FINE_E), lineName: "amplifier error now"),
        .init(id: Int32(SIM_ADC_I_EST), name: "i_est (from code)", unit: "mA", scale: 1000, fineField: Int32(SIM_FINE_I), lineName: "i terminal"),
        .init(id: Int32(SIM_ADC_I_TRUE), name: "i_true", unit: "mA", scale: 1000, fineField: Int32(SIM_FINE_I), lineName: "i terminal"),
        .init(id: Int32(SIM_ADC_E_TRUE), name: "e_true (amplifier)", unit: "mA", scale: 1000, fineField: Int32(SIM_FINE_E), lineName: "amplifier error now"),
        .init(id: Int32(SIM_ADC_CODE), name: "code", unit: "LSB", scale: 1, fineField: nil, lineName: "held sample, s1 dashed"),
        .init(id: Int32(SIM_ADC_V), name: "v", unit: "V", scale: 1, fineField: nil, lineName: "held sample, s1 dashed"),
        .init(id: Int32(SIM_ADC_U), name: "u terminal", unit: "V", scale: 1, fineField: Int32(SIM_FINE_U), lineName: "u terminal"),
    ]
}

@MainActor
@Observable
final class SimModel {
    // configuration
    var simDir: String
    var cfgFiles: [CfgFile] = []
    var overrides: String = "vbus=15.2"
    var senseMode: Int = -1            // -1: from the files, 0 ideal, 1 table, 2 response model
    var debugLog = false
    var fineMode: Int = Int(SIM_FINE_RING.rawValue)
    var fineWindowMs0: Double = 0
    var fineWindowMs1: Double = 50
    var fineLog2: Int = 21
    // command line: add wait_idle after each command that changes the firmware state (if the line has no wait command)
    var waitAfterEach = true
    // command line: the simulator stays paused, the first command stops at its first event (for stepping from the start)
    var pauseAtStart = false

    // session
    private(set) var lib: SimLibrary?
    var loadError: String?
    private(set) var sessionID = 0
    private(set) var simT: Double = 0
    private(set) var mode: Int32 = 0
    private(set) var busy = false
    private(set) var queued: Int32 = 0
    private(set) var halted = false
    private(set) var haltReason = ""
    private(set) var loopState = "-"
    private(set) var runningCommand = ""
    private(set) var nEvents: UInt64 = 0
    private(set) var nWrap: UInt64 = 0
    private(set) var lastEvent = ""
    private(set) var fineCount: UInt64 = 0
    private(set) var fineFirst: Double = 0
    private(set) var fineLast: Double = 0

    // log
    let logStore = LogStore()
    private(set) var logVersion = 0
    private var logSeq: UInt64 = 0
    private var commandHistory: [String] = []

    // view
    var viewT0: Double = 0
    var viewT1: Double = 1500 * pwmPeriodClocks / 10
    var cursorT: Double?
    var hoverT: Double?
    var follow = true
    private(set) var redrawToken = 0
    var showU = true
    var showI = true
    var showIW = false
    var showE = false
    var showGates = true
    var showADC = true
    var showCC = false
    var showIWrap = false
    var adcOnCurrent = true
    // the y range of the ADC lane only from the samples (the lines and the band can go out of the lane). Off: the samples, the lines and the band.
    var adcFitSamples = false
    /// the ±1 sd band of a sample around the error line (field i_est − i_true)
    var adcBand = true
    /// the gates lane: the three phases on top of each other (two rows: hs, ls), dashed
    var gatesOverlay = false
    /// the lanes that show only their title (LaneDef.id)
    var collapsedLanes: Set<String> = []
    var adcField: Int32 = Int32(SIM_ADC_I_ERR)

    // step inputs
    var stepUs: Double = 100
    var runToMs: Double = 10

    private var timer: Timer?
    private var lastDataGen: UInt64 = 0
    private var lastRedraw = Date.distantPast

    // scenarios
    var scenarios: [Scenario] = []
    var selectedScenario: String?
    private(set) var activeScenario: Scenario?
    // the view of the active scenario waits for the end of its commands
    private var scenarioRunning = false
    /// The commands of the active scenario ended and its view is set
    private(set) var scenarioDone = false

    // log filter: only the lines with this text (empty: all)
    var logFilter = ""

    // main area: 0 plots, 1 model diagram
    var mainView = 0
    // model diagram: the selected block
    var selectedBlock: String? = "amp"
    // the parameters now (name: value, help), from params_text
    var paramValues: [String: Double] = [:]
    var paramHelp: [String: String] = [:]
    var paramOrder: [String] = []
    // the values after the parameter files, before the overrides (for "revert" during a session)
    var baseValues: [String: Double] = [:]
    // changed parameters that apply only at the next reset
    var pendingReset: Set<String> = []
    // the last error of a parameter change
    var paramMessage: String?

    init() {
        simDir = SimModel.findSimDir()
        scanConfigs()
        scanScenarios()
    }

    var scenarioDir: String { (simDir as NSString).appendingPathComponent("scenarios") }

    func scanScenarios() {
        scenarios = Scenario.scan(scenarioDir)
        if selectedScenario == nil || !scenarios.contains(where: { $0.id == selectedScenario }) {
            selectedScenario = scenarios.first?.id
        }
    }

    /// Reset the simulator with the setup of the scenario, run its commands, and show its view at the end
    func runScenario(_ id: String? = nil) {
        guard let sc = scenarios.first(where: { $0.id == (id ?? selectedScenario) }) else { return }
        selectedScenario = sc.id
        if !sc.config.isEmpty {
            let want = Set(sc.config)
            for i in cfgFiles.indices { cfgFiles[i].enabled = want.contains(cfgFiles[i].name) }
        }
        overrides = sc.set.joined(separator: "\n")
        senseMode = sc.sense ?? -1
        if let l = sc.lanes {
            showU = l.contains("u"); showI = l.contains("i"); showIW = l.contains("iw"); showE = l.contains("e")
            showGates = l.contains("gates"); showADC = l.contains("adc"); showCC = l.contains("cc"); showIWrap = l.contains("iwrap")
        }
        if let a = sc.adc, let f = Scenario.adcFieldID(a) { adcField = f }
        activeScenario = sc
        load(commands: sc.commands.joined(separator: "; "))
        // the queue has the commands now (sim_api command is synchronous)
        scenarioRunning = lib != nil
        scenarioDone = false
    }

    private func applyScenarioView(_ sc: Scenario) {
        guard let c = sc.viewCenterMs else { return }
        let span = (sc.viewSpanMs ?? 0.04) * 150_000
        let center = c >= 0 ? c * 150_000 : simT + c * 150_000
        follow = false
        viewT0 = center - span / 2
        viewT1 = center + span / 2
        // the cursor on the first edge in the view
        cursorT = nil
        if let lib {
            var t = 0.0
            let found = lib.withLock { lib.api.pointee.find_change!(Int32(SIM_STREAM_FINE.rawValue), viewT0, 1, SimModel.gateMask, &t) == 0 }
            if found && t < viewT1 { cursorT = t }
        }
    }

    static let gateMask: UInt32 = 0x3f << UInt32(SIM_FINE_GATE)

    /// Cursor to the next or previous gate edge (any half bridge). A wide view zooms to 20 µs.
    func jumpEdge(forward: Bool) {
        guard let lib else { return }
        let from = cursorT ?? (forward ? viewT0 : viewT1)
        var t = 0.0
        let ok = lib.withLock { lib.api.pointee.find_change!(Int32(SIM_STREAM_FINE.rawValue), from, forward ? 1 : 0, SimModel.gateMask, &t) == 0 }
        guard ok else { return }
        cursorT = t
        var span = viewT1 - viewT0
        if span > 100 * 150 { span = 20 * 150 }
        follow = false
        viewT0 = t - span / 2
        viewT1 = t + span / 2
    }

    func jumpSample(forward: Bool) {
        cursorJump(streams: (2..<8).map { Int32($0) }, forward: forward)
    }

    static func findSimDir() -> String {
        if let env = ProcessInfo.processInfo.environment["SMOL_SIM_DIR"] { return env }
        if let d = Bundle.main.object(forInfoDictionaryKey: "SmolSimDir") as? String, FileManager.default.fileExists(atPath: d) {
            return d
        }
        // the bundle is in sim/app/build/SmolSim.app
        let b = Bundle.main.bundleURL
        return b.deletingLastPathComponent().deletingLastPathComponent().deletingLastPathComponent().path
    }

    var libraryPath: String {
        if let p = Bundle.main.privateFrameworksPath {
            let f = (p as NSString).appendingPathComponent("libsmol_sim_api.dylib")
            if FileManager.default.fileExists(atPath: f) { return f }
        }
        return (simDir as NSString).appendingPathComponent("build/libsmol_sim_api.dylib")
    }

    func scanConfigs() {
        let dir = (simDir as NSString).appendingPathComponent("configs")
        let names = ((try? FileManager.default.contentsOfDirectory(atPath: dir)) ?? []).filter { $0.hasSuffix(".cfg") }
        // board.cfg first, then the motor files
        let sorted = names.sorted { a, b in
            if a == "board.cfg" { return true }
            if b == "board.cfg" { return false }
            return a < b
        }
        let defaults: Set<String> = ["board.cfg", "stepper_17hs16.cfg"]
        cfgFiles = sorted.map { CfgFile(name: $0, enabled: defaults.contains($0)) }
    }

    // MARK: session

    func load(commands: String? = nil) {
        stopTimer()
        if commands == nil { activeScenario = nil; scenarioRunning = false; scenarioDone = false }
        lib?.destroy()
        lib = nil
        logStore.clear()
        logSeq = 0
        logVersion += 1
        loadError = nil
        halted = false
        haltReason = ""
        let cfg = sim_api_config_t(fine_log2: UInt32(fineLog2), period_log2: 0, adc_log2: 0)
        do {
            let l = try SimLibrary(libraryPath: libraryPath, config: cfg)
            for f in cfgFiles where f.enabled {
                if l.loadParams((simDir as NSString).appendingPathComponent("configs/\(f.name)")) != 0 {
                    loadError = "Cannot load configs/\(f.name) (see the log)"
                }
            }
            baseValues = Dictionary(SimModel.parseParams(l.paramsText()).map { ($0.name, $0.value) }, uniquingKeysWith: { a, _ in a })
            for line in overrides.split(whereSeparator: { $0 == "\n" || $0 == ";" || $0 == "," }) {
                let s = line.trimmingCharacters(in: .whitespaces)
                if s.isEmpty || s.hasPrefix("#") { continue }
                let parts = s.split(separator: "=", maxSplits: 1).map { $0.trimmingCharacters(in: .whitespaces) }
                if parts.count != 2 || l.setParam(parts[0], parts[1]) != 0 {
                    loadError = "Bad parameter: \(s)"
                }
            }
            if senseMode == 1 || senseMode == 2 {
                l.loadAmpTable((simDir as NSString).appendingPathComponent("data/amp_cal16.csv"))
                if senseMode == 2 {
                    // the response model is in board.cfg (amp_resp line). loadAmpTable sets mode 1.
                    l.setParam("sense_mode", "2")
                }
            }
            else if senseMode == 0 {
                l.setParam("sense_mode", "0")
            }
            l.setLogLevel(debugLog ? 0 : 1)
            applyFine(l)
            let r = l.start()
            if r != 0 { loadError = "The simulator did not start (\(r)), see the log" }
            lib = l
            sessionID += 1
            pendingReset = []
            paramMessage = nil
            refreshParams()
            if let c = commands, !c.isEmpty {
                l.command(c, run: true)
            }
            viewT0 = 0
            viewT1 = 150_000
            cursorT = nil
            follow = true
            startTimer()
            poll()
        } catch {
            loadError = error.localizedDescription
        }
    }

    func applyFine(_ l: SimLibrary? = nil) {
        guard let l = l ?? lib else { return }
        let m = sim_api_fine_t(rawValue: UInt32(fineMode))
        l.setFine(m, fineWindowMs0 * 150_000, fineWindowMs1 * 150_000)
    }

    func paramsText() -> String { lib?.paramsText() ?? "" }

    /// A line of the app in the log, as a command echo ("@t > text")
    func appendAppLog(_ text: String) {
        logStore.lines.append(LogLine(t: simT, level: 5, text: String(format: "@%.6f > ", simT / clockHz) + text))
        logVersion += 1
    }

    /// Commands that do not change the firmware state: no wait_idle after them
    static let noWaitCommands: Set<String> = ["set", "echo", "params", "cal_show", "cal_load", "trace", "trace_off", "adc_log", "adc_log_off",
                                              "fs_put", "fs_get", "loop_end_delay", "replay", "wait", "wait_idle"]

    /// The command line with wait_idle after each command that changes the firmware state (waitAfterEach).
    /// A line with a wait or wait_idle command stays as it is (the user sets the times, as in the CLI).
    func expand(_ text: String) -> String {
        let cmds = text.split(whereSeparator: { $0 == ";" || $0 == "\n" })
            .map { $0.trimmingCharacters(in: .whitespaces) }
            .filter { !$0.isEmpty && !$0.hasPrefix("#") }
        let names = cmds.map { String($0.split(separator: " ").first ?? "") }
        guard waitAfterEach, !names.contains("wait"), !names.contains("wait_idle") else { return cmds.joined(separator: "; ") }
        var out: [String] = []
        for (c, n) in zip(cmds, names) {
            out.append(c)
            // "state" without a name only prints the state
            let prints = (n == "state") && !c.contains(" ")
            if !SimModel.noWaitCommands.contains(n) && !prints { out.append("wait_idle") }
        }
        return out.joined(separator: "; ")
    }

    func send(_ text: String) {
        guard let lib, !text.trimmingCharacters(in: .whitespaces).isEmpty else { return }
        lib.command(expand(text), run: !pauseAtStart)
        commandHistory.append(text)
        poll()
    }

    func historyItem(back: Int) -> String? {
        guard back > 0, back <= commandHistory.count else { return nil }
        return commandHistory[commandHistory.count - back]
    }

    /// Continue the command that waits (paused). Without a command, the time does not move.
    func run() { lib?.setMode(SIM_MODE_RUN) }
    func pause() { lib?.setMode(SIM_MODE_PAUSED) }
    func toggleRun() {
        if !isPaused { pause() }
        else if hasCommand { run() }
    }
    /// A command runs or waits in the queue
    var hasCommand: Bool { busy || queued > 0 }
    func stepEvents(_ n: Int = 1) { lib?.setMode(SIM_MODE_STEP, Double(n)) }
    func stepPeriod() { lib?.setMode(SIM_MODE_RUN_TO, simT + pwmPeriodClocks) }
    func stepTime() { lib?.setMode(SIM_MODE_RUN_TO, simT + stepUs * 150) }
    func step(us: Double) { lib?.setMode(SIM_MODE_RUN_TO, simT + us * 150) }
    func runTo() { lib?.setMode(SIM_MODE_RUN_TO, runToMs * 150_000) }
    func abortCommand() { lib?.abortCommand() }

    var isPaused: Bool { mode == Int32(SIM_MODE_PAUSED.rawValue) }

    // MARK: polling

    private func startTimer() {
        let t = Timer(timeInterval: 1.0 / 30.0, repeats: true) { [weak self] _ in
            MainActor.assumeIsolated { self?.poll() }
        }
        RunLoop.main.add(t, forMode: .common)
        timer = t
    }

    private func stopTimer() {
        timer?.invalidate()
        timer = nil
    }

    func poll() {
        guard let lib else { return }
        var lines: [sim_api_log_line_t] = []
        var fr = (count: UInt64(0), t0: 0.0, t1: 0.0)
        let st = lib.withLock { () -> sim_api_status_t in
            let s = lib.status()
            lines = lib.logLines(from: logSeq, max: 20000)
            fr = lib.streamRange(Int32(SIM_STREAM_FINE.rawValue))
            return s
        }
        if !lines.isEmpty {
            for l in lines {
                var text = String(cTuple: l.text)
                if l.level >= 4 {
                    text = String(format: "@%.6f %@", l.t / clockHz, text)
                }
                logStore.lines.append(LogLine(t: l.t, level: l.level, text: text))
            }
            logSeq = lines.last!.seq + 1
            logVersion += 1
        }
        if simT != st.t { simT = st.t }
        if mode != st.mode { mode = st.mode }
        if busy != (st.busy != 0) { busy = st.busy != 0 }
        if queued != st.queued { queued = st.queued }
        if halted != (st.halted != 0) { halted = st.halted != 0 }
        let hr = String(cTuple: st.halt_reason)
        if haltReason != hr { haltReason = hr }
        let ls = String(cTuple: st.loop_state)
        if loopState != ls { loopState = ls }
        let rc = String(cTuple: st.command)
        if runningCommand != rc { runningCommand = rc }
        nEvents = st.n_events
        nWrap = st.n_wrap
        let le = SimModel.eventName(which: st.last_which, sub: st.last_sub, phase: st.last_phase, t: st.last_event_t)
        if lastEvent != le { lastEvent = le }
        fineCount = fr.count
        fineFirst = fr.t0
        fineLast = fr.t1

        if scenarioRunning, let sc = activeScenario, !hasCommand, isPaused {
            scenarioRunning = false
            scenarioDone = true
            applyScenarioView(sc)
        }
        let now = Date()
        // max. 15 redraws per second while the simulator runs
        if isPaused || now.timeIntervalSince(lastRedraw) > 1.0 / 15.0 {
            if follow {
                let span = viewT1 - viewT0
                let t1 = max(st.t, span)
                if viewT1 != t1 {
                    viewT1 = t1
                    viewT0 = t1 - span
                }
            }
            if st.data_gen != lastDataGen {
                lastDataGen = st.data_gen
                lastRedraw = now
                redrawToken += 1
            }
        }
    }

    func requestRedraw() { redrawToken += 1 }

    static func eventName(which: Int32, sub: Int32, phase: Int32, t: Double) -> String {
        let ph = ["A", "B", "C"][Int(max(0, min(2, phase)))]
        let name: String
        switch which {
        case 0: name = "PWM wrap"
        case 1: name = sub == 2 ? "ADC publish \(ph)" : "ADC hold \(ph) sample \(sub)"
        case 2: name = "loop IRQ"
        case 3: name = "trace"
        default: return "-"
        }
        return String(format: "%@ at %.4f µs", name, t / 150)
    }

    func recentEvents(_ n: Int) -> [sim_api_event_t] {
        guard let lib else { return [] }
        return lib.withLock { lib.events(n) }
    }

    // MARK: view

    func zoom(factor: Double, around t: Double) {
        let span = max(10, (viewT1 - viewT0) * factor)
        let f = (t - viewT0) / (viewT1 - viewT0)
        viewT0 = t - f * span
        viewT1 = viewT0 + span
        follow = false
    }

    func pan(by dt: Double) {
        viewT0 += dt
        viewT1 += dt
        follow = false
    }

    func setSpan(clocks: Double) {
        let c = cursorT ?? (follow ? simT : (viewT0 + viewT1) / 2)
        if follow {
            viewT1 = max(simT, clocks)
            viewT0 = viewT1 - clocks
        }
        else {
            viewT0 = c - clocks / 2
            viewT1 = c + clocks / 2
        }
    }

    func zoomAll() {
        guard let lib else { return }
        var lo = Double.infinity, hi = -Double.infinity
        lib.withLock {
            for s in 0..<Int32(SIM_STREAM_COUNT.rawValue) {
                let r = lib.streamRange(s)
                if r.count > 0 { lo = min(lo, r.t0); hi = max(hi, r.t1) }
            }
        }
        if lo < hi {
            viewT0 = lo
            viewT1 = hi
            follow = false
        }
    }

    func zoomFine() {
        if fineCount > 1 {
            viewT0 = fineFirst
            viewT1 = fineLast
            follow = false
        }
    }

    func centerOnCursor() {
        guard let c = cursorT else { return }
        let span = viewT1 - viewT0
        viewT0 = c - span / 2
        viewT1 = c + span / 2
        follow = false
    }

    /// Move the cursor to the next or previous record of the streams
    func cursorJump(streams: [Int32], forward: Bool) {
        guard let lib else { return }
        let c = cursorT ?? simT
        var best: Double?
        lib.withLock {
            for s in streams {
                if forward {
                    if let t = lib.nextAfter(s, c + 1e-6) { best = best.map { min($0, t) } ?? t }
                }
                else if let r = lib.readAt(s, c - 1e-6) {
                    best = best.map { max($0, r.t) } ?? r.t
                }
            }
        }
        guard let b = best else { return }
        cursorT = b
        if b < viewT0 || b > viewT1 { centerOnCursor() }
    }

    /// Set the fine recording window to the view
    func fineWindowToView() {
        fineWindowMs0 = viewT0 / 150_000
        fineWindowMs1 = viewT1 / 150_000
        fineMode = Int(SIM_FINE_WINDOW.rawValue)
        applyFine()
    }

    /// The cursor values as text (test script, and the "Copy" button of the readout)
    func readoutText() -> String {
        guard let lib else { return "" }
        let t = cursorT ?? simT
        var out = String(format: "cursor %.4f us\n", t / 150)
        lib.withLock {
            if let f = lib.readAt(Int32(SIM_STREAM_FINE.rawValue), t)?.fields {
                for (name, base, sc) in [("u V", Int(SIM_FINE_U), 1.0), ("i mA", Int(SIM_FINE_I), 1000), ("e_a mA", Int(SIM_FINE_E), 1000), ("i_w mA", Int(SIM_FINE_IW), 1000)] {
                    out += String(format: "%-8@ %10.3f %10.3f %10.3f\n", name, Double(f[base]) * sc, Double(f[base + 1]) * sc, Double(f[base + 2]) * sc)
                }
                out += "gates    " + (0..<3).map { p in f[Int(SIM_FINE_GATE) + 2 * p] > 0.5 ? "HS" : (f[Int(SIM_FINE_GATE) + 2 * p + 1] > 0.5 ? "LS" : "off") }.joined(separator: " ") + "\n"
            }
            if let p = lib.readAt(Int32(SIM_STREAM_PERIOD.rawValue), t) {
                out += String(format: "period @%.3f us: cc_a %.0f %.0f %.0f, cc_b %.0f %.0f %.0f\n", p.t / 150, p.fields[0], p.fields[1], p.fields[2], p.fields[3], p.fields[4], p.fields[5])
            }
            for ph in 0..<3 {
                for s in 0..<2 {
                    if let r = lib.readAt(Int32(SIM_STREAM_ADC.rawValue) + Int32(2 * ph + s), t) {
                        let f = r.fields
                        out += String(format: "ADC %@%d @%.3f us: code %.0f v %.4f i_true %.3f e_true %.3f i_est %.3f err %.3f mA u %.3f V\n", ["A", "B", "C"][ph], s, r.t / 150, f[0], f[1], f[2] * 1000, f[3] * 1000, f[5] * 1000, f[6] * 1000, f[4])
                    }
                }
            }
        }
        return out
    }
}
