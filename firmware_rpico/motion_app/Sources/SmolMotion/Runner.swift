import CMotion
import Foundation

/// Execution of a plan in the simulator or on boards. The runners work on their own threads and report with the callbacks (any thread).

let motStateNames = ["off", "enter", "hold", "run", "brake", "fault"]
let motFaultNames = ["none", "queue underrun", "abort", "servo stopped", "servo not at rest in position hold"]
let motErrNames = ["ok", "state", "queue full", "duration", "start time", "limit", "range", "no bus time"]
let motQueueN = 32
let countsPerRev = 16384.0

struct MotStatus {
    var state = 0, fault = 0, queued = 0, done = 0, pushed = 0
    var nowNs: Int64 = 0, tailEndNs: Int64 = 0, refNrev: Int64 = 0
    var errCounts = 0.0
    var logCount = 0

    var stateName: String { state < motStateNames.count ? motStateNames[state] : "?" }
    var faultName: String { fault < motFaultNames.count ? motFaultNames[fault] : "?" }
    var isFault: Bool { state == 4 || state == 5 || state == 0 }
}

/// one log sample: time from the run start (s), position reference (rev), following error reference - estimate (counts), i_q demand (A)
struct LogSample {
    var t: Double
    var ref: Double
    var err: Double
    var iq: Double
}

struct RunSettings {
    var leadS = 0.2
    var logDec = 20
    var limits = Limits()
}

protocol RunnerDelegate: AnyObject {
    func runnerLog(_ s: String)
    func runnerStatus(axis: Int, _ st: MotStatus)
    func runnerSamples(axis: Int, _ s: [LogSample])
    func runnerDone(ok: Bool, _ msg: String)
    /// motor and FOC servo parameters of an axis (from the console text at the connection)
    func runnerMotor(axis: Int, _ p: MotorParams)
}

extension RunnerDelegate {
    func runnerMotor(axis: Int, _ p: MotorParams) {}
}

/// the unwrap of the low 32 bits of the bus time (ns) of the log samples
struct BusTime32 {
    var last: Int64
    mutating func full(_ t32: UInt32) -> Int64 {
        last += Int64(Int32(bitPattern: t32 &- UInt32(truncatingIfNeeded: last)))
        return last
    }
}

// MARK: - simulator

final class SimRunner {
    private var axes: [SimAxis] = []
    private let queue = DispatchQueue(label: "SmolMotion.sim")
    private var abortFlag = false
    weak var delegate: RunnerDelegate?
    var isPrepared: Bool { !axes.isEmpty }

    func close() {
        queue.sync {
            for a in axes { a.destroy() }
            axes = []
        }
    }

    func abort() { abortFlag = true }

    private func log(_ s: String) { delegate?.runnerLog(s) }

    static func parseStatus(_ lines: [String]) -> MotStatus? {
        guard let l = lines.last(where: { $0.contains("mot: status ") }) else { return nil }
        var d: [String: String] = [:]
        for tok in l.split(separator: " ") {
            let kv = tok.split(separator: "=", maxSplits: 1)
            if kv.count == 2 { d[String(kv[0])] = String(kv[1]) }
        }
        var s = MotStatus()
        s.state = motStateNames.firstIndex(of: d["st"] ?? "") ?? 0
        s.fault = Int(d["fault"] ?? "") ?? 0
        s.queued = Int(d["queued"] ?? "") ?? 0
        s.done = Int(d["done"] ?? "") ?? 0
        s.pushed = Int(d["pushed"] ?? "") ?? 0
        s.nowNs = Int64(d["now"] ?? "") ?? 0
        s.tailEndNs = Int64(d["tail_end"] ?? "") ?? 0
        s.refNrev = Int64(d["ref"] ?? "") ?? 0
        s.errCounts = Double(d["err"] ?? "") ?? 0
        s.logCount = Int(d["log"] ?? "") ?? 0
        return s
    }

    /// load and boot the simulators, run the setup commands, set the limits and enable the motion mode
    func prepare(libPath: String, simDir: String, configs: [[String]], setup: String, settings: RunSettings, done: @escaping (Bool) -> Void) {
        queue.async { [self] in
            for a in axes { a.destroy() }
            axes = []
            do {
                for (i, cfgs) in configs.enumerated() {
                    let ax = try SimAxis(libraryPath: libPath)
                    for c in cfgs where !c.isEmpty {
                        let path = c.hasPrefix("/") ? c : simDir + "/" + c
                        if ax.loadParams(path) != 0 { throw SimAxis.LoadError("Axis \(i + 1): the parameter file \(path) is not valid") }
                    }
                    _ = ax.setParam("locked", "0")
                    if ax.start() != 0 { throw SimAxis.LoadError("Axis \(i + 1): the simulator does not start") }
                    axes.append(ax)
                }
            } catch {
                log("error: \(error.localizedDescription)")
                for a in axes { a.destroy() }
                axes = []
                done(false)
                return
            }
            log("simulator: \(axes.count) axes loaded, setup commands")
            let l = settings.limits
            let cmds = setup + String(format: "\nmot_set v_max %.6g\nmot_set a_max %.6g\nmot_set j_max %.6g\nmot_set brake %.6g\nmot_set log_dec %d\nmot_enable\nwait 5\nmot_status", l.v, l.a, l.j, l.brake, settings.logDec)
            let seqs = axes.map { $0.submit(cmds) }
            var ok = true
            for (i, a) in axes.enumerated() {
                if let h = a.waitIdle() { log("axis \(i + 1): \(h)"); ok = false; continue }
                let lines = a.lines(from: seqs[i])
                for line in lines where line.contains("ERR") || line.contains("foc: running") || line.contains("mot: enable") || line.contains("mot: fault") || line.hasPrefix("WRN") {
                    log("axis \(i + 1): \(line)")
                }
                var mp = MotorParams()
                mp.parse(lines)
                if mp.hasMotor { delegate?.runnerMotor(axis: i, mp) }
                if let st = SimRunner.parseStatus(lines) {
                    delegate?.runnerStatus(axis: i, st)
                    if st.state != 2 { log("axis \(i + 1): motion state \(st.stateName), not hold"); ok = false }
                } else { ok = false }
            }
            done(ok)
        }
    }

    /// re-enable (clear a fault) and set the limits
    func reenable(settings: RunSettings, done: @escaping (Bool) -> Void) {
        queue.async { [self] in
            let l = settings.limits
            let cmds = String(format: "mot_set v_max %.6g\nmot_set a_max %.6g\nmot_set j_max %.6g\nmot_set brake %.6g\nmot_set log_dec %d\nmot_enable\nwait 5\nmot_status", l.v, l.a, l.j, l.brake, settings.logDec)
            var ok = true
            for (i, a) in axes.enumerated() {
                let r = a.run(cmds)
                if let st = SimRunner.parseStatus(r.lines) {
                    delegate?.runnerStatus(axis: i, st)
                    if st.state != 2 { ok = false; log("axis \(i + 1): motion state \(st.stateName)") }
                } else { ok = false }
            }
            done(ok)
        }
    }

    /// stream the plan: push the segments, step the time of all simulators together, collect the log
    func run(_ plan: Plan, settings: RunSettings, stepMs: Double = 20) {
        abortFlag = false
        queue.async { [self] in
            let n = min(axes.count, plan.axes)
            guard n > 0 else { delegate?.runnerDone(ok: false, "not prepared"); return }
            var st = [MotStatus](repeating: MotStatus(), count: n)
            for i in 0..<n { if let s = SimRunner.parseStatus(axes[i].run("mot_status").lines) { st[i] = s } }
            let start = (st.map { $0.nowNs }.max() ?? 0) + Int64(settings.leadS * 1e9)
            var next = [Int](repeating: 1, count: n)
            var logNext = st.map { $0.logCount }
            var clocks = [BusTime32](repeating: BusTime32(last: start), count: n)
            let end = start + plan.tNs.last! - plan.tNs[0]
            log(String(format: "run: %d segments per axis, %.3f s, start at bus time %.6f s", plan.segmentCount, plan.durationS, Double(start) * 1e-9))
            var failed: String?
            var tailSteps = 0
            var aborted = false
            while true {
                var seqs: [UInt64] = []
                for i in 0..<n {
                    var cmd = ""
                    var free = motQueueN - st[i].queued
                    while failed == nil && !abortFlag && free > 0 && next[i] <= plan.segmentCount {
                        let seg = plan.segment(axis: i, next[i])
                        let s = next[i] == 1 ? String(start) : "c"
                        cmd += "mot_push \(s) \(seg.durNs) \(seg.end.p) \(seg.end.v) \(seg.end.a) \(seg.end.j)\n"
                        next[i] += 1
                        free -= 1
                    }
                    // abort (user, or a push error): brake now, the queued segments do not run
                    if (abortFlag || failed != nil) && !aborted { cmd += "mot_abort\n" }
                    cmd += String(format: "wait %.3f\nmot_status\nmot_log %d 512", stepMs, logNext[i])
                    seqs.append(axes[i].submit(cmd))
                }
                if abortFlag || failed != nil {
                    failed = failed ?? "aborted"
                    aborted = true
                }
                for i in 0..<n {
                    if let h = axes[i].waitIdle() { failed = "axis \(i + 1): \(h)"; continue }
                    let lines = axes[i].lines(from: seqs[i])
                    var samples: [LogSample] = []
                    for line in lines {
                        if let r = line.range(of: "mot: log ") {
                            let f = line[r.upperBound...].split(separator: " ")
                            if f.count == 5, let idx = Int(f[0]), let t = UInt32(f[1]), let ref = Double(f[2]), let err = Double(f[3]), let iq = Double(f[4]) {
                                let tf = clocks[i].full(t)
                                samples.append(LogSample(t: Double(tf - start) * 1e-9, ref: ref / countsPerRev, err: err, iq: iq))
                                logNext[i] = idx + 1
                            }
                        } else if line.contains("mot: push error") {
                            failed = failed ?? "axis \(i + 1): \(line)"
                        } else if line.contains("mot: fault") || line.contains("foc: fault") {
                            log("axis \(i + 1): \(line)")
                        }
                    }
                    if !samples.isEmpty { delegate?.runnerSamples(axis: i, samples) }
                    if let s = SimRunner.parseStatus(lines) {
                        st[i] = s
                        delegate?.runnerStatus(axis: i, s)
                        if s.isFault, failed == nil { failed = "axis \(i + 1): motion state \(s.stateName), fault \(s.faultName)" }
                    }
                }
                let allPushed = (0..<n).allSatisfy { next[$0] > plan.segmentCount }
                let atRest = st.allSatisfy { $0.state == 2 && $0.queued == 0 }
                if failed != nil || (allPushed && atRest && (st.first?.nowNs ?? 0) >= end) {
                    // after a fault: some more steps for the brake and the log
                    tailSteps += 1
                    if tailSteps > 5 { break }
                }
                if (st.first?.nowNs ?? 0) > end + 3_000_000_000 { failed = failed ?? "timeout"; break }
            }
            delegate?.runnerDone(ok: failed == nil, failed ?? "done")
        }
    }
}

// MARK: - boards

final class BoardRunner {
    final class Board {
        let port: String
        let b: OpaquePointer
        init(port: String, b: OpaquePointer) { self.port = port; self.b = b }
        deinit { bl_close(b) }

        func req(_ id: UInt32, _ args: [Int64], timeout: Double = 0.5) -> [Int64]? {
            var r = [Int64](repeating: 0, count: 24)
            var a = args
            let n = bl_req(b, id, Int32(a.count), &a, &r, 24, timeout)
            return n >= 0 ? Array(r.prefix(Int(n))) : nil
        }

        func status() -> MotStatus? {
            guard let r = req(UInt32(BL_MSG_MOT_STATUS), []), r.count == 10 else { return nil }
            return MotStatus(state: Int(r[0]), fault: Int(r[1]), queued: Int(r[2]), done: Int(r[3]), pushed: Int(r[4]), nowNs: r[5], tailEndNs: r[6], refNrev: r[7],
                             errCounts: Double(r[8]) / 1000, logCount: Int(r[9]))
        }
    }

    private var boards: [Board] = []
    private let queue = DispatchQueue(label: "SmolMotion.boards")
    private var abortFlag = false
    weak var delegate: RunnerDelegate?
    var isPrepared: Bool { !boards.isEmpty }

    private func log(_ s: String) { delegate?.runnerLog(s) }

    func close() { queue.sync { boards = [] } }
    func abort() { abortFlag = true }

    static func listPorts() -> [(path: String, serial: String, name: String)] {
        var buf = [CChar](repeating: 0, count: 16384)
        let n = bl_list_ports(&buf, Int32(buf.count))
        if n <= 0 { return [] }
        return String(cString: buf).split(separator: "\n").compactMap { l in
            let f = l.split(separator: "\t", omittingEmptySubsequences: false).map(String.init)
            return f.count >= 3 ? (f[0], f[1], f[2]) : nil
        }
    }

    private func setLimits(_ bd: Board, _ s: RunSettings) -> Bool {
        let l = s.limits
        let vals: [(Int64, Int64)] = [(0, Int64(l.v * 1e9)), (1, Int64(l.a * 1e9)), (2, Int64(l.j * 1e9)), (3, Int64(l.brake * 1e9)), (4, Int64(s.logDec))]
        for (w, v) in vals {
            guard let r = bd.req(UInt32(BL_MSG_MOT_SET), [w, v]), r.count == 2, r[0] == 1 else { return false }
        }
        return true
    }

    private func enable(_ i: Int, _ bd: Board) -> Bool {
        var reply = bd.req(UInt32(BL_MSG_MOT_ENABLE), [1])
        // ERR_STATE while the FOC servo settles: try again for up to 2 s
        for _ in 0..<20 where reply?.count == 2 && reply?[0] == 1 {
            usleep(100_000)
            reply = bd.req(UInt32(BL_MSG_MOT_ENABLE), [1])
        }
        guard let r = reply, r.count == 2 else { log("axis \(i + 1): no reply to MOT_ENABLE"); return false }
        if r[0] != 0 { log("axis \(i + 1): MOT_ENABLE: \(motErrNames[Int(r[0]) % motErrNames.count]) (the FOC servo must run: foc_start, or select \"Start the FOC servo\")"); return false }
        for _ in 0..<50 {
            usleep(10000)
            if let s = bd.status() {
                delegate?.runnerStatus(axis: i, s)
                if s.state == 2 { return true }
                if s.state == 0 { log("axis \(i + 1): motion mode not entered: \(s.faultName)"); return false }
            }
        }
        log("axis \(i + 1): motion mode: no hold state")
        return false
    }

    /// text mode: one command, the reply lines (also to the log)
    /// all text replies of the axes in prepare (for the motor parameters)
    private var textLines: [[String]] = []

    private func text(_ i: Int, _ b: OpaquePointer, _ line: String, wait: Double = 0.3) -> [String] {
        var out = [CChar](repeating: 0, count: 8192)
        bl_text(b, line, wait, &out, 8192)
        log("axis \(i + 1) > \(line)")
        // "\r\n" is one Character: split with isNewline. Not in the log: the echo of the command (it can come in parts) and the DBG lines.
        let lines = String(cString: out).split(whereSeparator: { $0.isNewline }).map(String.init)
            .filter { !$0.isEmpty && !line.hasPrefix($0) && !$0.hasPrefix("DBG ") }
        for l in lines { log("axis \(i + 1) < \(l)") }
        if i < textLines.count { textLines[i] += lines }
        return lines
    }

    /// text mode: if the FOC servo does not run, drv_en and foc_start. Then wait until the servo is in position hold (not in the settle phase), at most 5 s.
    /// MOT_ENABLE is refused while the servo settles (a foc_start in the setup commands, or the start here).
    private func ensureFoc(_ i: Int, _ b: OpaquePointer) -> Bool {
        var out: [String] = []
        var started = false
        for _ in 0..<25 {
            var st = text(i, b, "foc_status", wait: 0.2)
            if st.isEmpty { st = text(i, b, "foc_status", wait: 0.3) }
            if st.isEmpty { log("axis \(i + 1): no reply to foc_status"); return false }
            if st.contains(where: { $0.contains("foc: not running") }) {
                if started { break }
                log("axis \(i + 1): the FOC servo does not run: drv_en, foc_start")
                _ = text(i, b, "drv_en")
                out = text(i, b, "foc_start", wait: 0.5)
                started = true
                continue
            }
            if !st.contains(where: { $0.contains("foc: settle") }) { return true }
        }
        if !started { log("axis \(i + 1): the FOC servo did not leave the settle phase in 5 s"); return false }
        // the first error line of foc_start tells why (for example: J or theta0 not known, VBUS too low)
        let errLine = out.first(where: { $0.hasPrefix("ERR") && $0.contains("foc:") }) ?? out.first(where: { $0.contains("foc:") && $0.contains("not") })
        let why = errLine.map { l in l.range(of: "foc: ").map { String(l[$0.upperBound...]) } ?? l } ?? "no reason in the reply"
        log("axis \(i + 1): the FOC servo does not start: \(why). Calibrate the motor in the console (id_dyn).")
        return false
    }

    /// open the ports, send the setup commands in text mode ("wait <ms>" waits), FOC start (startFoc), binary mode, bus time sync, limits, motion mode
    /// needMotor: the motor parameters are necessary (limits from the motor). If the FOC servo ran before the connection, its start text is not
    /// available: stop and start it again (at rest, a short time without torque).
    func prepare(ports: [String], setup: String, startFoc: Bool = false, needMotor: Bool = false, settings: RunSettings, done: @escaping (Bool) -> Void) {
        queue.async { [self] in
            boards = []
            textLines = [[String]](repeating: [], count: ports.count)
            var ok = true
            for (i, p) in ports.enumerated() {
                var err = [CChar](repeating: 0, count: 256)
                guard let b = bl_open(p, &err, 256) else { log("axis \(i + 1): \(String(cString: err))"); ok = false; break }
                let bd = Board(port: p, b: b)
                log("axis \(i + 1): \(p), USB serial \(String(cString: bl_serial(b)))")
                // the first command after the port opens is sometimes lost: a harmless command first
                var junk = [CChar](repeating: 0, count: 8192)
                bl_text(b, "state", 0.3, &junk, 8192)
                for line in setup.split(separator: "\n").map({ $0.trimmingCharacters(in: .whitespaces) }) where !line.isEmpty && !line.hasPrefix("#") {
                    if line.hasPrefix("wait ") {
                        usleep(useconds_t((Double(line.dropFirst(5)) ?? 0) * 1000))
                        continue
                    }
                    _ = text(i, b, line)
                }
                if startFoc && !ensureFoc(i, b) { ok = false; break }
                if needMotor {
                    var mp = MotorParams()
                    mp.parse(textLines[i])
                    if !mp.hasMotor && startFoc {
                        log("axis \(i + 1): the FOC servo ran before the connection: stop and start again for the motor parameters")
                        _ = text(i, b, "stop")
                        if !ensureFoc(i, b) { ok = false; break }
                    }
                    _ = text(i, b, "foc_param")
                    mp.parse(textLines[i])
                    if mp.complete { delegate?.runnerMotor(axis: i, mp) } else { log("axis \(i + 1): motor parameters not complete: \(mp.summary)") }
                }
                let v = bl_binary(b, &err, 256)
                if v < 0 { log("axis \(i + 1): \(String(cString: err))"); ok = false; break }
                if v < 2 { log("axis \(i + 1): binary protocol version \(v): no motion messages (flash the new firmware)"); ok = false; break }
                if bl_usb_sync(b, &err, 256) != 0 { log("axis \(i + 1): bus time sync: \(String(cString: err))"); ok = false; break }
                if !setLimits(bd, settings) { log("axis \(i + 1): MOT_SET failed"); ok = false; break }
                if !enable(i, bd) { ok = false; break }
                boards.append(bd)
            }
            if !ok { boards = [] }
            done(ok)
        }
    }

    func reenable(settings: RunSettings, done: @escaping (Bool) -> Void) {
        queue.async { [self] in
            var ok = true
            for (i, bd) in boards.enumerated() where !(setLimits(bd, settings) && enable(i, bd)) { ok = false }
            done(ok)
        }
    }

    /// stream the plan: one thread per board, the same start time on all boards
    func run(_ plan: Plan, settings: RunSettings) {
        abortFlag = false
        queue.async { [self] in
            let n = min(boards.count, plan.axes)
            guard n > 0 else { delegate?.runnerDone(ok: false, "not prepared"); return }
            var now: Int64 = 0
            for bd in boards.prefix(n) {
                guard let s = bd.status() else { delegate?.runnerDone(ok: false, "no status"); return }
                now = max(now, s.nowNs)
            }
            let start = now + Int64(settings.leadS * 1e9)
            let end = start + plan.tNs.last! - plan.tNs[0]
            log(String(format: "run: %d segments per axis, %.3f s, start at bus time %.6f s", plan.segmentCount, plan.durationS, Double(start) * 1e-9))
            let group = DispatchGroup()
            let failLock = NSLock()
            var failed: String?
            func fail(_ s: String) {
                failLock.lock()
                if failed == nil { failed = s }
                failLock.unlock()
            }
            func hasFailed() -> Bool {
                failLock.lock()
                defer { failLock.unlock() }
                return failed != nil
            }
            for i in 0..<n {
                let bd = boards[i]
                group.enter()
                Thread.detachNewThread { [self] in
                    defer { group.leave() }
                    var next = 1
                    var clock = BusTime32(last: start)
                    var logNext = -1
                    var st = MotStatus()
                    var tail = 0
                    var aborted = false
                    while true {
                        if (abortFlag || hasFailed()) && !aborted {
                            _ = bd.req(UInt32(BL_MSG_MOT_ABORT), [])
                            aborted = true
                        }
                        guard let s = bd.status() else { fail("axis \(i + 1): no status"); break }
                        st = s
                        if logNext < 0 { logNext = s.logCount }
                        delegate?.runnerStatus(axis: i, s)
                        if s.isFault { fail("axis \(i + 1): motion state \(s.stateName), fault \(s.faultName)") }
                        // pushes
                        var free = motQueueN - s.queued
                        while !aborted && !hasFailed() && free > 0 && next <= plan.segmentCount {
                            let seg = plan.segment(axis: i, next)
                            guard let r = bd.req(UInt32(BL_MSG_MOT_PUSH), [next == 1 ? start : -1, Int64(seg.durNs), seg.end.p, seg.end.v, seg.end.a, seg.end.j]), r.count == 3 else {
                                fail("axis \(i + 1): no reply to MOT_PUSH"); break
                            }
                            if r[0] != 0 { fail("axis \(i + 1): push \(next): \(motErrNames[Int(r[0]) % motErrNames.count])"); break }
                            next += 1
                            free = Int(r[2])
                        }
                        // log
                        var samples: [LogSample] = []
                        for _ in 0..<16 {
                            guard let r = bd.req(UInt32(BL_MSG_MOT_LOG_GET), [Int64(logNext)]), r.count == 10 else { break }
                            let k = Int(r[1])
                            if k == 0 {
                                // lost samples (ring overwritten): skip to the oldest one that the device has
                                if st.logCount - logNext > 400 { logNext = st.logCount - 400 }
                                break
                            }
                            for m in 0..<k {
                                let tf = clock.full(UInt32(truncatingIfNeeded: r[2 + 4 * m]))
                                samples.append(LogSample(t: Double(tf - start) * 1e-9, ref: Double(r[3 + 4 * m]) * 1e-9, err: Double(r[4 + 4 * m]) / 1000, iq: Double(r[5 + 4 * m]) * 1e-6))
                            }
                            logNext += k
                            if k < 2 { break }
                        }
                        if !samples.isEmpty { delegate?.runnerSamples(axis: i, samples) }
                        let finished = next > plan.segmentCount && st.state == 2 && st.queued == 0 && st.nowNs >= end
                        if finished || hasFailed() || aborted {
                            tail += 1
                            if tail > 40 { break }
                        }
                        if st.nowNs > end + 5_000_000_000 { fail("axis \(i + 1): timeout"); break }
                        usleep(2000)
                    }
                }
            }
            group.wait()
            if abortFlag && failed == nil { failed = "aborted" }
            delegate?.runnerDone(ok: failed == nil, failed ?? "done")
        }
    }
}
