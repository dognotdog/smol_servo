import Foundation

/// Headless test: SmolMotion --sim-test [moves|spline|lissajous|underrun] ...
/// Plans the default profile of each type (2 axes), runs it in the simulator, and prints the result. Exit code 1 on a failure.
final class SimTest: RunnerDelegate {
    private var done = false
    private var ok = false
    private var msg = ""
    private var samples: [[LogSample]] = [[], []]
    private var status: [MotStatus] = [MotStatus(), MotStatus()]
    private let lock = NSLock()

    func runnerLog(_ s: String) { print("  log: \(s)") }
    func runnerStatus(axis: Int, _ st: MotStatus) { lock.lock(); status[axis] = st; lock.unlock() }
    func runnerSamples(axis: Int, _ s: [LogSample]) { lock.lock(); samples[axis].append(contentsOf: s); lock.unlock() }
    func runnerDone(ok: Bool, _ msg: String) { lock.lock(); self.ok = ok; self.msg = msg; done = true; lock.unlock() }

    private func wait() {
        while true {
            lock.lock()
            let d = done
            lock.unlock()
            if d { return }
            usleep(10000)
        }
    }

    static func run(_ args: [String]) {
        var kinds = args.drop(while: { $0 != "--sim-test" }).dropFirst().map { $0 }
        if kinds.isEmpty { kinds = ["moves", "spline", "lissajous", "underrun", "limit"] }
        let model = TargetSettings()
        let simDir = URL(fileURLWithPath: #filePath).deletingLastPathComponent().appendingPathComponent("../../../sim").standardizedFileURL.path
        // the signed copy in the bundle first: a signed app (hardened runtime) cannot load the unsigned library of sim/build
        let bundled = Bundle.main.bundleURL.appendingPathComponent("Contents/Frameworks/libsmol_sim_api.dylib").path
        let lib = FileManager.default.fileExists(atPath: bundled) ? bundled : simDir + "/build/libsmol_sim_api.dylib"
        let t = SimTest()
        let r = SimRunner()
        r.delegate = t
        var settings = RunSettings()
        settings.leadS = 0.05
        var prepOk = false
        t.done = false
        r.prepare(libPath: lib, simDir: simDir, configs: [model.simConfigs[0].split(separator: " ").map(String.init), model.simConfigs[1].split(separator: " ").map(String.init)],
                  setup: model.simSetup, settings: settings) { ok in prepOk = ok; t.runnerDone(ok: ok, "prepare") }
        t.wait()
        print("prepare: \(prepOk)")
        if !prepOk { exit(1) }
        var failures = 0
        for k in kinds {
            var p = Profile()
            var expectFault = false
            var faultCode = 1
            switch k {
            case "moves": p.kind = .moves
            case "spline": p.kind = .spline
            case "lissajous": p.kind = .lissajous
            case "limit":
                // above the velocity limit in the middle: push error, then the runner aborts (fault ABORT)
                p.kind = .lissajous
                p.lissajous.duration = 2.0
                expectFault = true
                faultCode = 2
            case "underrun":
                // a plan that does not end at rest: the last segment is cut off (only the segments to the middle of the profile are sent)
                p.kind = .lissajous
                expectFault = true
            default: continue
            }
            var plan = Planner.plan(p)
            if let e = plan.error { print("\(k): plan error \(e)"); failures += 1; continue }
            if expectFault && faultCode == 1 {
                let half = plan.tNs.count / 2
                plan.tNs = Array(plan.tNs.prefix(half))
                plan.states = plan.states.map { Array($0.prefix(half)) }
            }
            print(String(format: "\(k): %d segments, %.3f s, peaks x v %.2f a %.1f j %.0f", plan.segmentCount, plan.durationS, plan.preview[0].peak[0], plan.preview[0].peak[1], plan.preview[0].peak[2]))
            for w in plan.warnings { print("  warning: \(w)") }
            t.samples = [[], []]
            t.done = false
            let t0 = Date()
            r.run(plan, settings: settings)
            t.wait()
            print(String(format: "  result: %@ (%@), wall time %.2f s", t.ok ? "ok" : "failed", t.msg, Date().timeIntervalSince(t0)))
            for a in 0..<2 {
                let s = t.samples[a]
                guard !s.isEmpty else { print("  axis \(a + 1): no samples"); failures += 1; continue }
                // compare the reference with the plan at the sample times
                let pv = plan.preview[a]
                var maxRefDev = 0.0
                var j = 0
                for x in s where x.t >= 0 && x.t <= plan.durationS {
                    while j + 1 < pv.t.count && pv.t[j + 1] < x.t { j += 1 }
                    if j + 1 < pv.t.count {
                        let f = (x.t - pv.t[j]) / (pv.t[j + 1] - pv.t[j])
                        let pp = pv.p[j] + f * (pv.p[j + 1] - pv.p[j])
                        maxRefDev = max(maxRefDev, abs(pp - x.ref) * countsPerRev)
                    }
                }
                let rms = (s.map { $0.err * $0.err }.reduce(0, +) / Double(s.count)).squareRoot()
                let st = t.status[a]
                print(String(format: "  axis %d: %d samples, t %.3f..%.3f s, reference - plan max %.3f counts (linear interpolation of the plan), error rms %.2f max %.2f counts, final %@ %@ ref %.6f rev",
                             a + 1, s.count, s.first!.t, s.last!.t, maxRefDev, rms, s.map { abs($0.err) }.max()!, st.stateName, st.faultName, Double(st.refNrev) * 1e-9))
            }
            if expectFault {
                if t.ok || (t.status[0].fault != faultCode && t.status[1].fault != faultCode) { print("  FAIL: expected the fault \(motFaultNames[faultCode])"); failures += 1 }
                // clear the fault for the next profile
                t.done = false
                r.reenable(settings: settings) { ok in t.runnerDone(ok: ok, "enable") }
                t.wait()
            } else if !t.ok { failures += 1 }
        }
        r.close()
        print(failures == 0 ? "all ok" : "\(failures) failures")
        exit(failures == 0 ? 0 : 1)
    }
}
