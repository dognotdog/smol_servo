import CMotion
import Foundation

/// Motion profile of 1 or 2 axes, and the planner: profile -> knots -> segments (firmware_rpico/src/smol_motion.h).
/// Units in the app: rev, rev/s, rev/s^2, rev/s^3, s. On the wire: nrev and ns (smol_motion_seg.h).

enum ProfileKind: String, Codable, CaseIterable, Identifiable {
    case moves = "Moves"
    case spline = "Timed waypoints"
    case lissajous = "Lissajous"
    var id: String { rawValue }
}

/// Moves: t is the dwell before the move (s). Timed waypoints: t is the time from the start (s).
struct Waypoint: Codable, Identifiable, Equatable {
    var id = UUID()
    var t: Double
    var x: Double
    var y: Double
}

struct Limits: Codable, Equatable {
    var v = 3.0      // rev/s
    var a = 100.0    // rev/s^2
    var j = 5000.0   // rev/s^3
    var brake = 100.0 // rev/s^2 (firmware brake after an underrun or abort)
}

/// x = ax (sin(nx phi + px) - sin(px)), y the same with the y values. phi goes from 0 to 2 pi cycles with a rest-to-rest
/// polynomial of degree 7 in the time, thus the motion starts and ends at rest with continuous jerk.
struct LissajousParams: Codable, Equatable {
    var ax = 0.5, ay = 0.5
    var nx = 1.0, ny = 1.0
    var pxDeg = 90.0, pyDeg = 0.0
    var cycles = 1.0
    var duration = 2.5
    var step = 0.01
}

struct Profile: Codable, Equatable {
    var axes = 2
    var kind = ProfileKind.moves
    var moves: [Waypoint] = [
        Waypoint(t: 0, x: 1, y: 0.5),
        Waypoint(t: 0.2, x: 0, y: 1),
        Waypoint(t: 0.2, x: 0, y: 0),
    ]
    var spline: [Waypoint] = [
        Waypoint(t: 0.5, x: 0.5, y: 0.25),
        Waypoint(t: 1.0, x: 1.0, y: -0.25),
        Waypoint(t: 1.5, x: 0.5, y: 0.5),
        Waypoint(t: 2.0, x: 0, y: 0),
    ]
    var lissajous = LissajousParams()
    var limits = Limits()
}

/// A state in SI units (rev)
struct Knot {
    var p = 0.0, v = 0.0, a = 0.0, j = 0.0
}

/// The plan of one profile: the knot times (shared by all axes) and the states, the segments, the preview samples
struct Plan {
    var axes = 1
    var tNs: [Int64] = []
    var states: [[smol_mot_state_t]] = []
    var preview: [AxisPreview] = []
    var warnings: [String] = []
    var error: String?

    var durationS: Double { tNs.last.map { Double($0) * 1e-9 } ?? 0 }
    var segmentCount: Int { max(0, tNs.count - 1) }

    /// segment k (1-based knot index k): duration and the end state of an axis
    func segment(axis: Int, _ k: Int) -> (durNs: UInt32, end: smol_mot_state_t) {
        (UInt32(tNs[k] - tNs[k - 1]), states[axis][k])
    }
}

/// Planned samples of one axis (rev units), from the same polynomial as the firmware
struct AxisPreview {
    var t: [Double] = []
    var p: [Double] = []
    var v: [Double] = []
    var a: [Double] = []
    var j: [Double] = []
    var peak = [0.0, 0.0, 0.0]
}

enum Planner {
    static let nrev = 1e9
    // segment duration limits of the firmware: 1 ms .. 1 s. The planner splits longer intervals into parts of at most 0.5 s.
    static let minSegNs: Int64 = 1_000_000
    static let maxSegNs: Int64 = 500_000_000

    // rest-to-rest polynomial of degree 7: s = 35u^4 - 84u^5 + 70u^6 - 20u^7, peaks of s', s'', s'''
    static let sPeakV = 2.1875, sPeakA = 7.513188404399293, sPeakJ = 52.5

    // the moves use 99 % of each limit: the firmware refuses a peak above its limit by any amount (rounding of the segment end values)
    static let planMargin = 0.99

    static func restToRestTime(_ d: Double, _ lim: Limits) -> Double {
        let d = abs(d)
        if d == 0 { return 0 }
        let m = planMargin
        return max(sPeakV * d / (m * lim.v), (sPeakA * d / (m * lim.a)).squareRoot(), cbrt(sPeakJ * d / (m * lim.j)))
    }

    static func plan(_ prof: Profile) -> Plan {
        var plan = Plan()
        plan.axes = max(1, min(2, prof.axes))
        var times: [Double] = []
        var knots: [[Knot]] = Array(repeating: [], count: plan.axes)
        switch prof.kind {
        case .moves: planMoves(prof, &times, &knots)
        case .spline:
            if let e = planSpline(prof, &times, &knots) { plan.error = e; return plan }
        case .lissajous: planLissajous(prof, &times, &knots)
        }
        if times.count < 2 { plan.error = "The profile has no motion"; return plan }
        quantize(&plan, times, knots)
        if plan.error != nil { return plan }
        split(&plan)
        makePreview(&plan, prof.limits)
        return plan
    }

    // MARK: profiles

    private static func planMoves(_ prof: Profile, _ times: inout [Double], _ knots: inout [[Knot]]) {
        var t = 0.0
        var cur = [0.0, 0.0]
        func add() {
            times.append(t)
            for a in 0..<knots.count { knots[a].append(Knot(p: cur[a])) }
        }
        add()
        for w in prof.moves {
            if w.t > 0 {
                t += w.t
                add()
            }
            let target = [w.x, w.y]
            var dur = 0.0
            for a in 0..<knots.count { dur = max(dur, restToRestTime(target[a] - cur[a], prof.limits)) }
            if dur == 0 { continue }
            dur = (max(dur, 0.002) * 1000).rounded(.up) / 1000
            t += dur
            for a in 0..<knots.count { cur[a] = target[a] }
            add()
        }
    }

    private static func planSpline(_ prof: Profile, _ times: inout [Double], _ knots: inout [[Knot]]) -> String? {
        var tt = [0.0]
        var pp: [[Double]] = [[0.0], [0.0]]
        for w in prof.spline {
            guard w.t > (tt.last ?? 0) else { return "Timed waypoints: the times must increase (from 0)" }
            tt.append(w.t)
            pp[0].append(w.x)
            pp[1].append(w.y)
        }
        let n = tt.count
        if n < 2 { return "Timed waypoints: no waypoint" }
        for a in 0..<knots.count {
            // velocity: Catmull-Rom (central difference), acceleration: central difference of the velocities, jerk: central difference of the
            // accelerations. Rest at the ends (v = a = j = 0). All axes have the same knot times, thus the axes stay synchronous.
            var v = [Double](repeating: 0, count: n)
            var acc = [Double](repeating: 0, count: n)
            var jk = [Double](repeating: 0, count: n)
            for i in 1..<(n - 1) { v[i] = (pp[a][i + 1] - pp[a][i - 1]) / (tt[i + 1] - tt[i - 1]) }
            for i in 1..<(n - 1) { acc[i] = (v[i + 1] - v[i - 1]) / (tt[i + 1] - tt[i - 1]) }
            for i in 1..<(n - 1) { jk[i] = (acc[i + 1] - acc[i - 1]) / (tt[i + 1] - tt[i - 1]) }
            knots[a] = (0..<n).map { Knot(p: pp[a][$0], v: v[$0], a: acc[$0], j: jk[$0]) }
        }
        times = tt
        return nil
    }

    private static func planLissajous(_ prof: Profile, _ times: inout [Double], _ knots: inout [[Knot]]) {
        let l = prof.lissajous
        let T = max(0.01, l.duration)
        let step = min(max(0.001, l.step), 0.5)
        let n = max(1, Int((T / step).rounded(.up)))
        let phiTot = 2 * Double.pi * l.cycles
        let amp = [l.ax, l.ay], har = [l.nx, l.ny], ph = [l.pxDeg * .pi / 180, l.pyDeg * .pi / 180]
        for k in 0...n {
            let t = (k == n) ? T : Double(k) * step
            let u = t / T
            // phi and its time derivatives
            let u2 = u * u, u3 = u2 * u, u4 = u3 * u, u5 = u4 * u, u6 = u5 * u, u7 = u6 * u
            let s0 = 35 * u4 - 84 * u5 + 70 * u6 - 20 * u7
            let s1 = (140 * u3 - 420 * u4 + 420 * u5 - 140 * u6) / T
            let s2 = (420 * u2 - 1680 * u3 + 2100 * u4 - 840 * u5) / (T * T)
            let s3 = (840 * u - 5040 * u2 + 8400 * u3 - 4200 * u4) / (T * T * T)
            let p0 = phiTot * s0, p1 = phiTot * s1, p2 = phiTot * s2, p3 = phiTot * s3
            times.append(t)
            for a in 0..<knots.count {
                let A = amp[a], h = har[a], x = h * p0 + ph[a]
                let f0 = A * (sin(x) - sin(ph[a]))
                let f1 = A * h * cos(x), f2 = -A * h * h * sin(x), f3 = -A * h * h * h * cos(x)
                knots[a].append(Knot(p: f0, v: f1 * p1, a: f2 * p1 * p1 + f1 * p2, j: f3 * p1 * p1 * p1 + 3 * f2 * p1 * p2 + f1 * p3))
            }
        }
    }

    // MARK: segments

    private static func toState(_ k: Knot) -> smol_mot_state_t {
        smol_mot_state_t(p: Int64((k.p * nrev).rounded()), v: Int64((k.v * nrev).rounded()), a: Int64((k.a * nrev).rounded()), j: Int64((k.j * nrev).rounded()))
    }

    private static func quantize(_ plan: inout Plan, _ times: [Double], _ knots: [[Knot]]) {
        plan.tNs = []
        plan.states = Array(repeating: [], count: plan.axes)
        for (i, t) in times.enumerated() {
            let tn = Int64((t * 1e9).rounded())
            if let last = plan.tNs.last, tn - last < minSegNs {
                plan.warnings.append(String(format: "Knot at %.4f s dropped: less than 1 ms after the knot before it", t))
                continue
            }
            plan.tNs.append(tn)
            for a in 0..<plan.axes { plan.states[a].append(toState(knots[a][i])) }
        }
        // the profile must start and end at rest (the firmware brakes and holds a fault if the queue ends while not at rest)
        for a in 0..<plan.axes {
            if var last = plan.states[a].last, !(last.v == 0 && last.a == 0 && last.j == 0) {
                plan.warnings.append("Axis \(a + 1): the profile does not end at rest: the last state is set to rest")
                last.v = 0; last.a = 0; last.j = 0
                plan.states[a][plan.states[a].count - 1] = last
            }
        }
    }

    /// split the intervals longer than maxSegNs: the states of the same polynomial at the split times
    private static func split(_ plan: inout Plan) {
        var tNs: [Int64] = [plan.tNs[0]]
        var states: [[smol_mot_state_t]] = (0..<plan.axes).map { [plan.states[$0][0]] }
        for k in 1..<plan.tNs.count {
            let t0 = plan.tNs[k - 1], dur = plan.tNs[k] - t0
            let n = Int((dur + maxSegNs - 1) / maxSegNs)
            if n > 1 {
                let ds = Double(dur) * 1e-9
                var coef = [[Double]](repeating: [Double](repeating: 0, count: 8), count: plan.axes)
                for a in 0..<plan.axes {
                    var s0 = plan.states[a][k - 1], s1 = plan.states[a][k]
                    smol_mot_seg_coef(&s0, &s1, ds, &coef[a])
                }
                for m in 1..<n {
                    let tm = t0 + dur * Int64(m) / Int64(n)
                    tNs.append(tm)
                    let u = Double(tm - t0) / Double(dur)
                    for a in 0..<plan.axes {
                        var o = [0.0, 0.0, 0.0, 0.0]
                        smol_mot_seg_eval(&coef[a], ds, u, &o)
                        states[a].append(smol_mot_state_t(p: Int64(o[0].rounded()), v: Int64(o[1].rounded()), a: Int64(o[2].rounded()), j: Int64(o[3].rounded())))
                    }
                }
            }
            tNs.append(plan.tNs[k])
            for a in 0..<plan.axes { states[a].append(plan.states[a][k]) }
        }
        plan.tNs = tNs
        plan.states = states
    }

    private static func makePreview(_ plan: inout Plan, _ lim: Limits) {
        let total = Double(plan.tNs.last! - plan.tNs[0]) * 1e-9
        // approx. 4000 samples, at least each 1 ms is not necessary for the plot
        let dt = max(total / 4000, 1e-4)
        plan.preview = []
        for a in 0..<plan.axes {
            var pv = AxisPreview()
            for k in 1..<plan.tNs.count {
                let t0 = Double(plan.tNs[k - 1]) * 1e-9, ds = Double(plan.tNs[k] - plan.tNs[k - 1]) * 1e-9
                var s0 = plan.states[a][k - 1], s1 = plan.states[a][k]
                var c = [Double](repeating: 0, count: 8)
                smol_mot_seg_coef(&s0, &s1, ds, &c)
                var pk = [0.0, 0.0, 0.0]
                smol_mot_seg_peaks(&c, ds, 64, &pk)
                for i in 0..<3 { pv.peak[i] = max(pv.peak[i], pk[i] / nrev) }
                let m = max(1, Int((ds / dt).rounded(.up)))
                for i in 0..<m {
                    let u = Double(i) / Double(m)
                    var o = [0.0, 0.0, 0.0, 0.0]
                    smol_mot_seg_eval(&c, ds, u, &o)
                    pv.t.append(t0 + u * ds)
                    pv.p.append(o[0] / nrev); pv.v.append(o[1] / nrev); pv.a.append(o[2] / nrev); pv.j.append(o[3] / nrev)
                }
                if k == plan.tNs.count - 1 {
                    var o = [0.0, 0.0, 0.0, 0.0]
                    smol_mot_seg_eval(&c, ds, 1, &o)
                    pv.t.append(t0 + ds)
                    pv.p.append(o[0] / nrev); pv.v.append(o[1] / nrev); pv.a.append(o[2] / nrev); pv.j.append(o[3] / nrev)
                }
            }
            let names = ["velocity", "acceleration", "jerk"], lims = [lim.v, lim.a, lim.j], units = ["rev/s", "rev/s²", "rev/s³"]
            for i in 0..<3 where pv.peak[i] > lims[i] * (1 + 1e-6) {
                plan.warnings.append(String(format: "Axis %d: peak %@ %.3g %@ is above the limit %.3g (the firmware rejects the segment)", a + 1, names[i], pv.peak[i], units[i], lims[i]))
            }
            plan.preview.append(pv)
        }
    }
}
