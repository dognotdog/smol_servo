import Foundation

/// Motor and FOC servo parameters of one axis, from the console text of the firmware:
/// "foc: motor: ..." and "foc: |u| max ..." (printed at foc_start), "foc: config: ..." (foc_start and foc_param).
struct MotorParams: Equatable {
    var np = 0.0          // pole pairs
    var r = 0.0           // Ohm
    var l = 0.0           // H
    var psi = 0.0         // Wb
    var kt = 0.0          // N m/A
    var j = 0.0           // kg m^2
    var tauC = 0.0        // N m, Coulomb friction (tau_ci)
    var b = 0.0           // N m s, viscous friction (B_i)
    var uMax = 0.0        // V, voltage limit of the FOC servo at the VBUS of foc_start
    var iMax = 0.0        // A, current demand clamp of the FOC servo (foc_set i_max)
    var wTrip = 0.0       // rev/s, speed trip of the FOC servo (foc_set w_trip)

    var hasMotor: Bool { np > 0 && kt > 0 && j > 0 && psi > 0 }
    var complete: Bool { hasMotor && uMax > 0 && iMax > 0 && wTrip > 0 }

    /// the first number after "key " in a line
    private static func num(_ line: String, _ key: String) -> Double? {
        guard let r = line.range(of: key + " ") else { return nil }
        let rest = line[r.upperBound...]
        let tok = rest.prefix { "0123456789.-+e".contains($0) }
        return Double(tok)
    }

    /// take the values of the console lines (a later line replaces an earlier value)
    mutating func parse(_ lines: [String]) {
        for l in lines {
            if l.contains("foc: motor:") {
                if let v = Self.num(l, "np") { np = v }
                if let v = Self.num(l, "R") { r = v }
                if let v = Self.num(l, "L") { self.l = v * 1e-3 }
                if let v = Self.num(l, "psi_m") { psi = v * 1e-3 }
                if let v = Self.num(l, "(k_t") { kt = v }
                if let v = Self.num(l, "J") { j = v }
                if let v = Self.num(l, "tau_ci") { tauC = v * 1e-3 }
                if let v = Self.num(l, "B_i") { b = v * 1e-3 }
            } else if l.contains("foc: |u| max") {
                if let v = Self.num(l, "|u| max") { uMax = v }
            } else if l.contains("foc: config: i_max") {
                if let v = Self.num(l, "i_max") { iMax = v }
                if let v = Self.num(l, "w_trip") { wTrip = v }
            }
        }
    }

    /// |u| (V) at the speed v (rev/s) with the current i (A): u_q = R i + w_e psi, u_d = -w_e L i
    func voltage(_ v: Double, _ i: Double) -> Double {
        let we = 2 * .pi * np * v
        let uq = r * i + we * psi, ud = we * l * i
        return (uq * uq + ud * ud).squareRoot()
    }

    /// the speed (rev/s) where |u| at i_max reaches uMax (bisection)
    var vVoltage: Double {
        if voltage(0, iMax) >= uMax { return 0 }
        var lo = 0.0, hi = 1.0
        while voltage(hi, iMax) < uMax && hi < 1e4 { hi *= 2 }
        for _ in 0..<60 {
            let m = 0.5 * (lo + hi)
            if voltage(m, iMax) < uMax { lo = m } else { hi = m }
        }
        return lo
    }

    /// the limits from the parameters. fraction (0..1] is the margin, for example 0.5: half of each motor limit.
    /// v: the voltage limit at i_max and the speed trip. a: the torque at i_max less the friction at v, over J. brake = a.
    /// j: the voltage reserve at v gives di/dt = (uMax - |u(v)|) / L, then j = k_t di/dt / J.
    func limits(fraction: Double) -> Limits? {
        guard complete, fraction > 0 else { return nil }
        let f = min(fraction, 1)
        let v = f * min(vVoltage, wTrip)
        let torque = kt * iMax - tauC - b * 2 * .pi * v
        guard v > 0, torque > 0 else { return nil }
        let a = f * torque / (2 * .pi * j)
        let reserve = uMax - voltage(v, iMax)
        let jerk = l > 0 && reserve > 0 ? f * kt * (reserve / l) / (2 * .pi * j) : 0
        guard jerk > 0 else { return nil }
        return Limits(v: v, a: a, j: jerk, brake: a)
    }

    var summary: String {
        String(format: "np %.0f, R %.3g Ohm, L %.3g mH, k_t %.4g N m/A, J %.1f g cm², tau_c %.2f mN m, B %.3g mN m s, |u| max %.2f V, i_max %.2f A, w_trip %.1f rev/s",
               np, r, l * 1e3, kt, j * 1e7, tauC * 1e3, b * 1e3, uMax, iMax, wTrip)
    }
}

extension Limits {
    /// the lower value of each limit
    func min(_ o: Limits) -> Limits {
        Limits(v: Swift.min(v, o.v), a: Swift.min(a, o.a), j: Swift.min(j, o.j), brake: Swift.min(brake, o.brake))
    }

    /// the values rounded down to 2 significant digits (the planner and the fields show plain numbers)
    var rounded: Limits {
        func r(_ x: Double) -> Double {
            guard x > 0 else { return x }
            let p = pow(10, floor(log10(x)) - 1)
            return floor(x / p) * p
        }
        return Limits(v: r(v), a: r(a), j: r(j), brake: r(brake))
    }
}
