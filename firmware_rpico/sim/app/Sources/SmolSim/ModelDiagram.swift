import AppKit
import SwiftUI

// MARK: parameters of the plant (params_text, set_param, the overrides of the setup)

struct ParamInfo {
    let name: String
    let value: Double
    let help: String
}

extension SimModel {
    /// Parameters that the plant reads only at the reset (sim_plant_init)
    static let resetOnlyParams: Set<String> = ["motor_type", "shared_terminal", "seed", "theta0_deg", "omega0"]

    /// Parameters with a fixed set of values
    static let paramChoices: [String: [(Int, String)]] = [
        "motor_type": [(0, "0 none"), (1, "1 rl"), (2, "2 wye3"), (3, "3 delta3"), (4, "4 stepper2")],
        "shared_terminal": [(0, "A"), (1, "B"), (2, "C")],
        "locked": [(0, "0 free"), (1, "1 locked")],
    ]

    /// "name value help" lines of params_text
    static func parseParams(_ text: String) -> [ParamInfo] {
        text.split(separator: "\n").compactMap { line in
            let parts = line.split(separator: " ", maxSplits: 2, omittingEmptySubsequences: true)
            guard parts.count >= 2, let v = Double(parts[1]) else { return nil }
            let help = parts.count > 2 ? parts[2].trimmingCharacters(in: .whitespaces) : ""
            return ParamInfo(name: String(parts[0]), value: v, help: help)
        }
    }

    func refreshParams() {
        guard let l = lib else { return }
        let ps = SimModel.parseParams(l.paramsText())
        paramOrder = ps.map(\.name)
        paramValues = Dictionary(ps.map { ($0.name, $0.value) }, uniquingKeysWith: { a, _ in a })
        paramHelp = Dictionary(ps.map { ($0.name, $0.help) }, uniquingKeysWith: { a, _ in a })
    }

    /// The overrides of the setup as (name, value) entries. Other lines (comments) have an empty name.
    private func overrideEntries() -> [(name: String, value: String)] {
        overrides.split(whereSeparator: { $0 == "\n" || $0 == ";" || $0 == "," }).map { raw in
            let s = raw.trimmingCharacters(in: .whitespaces)
            if s.hasPrefix("#") { return ("", s) }
            let parts = s.split(separator: "=", maxSplits: 1).map { $0.trimmingCharacters(in: .whitespaces) }
            return parts.count == 2 ? (parts[0], parts[1]) : ("", s)
        }
    }

    func overrideValue(_ name: String) -> String? {
        overrideEntries().last { $0.name == name }?.value
    }

    /// Set (value) or remove (nil) the override of a parameter. One entry per line.
    func setOverride(_ name: String, _ value: String?) {
        var out: [String] = []
        var done = false
        for e in overrideEntries() {
            if e.name.isEmpty { if !e.value.isEmpty { out.append(e.value) }; continue }
            if e.name == name {
                if let value, !done { out.append("\(name)=\(value)"); done = true }
                continue
            }
            out.append("\(e.name)=\(e.value)")
        }
        if let value, !done { out.append("\(name)=\(value)") }
        overrides = out.joined(separator: "\n")
    }

    /// The number of overrides in a set of parameters
    func overrideCount(_ names: [String]) -> Int {
        let set = Set(overrideEntries().map(\.name))
        return names.filter { set.contains($0) }.count
    }

    /// Change a parameter: an override in the setup, and now in the simulator (if the plant reads it at each step)
    func applyParam(_ name: String, _ text: String) {
        let t = text.trimmingCharacters(in: .whitespaces)
        guard let v = Double(t) else {
            paramMessage = "\(name): \"\(t)\" is not a number"
            return
        }
        paramMessage = nil
        setOverride(name, t)
        setNow(name, v)
    }

    /// Remove the override of a parameter: the value of the parameter files
    func revertParam(_ name: String) {
        setOverride(name, nil)
        paramMessage = nil
        if let b = baseValues[name] { setNow(name, b) }
    }

    private func setNow(_ name: String, _ v: Double) {
        if paramValues[name] == v { pendingReset.remove(name); return }
        if SimModel.resetOnlyParams.contains(name) || lib == nil {
            pendingReset.insert(name)
            return
        }
        let s = String(format: "%.9g", v)
        let r = lib?.setParam(name, s) ?? -1
        if r == 0 {
            pendingReset.remove(name)
            appendAppLog("set \(name) \(s) (app, now)")
            refreshParams()
        } else {
            pendingReset.insert(name)
            paramMessage = r == -2 ? "this sense mode needs its data files: reset with this sense mode" : "\(name): the simulator did not accept \(s)"
        }
        requestRedraw()
    }

    /// The sense mode of the setup (-1 from the files, 0 ideal, 1 table, 2 response model) and now
    func setSenseMode(_ m: Int) {
        senseMode = m
        paramMessage = nil
        let v = m >= 0 ? Double(m) : (baseValues["sense_mode"] ?? 0)
        setNow("sense_mode", v)
    }

    func laneShown(_ key: String) -> Bool {
        switch key {
        case "u": return showU
        case "i": return showI
        case "e": return showE
        case "gates": return showGates
        case "adc": return showADC
        case "cc": return showCC
        default: return false
        }
    }

    func setLane(_ key: String, _ on: Bool) {
        switch key {
        case "u": showU = on
        case "i": showI = on
        case "e": showE = on
        case "gates": showGates = on
        case "adc": showADC = on
        case "cc": showCC = on
        default: break
        }
        requestRedraw()
    }

    func paramText(_ name: String) -> String {
        guard let v = paramValues[name] else { return "–" }
        return String(format: "%g", v)
    }
}

// MARK: blocks and connections

struct DiagramBlock: Identifiable {
    let id: String
    let title: String
    let col: Double
    let row: Double
    let params: [String]
    let about: String
    let summary: @MainActor (SimModel) -> [String]
}

struct DiagramLink: Identifiable {
    var id: String { "\(from)-\(to)-\(label)" }
    let from: String
    let to: String
    let label: String
    // the plot lane of this signal (click: show or hide the lane): u, i, e, gates, adc, cc
    var lane: String? = nil
    // offset across the arrow, points (two arrows between the same blocks)
    var offset: CGFloat = 0
}

@MainActor private func f(_ m: SimModel, _ n: String, _ scale: Double = 1, _ fmt: String = "%g") -> String {
    guard let v = m.paramValues[n] else { return "–" }
    return String(format: fmt, v * scale)
}

@MainActor enum ModelDiagram {
    static let cols = 5.0
    static let rows = 3.0

    static let blocks: [DiagramBlock] = [
        DiagramBlock(id: "solver", title: "Solver", col: 0, row: 0, params: ["h_max_clocks", "seed"],
                     about: "The integration of the plant between the events (PWM edges, ADC holds, loop IRQ). The seed sets the random numbers (noise, jitter).") { m in
            ["h \(f(m, "h_max_clocks")) clk", "seed \(f(m, "seed"))"]
        },
        DiagramBlock(id: "supply", title: "Supply", col: 2, row: 0, params: ["vbus"],
                     about: "The DC supply of the half bridges.") { m in
            ["VBUS \(f(m, "vbus")) V"]
        },
        DiagramBlock(id: "firmware", title: "Firmware", col: 0, row: 1, params: [],
                     about: "The code of firmware_rpico/src without changes: the servo loop, the motor id and the current sense calibration. The commands of the command line start its functions.") { m in
            ["loop \(m.loopState)", m.runningCommand.isEmpty ? "no command" : m.runningCommand]
        },
        DiagramBlock(id: "driver", title: "Gate driver", col: 1, row: 1, params: ["t_bbm_ns", "t_off_ns", "t_on_ns", "t_on_jitter_ns", "t_slew_ns"],
                     about: "TMC6200 in single-line mode: H selects the FET, L enables the half bridge. The firmware sets the BBM time at drv_en.") { m in
            ["BBM \(f(m, "t_bbm_ns")) ns", "on \(f(m, "t_on_ns"))/off \(f(m, "t_off_ns"))", "slew \(f(m, "t_slew_ns")) ns"]
        },
        DiagramBlock(id: "bridge", title: "Half bridges", col: 2, row: 1, params: ["r_on", "v_diode", "r_diode", "c_node", "g_leak", "float_node_f0", "float_node_zeta", "float_node_vd"],
                     about: "Three half bridges with the FET on resistance, the body diodes and the terminal capacitance (the swing in the dead time). The output voltage of a floating terminal (half bridge off) is a 2nd-order filter (float_node_f0, float_node_zeta, clamps float_node_vd below 0 V and above VBUS) of the zero-current node voltage, fit to the scope. Only the trace and the plots use it.") { m in
            ["R_on \(f(m, "r_on", 1e3)) mΩ", "C \(f(m, "c_node", 1e12)) pF", "diode \(f(m, "v_diode")) V"]
        },
        DiagramBlock(id: "windings", title: "Windings", col: 3, row: 1,
                     params: ["motor_type", "shared_terminal", "r_winding", "l_ls", "l_m", "l_2", "psi_m", "pole_pairs"],
                     about: "The electrical model of the motor: the windings between the terminals, R, L (with the saliency) and the back-EMF of the rotor.") { m in
            let types = ["none", "rl", "wye3", "delta3", "stepper2"]
            let t = Int(m.paramValues["motor_type"] ?? -1)
            return [t >= 0 && t < types.count ? types[t] : "–", "R \(f(m, "r_winding")) Ω", "L_m \(f(m, "l_m", 1e3)) mH"]
        },
        DiagramBlock(id: "rotor", title: "Rotor and load", col: 4, row: 1,
                     params: ["locked", "inertia", "b_visc", "tau_coulomb", "tau_load", "cog_nm", "cog_harmonic", "theta0_deg", "omega0"],
                     about: "The mechanical model: inertia, friction, cogging and the load torque. Locked: the rotor does not turn.") { m in
            if (m.paramValues["locked"] ?? 0) != 0 { return ["locked", "θ0 \(f(m, "theta0_deg"))°"] }
            return ["free", "J \(f(m, "inertia"))", "load \(f(m, "tau_load")) Nm"]
        },
        DiagramBlock(id: "shunt", title: "Shunts", col: 3, row: 2, params: ["r_shunt"],
                     about: "The phase shunts in series with each terminal (load side). Thus the common mode voltage of each amplifier is the terminal voltage.") { m in
            ["\(f(m, "r_shunt", 1e3)) mΩ"]
        },
        DiagramBlock(id: "amp", title: "Sense amp", col: 2, row: 2, params: ["gain", "zero_v", "zero_mv.0", "zero_mv.1", "zero_mv.2", "gain_hi.0", "gain_hi.1", "gain_hi.2",
                                                                               "float_lo_ma.0", "float_lo_ma.1", "float_lo_ma.2",
                                                                               "float_hi_ma.0", "float_hi_ma.1", "float_hi_ma.2", "float_tr_gain"],
                     about: "The TMC6200 current sense amplifiers. Sense mode 1 adds the measured error and noise of the table (amp_table in board.cfg) after the last commanded edge. Sense mode 2 is the response model (amp_resp in board.cfg, fit to the table): a DC level of the terminal voltage plus the edge responses of all edges. A terminal with its half bridge off (floating) follows the motor node: its DC level goes from 0 (0 V) to d1f (VBUS), plus the offsets float_lo_ma and float_hi_ma. Each move of its voltage adds the floating edge responses (measured with one terminal floating) times float_tr_gain and the move amplitude. On channel A, the dip after a floating fall is large only after a long high time (gate fgate in the response file). The floating kernels and the gate are only in the file of the board before the VS/VCP rework (board_prerework.cfg). In modes 1 and 2, gain_hi changes the gain with the terminal voltage. The firmware sets the gain at drv_en.") { m in
            let modes = ["ideal", "table", "response"]
            let i = Int(m.paramValues["sense_mode"] ?? 0)
            let mode = i >= 0 && i < modes.count ? modes[i] : "?"
            return ["sense \(mode)", "gain \(f(m, "gain"))", "zero \(f(m, "zero_v", 1, "%.3f")) V"]
        },
        DiagramBlock(id: "adc", title: "ADC", col: 1, row: 2, params: ["hold_early_ns", "hold_jitter_ns", "adc_noise_lsb"],
                     about: "The RP2350 ADC: two holds per PWM period (counter 0 and TOP), 12 bit, 3.3 V.") { m in
            ["noise \(f(m, "adc_noise_lsb")) LSB", "jitter \(f(m, "hold_jitter_ns")) ns", "early \(f(m, "hold_early_ns")) ns"]
        },
    ]

    static let links: [DiagramLink] = [
        DiagramLink(from: "firmware", to: "driver", label: "PWM cc", lane: "cc"),
        DiagramLink(from: "driver", to: "bridge", label: "gates", lane: "gates"),
        DiagramLink(from: "supply", to: "bridge", label: "VBUS"),
        DiagramLink(from: "bridge", to: "windings", label: "u terminal", lane: "u"),
        DiagramLink(from: "windings", to: "rotor", label: "torque", offset: -14),
        DiagramLink(from: "rotor", to: "windings", label: "θ, ω", offset: 14),
        DiagramLink(from: "windings", to: "shunt", label: "i terminal", lane: "i"),
        DiagramLink(from: "shunt", to: "amp", label: "v shunt"),
        DiagramLink(from: "amp", to: "adc", label: "v + error", lane: "e"),
        DiagramLink(from: "adc", to: "firmware", label: "code", lane: "adc"),
    ]

    static func block(_ id: String) -> DiagramBlock? { blocks.first { $0.id == id } }

    /// The parameters of the plant that no block has (new parameters): in the solver block
    static func otherParams(_ m: SimModel) -> [String] {
        let used = Set(blocks.flatMap(\.params) + ["sense_mode"])
        return m.paramOrder.filter { !used.contains($0) }
    }
}

// MARK: view

struct ModelDiagramView: View {
    @Bindable var model: SimModel

    var body: some View {
        HStack(spacing: 0) {
            GeometryReader { geo in
                DiagramCanvas(model: model, size: geo.size)
            }
            .background(Color(nsColor: .controlBackgroundColor))
            Divider()
            BlockInspector(model: model)
                .frame(width: 340)
        }
    }
}

private struct DiagramCanvas: View {
    @Bindable var model: SimModel
    let size: CGSize

    private func rect(_ b: DiagramBlock) -> CGRect {
        let cw = size.width / ModelDiagram.cols
        let ch = size.height / ModelDiagram.rows
        let w = min(cw * 0.6, 200)
        let h = min(ch * 0.62, 104)
        let c = CGPoint(x: (b.col + 0.5) * cw, y: (b.row + 0.5) * ch)
        return CGRect(x: c.x - w / 2, y: c.y - h / 2, width: w, height: h)
    }

    /// The points of a link: straight in a row or a column, else horizontal then vertical
    private func points(_ l: DiagramLink) -> [CGPoint] {
        guard let a = ModelDiagram.block(l.from), let b = ModelDiagram.block(l.to) else { return [] }
        let ra = rect(a)
        let rb = rect(b)
        if a.row == b.row {
            let y = ra.midY + l.offset
            return b.col > a.col ? [CGPoint(x: ra.maxX, y: y), CGPoint(x: rb.minX, y: y)] : [CGPoint(x: ra.minX, y: y), CGPoint(x: rb.maxX, y: y)]
        }
        if a.col == b.col {
            let x = ra.midX + l.offset
            return b.row > a.row ? [CGPoint(x: x, y: ra.maxY), CGPoint(x: x, y: rb.minY)] : [CGPoint(x: x, y: ra.minY), CGPoint(x: x, y: rb.maxY)]
        }
        let x0 = b.col > a.col ? ra.maxX : ra.minX
        let yEnd = b.row > a.row ? rb.minY : rb.maxY
        return [CGPoint(x: x0, y: ra.midY), CGPoint(x: rb.midX, y: ra.midY), CGPoint(x: rb.midX, y: yEnd)]
    }

    private func labelPoint(_ l: DiagramLink, _ p: [CGPoint]) -> CGPoint {
        guard p.count >= 2 else { return .zero }
        let m = CGPoint(x: (p[0].x + p[1].x) / 2, y: (p[0].y + p[1].y) / 2)
        if p[0].y == p[1].y {
            // two arrows: the label at the outer side
            return CGPoint(x: m.x, y: m.y + (l.offset < 0 ? -11 : l.offset > 0 ? 11 : 0))
        }
        return m
    }

    private func laneOn(_ l: DiagramLink) -> Bool { l.lane.map { model.laneShown($0) } ?? false }

    var body: some View {
        ZStack(alignment: .topLeading) {
            Canvas { ctx, _ in
                for l in ModelDiagram.links {
                    let p = points(l)
                    guard p.count >= 2 else { continue }
                    var path = Path()
                    path.addLines(p)
                    let color: Color = laneOn(l) ? .accentColor : .secondary
                    ctx.stroke(path, with: .color(color), lineWidth: 1.5)
                    // arrow head
                    let e = p[p.count - 1]
                    let s = p[p.count - 2]
                    let ang = atan2(e.y - s.y, e.x - s.x)
                    var head = Path()
                    head.move(to: e)
                    head.addLine(to: CGPoint(x: e.x - 9 * cos(ang - 0.4), y: e.y - 9 * sin(ang - 0.4)))
                    head.addLine(to: CGPoint(x: e.x - 9 * cos(ang + 0.4), y: e.y - 9 * sin(ang + 0.4)))
                    head.closeSubpath()
                    ctx.fill(head, with: .color(color))
                }
            }
            ForEach(ModelDiagram.links) { l in
                let p = points(l)
                let on = laneOn(l)
                Group {
                    if let lane = l.lane {
                        Button {
                            model.setLane(lane, !model.laneShown(lane))
                        } label: {
                            Text(l.label)
                                .font(.system(size: 9.5, weight: on ? .semibold : .regular))
                                .padding(.horizontal, 5).padding(.vertical, 1)
                                .background(Capsule().fill(on ? Color.accentColor.opacity(0.18) : Color.clear).background(Capsule().fill(Color(nsColor: .controlBackgroundColor))))
                                .overlay(Capsule().stroke(on ? Color.accentColor : Color.secondary.opacity(0.5), lineWidth: 0.8))
                        }
                        .buttonStyle(.plain)
                        .help(on ? "The plot lane of \(l.label) is on. Click: hide it." : "Click: show \(l.label) in the plots.")
                    } else {
                        Text(l.label)
                            .font(.system(size: 9.5))
                            .foregroundStyle(.secondary)
                            .padding(.horizontal, 3)
                            .background(Color(nsColor: .controlBackgroundColor))
                    }
                }
                .fixedSize()
                .position(labelPoint(l, p))
            }
            ForEach(ModelDiagram.blocks) { b in
                let r = rect(b)
                BlockBox(model: model, block: b, selected: model.selectedBlock == b.id)
                    .frame(width: r.width, height: r.height)
                    .position(x: r.midX, y: r.midY)
                    .onTapGesture { model.selectedBlock = b.id }
            }
            Text("Click a block: its parameters. Click a signal: its plot lane (⌘1 plots).")
                .font(.caption)
                .foregroundStyle(.secondary)
                .padding(8)
                .frame(width: size.width * 0.36, alignment: .trailing)
                .position(x: size.width * 0.8, y: 18)
        }
    }
}

private struct BlockBox: View {
    let model: SimModel
    let block: DiagramBlock
    let selected: Bool

    var body: some View {
        let names = block.params + (block.id == "amp" ? ["sense_mode"] : []) + (block.id == "solver" ? ModelDiagram.otherParams(model) : [])
        let set = model.overrideCount(names) + (block.id == "amp" && model.senseMode >= 0 ? 1 : 0)
        let pending = !model.pendingReset.isDisjoint(with: names)
        VStack(alignment: .leading, spacing: 2) {
            Text(block.title).font(.system(size: 12, weight: .semibold)).lineLimit(1).minimumScaleFactor(0.75)
            ForEach(Array(block.summary(model).enumerated()), id: \.offset) { _, line in
                Text(line).font(.system(size: 9.5, design: .monospaced)).foregroundStyle(.secondary).lineLimit(1).truncationMode(.tail)
            }
            Spacer(minLength: 0)
        }
        .padding(7)
        .frame(maxWidth: .infinity, maxHeight: .infinity, alignment: .topLeading)
        .background(RoundedRectangle(cornerRadius: 7).fill(Color(nsColor: .windowBackgroundColor)))
        .overlay(RoundedRectangle(cornerRadius: 7).stroke(selected ? Color.accentColor : (pending ? Color.orange : Color.secondary.opacity(0.45)), lineWidth: selected ? 2.5 : 1))
        .overlay(alignment: .topTrailing) {
            HStack(spacing: 2) {
                if pending {
                    Image(systemName: "arrow.clockwise.circle.fill").foregroundStyle(.orange)
                        .background(Circle().fill(Color(nsColor: .windowBackgroundColor)))
                        .help("A change applies at the next reset")
                }
                if set > 0 {
                    Text("\(set)").font(.system(size: 9, weight: .bold)).foregroundStyle(.white)
                        .padding(.horizontal, 4).padding(.vertical, 1).background(Capsule().fill(Color.accentColor))
                        .help("\(set) value(s) set in the setup")
                }
            }
            .offset(x: 6, y: -7)
        }
        .contentShape(Rectangle())
    }
}

// MARK: inspector

private struct BlockInspector: View {
    @Bindable var model: SimModel

    var body: some View {
        VStack(alignment: .leading, spacing: 0) {
            if let id = model.selectedBlock, let b = ModelDiagram.block(id) {
                VStack(alignment: .leading, spacing: 4) {
                    Text(b.title).font(.headline)
                    Text(b.about).font(.caption).foregroundStyle(.secondary).fixedSize(horizontal: false, vertical: true)
                }
                .padding(10)
                Divider()
                ScrollView {
                    VStack(alignment: .leading, spacing: 10) {
                        if b.id == "amp" { SenseModeRow(model: model) }
                        let names = b.params + (b.id == "solver" ? ModelDiagram.otherParams(model) : [])
                        if names.isEmpty && b.id != "amp" {
                            Text("No parameters. Use the command line for the firmware commands.").font(.caption).foregroundStyle(.secondary)
                        }
                        ForEach(names, id: \.self) { n in
                            ParamRow(model: model, name: n)
                        }
                    }
                    .padding(10)
                }
            } else {
                Text("Select a block.").foregroundStyle(.secondary).padding(10)
                Spacer()
            }
            Divider()
            VStack(alignment: .leading, spacing: 6) {
                if let msg = model.paramMessage {
                    Text(msg).font(.caption).foregroundStyle(.red).fixedSize(horizontal: false, vertical: true)
                }
                Text("A change goes into the setup (Parameters) and applies now, at the simulated time. ↻: the change applies at the next reset.")
                    .font(.caption2).foregroundStyle(.secondary).fixedSize(horizontal: false, vertical: true)
                HStack {
                    Button("Reset with this setup") { model.load() }
                        .help("Reset the simulator with the setup and boot the firmware (⇧⌘L)")
                    if !model.pendingReset.isEmpty {
                        Text("\(model.pendingReset.count) change(s) wait for the reset").font(.caption).foregroundStyle(.orange)
                    }
                }
            }
            .padding(10)
        }
    }
}

private struct SenseModeRow: View {
    @Bindable var model: SimModel

    var body: some View {
        VStack(alignment: .leading, spacing: 3) {
            HStack {
                Text("sense_mode").font(.system(size: 11, weight: model.senseMode >= 0 ? .bold : .regular, design: .monospaced))
                if model.pendingReset.contains("sense_mode") { Image(systemName: "arrow.clockwise.circle.fill").foregroundStyle(.orange) }
                Spacer()
                Text("now \(model.paramText("sense_mode"))").font(.system(size: 10, design: .monospaced)).foregroundStyle(.secondary)
            }
            Picker("", selection: Binding(get: { model.senseMode }, set: { model.setSenseMode($0) })) {
                Text("files").tag(-1)
                Text("0 ideal").tag(0)
                Text("1 table").tag(1)
                Text("2 response").tag(2)
            }
            .pickerStyle(.segmented)
            .labelsHidden()
            Text("0: no amplifier error. 1: the error and noise of the measured table after the last commanded edge. 2: the response model: a DC level of the terminal voltage plus the edge responses of all edges in the last 50 µs, also for a floating terminal. Files: the value of the parameter files.")
                .font(.caption2).foregroundStyle(.secondary).fixedSize(horizontal: false, vertical: true)
        }
    }
}

private struct ParamRow: View {
    @Bindable var model: SimModel
    let name: String
    @State private var draft = ""
    @FocusState private var focused: Bool

    var body: some View {
        let over = model.overrideValue(name)
        let pending = model.pendingReset.contains(name)
        VStack(alignment: .leading, spacing: 3) {
            HStack(spacing: 4) {
                Text(name).font(.system(size: 11, weight: over != nil ? .bold : .regular, design: .monospaced))
                if SimModel.resetOnlyParams.contains(name) {
                    Image(systemName: "arrow.clockwise").font(.system(size: 9)).foregroundStyle(pending ? .orange : .secondary)
                        .help(pending ? "The change applies at the next reset" : "A change applies only at the reset")
                }
                Spacer()
                if let choices = SimModel.paramChoices[name] {
                    Picker("", selection: Binding(get: { Int(currentValue) }, set: { model.applyParam(name, "\($0)") })) {
                        ForEach(choices, id: \.0) { Text($0.1).tag($0.0) }
                    }
                    .labelsHidden()
                    .frame(width: 120)
                } else {
                    TextField("", text: $draft)
                        .font(.system(size: 11, design: .monospaced))
                        .multilineTextAlignment(.trailing)
                        .frame(width: 120)
                        .focused($focused)
                        .onSubmit { model.applyParam(name, draft) }
                }
                Button {
                    model.revertParam(name)
                } label: {
                    Image(systemName: "arrow.uturn.backward")
                }
                .buttonStyle(.borderless)
                .disabled(over == nil)
                .help("Use the value of the parameter files (\(model.baseValues[name].map { String(format: "%g", $0) } ?? "–"))")
            }
            Text(model.paramHelp[name] ?? "").font(.caption2).foregroundStyle(.secondary).fixedSize(horizontal: false, vertical: true)
            if pending, let o = over {
                Text("now \(model.paramText(name)), after the reset \(o)").font(.caption2).foregroundStyle(.orange)
            }
        }
        .onAppear { draft = shownText }
        .onChange(of: shownText) { if !focused { draft = shownText } }
        .onChange(of: focused) { if !focused { draft = shownText } }
    }

    /// The setup value if it waits for a reset, else the value now
    private var currentValue: Double {
        if model.pendingReset.contains(name), let o = model.overrideValue(name), let v = Double(o) { return v }
        return model.paramValues[name] ?? 0
    }

    private var shownText: String {
        if model.pendingReset.contains(name), let o = model.overrideValue(name) { return o }
        return model.paramText(name)
    }
}
