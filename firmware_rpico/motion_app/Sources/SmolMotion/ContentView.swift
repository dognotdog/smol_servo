import Charts
import SwiftUI

struct ContentView: View {
    @EnvironmentObject var m: AppModel

    var body: some View {
        HSplitView {
            ScrollView {
                ProfileEditor().padding(12)
            }
            .frame(minWidth: 330, idealWidth: 360, maxWidth: 460)
            VSplitView {
                PlotArea()
                    .frame(minHeight: 320)
                ExecutionPanel()
                    .frame(minHeight: 230, idealHeight: 280)
            }
            .frame(minWidth: 640)
        }
        .toolbar {
            ToolbarItemGroup {
                Button("Open…") { m.openProfile() }
                Button("Save…") { m.saveProfile() }
                Button("Export run…") { m.exportRun() }
                    .disabled(m.runs.allSatisfy { $0.samples.isEmpty })
            }
        }
    }
}

// MARK: - profile editor

struct NumField: View {
    let label: String
    @Binding var value: Double
    var body: some View {
        LabeledContent(label) {
            TextField(label, value: $value, format: .number.precision(.fractionLength(0...6)))
                .labelsHidden()
                .multilineTextAlignment(.trailing)
                .frame(width: 90)
        }
    }
}

struct ProfileEditor: View {
    @EnvironmentObject var m: AppModel

    var body: some View {
        VStack(alignment: .leading, spacing: 14) {
            GroupBox("Profile") {
                VStack(alignment: .leading, spacing: 8) {
                    Picker("Axes", selection: $m.profile.axes) {
                        Text("1 axis (x)").tag(1)
                        Text("2 axes (x, y)").tag(2)
                    }
                    Picker("Type", selection: $m.profile.kind) {
                        ForEach(ProfileKind.allCases) { Text($0.rawValue).tag($0) }
                    }
                }
                .padding(4)
            }
            GroupBox("Limits (planner and firmware)") {
                VStack(alignment: .leading, spacing: 4) {
                    HStack {
                        Toggle("From the motor calibration", isOn: $m.settings.limitsFromMotor)
                        Spacer()
                        if m.settings.limitsFromMotor {
                            TextField("", value: $m.settings.limitFraction, format: .percent.precision(.fractionLength(0)))
                                .multilineTextAlignment(.trailing)
                                .frame(width: 60)
                                .help("The fraction of each motor limit (a margin)")
                        }
                    }
                    Group {
                        NumField(label: "Velocity, rev/s", value: $m.profile.limits.v)
                        NumField(label: "Acceleration, rev/s²", value: $m.profile.limits.a)
                        NumField(label: "Jerk, rev/s³", value: $m.profile.limits.j)
                        NumField(label: "Brake (underrun, abort), rev/s²", value: $m.profile.limits.brake)
                    }
                    .disabled(m.settings.limitsFromMotor)
                    if m.settings.limitsFromMotor { MotorLimitsInfo() }
                }
                .padding(4)
            }
            switch m.profile.kind {
            case .moves:
                WaypointTable(title: "Moves (from the origin at 0)", tLabel: "Dwell s", points: $m.profile.moves, axes: m.profile.axes)
                Text("Each move goes from rest to rest. The axes start and stop together. The time of each move is the shortest time within the limits.")
                    .font(.caption).foregroundStyle(.secondary)
            case .spline:
                WaypointTable(title: "Timed waypoints (start at 0, t = 0)", tLabel: "Time s", points: $m.profile.spline, axes: m.profile.axes)
                Text("The path goes through each waypoint at its time. Velocity and acceleration at a waypoint come from the waypoints next to it. The start and the end are at rest.")
                    .font(.caption).foregroundStyle(.secondary)
            case .lissajous:
                GroupBox("Lissajous: x = ax (sin(nx φ + px) − sin px)") {
                    VStack(spacing: 4) {
                        NumField(label: "ax, rev", value: $m.profile.lissajous.ax)
                        NumField(label: "nx", value: $m.profile.lissajous.nx)
                        NumField(label: "px, deg", value: $m.profile.lissajous.pxDeg)
                        if m.profile.axes > 1 {
                            NumField(label: "ay, rev", value: $m.profile.lissajous.ay)
                            NumField(label: "ny", value: $m.profile.lissajous.ny)
                            NumField(label: "py, deg", value: $m.profile.lissajous.pyDeg)
                        }
                        NumField(label: "Cycles of φ", value: $m.profile.lissajous.cycles)
                        NumField(label: "Duration, s", value: $m.profile.lissajous.duration)
                        NumField(label: "Segment length, s", value: $m.profile.lissajous.step)
                    }
                    .padding(4)
                }
                Text("φ goes from 0 to 2π × cycles, from rest to rest. Circle: ax = ay, nx = ny = 1, px = 90, py = 0.")
                    .font(.caption).foregroundStyle(.secondary)
            }
            PlanSummary()
        }
    }
}

/// the motor limits of each axis, or how to get them
struct MotorLimitsInfo: View {
    @EnvironmentObject var m: AppModel

    var body: some View {
        VStack(alignment: .leading, spacing: 2) {
            ForEach(0..<m.profile.axes, id: \.self) { a in
                if let l = m.motorLimits(a) {
                    Text(String(format: "Axis %d: v %.3g rev/s, a %.3g rev/s², j %.3g rev/s³", a + 1, l.v, l.a, l.j))
                        .help(m.motor[a]?.summary ?? "")
                } else {
                    Text("Axis \(a + 1): not known. Run (or Connect) reads the motor parameters.")
                }
            }
            Text("v: voltage limit at i_max and the speed trip. a: torque at i_max less friction, over J. j: voltage reserve at v, over L. Brake = a. The lowest value of the axes applies.")
        }
        .font(.caption).foregroundStyle(.secondary)
        .fixedSize(horizontal: false, vertical: true)
    }
}

struct WaypointTable: View {
    let title: String
    let tLabel: String
    @Binding var points: [Waypoint]
    let axes: Int

    var body: some View {
        GroupBox(title) {
            VStack(spacing: 4) {
                HStack {
                    Text(tLabel).frame(width: 80, alignment: .leading)
                    Text("x rev").frame(width: 80, alignment: .leading)
                    if axes > 1 { Text("y rev").frame(width: 80, alignment: .leading) }
                    Spacer()
                }
                .font(.caption).foregroundStyle(.secondary)
                ForEach($points) { $p in
                    HStack {
                        TextField("", value: $p.t, format: .number.precision(.fractionLength(0...6))).frame(width: 80)
                        TextField("", value: $p.x, format: .number.precision(.fractionLength(0...6))).frame(width: 80)
                        if axes > 1 { TextField("", value: $p.y, format: .number.precision(.fractionLength(0...6))).frame(width: 80) }
                        Spacer()
                        Button {
                            points.removeAll { $0.id == p.id }
                        } label: { Image(systemName: "minus.circle") }
                        .buttonStyle(.borderless)
                    }
                }
                HStack {
                    Button("Add") {
                        let last = points.last ?? Waypoint(t: 0, x: 0, y: 0)
                        points.append(Waypoint(t: tLabel.hasPrefix("Time") ? last.t + 0.5 : 0, x: last.x, y: last.y))
                    }
                    Spacer()
                }
            }
            .padding(4)
        }
    }
}

struct PlanSummary: View {
    @EnvironmentObject var m: AppModel

    var body: some View {
        GroupBox("Plan") {
            VStack(alignment: .leading, spacing: 4) {
                if let e = m.plan.error {
                    Text(e).foregroundStyle(.red)
                } else {
                    Text(String(format: "%.3f s, %d segments per axis", m.plan.durationS, m.plan.segmentCount))
                    ForEach(0..<m.plan.preview.count, id: \.self) { a in
                        let pk = m.plan.preview[a].peak
                        Text(String(format: "Axis %d peaks: v %.3g rev/s, a %.3g rev/s², j %.3g rev/s³", a + 1, pk[0], pk[1], pk[2]))
                            .font(.caption.monospacedDigit())
                    }
                    ForEach(m.plan.warnings, id: \.self) { w in
                        Text(w).font(.caption).foregroundStyle(.orange)
                    }
                }
            }
            .frame(maxWidth: .infinity, alignment: .leading)
            .padding(4)
        }
    }
}

// MARK: - plots

enum PlotVar: String, CaseIterable, Identifiable {
    case position = "Position"
    case error = "Following error"
    case velocity = "Velocity"
    case acceleration = "Acceleration"
    case jerk = "Jerk"
    case current = "i_q"
    var id: String { rawValue }
    var unit: String {
        switch self {
        case .position: return "rev"
        case .error: return "counts"
        case .velocity: return "rev/s"
        case .acceleration: return "rev/s²"
        case .jerk: return "rev/s³"
        case .current: return "A"
        }
    }
}

struct PlotPoint: Identifiable {
    let id: Int
    let series: String
    let t: Double
    let y: Double
}

struct XYPoint: Identifiable {
    let id: Int
    let series: String
    let x: Double
    let y: Double
}

/// at most n points of an array (stride)
func decimate(_ count: Int, _ n: Int) -> StrideTo<Int> {
    stride(from: 0, to: count, by: max(1, count / n))
}

struct PlotArea: View {
    @EnvironmentObject var m: AppModel
    @State private var v = PlotVar.position

    var body: some View {
        VStack(alignment: .leading) {
            Picker("Plot", selection: $v) {
                ForEach(PlotVar.allCases) { Text($0.rawValue).tag($0) }
            }
            .pickerStyle(.segmented)
            .frame(maxWidth: 640)
            HStack {
                timeChart
                if m.plan.axes > 1 { xyChart.frame(width: 300) }
            }
        }
        .padding(10)
    }

    private var timePoints: [PlotPoint] {
        var pts: [PlotPoint] = []
        var id = 0
        let n = min(m.plan.axes, m.plan.preview.count)
        let names = ["x", "y"]
        for a in 0..<n {
            let pv = m.plan.preview[a]
            let ys: [Double]? = {
                switch v {
                case .position: return pv.p
                case .velocity: return pv.v
                case .acceleration: return pv.a
                case .jerk: return pv.j
                default: return nil
                }
            }()
            if let ys {
                for i in decimate(pv.t.count, 1500) {
                    pts.append(PlotPoint(id: id, series: "\(names[a]) plan", t: pv.t[i], y: ys[i])); id += 1
                }
            }
            let s = m.runs[a].samples
            if !s.isEmpty {
                for i in decimate(s.count, 1500) {
                    let y: Double?
                    switch v {
                    case .position: y = s[i].ref - s[i].err / countsPerRev
                    case .error: y = s[i].err
                    case .current: y = s[i].iq
                    default: y = nil
                    }
                    if let y { pts.append(PlotPoint(id: id, series: "\(names[a]) run", t: s[i].t, y: y)); id += 1 }
                }
            }
        }
        return pts
    }

    private var timeChart: some View {
        let pts = timePoints
        let t0 = min(0, pts.map(\.t).min() ?? 0)
        let t1 = max(m.plan.durationS, pts.map(\.t).max() ?? 1, t0 + 1e-3)
        return Chart(pts) { p in
            LineMark(x: .value("t, s", p.t), y: .value(v.unit, p.y))
                .foregroundStyle(by: .value("Series", p.series))
                .lineStyle(StrokeStyle(lineWidth: p.series.hasSuffix("run") ? 1.5 : 1, dash: p.series.hasSuffix("run") ? [] : [4, 2]))
        }
        .chartXScale(domain: t0...t1)
        .chartXAxisLabel("t, s")
        .chartYAxisLabel("\(v.rawValue), \(v.unit)")
    }

    private var xyPoints: [XYPoint] {
        var pts: [XYPoint] = []
        var id = 0
        guard m.plan.preview.count > 1 else { return pts }
        let px = m.plan.preview[0], py = m.plan.preview[1]
        for i in decimate(px.p.count, 1500) {
            pts.append(XYPoint(id: id, series: "plan", x: px.p[i], y: py.p[i])); id += 1
        }
        let sx = m.runs[0].samples, sy = m.runs[1].samples
        let k = min(sx.count, sy.count)
        for i in decimate(k, 1500) {
            pts.append(XYPoint(id: id, series: "run", x: sx[i].ref - sx[i].err / countsPerRev, y: sy[i].ref - sy[i].err / countsPerRev)); id += 1
        }
        return pts
    }

    private var xyChart: some View {
        // the same scale on both axes: a circle is round
        let pts = xyPoints
        let lo = min(pts.map(\.x).min() ?? -1, pts.map(\.y).min() ?? -1)
        let hi = max(pts.map(\.x).max() ?? 1, pts.map(\.y).max() ?? 1)
        let pad = max(0.05 * (hi - lo), 1e-3)
        return Chart(pts) { p in
            LineMark(x: .value("x, rev", p.x), y: .value("y, rev", p.y))
                .foregroundStyle(by: .value("Series", p.series))
                .lineStyle(StrokeStyle(lineWidth: 1, dash: p.series == "plan" ? [4, 2] : []))
        }
        .chartXScale(domain: (lo - pad)...(hi + pad))
        .chartYScale(domain: (lo - pad)...(hi + pad))
        .chartXAxisLabel("x, rev")
        .chartYAxisLabel("y, rev")
        .aspectRatio(1, contentMode: .fit)
    }
}

// MARK: - execution

struct ExecutionPanel: View {
    @EnvironmentObject var m: AppModel

    var body: some View {
        HStack(alignment: .top, spacing: 12) {
            VStack(alignment: .leading, spacing: 8) {
                HStack {
                    Picker("Target", selection: $m.settings.target) {
                        ForEach(Target.allCases) { Text($0.rawValue).tag($0) }
                    }
                    .pickerStyle(.segmented)
                    .frame(width: 220)
                    NumField(label: "Start lead, ms", value: $m.settings.leadMs).frame(width: 190)
                }
                .disabled(m.busy)
                if m.settings.target == .sim { simSettings } else { boardSettings }
                HStack {
                    Button("Run") { m.run() }
                        .keyboardShortcut("r")
                        .buttonStyle(.borderedProminent)
                        .disabled(m.busy || m.plan.error != nil)
                        .help("Connect if necessary, clear a fault, set the limits, set the origin at the current position, then run the profile")
                    Button("Stop") { m.abort() }
                        .keyboardShortcut(".")
                        .disabled(!m.running)
                        .help("Brake to a stop now")
                    Divider().frame(height: 16)
                    Button(m.isReady ? "Reconnect" : "Connect") { m.prepare() }
                        .disabled(m.busy)
                        .help("Connect and start the motion mode without a run. The motor then holds its position.")
                    Button("Set origin") { m.reenable() }
                        .disabled(m.busy)
                        .help("Clear a fault and set the origin at the current position (connects if necessary)")
                    Button("Disconnect") { m.disconnect() }
                        .disabled(m.busy || !m.prepared)
                }
                HStack(alignment: .firstTextBaseline, spacing: 6) {
                    if m.busy {
                        ProgressView().controlSize(.small)
                    } else {
                        Image(systemName: m.statusIsError ? "exclamationmark.triangle.fill" : (m.isReady ? "checkmark.circle.fill" : "circle"))
                            .foregroundStyle(m.statusIsError ? .red : (m.isReady ? .green : .secondary))
                    }
                    Text(m.isStale && !m.busy && !m.statusIsError ? "The connection settings changed. Run connects again." : m.statusText)
                        .foregroundStyle(m.statusIsError ? .red : .primary)
                        .fixedSize(horizontal: false, vertical: true)
                        .textSelection(.enabled)
                }
                .font(.callout)
                if m.prepared {
                    ForEach(0..<m.plan.axes, id: \.self) { a in
                        let s = m.runs[a].status
                        Text(String(format: "Axis %d: %@%@, queue %d, done %d, pushed %d, ref %.4f rev, error %.2f counts", a + 1, s.stateName,
                                    s.fault != 0 ? " (\(s.faultName))" : "", s.queued, s.done, s.pushed, Double(s.refNrev) * 1e-9, s.errCounts))
                            .font(.caption.monospacedDigit())
                            .foregroundStyle(s.isFault ? .red : .primary)
                    }
                }
            }
            .frame(width: 470, alignment: .leading)
            LogView(lines: m.logLines)
        }
        .padding(10)
    }

    private var simSettings: some View {
        VStack(alignment: .leading, spacing: 4) {
            ForEach(0..<m.plan.axes, id: \.self) { a in
                LabeledContent("Axis \(a + 1) parameters") {
                    TextField("", text: $m.settings.simConfigs[a]).font(.caption.monospaced())
                }
            }
            Text("Setup commands (sim syntax). Then the app sets the limits and sends mot_enable.").font(.caption).foregroundStyle(.secondary)
            TextEditor(text: $m.settings.simSetup).font(.caption.monospaced()).frame(height: 70)
        }
        .disabled(m.busy)
    }

    private var boardSettings: some View {
        VStack(alignment: .leading, spacing: 4) {
            ForEach(0..<m.plan.axes, id: \.self) { a in
                BoardRow(axis: a)
            }
            if m.smolBoards.isEmpty {
                Text("No smol-servo board found. Connect a board by USB. The list updates automatically.")
                    .font(.caption).foregroundStyle(.orange)
            }
            HStack {
                Toggle("Start the FOC servo (drv_en, foc_start)", isOn: $m.settings.startFoc)
                    .help("If the FOC servo does not run, the app starts it. The motor must be calibrated (id_dyn).")
                Toggle("All serial ports", isOn: $m.settings.showAllPorts)
            }
            .font(.caption)
            Text("Text mode commands before the binary mode (\"wait <ms>\" waits):").font(.caption).foregroundStyle(.secondary)
            TextEditor(text: $m.settings.boardSetup).font(.caption.monospaced()).frame(height: 56)
        }
        .disabled(m.busy)
    }
}

/// the board of one axis: picker (detected boards by name), connection state, name
struct BoardRow: View {
    @EnvironmentObject var m: AppModel
    let axis: Int
    @State private var editing = false
    @State private var name = ""

    var body: some View {
        let sel = m.settings.boards[axis]
        HStack {
            Picker("Axis \(axis + 1)", selection: $m.settings.boards[axis]) {
                Text("No board").tag("")
                ForEach(m.pickerPorts) { p in
                    Text(m.settings.boardNames[p.serial] != nil ? "\(m.boardName(p.serial))  ·  …\(p.serial.suffix(6))" : m.boardName(p.serial)).tag(p.serial)
                }
                if !sel.isEmpty && !m.pickerPorts.contains(where: { $0.serial == sel }) {
                    Text("\(m.boardName(sel))  ·  not connected").tag(sel)
                }
            }
            .frame(maxWidth: 330)
            Image(systemName: sel.isEmpty ? "circle.dashed" : (m.isConnected(sel) ? "cable.connector" : "cable.connector.slash"))
                .foregroundStyle(sel.isEmpty ? Color.secondary : (m.isConnected(sel) ? Color.green : Color.orange))
                .help(sel.isEmpty ? "No board" : "USB serial \(sel), " + (m.isConnected(sel) ? (m.ports.first { $0.serial == sel }?.path ?? "") : "not connected"))
            Button {
                name = m.settings.boardNames[sel] ?? ""
                editing = true
            } label: { Image(systemName: "pencil") }
            .buttonStyle(.borderless)
            .disabled(sel.isEmpty)
            .help("Name this board (for example: board 2)")
            .popover(isPresented: $editing) {
                HStack {
                    TextField("Name of \(sel)", text: $name)
                        .frame(width: 180)
                        .onSubmit { commit(sel) }
                    Button("OK") { commit(sel) }.keyboardShortcut(.defaultAction)
                }
                .padding(10)
            }
        }
    }

    private func commit(_ serial: String) {
        let n = name.trimmingCharacters(in: .whitespaces)
        m.settings.boardNames[serial] = n.isEmpty ? nil : n
        editing = false
    }
}

struct LogView: View {
    let lines: [String]
    var body: some View {
        ScrollViewReader { proxy in
            ScrollView {
                LazyVStack(alignment: .leading, spacing: 1) {
                    ForEach(Array(lines.enumerated()), id: \.offset) { i, l in
                        Text(l).font(.caption.monospaced()).textSelection(.enabled).id(i)
                    }
                }
                .frame(maxWidth: .infinity, alignment: .leading)
                .padding(4)
            }
            .background(Color(nsColor: .textBackgroundColor))
            .onChange(of: lines.count) { _, n in
                if n > 0 { proxy.scrollTo(n - 1, anchor: .bottom) }
            }
        }
    }
}
