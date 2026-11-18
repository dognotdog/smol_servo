import AppKit
import CSimAPI
import SwiftUI

/// Main window: scenarios and cursor values at the left, plots at the top, log and command line at the bottom.
struct ContentView: View {
    @Bindable var model: SimModel

    var body: some View {
        HSplitView {
            Sidebar(model: model)
                .frame(minWidth: 280, idealWidth: 330, maxWidth: 480)
            VStack(spacing: 0) {
                ControlBar(model: model)
                Divider()
                VSplitView {
                    Group {
                        if model.mainView == 1 {
                            ModelDiagramView(model: model)
                        } else {
                            PlotView(model: model)
                        }
                    }
                    .frame(minHeight: 320, idealHeight: 660)
                    VStack(spacing: 0) {
                        CommandBar(model: model)
                        LogView(model: model)
                    }
                    .frame(minHeight: 110, idealHeight: 200)
                }
                StatusBar(model: model)
            }
            .frame(minWidth: 700)
        }
        .onAppear {
            if model.lib == nil { model.load() }
            TestScript.runIfRequested(model)
        }
    }
}

// MARK: control bar: stepping, navigation, view

struct ControlBar: View {
    @Bindable var model: SimModel

    var body: some View {
        HStack(spacing: 6) {
            Picker("", selection: $model.mainView) {
                Label("Plots", systemImage: "waveform.path.ecg").tag(0)
                Label("Model", systemImage: "square.grid.3x2").tag(1)
            }
            .pickerStyle(.segmented)
            .labelsHidden()
            .fixedSize()
            .help("Plots (⌘1), or the model as a block diagram with its parameters (⌘2)")
            Divider().frame(height: 18)
            Button {
                model.toggleRun()
            } label: {
                Label(model.isPaused ? "Continue" : "Pause", systemImage: model.isPaused ? "play.fill" : "pause.fill")
                    .frame(minWidth: 78)
            }
            .keyboardShortcut("r", modifiers: .command)
            .disabled(model.isPaused && !model.hasCommand)
            .help("Pause the commands, or continue them (⌘R). Without a command, the time does not move.")
            Button("Event") { model.stepEvents(1) }
                .keyboardShortcut(.rightArrow, modifiers: .command)
                .help("Step by one event: PWM wrap, ADC hold, ADC publish, loop IRQ (⌘→)")
            Button("Period") { model.stepPeriod() }
                .keyboardShortcut(.rightArrow, modifiers: [.command, .shift])
                .help("Step by one PWM period, 2500 clocks = 16.7 µs (⇧⌘→)")
            Menu("Step") {
                Button("10 events") { model.stepEvents(10) }
                Button("100 events") { model.stepEvents(100) }
                Divider()
                ForEach([(10.0, "10 µs"), (100, "100 µs"), (1000, "1 ms"), (10_000, "10 ms"), (100_000, "100 ms")], id: \.0) { us, name in
                    Button(name) { model.step(us: us) }
                }
            }
            .fixedSize()
            .help("Step by more events or by a time")
            Divider().frame(height: 18)
            Group {
                Button { model.jumpEdge(forward: false) } label: { Image(systemName: "chevron.left") }
                    .keyboardShortcut("[", modifiers: .command)
                    .help("Cursor to the previous gate edge (⌘[)")
                Text("edge").foregroundStyle(.secondary)
                Button { model.jumpEdge(forward: true) } label: { Image(systemName: "chevron.right") }
                    .keyboardShortcut("]", modifiers: .command)
                    .help("Cursor to the next gate edge (⌘]). A wide view zooms to 20 µs.")
                Button { model.jumpSample(forward: false) } label: { Image(systemName: "chevron.left") }
                    .keyboardShortcut("[", modifiers: [.command, .option])
                    .help("Cursor to the previous ADC sample (⌥⌘[)")
                Text("sample").foregroundStyle(.secondary)
                Button { model.jumpSample(forward: true) } label: { Image(systemName: "chevron.right") }
                    .keyboardShortcut("]", modifiers: [.command, .option])
                    .help("Cursor to the next ADC sample (⌥⌘])")
            }
            Divider().frame(height: 18)
            Text(String(format: "t %.6f s", model.simT / clockHz))
                .font(.system(.body, design: .monospaced))
                .fixedSize()
            Spacer(minLength: 4)
            Toggle("Follow", isOn: $model.follow)
                .toggleStyle(.checkbox)
                .help("The view follows the simulated time")
            Menu("Span") {
                ForEach([(1.0, "1 µs"), (10, "10 µs"), (100, "100 µs"), (1000, "1 ms"), (10_000, "10 ms"), (100_000, "100 ms"), (1_000_000, "1 s"), (10_000_000, "10 s")], id: \.0) { us, name in
                    Button(name) { model.setSpan(clocks: us * 150) }
                }
                Divider()
                Button("All records") { model.zoomAll() }
                Button("Fine records") { model.zoomFine() }
                Button("Center on the cursor") { model.centerOnCursor() }
            }
            .fixedSize()
            Menu("Lanes") {
                Toggle("u terminal", isOn: $model.showU)
                Toggle("i terminal", isOn: $model.showI)
                Toggle("gates", isOn: $model.showGates)
                Toggle("gates: A, B, C overlaid (dashed)", isOn: $model.gatesOverlay)
                Toggle("ADC samples", isOn: $model.showADC)
                Picker("ADC lane shows", selection: $model.adcField) {
                    ForEach(AdcFieldChoice.all) { c in Text(c.name).tag(c.id) }
                }
                Toggle("ADC lane: y range only from the samples", isOn: $model.adcFitSamples)
                Toggle("ADC lane: ±1 sd band (i_est − i_true)", isOn: $model.adcBand)
                Divider()
                Toggle("ADC holds on i terminal", isOn: $model.adcOnCurrent)
                Toggle("i winding", isOn: $model.showIW)
                Toggle("amplifier error now", isOn: $model.showE)
                Toggle("PWM cc", isOn: $model.showCC)
                Toggle("i at the wrap (per period)", isOn: $model.showIWrap)
                Divider()
                Button("Expand all lanes") { model.collapsedLanes = [] }
                    .disabled(model.collapsedLanes.isEmpty)
            }
            .fixedSize()
        }
        .padding(.horizontal, 8)
        .padding(.vertical, 5)
        .disabled(model.lib == nil)
    }
}

// MARK: command line and log filter

struct CommandBar: View {
    @Bindable var model: SimModel
    @State private var text = ""
    @State private var back = 0

    private func submit() {
        model.send(text)
        text = ""
        back = 0
    }

    var body: some View {
        HStack(spacing: 6) {
            Image(systemName: "chevron.right").foregroundStyle(.secondary)
            TextField("command, for example: id_pulse 0 3000 256", text: $text)
                .textFieldStyle(.roundedBorder)
                .font(.system(.body, design: .monospaced))
                .onSubmit(submit)
                .onKeyPress(.upArrow) {
                    if let h = model.historyItem(back: back + 1) { back += 1; text = h }
                    return .handled
                }
                .onKeyPress(.downArrow) {
                    if back > 1, let h = model.historyItem(back: back - 1) { back -= 1; text = h }
                    else { back = 0; text = "" }
                    return .handled
                }
                .help("Return runs the commands (separate them with ;). The time moves only while a command runs.")
            Button("Stop") { model.abortCommand() }
                .disabled(!model.hasCommand)
                .help("Stop the command that runs and clear the queue")
            Menu {
                Toggle("wait_idle after each command", isOn: $model.waitAfterEach)
                Toggle("Start the commands paused", isOn: $model.pauseAtStart)
            } label: {
                Image(systemName: "ellipsis.circle")
            }
            .menuIndicator(.hidden)
            .fixedSize()
            .help("Command options")
            Divider().frame(height: 18)
            Image(systemName: "line.3.horizontal.decrease").foregroundStyle(.secondary)
            TextField("filter the log", text: $model.logFilter)
                .textFieldStyle(.roundedBorder)
                .frame(width: 170)
                .help("Show only the log lines with this text (for example: motor id). Double-click a log line: the cursor goes to its time.")
        }
        .padding(6)
        .disabled(model.lib == nil)
    }
}

struct StatusBar: View {
    let model: SimModel

    var body: some View {
        HStack(spacing: 14) {
            if model.halted {
                Text("HALTED: \(model.haltReason)").foregroundStyle(.red)
            }
            Text(!model.isPaused ? "running" : (model.hasCommand ? "paused in command" : "idle"))
                .foregroundStyle(!model.isPaused ? .green : (model.hasCommand ? .orange : .secondary))
            if let sc = model.activeScenario { Text(sc.name) }
            Text("loop \(model.loopState)")
            if model.busy { Text(model.runningCommand).foregroundStyle(.blue) }
            if model.queued > 0 { Text("+\(model.queued) queued").foregroundStyle(.secondary) }
            if model.isPaused && model.hasCommand { Text("last: \(model.lastEvent)").foregroundStyle(.secondary) }
            Spacer()
        }
        .font(.system(size: 11, design: .monospaced))
        .lineLimit(1)
        .padding(.horizontal, 8)
        .padding(.vertical, 3)
        .background(.bar)
    }
}

// MARK: sidebar

struct Sidebar: View {
    @Bindable var model: SimModel

    var body: some View {
        VStack(alignment: .leading, spacing: 0) {
            ScenarioList(model: model)
                .frame(minHeight: 160, idealHeight: 300)
            Divider()
            ScrollView {
                VStack(alignment: .leading, spacing: 10) {
                    CursorReadout(model: model)
                        .frame(maxWidth: .infinity, alignment: .leading)
                    SetupPanel(model: model)
                }
                .padding(8)
            }
        }
    }
}

struct ScenarioList: View {
    @Bindable var model: SimModel

    var body: some View {
        VStack(alignment: .leading, spacing: 4) {
            HStack {
                Text("Scenarios").font(.headline)
                Spacer()
                Button { model.scanScenarios() } label: { Image(systemName: "arrow.clockwise") }
                    .buttonStyle(.borderless)
                    .help("Read the scenario files again")
                Button { NSWorkspace.shared.open(URL(fileURLWithPath: model.scenarioDir)) } label: { Image(systemName: "folder") }
                    .buttonStyle(.borderless)
                    .help("Open the scenario folder (sim/scenarios, *.scn)")
            }
            .padding(.horizontal, 8)
            .padding(.top, 6)
            List(model.scenarios, selection: $model.selectedScenario) { sc in
                VStack(alignment: .leading, spacing: 2) {
                    Text(sc.name).font(.body.weight(.medium))
                    if !sc.about.isEmpty {
                        Text(sc.about).font(.caption).foregroundStyle(.secondary).lineLimit(3)
                    }
                }
                .padding(.vertical, 2)
                .tag(sc.id)
                .help(sc.commands.joined(separator: "\n"))
            }
            .contextMenu(forSelectionType: String.self) { ids in
                Button("Run") { model.runScenario(ids.first) }
            } primaryAction: { ids in
                model.runScenario(ids.first)
            }
            HStack {
                Button {
                    model.runScenario()
                } label: {
                    Label("Run scenario", systemImage: "play.circle")
                }
                .keyboardShortcut(.return, modifiers: .command)
                .disabled(model.selectedScenario == nil)
                .help("Reset the simulator with the setup of the scenario and run its commands (⌘↩, or double-click)")
                Spacer()
            }
            .padding(.horizontal, 8)
            .padding(.bottom, 6)
        }
    }
}

struct SetupPanel: View {
    @Bindable var model: SimModel
    @State private var open = false
    @State private var showParams = false
    @State private var paramsText = ""

    var body: some View {
        DisclosureGroup("Setup", isExpanded: $open) {
            VStack(alignment: .leading, spacing: 6) {
                Text("A scenario sets these values when it starts.").font(.caption).foregroundStyle(.secondary)
                Text("Parameter files (configs/, in this order)").font(.caption).foregroundStyle(.secondary)
                ForEach($model.cfgFiles) { $f in
                    Toggle(f.name, isOn: $f.enabled).toggleStyle(.checkbox)
                }
                Text("Parameters (name=value, one per line)").font(.caption).foregroundStyle(.secondary)
                TextEditor(text: $model.overrides)
                    .font(.system(size: 11, design: .monospaced))
                    .frame(height: 50)
                    .border(Color.secondary.opacity(0.3))
                Picker("Sense", selection: $model.senseMode) {
                    Text("from the files").tag(-1)
                    Text("0 ideal").tag(0)
                    Text("1 table (amp_table of the configs)").tag(1)
                    Text("2 response model (amp_resp of the configs)").tag(2)
                }
                Toggle("Debug log (DBG lines)", isOn: $model.debugLog).toggleStyle(.checkbox)
                Divider()
                Picker("Fine records", selection: $model.fineMode) {
                    Text("off").tag(Int(SIM_FINE_OFF.rawValue))
                    Text("last records (ring)").tag(Int(SIM_FINE_RING.rawValue))
                    Text("time window").tag(Int(SIM_FINE_WINDOW.rawValue))
                }
                .onChange(of: model.fineMode) { model.applyFine() }
                if model.fineMode == Int(SIM_FINE_WINDOW.rawValue) {
                    HStack {
                        TextField("from", value: $model.fineWindowMs0, format: .number).frame(width: 70)
                        Text("to")
                        TextField("to", value: $model.fineWindowMs1, format: .number).frame(width: 70)
                        Text("ms")
                        Button("Apply") { model.applyFine() }
                    }
                    Button("Window = view") { model.fineWindowToView() }
                }
                Picker("Ring size", selection: $model.fineLog2) {
                    Text("1 M records").tag(20)
                    Text("2 M records").tag(21)
                    Text("4 M records").tag(22)
                    Text("8 M records").tag(23)
                }
                Text(String(format: "fine records %llu (%.3f–%.3f ms)", model.fineCount, model.fineFirst / 150_000, model.fineLast / 150_000))
                    .font(.caption).foregroundStyle(.secondary)
                Divider()
                HStack {
                    TextField("simulator folder", text: $model.simDir)
                        .font(.system(size: 10, design: .monospaced))
                    Button("Scan") { model.scanConfigs(); model.scanScenarios() }
                }
                HStack {
                    Button("Reset with this setup") { model.load() }
                        .keyboardShortcut("l", modifiers: [.command, .shift])
                        .help("Reset the simulator with these values and boot the firmware, without commands (⇧⌘L)")
                    Button("Parameters…") {
                        paramsText = model.paramsText()
                        showParams = true
                    }
                    .disabled(model.lib == nil)
                }
                if let e = model.loadError {
                    Text(e).foregroundStyle(.red).font(.caption)
                }
            }
            .padding(.top, 4)
            .frame(maxWidth: .infinity, alignment: .leading)
        }
        .sheet(isPresented: $showParams) {
            VStack(alignment: .leading) {
                Text("Parameters now").font(.headline)
                ScrollView {
                    Text(paramsText).font(.system(size: 11, design: .monospaced)).textSelection(.enabled)
                        .frame(maxWidth: .infinity, alignment: .leading)
                }
                HStack { Spacer(); Button("Close") { showParams = false }.keyboardShortcut(.defaultAction) }
            }
            .padding()
            .frame(width: 720, height: 520)
        }
    }
}

// MARK: cursor values

struct CursorReadout: View {
    let model: SimModel

    private func mA(_ v: Float) -> String { String(format: "%.2f", Double(v) * 1000) }
    private func v2(_ v: Float) -> String { String(format: "%.3f", Double(v)) }

    var body: some View {
        _ = model.redrawToken
        let t = model.cursorT ?? model.simT
        guard let lib = model.lib else { return AnyView(Text("no simulator").foregroundStyle(.secondary)) }
        let fine = lib.withLock { lib.readAt(Int32(SIM_STREAM_FINE.rawValue), t) }
        let per = (model.showCC || model.showIWrap) ? lib.withLock { lib.readAt(Int32(SIM_STREAM_PERIOD.rawValue), t) } : nil
        var adc: [(Int, Int, Double, [Float])] = []
        lib.withLock {
            for p in 0..<3 {
                for s in 0..<2 {
                    if let r = lib.readAt(Int32(SIM_STREAM_ADC.rawValue) + Int32(2 * p + s), t) { adc.append((p, s, r.t, r.fields)) }
                }
            }
        }
        adc.sort { $0.2 > $1.2 }
        let mono = Font.system(size: 10.5, design: .monospaced)
        return AnyView(VStack(alignment: .leading, spacing: 6) {
            HStack {
                Text(model.cursorT == nil ? "Now" : "Cursor").font(.headline)
                Text(String(format: "%.3f µs", t / 150)).font(mono)
                Spacer()
                Button("Copy") {
                    NSPasteboard.general.clearContents()
                    NSPasteboard.general.setString(model.readoutText(), forType: .string)
                }
                .controlSize(.small)
                .help("Copy all values at the cursor as text")
            }
            if let f = fine?.fields {
                Grid(alignment: .trailing, horizontalSpacing: 12, verticalSpacing: 1) {
                    GridRow {
                        Text("").gridColumnAlignment(.leading)
                        ForEach(0..<3, id: \.self) { Text(phaseNames[$0]).foregroundStyle(Color(phaseColors[$0])) }
                    }
                    GridRow {
                        Text("gate")
                        ForEach(0..<3, id: \.self) { p in
                            let hs = f[Int(SIM_FINE_GATE) + 2 * p] > 0.5
                            let ls = f[Int(SIM_FINE_GATE) + 2 * p + 1] > 0.5
                            Text(hs ? "HS" : (ls ? "LS" : "off"))
                        }
                    }
                    GridRow { Text("u V"); ForEach(0..<3, id: \.self) { Text(v2(f[Int(SIM_FINE_U) + $0])) } }
                    GridRow { Text("i mA"); ForEach(0..<3, id: \.self) { Text(mA(f[Int(SIM_FINE_I) + $0])) } }
                    if model.showIW {
                        GridRow { Text("i_w mA"); ForEach(0..<3, id: \.self) { Text(mA(f[Int(SIM_FINE_IW) + $0])) } }
                    }
                    if model.showE {
                        GridRow { Text("e_a mA"); ForEach(0..<3, id: \.self) { Text(mA(f[Int(SIM_FINE_E) + $0])) } }
                    }
                }
                .font(mono)
            }
            else {
                Text("no fine record at this time").font(.caption).foregroundStyle(.secondary)
            }
            if let p = per {
                Grid(alignment: .trailing, horizontalSpacing: 12, verticalSpacing: 1) {
                    GridRow {
                        Text("period").gridColumnAlignment(.leading)
                        Text("A"); Text("B"); Text("C")
                    }
                    GridRow { Text("cc H"); ForEach(0..<3, id: \.self) { Text(String(format: "%.0f", p.fields[Int(SIM_PERIOD_CC_A) + $0])) } }
                    GridRow { Text("cc L"); ForEach(0..<3, id: \.self) { Text(String(format: "%.0f", p.fields[Int(SIM_PERIOD_CC_B) + $0])) } }
                    GridRow { Text("i wrap mA"); ForEach(0..<3, id: \.self) { Text(mA(p.fields[Int(SIM_PERIOD_I) + $0])) } }
                }
                .font(mono)
            }
            if !adc.isEmpty {
                Text("ADC samples at or before the cursor (mA)").font(.caption).foregroundStyle(.secondary)
                Grid(alignment: .trailing, horizontalSpacing: 8, verticalSpacing: 1) {
                    GridRow {
                        Text("").gridColumnAlignment(.leading)
                        Text("Δt µs"); Text("i_true"); Text("i_est"); Text("err")
                    }
                    ForEach(adc, id: \.2) { a in
                        GridRow {
                            Text("\(phaseNames[a.0])\(a.1)").foregroundStyle(Color(phaseColors[a.0]))
                            Text(String(format: "%.2f", (a.2 - t) / 150))
                            Text(mA(a.3[Int(SIM_ADC_I_TRUE)]))
                            Text(mA(a.3[Int(SIM_ADC_I_EST)]))
                            Text(mA(a.3[Int(SIM_ADC_I_ERR)]))
                        }
                    }
                }
                .font(.system(size: 10, design: .monospaced))
                Text("err = i_est − i_true. Copy gives code, v, e_true, u.").font(.caption2).foregroundStyle(.secondary)
            }
        })
    }
}
