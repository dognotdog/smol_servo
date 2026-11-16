import AppKit
import CSimAPI
import SwiftUI

enum SeriesStyle {
    case line
    case step
    case points(sample: Int)
    // a filled band between the column min. and max.
    case band
}

struct SeriesDef {
    let stream: Int32
    let field: Int32
    let scale: Double
    let offset: Double
    let color: NSColor
    let name: String
    let style: SeriesStyle
    var dashed = false
    // a dash pattern instead of the default (dashed), and its phase
    var dashPattern: [CGFloat]? = nil
    var dashPhase: CGFloat = 0
    var lineWidth: CGFloat = 1.2
    // dots at the knots of a line, when they are far apart
    var knots = true
    // not a stream: the amplifier error curve of this phase (sim_api amp_curve)
    var ampPhase: Int? = nil
    // with ampPhase: the ±1 sd band of a sample (sim_api amp_band), not the curve
    var ampBand = false
}

struct LaneDef {
    // the key of the lane (collapsed lanes)
    let id: String
    let title: String
    let unit: String
    let series: [SeriesDef]
    var digital = false
    var weight: CGFloat = 1
    // labels of the digital rows, top first
    var rowLabels: [String] = []
    // the y range only from the point series (if they have values in the view)
    var yFromPoints = false
}

let phaseColors: [NSColor] = [.systemRed, .systemGreen, .systemBlue]
let phaseNames = ["A", "B", "C"]

private let sFine = Int32(SIM_STREAM_FINE.rawValue)
private let sPeriod = Int32(SIM_STREAM_PERIOD.rawValue)
private func sAdc(_ p: Int, _ s: Int) -> Int32 { Int32(SIM_STREAM_ADC.rawValue) + Int32(2 * p + s) }

extension SimModel {
    var lanes: [LaneDef] {
        var out: [LaneDef] = []
        let adcChoice = AdcFieldChoice.all.first { $0.id == adcField } ?? AdcFieldChoice.all[0]
        if showU {
            out.append(LaneDef(id: "u", title: "u terminal", unit: "V", series: (0..<3).map {
                SeriesDef(stream: sFine, field: Int32(SIM_FINE_U + $0), scale: 1, offset: 0, color: phaseColors[$0], name: "u_\(phaseNames[$0].lowercased())", style: .line)
            }, weight: 1.2))
        }
        if showI {
            var s: [SeriesDef] = (0..<3).map {
                SeriesDef(stream: sFine, field: Int32(SIM_FINE_I + $0), scale: 1000, offset: 0, color: phaseColors[$0], name: "i_\(phaseNames[$0].lowercased())", style: .line)
            }
            if adcOnCurrent {
                for p in 0..<3 {
                    for k in 0..<2 {
                        s.append(SeriesDef(stream: sAdc(p, k), field: Int32(SIM_ADC_I_TRUE), scale: 1000, offset: 0, color: phaseColors[p], name: k == 0 ? "hold \(phaseNames[p])" : "", style: .points(sample: k)))
                    }
                }
            }
            out.append(LaneDef(id: "i", title: "i terminal" + (adcOnCurrent ? " + ADC holds (○ s0, □ s1)" : ""), unit: "mA", series: s, weight: 1.5))
        }
        if showIW {
            let wc: [NSColor] = [.systemOrange, .systemPurple, .systemBrown]
            out.append(LaneDef(id: "iw", title: "i winding", unit: "mA", series: (0..<3).map {
                SeriesDef(stream: sFine, field: Int32(SIM_FINE_IW + $0), scale: 1000, offset: 0, color: wc[$0], name: "w\($0)", style: .line)
            }))
        }
        if showE {
            out.append(LaneDef(id: "e", title: "amplifier error now (table)", unit: "mA", series: (0..<3).map {
                SeriesDef(stream: sFine, field: Int32(SIM_FINE_E + $0), scale: 1000, offset: 0, color: phaseColors[$0], name: "e_\(phaseNames[$0].lowercased())", style: .line, ampPhase: $0)
            }, weight: 0.8))
        }
        if showGates {
            var s: [SeriesDef] = []
            var labels: [String] = []
            if gatesOverlay {
                // two rows (hs, ls), the three phases on top of each other: dashed with shifted dashes and a small offset
                for p in 0..<3 {
                    for j in 0..<2 {
                        let row = 1 - j
                        s.append(SeriesDef(stream: sFine, field: Int32(SIM_FINE_GATE + 2 * p + j), scale: 0.6, offset: Double(row) + 0.12 + 0.1 * Double(p),
                                           color: phaseColors[p], name: j == 0 ? phaseNames[p] : "", style: .step,
                                           dashPattern: [5, 10], dashPhase: CGFloat(5 * p), lineWidth: 1.6))
                    }
                }
                labels = ["hs", "ls"]
            } else {
                for p in 0..<3 {
                    for (j, nm) in ["hs", "ls"].enumerated() {
                        let row = 5 - (2 * p + j)
                        s.append(SeriesDef(stream: sFine, field: Int32(SIM_FINE_GATE + 2 * p + j), scale: 0.7, offset: Double(row) + 0.15, color: phaseColors[p], name: "", style: .step))
                        labels.append("\(nm) \(phaseNames[p])")
                    }
                }
            }
            out.append(LaneDef(id: "gates", title: gatesOverlay ? "gates (A, B, C overlaid)" : "gates", unit: "", series: s, digital: true, weight: gatesOverlay ? 0.6 : 1.1, rowLabels: labels))
        }
        if showADC {
            var s: [SeriesDef] = []
            // the ±1 sd band of a sample around the error line, under the lines
            if adcBand && adcChoice.id == Int32(SIM_ADC_I_ERR) {
                for p in 0..<3 {
                    s.append(SeriesDef(stream: sFine, field: 0, scale: adcChoice.scale, offset: 0, color: phaseColors[p].withAlphaComponent(0.13), name: "", style: .band, ampPhase: p, ampBand: true))
                }
            }
            // the actual (continuous) value as a line under the samples, or the held samples when there is no continuous value
            for p in 0..<3 {
                if let ff = adcChoice.fineField {
                    s.append(SeriesDef(stream: sFine, field: ff + Int32(p), scale: adcChoice.scale, offset: 0, color: phaseColors[p].withAlphaComponent(0.55), name: "", style: .line, lineWidth: 1, knots: false,
                                       ampPhase: ff == Int32(SIM_FINE_E) ? p : nil))
                }
                else {
                    for k in 0..<2 {
                        s.append(SeriesDef(stream: sAdc(p, k), field: adcChoice.id, scale: adcChoice.scale, offset: 0, color: phaseColors[p].withAlphaComponent(0.55), name: "", style: .step, dashed: k == 1, lineWidth: 1))
                    }
                }
            }
            for p in 0..<3 {
                for k in 0..<2 {
                    s.append(SeriesDef(stream: sAdc(p, k), field: adcChoice.id, scale: adcChoice.scale, offset: 0, color: phaseColors[p], name: k == 0 ? phaseNames[p] : "", style: .points(sample: k)))
                }
            }
            let bandText = (adcBand && adcChoice.id == Int32(SIM_ADC_I_ERR)) ? ", band: ±1 sd" : ""
            out.append(LaneDef(id: "adc", title: "ADC \(adcChoice.name) (○ sample 0, □ sample 1, line: \(adcChoice.lineName)\(bandText))", unit: adcChoice.unit, series: s, weight: 1.2, yFromPoints: adcFitSamples))
        }
        if showCC {
            var s: [SeriesDef] = (0..<3).map {
                SeriesDef(stream: sPeriod, field: Int32(SIM_PERIOD_CC_A + $0), scale: 1, offset: 0, color: phaseColors[$0], name: "cc_a \(phaseNames[$0])", style: .step)
            }
            s += (0..<3).map {
                SeriesDef(stream: sPeriod, field: Int32(SIM_PERIOD_CC_B + $0), scale: 1, offset: 0, color: phaseColors[$0].withAlphaComponent(0.6), name: "cc_b \(phaseNames[$0])", style: .step, dashed: true)
            }
            out.append(LaneDef(id: "cc", title: "PWM cc per period (solid A: H, dashed B: L)", unit: "cc", series: s, weight: 0.9))
        }
        if showIWrap {
            out.append(LaneDef(id: "iwrap", title: "i terminal at the wrap (per period)", unit: "mA", series: (0..<3).map {
                SeriesDef(stream: sPeriod, field: Int32(SIM_PERIOD_I + $0), scale: 1000, offset: 0, color: phaseColors[$0], name: "i_\(phaseNames[$0].lowercased())", style: .step)
            }))
        }
        return out
    }
}

/// Plot of all lanes with a shared time axis. Drag: pan. Scroll or pinch: zoom. Click: cursor. Option-drag: zoom to the selection.
final class PlotNSView: NSView {
    weak var model: SimModel?
    private let buffers = QueryBuffers()
    private var dragStart: NSPoint?
    private var dragT0: Double = 0
    private var dragT1: Double = 0
    private var dragMoved = false
    private var selecting = false
    private var selX: (CGFloat, CGFloat)?
    private var tracking: NSTrackingArea?

    private let leftMargin: CGFloat = 70
    private let rightMargin: CGFloat = 10
    private let topMargin: CGFloat = 4
    private let axisHeight: CGFloat = 24
    private let collapsedHeight: CGFloat = 18
    // the title of each lane (click: collapse or expand the lane)
    private var titleHits: [(NSRect, String)] = []

    override var isFlipped: Bool { true }
    override var acceptsFirstResponder: Bool { true }

    var plotRect: NSRect {
        NSRect(x: leftMargin, y: topMargin, width: max(10, bounds.width - leftMargin - rightMargin), height: max(10, bounds.height - topMargin - axisHeight))
    }

    override func updateTrackingAreas() {
        super.updateTrackingAreas()
        if let t = tracking { removeTrackingArea(t) }
        let t = NSTrackingArea(rect: bounds, options: [.mouseMoved, .mouseEnteredAndExited, .activeInKeyWindow, .inVisibleRect], owner: self)
        addTrackingArea(t)
        tracking = t
    }

    private func tAt(_ x: CGFloat) -> Double {
        guard let m = model else { return 0 }
        let r = plotRect
        return m.viewT0 + Double((x - r.minX) / r.width) * (m.viewT1 - m.viewT0)
    }

    private func xAt(_ t: Double, _ t0: Double, _ t1: Double, _ r: NSRect) -> CGFloat {
        r.minX + CGFloat((t - t0) / (t1 - t0)) * r.width
    }

    // MARK: draw

    override func draw(_ dirtyRect: NSRect) {
        guard let ctx = NSGraphicsContext.current?.cgContext else { return }
        NSColor.textBackgroundColor.setFill()
        bounds.fill()
        guard let m = model else { return }
        let t0 = m.viewT0
        let t1 = max(m.viewT1, t0 + 1)
        let pr = plotRect
        let lanes = m.lanes
        if lanes.isEmpty { return }
        let gap: CGFloat = 6
        let collapsed = m.collapsedLanes
        let open = lanes.filter { !collapsed.contains($0.id) }
        let totalW = max(0.01, open.reduce(0) { $0 + $1.weight })
        let avail = max(0, pr.height - gap * CGFloat(lanes.count - 1) - collapsedHeight * CGFloat(lanes.count - open.count))
        titleHits = []
        let ncol = max(2, Int(pr.width))

        // fine recording window
        if m.fineMode == Int(SIM_FINE_WINDOW.rawValue) {
            let a = xAt(m.fineWindowMs0 * 150_000, t0, t1, pr)
            let b = xAt(m.fineWindowMs1 * 150_000, t0, t1, pr)
            let rr = NSRect(x: max(pr.minX, a), y: pr.minY, width: max(0, min(pr.maxX, b) - max(pr.minX, a)), height: pr.height)
            NSColor.systemYellow.withAlphaComponent(0.07).setFill()
            rr.fill()
        }

        var y = pr.minY
        let lib = m.lib
        for lane in lanes {
            let isCollapsed = collapsed.contains(lane.id)
            let h = isCollapsed ? collapsedHeight : avail * lane.weight / totalW
            let lr = NSRect(x: pr.minX, y: y, width: pr.width, height: h)
            drawLane(ctx, lane, lr, t0, t1, ncol, isCollapsed ? nil : lib, collapsed: isCollapsed)
            y += h + gap
        }
        drawTimeAxis(ctx, pr, t0, t1)

        // now line, cursor, hover, selection
        if lib != nil {
            let xn = xAt(m.simT, t0, t1, pr)
            if xn >= pr.minX && xn <= pr.maxX {
                ctx.setStrokeColor(NSColor.systemOrange.cgColor)
                ctx.setLineWidth(1.5)
                ctx.setLineDash(phase: 0, lengths: [4, 3])
                ctx.strokeLineSegments(between: [CGPoint(x: xn, y: pr.minY), CGPoint(x: xn, y: pr.maxY)])
                ctx.setLineDash(phase: 0, lengths: [])
            }
        }
        if let c = m.cursorT {
            let xc = xAt(c, t0, t1, pr)
            if xc >= pr.minX && xc <= pr.maxX {
                ctx.setStrokeColor(NSColor.labelColor.cgColor)
                ctx.setLineWidth(1)
                ctx.strokeLineSegments(between: [CGPoint(x: xc, y: pr.minY), CGPoint(x: xc, y: pr.maxY)])
            }
        }
        if let ht = m.hoverT {
            let xh = xAt(ht, t0, t1, pr)
            ctx.setStrokeColor(NSColor.secondaryLabelColor.withAlphaComponent(0.4).cgColor)
            ctx.setLineWidth(1)
            ctx.strokeLineSegments(between: [CGPoint(x: xh, y: pr.minY), CGPoint(x: xh, y: pr.maxY)])
            let s = formatTime(ht) + (m.cursorT.map { "   Δ " + formatDelta(ht - $0) } ?? "")
            drawText(s, at: NSPoint(x: pr.maxX - 4, y: pr.minY + 2), size: 11, color: .secondaryLabelColor, alignRight: true, bg: true)
        }
        if let (a, b) = selX {
            NSColor.selectedContentBackgroundColor.withAlphaComponent(0.2).setFill()
            NSRect(x: min(a, b), y: pr.minY, width: abs(b - a), height: pr.height).fill()
        }
    }

    private func drawLane(_ ctx: CGContext, _ lane: LaneDef, _ lr: NSRect, _ t0: Double, _ t1: Double, _ ncol: Int, _ lib: SimLibrary?, collapsed: Bool) {
        // frame
        NSColor.controlBackgroundColor.setFill()
        lr.fill()
        NSColor.separatorColor.setStroke()
        NSBezierPath(rect: lr.insetBy(dx: 0.5, dy: 0.5)).stroke()
        if collapsed {
            drawLaneTitle(lane, lr, collapsed: true)
            return
        }

        var results: [QueryResult] = []
        if let lib {
            lib.withLock {
                for s in lane.series {
                    if let ap = s.ampPhase {
                        results.append(s.ampBand ? buffers.ampBand(lib, phase: ap, t0: t0, t1: t1, ncol: ncol) : buffers.ampCurve(lib, phase: ap, t0: t0, t1: t1, ncol: ncol))
                    } else {
                        results.append(buffers.query(lib, stream: s.stream, field: s.field, t0: t0, t1: t1, ncol: ncol, maxPts: 2 * ncol))
                    }
                }
            }
        }
        // y range
        var lo = Double.infinity, hi = -Double.infinity
        if lane.digital {
            lo = 0
            hi = Double(lane.rowLabels.count)
        }
        else {
            var pairs = Array(zip(lane.series, results))
            if lane.yFromPoints {
                let pts = pairs.filter { s, r in
                    guard case .points = s.style else { return false }
                    if case .points(let tt, _) = r { return tt.contains { $0 >= t0 && $0 <= t1 } }
                    if case .columns(let mn, _) = r { return mn.contains { $0.isFinite } }
                    return false
                }
                if !pts.isEmpty { pairs = pts }
            }
            for (s, r) in pairs {
                switch r {
                case .none: break
                case .points(let tt, let v):
                    for (i, x) in v.enumerated() where tt[i] >= t0 && tt[i] <= t1 && x.isFinite {
                        let d = Double(x) * s.scale + s.offset
                        lo = min(lo, d); hi = max(hi, d)
                    }
                    if lo > hi, let f = v.first, f.isFinite {
                        // a held value (step) from before the range
                        let d = Double(f) * s.scale + s.offset
                        lo = min(lo, d); hi = max(hi, d)
                    }
                case .columns(let mn, let mx):
                    for i in 0..<mn.count where mn[i].isFinite {
                        lo = min(lo, Double(mn[i]) * s.scale + s.offset)
                        hi = max(hi, Double(mx[i]) * s.scale + s.offset)
                    }
                }
            }
            if !lo.isFinite || !hi.isFinite { lo = -1; hi = 1 }
            if hi - lo < 1e-9 { lo -= 1; hi += 1 }
            let pad = (hi - lo) * 0.08
            lo -= pad
            hi += pad
        }
        let yOf: (Double) -> CGFloat = { v in lr.maxY - CGFloat((v - lo) / (hi - lo)) * lr.height }

        // grid and labels
        if lane.digital {
            for (i, l) in lane.rowLabels.enumerated() {
                let row = Double(lane.rowLabels.count - 1 - i)
                drawText(l, at: NSPoint(x: lr.minX - 4, y: yOf(row + 0.5) - 7), size: 9, color: .secondaryLabelColor, alignRight: true)
                ctx.setStrokeColor(NSColor.separatorColor.withAlphaComponent(0.4).cgColor)
                ctx.setLineWidth(0.5)
                ctx.strokeLineSegments(between: [CGPoint(x: lr.minX, y: yOf(row)), CGPoint(x: lr.maxX, y: yOf(row))])
            }
        }
        else {
            let ticks = niceTicks(lo, hi, maxTicks: max(3, Int(lr.height / 22)))
            for v in ticks {
                let yy = yOf(v)
                ctx.setStrokeColor((abs(v) < 1e-12 ? NSColor.secondaryLabelColor.withAlphaComponent(0.6) : NSColor.separatorColor.withAlphaComponent(0.35)).cgColor)
                ctx.setLineWidth(0.5)
                ctx.strokeLineSegments(between: [CGPoint(x: lr.minX, y: yy), CGPoint(x: lr.maxX, y: yy)])
                drawText(formatValue(v, step: ticks.count > 1 ? ticks[1] - ticks[0] : 1), at: NSPoint(x: lr.minX - 4, y: yy - 7), size: 9, color: .secondaryLabelColor, alignRight: true)
            }
        }

        // series
        ctx.saveGState()
        ctx.clip(to: lr)
        for (s, r) in zip(lane.series, results) {
            ctx.setStrokeColor(s.color.cgColor)
            ctx.setFillColor(s.color.cgColor)
            ctx.setLineWidth(s.lineWidth)
            if let pat = s.dashPattern {
                ctx.setLineDash(phase: s.dashPhase, lengths: pat)
            } else {
                ctx.setLineDash(phase: 0, lengths: s.dashed ? [5, 3] : [])
            }
            switch r {
            case .none:
                break
            case .points(let tt, let v):
                drawPoints(ctx, s, tt, v, t0, t1, lr, yOf)
            case .columns(let mn, let mx):
                drawColumns(ctx, s, mn, mx, lr, yOf)
            }
        }
        ctx.setLineDash(phase: 0, lengths: [])
        ctx.restoreGState()

        drawLaneTitle(lane, lr, collapsed: false)
    }

    /// The title with ▸ (collapsed) or ▾, and the legend
    private func drawLaneTitle(_ lane: LaneDef, _ lr: NSRect, collapsed: Bool) {
        var x = lr.minX + 4
        let title = (collapsed ? "▸ " : "▾ ") + (lane.unit.isEmpty ? lane.title : "\(lane.title) [\(lane.unit)]")
        let w = drawText(title, at: NSPoint(x: x, y: lr.minY + 2), size: 10, color: collapsed ? .secondaryLabelColor : .labelColor, bold: true, bg: true)
        titleHits.append((NSRect(x: lr.minX, y: lr.minY, width: w + 8, height: 16), lane.id))
        x += w + 10
        for s in lane.series where !s.name.isEmpty {
            x += drawText(s.name, at: NSPoint(x: x, y: lr.minY + 2), size: 10, color: s.color, bg: true) + 8
        }
    }

    private func drawPoints(_ ctx: CGContext, _ s: SeriesDef, _ tt: [Double], _ v: [Float], _ t0: Double, _ t1: Double, _ lr: NSRect, _ yOf: (Double) -> CGFloat) {
        let n = tt.count
        if n == 0 { return }
        switch s.style {
        case .band:
            break
        case .points(let sample):
            for i in 0..<n where v[i].isFinite {
                let x = xAt(tt[i], t0, t1, lr)
                let y = yOf(Double(v[i]) * s.scale + s.offset)
                let r = CGRect(x: x - 3, y: y - 3, width: 6, height: 6)
                if sample == 0 { ctx.strokeEllipse(in: r) } else { ctx.stroke(r) }
            }
        case .line, .step:
            let path = CGMutablePath()
            var started = false
            var px: CGFloat = 0
            var py: CGFloat = 0
            for i in 0..<n {
                guard v[i].isFinite else { started = false; continue }
                let x = xAt(tt[i], t0, t1, lr)
                let y = yOf(Double(v[i]) * s.scale + s.offset)
                if !started {
                    path.move(to: CGPoint(x: x, y: y))
                    started = true
                }
                else if case .step = s.style {
                    path.addLine(to: CGPoint(x: x, y: py))
                    path.addLine(to: CGPoint(x: x, y: y))
                }
                else {
                    path.addLine(to: CGPoint(x: x, y: y))
                }
                px = x
                py = y
            }
            if case .step = s.style, started, let m = model {
                // the last value holds to the simulated time now
                let xn = min(lr.maxX, xAt(m.simT, t0, t1, lr))
                if xn > px { path.addLine(to: CGPoint(x: xn, y: py)) }
            }
            ctx.addPath(path)
            ctx.strokePath()
            // knots, when they are far apart
            if case .line = s.style, s.knots, n > 1, lr.width / CGFloat(n) > 8 {
                for i in 0..<n where v[i].isFinite {
                    let x = xAt(tt[i], t0, t1, lr)
                    let y = yOf(Double(v[i]) * s.scale + s.offset)
                    ctx.fillEllipse(in: CGRect(x: x - 1.5, y: y - 1.5, width: 3, height: 3))
                }
            }
        }
    }

    private func drawColumns(_ ctx: CGContext, _ s: SeriesDef, _ mn: [Float], _ mx: [Float], _ lr: NSRect, _ yOf: (Double) -> CGFloat) {
        let path = CGMutablePath()
        var started = false
        let dx = lr.width / CGFloat(mn.count)
        if case .band = s.style {
            // one filled rectangle per column
            for i in 0..<mn.count where mn[i].isFinite {
                let y0 = yOf(Double(mn[i]) * s.scale + s.offset)
                let y1 = yOf(Double(mx[i]) * s.scale + s.offset)
                ctx.fill(CGRect(x: lr.minX + CGFloat(i) * dx, y: min(y0, y1), width: dx + 0.5, height: max(1, abs(y1 - y0))))
            }
            return
        }
        var isPoints = false
        if case .points = s.style { isPoints = true }
        for i in 0..<mn.count {
            guard mn[i].isFinite else {
                // a gap: a line stops, a step holds its value
                if case .line = s.style { started = false }
                continue
            }
            let x = lr.minX + (CGFloat(i) + 0.5) * dx
            let y0 = yOf(Double(mn[i]) * s.scale + s.offset)
            let y1 = yOf(Double(mx[i]) * s.scale + s.offset)
            if isPoints {
                path.move(to: CGPoint(x: x, y: y0 + 1))
                path.addLine(to: CGPoint(x: x, y: y1 - 1))
                continue
            }
            if !started {
                path.move(to: CGPoint(x: x, y: y0))
                started = true
            }
            else {
                path.addLine(to: CGPoint(x: x, y: y0))
            }
            path.addLine(to: CGPoint(x: x, y: y1))
        }
        ctx.setLineWidth(isPoints ? 2 : 1)
        ctx.addPath(path)
        ctx.strokePath()
    }

    private func drawTimeAxis(_ ctx: CGContext, _ pr: NSRect, _ t0: Double, _ t1: Double) {
        let ms0 = t0 / 150_000
        let ms1 = t1 / 150_000
        let ticks = niceTicks(ms0, ms1, maxTicks: max(2, Int(pr.width / 90)))
        let step = ticks.count > 1 ? ticks[1] - ticks[0] : (ms1 - ms0)
        let dec = max(0, Int(-floor(log10(step))))
        let spanText = "span " + formatDelta(t1 - t0)
        let spanW = (spanText as NSString).size(withAttributes: [.font: NSFont.systemFont(ofSize: 10)]).width
        for v in ticks {
            let x = xAt(v * 150_000, t0, t1, pr)
            ctx.setStrokeColor(NSColor.separatorColor.withAlphaComponent(0.3).cgColor)
            ctx.setLineWidth(0.5)
            ctx.strokeLineSegments(between: [CGPoint(x: x, y: pr.minY), CGPoint(x: x, y: pr.maxY + 4)])
            // no tick label under the span text
            if x + 30 > pr.maxX - 4 - spanW { continue }
            drawText(String(format: "%.\(dec)f", v), at: NSPoint(x: x - 40, y: pr.maxY + 5), size: 10, color: .secondaryLabelColor, width: 80)
        }
        drawText("ms", at: NSPoint(x: 4, y: pr.maxY + 5), size: 10, color: .secondaryLabelColor)
        drawText(spanText, at: NSPoint(x: pr.maxX - 4, y: pr.maxY + 5), size: 10, color: .tertiaryLabelColor, alignRight: true)
    }

    @discardableResult
    private func drawText(_ s: String, at p: NSPoint, size: CGFloat, color: NSColor, bold: Bool = false, alignRight: Bool = false, width: CGFloat? = nil, bg: Bool = false) -> CGFloat {
        let font = bold ? NSFont.boldSystemFont(ofSize: size) : NSFont.monospacedDigitSystemFont(ofSize: size, weight: .regular)
        var attrs: [NSAttributedString.Key: Any] = [.font: font, .foregroundColor: color]
        if let width {
            let ps = NSMutableParagraphStyle()
            ps.alignment = .center
            attrs[.paragraphStyle] = ps
            (s as NSString).draw(in: NSRect(x: p.x, y: p.y, width: width, height: size + 4), withAttributes: attrs)
            return width
        }
        let sz = (s as NSString).size(withAttributes: attrs)
        let x = alignRight ? p.x - sz.width : p.x
        if bg {
            NSColor.controlBackgroundColor.withAlphaComponent(0.8).setFill()
            NSRect(x: x - 2, y: p.y, width: sz.width + 4, height: sz.height).fill()
        }
        (s as NSString).draw(at: NSPoint(x: x, y: p.y), withAttributes: attrs)
        return sz.width
    }

    // MARK: mouse

    override func mouseDown(with event: NSEvent) {
        window?.makeFirstResponder(self)
        guard let m = model else { return }
        let p = convert(event.locationInWindow, from: nil)
        dragStart = p
        dragT0 = m.viewT0
        dragT1 = m.viewT1
        dragMoved = false
        selecting = event.modifierFlags.contains(.option)
        selX = nil
    }

    override func mouseDragged(with event: NSEvent) {
        guard let m = model, let s = dragStart else { return }
        let p = convert(event.locationInWindow, from: nil)
        if abs(p.x - s.x) > 3 { dragMoved = true }
        guard dragMoved else { return }
        if selecting {
            selX = (s.x, p.x)
            needsDisplay = true
            return
        }
        let dt = Double(p.x - s.x) / Double(plotRect.width) * (dragT1 - dragT0)
        m.viewT0 = dragT0 - dt
        m.viewT1 = dragT1 - dt
        m.follow = false
    }

    override func mouseUp(with event: NSEvent) {
        guard let m = model else { return }
        let p = convert(event.locationInWindow, from: nil)
        if !dragMoved {
            if let hit = titleHits.first(where: { $0.0.contains(p) }) {
                if m.collapsedLanes.contains(hit.1) { m.collapsedLanes.remove(hit.1) } else { m.collapsedLanes.insert(hit.1) }
            }
            else if plotRect.contains(p) { m.cursorT = tAt(p.x) }
        }
        else if selecting, let (a, b) = selX, abs(b - a) > 4 {
            let ta = tAt(min(a, b))
            let tb = tAt(max(a, b))
            m.viewT0 = ta
            m.viewT1 = tb
            m.follow = false
        }
        selX = nil
        dragStart = nil
        needsDisplay = true
    }

    override func scrollWheel(with event: NSEvent) {
        guard let m = model else { return }
        let p = convert(event.locationInWindow, from: nil)
        let t = tAt(p.x)
        let span = m.viewT1 - m.viewT0
        if event.hasPreciseScrollingDeltas {
            // trackpad: horizontal pan, vertical zoom
            if abs(event.scrollingDeltaX) > abs(event.scrollingDeltaY) {
                m.pan(by: -Double(event.scrollingDeltaX) / Double(plotRect.width) * span)
            }
            else if event.scrollingDeltaY != 0 {
                m.zoom(factor: exp(Double(event.scrollingDeltaY) * 0.01), around: t)
            }
        }
        else if event.modifierFlags.contains(.shift) {
            m.pan(by: -Double(event.deltaY + event.deltaX) * 0.05 * span)
        }
        else if event.deltaY != 0 {
            m.zoom(factor: pow(1.2, Double(event.deltaY)), around: t)
        }
    }

    override func magnify(with event: NSEvent) {
        guard let m = model else { return }
        let p = convert(event.locationInWindow, from: nil)
        m.zoom(factor: 1.0 / (1.0 + Double(event.magnification)), around: tAt(p.x))
    }

    override func mouseMoved(with event: NSEvent) {
        let p = convert(event.locationInWindow, from: nil)
        model?.hoverT = plotRect.contains(p) ? tAt(p.x) : nil
    }

    override func mouseExited(with event: NSEvent) {
        model?.hoverT = nil
    }

    override func keyDown(with event: NSEvent) {
        guard let m = model else { return super.keyDown(with: event) }
        switch event.charactersIgnoringModifiers {
        case "+", "=": m.zoom(factor: 0.5, around: m.cursorT ?? (m.viewT0 + m.viewT1) / 2)
        case "-": m.zoom(factor: 2, around: m.cursorT ?? (m.viewT0 + m.viewT1) / 2)
        default: super.keyDown(with: event)
        }
    }
}

// MARK: formatting

func niceTicks(_ lo: Double, _ hi: Double, maxTicks: Int) -> [Double] {
    guard hi > lo, maxTicks > 0 else { return [lo] }
    let raw = (hi - lo) / Double(maxTicks)
    let mag = pow(10, floor(log10(raw)))
    let norm = raw / mag
    let step = (norm <= 1 ? 1 : norm <= 2 ? 2 : norm <= 5 ? 5 : 10) * mag
    var out: [Double] = []
    var v = ceil(lo / step) * step
    while v <= hi + step * 1e-9 && out.count < 100 {
        out.append(abs(v) < step * 1e-9 ? 0 : v)
        v += step
    }
    return out
}

func formatValue(_ v: Double, step: Double) -> String {
    let dec = max(0, min(6, Int(-floor(log10(max(abs(step), 1e-12))))))
    return String(format: "%.\(dec)f", v)
}

func formatTime(_ clocks: Double) -> String {
    String(format: "%.4f µs", clocks / 150)
}

func formatDelta(_ clocks: Double) -> String {
    let a = abs(clocks)
    if a < 150 { return String(format: "%.1f clk (%.1f ns)", clocks, clocks / 0.15) }
    if a < 150_000 { return String(format: "%.3f µs", clocks / 150) }
    if a < 150_000_000 { return String(format: "%.4f ms", clocks / 150_000) }
    return String(format: "%.4f s", clocks / 150e6)
}

struct PlotView: NSViewRepresentable {
    let model: SimModel

    func makeNSView(context: Context) -> PlotNSView {
        let v = PlotNSView()
        v.model = model
        return v
    }

    func updateNSView(_ v: PlotNSView, context: Context) {
        // the observed values: a change redraws the plot
        _ = model.viewT0
        _ = model.viewT1
        _ = model.cursorT
        _ = model.hoverT
        _ = model.redrawToken
        _ = model.lanes.count
        _ = model.adcField
        _ = model.adcFitSamples
        _ = model.adcBand
        _ = model.gatesOverlay
        _ = model.collapsedLanes
        _ = model.sessionID
        _ = model.fineMode
        v.model = model
        v.needsDisplay = true
    }
}
