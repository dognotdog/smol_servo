import AppKit
import SwiftUI

/// Text view of the log. Double-click on a line: the cursor goes to the time of the line.
final class LogTextView: NSTextView {
    var onTime: ((Double) -> Void)?

    override func mouseDown(with event: NSEvent) {
        super.mouseDown(with: event)
        guard event.clickCount == 2 else { return }
        let p = convert(event.locationInWindow, from: nil)
        let idx = characterIndexForInsertion(at: p)
        let ns = string as NSString
        guard idx <= ns.length else { return }
        let line = ns.substring(with: ns.lineRange(for: NSRange(location: min(idx, max(0, ns.length - 1)), length: 0)))
        // the first number with a decimal point is the time in s ("INF 0.409300 ...", "@0.409300 ...")
        if let r = line.range(of: #"[0-9]+\.[0-9]+"#, options: .regularExpression), let s = Double(line[r]) {
            onTime?(s * 150e6)
        }
    }
}

struct LogView: NSViewRepresentable {
    let model: SimModel

    final class Coordinator {
        var shown = 0
        var session = -1
        var filter = ""
    }

    func makeCoordinator() -> Coordinator { Coordinator() }

    func makeNSView(context: Context) -> NSScrollView {
        let scroll = NSScrollView()
        scroll.hasVerticalScroller = true
        scroll.hasHorizontalScroller = true
        scroll.autohidesScrollers = true
        let tv = LogTextView()
        tv.isEditable = false
        tv.isSelectable = true
        tv.isRichText = true
        tv.usesFindBar = true
        tv.isIncrementalSearchingEnabled = true
        tv.font = NSFont.monospacedSystemFont(ofSize: 11, weight: .regular)
        tv.textContainerInset = NSSize(width: 4, height: 4)
        tv.isHorizontallyResizable = true
        tv.isVerticallyResizable = true
        tv.autoresizingMask = [.width]
        tv.textContainer?.widthTracksTextView = false
        tv.textContainer?.containerSize = NSSize(width: CGFloat.greatestFiniteMagnitude, height: CGFloat.greatestFiniteMagnitude)
        tv.maxSize = NSSize(width: CGFloat.greatestFiniteMagnitude, height: CGFloat.greatestFiniteMagnitude)
        tv.onTime = { [weak model] t in
            MainActor.assumeIsolated {
                model?.cursorT = t
                model?.centerOnCursor()
            }
        }
        scroll.documentView = tv
        return scroll
    }

    func updateNSView(_ scroll: NSScrollView, context: Context) {
        _ = model.logVersion
        guard let tv = scroll.documentView as? LogTextView, let storage = tv.textStorage else { return }
        let c = context.coordinator
        let lines = model.logStore.lines
        let filter = model.logFilter.trimmingCharacters(in: .whitespaces)
        if c.session != model.sessionID || c.shown > lines.count || c.filter != filter {
            storage.setAttributedString(NSAttributedString())
            c.shown = 0
            c.session = model.sessionID
            c.filter = filter
        }
        if c.shown == lines.count { return }
        let atBottom = scroll.verticalScroller.map { $0.floatValue > 0.98 || $0.isHidden } ?? true
        let font = NSFont.monospacedSystemFont(ofSize: 11, weight: .regular)
        let add = NSMutableAttributedString()
        for l in lines[c.shown...] {
            if !filter.isEmpty && l.text.range(of: filter, options: .caseInsensitive) == nil { continue }
            let color: NSColor
            switch l.level {
            case 0: color = .secondaryLabelColor
            case 2: color = .systemOrange
            case 3, 4: color = .systemRed
            case 5: color = .systemBlue
            default: color = .labelColor
            }
            add.append(NSAttributedString(string: l.text + "\n", attributes: [.font: font, .foregroundColor: color]))
        }
        c.shown = lines.count
        storage.beginEditing()
        storage.append(add)
        // keep max. approx. 60000 lines in the view
        if storage.length > 6_000_000 {
            let ns = storage.string as NSString
            let cut = ns.lineRange(for: NSRange(location: storage.length - 4_000_000, length: 0)).location
            storage.deleteCharacters(in: NSRange(location: 0, length: cut))
        }
        storage.endEditing()
        if atBottom { tv.scrollToEndOfDocument(nil) }
    }
}
