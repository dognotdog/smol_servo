import Foundation

/// A scenario file (sim/scenarios/*.scn): a CLI script with "#@key value" lines for the app.
///   #@name, #@about: the text in the list
///   #@config FILE ...: the parameter files in configs/
///   #@set name=value: a parameter (more than one line is possible)
///   #@sense 0|1|2: the sense mode (else from the files)
///   #@lanes u i iw e gates adc cc iwrap: the plot lanes
///   #@adc i_err|i_est|i_true|e_true|code|v|u: the field of the ADC lane
///   #@view_ms CENTER SPAN: the view after the run, ms. A negative CENTER is from the end of the run.
/// The other lines are the commands (as in a CLI script). The app runs them as they are (no added wait_idle).
struct Scenario: Identifiable, Hashable {
    var id: String { file }
    let file: String
    var name: String
    var about = ""
    var config: [String] = []
    var set: [String] = []
    var sense: Int?
    var lanes: Set<String>?
    var adc: String?
    var viewCenterMs: Double?
    var viewSpanMs: Double?
    var commands: [String] = []

    static let laneKeys = ["u", "i", "iw", "e", "gates", "adc", "cc", "iwrap"]

    static func load(_ path: String) -> Scenario? {
        guard let text = try? String(contentsOfFile: path, encoding: .utf8) else { return nil }
        var s = Scenario(file: path, name: ((path as NSString).lastPathComponent as NSString).deletingPathExtension)
        for raw in text.split(separator: "\n", omittingEmptySubsequences: false) {
            let line = raw.trimmingCharacters(in: .whitespaces)
            if line.hasPrefix("#@") {
                let body = line.dropFirst(2)
                let parts = body.split(separator: " ", maxSplits: 1).map(String.init)
                let key = parts.first ?? ""
                let value = parts.count > 1 ? parts[1].trimmingCharacters(in: .whitespaces) : ""
                let words = value.split(separator: " ").map(String.init)
                switch key {
                case "name": s.name = value
                case "about": s.about = value
                case "config": s.config = words
                case "set": s.set.append(value)
                case "sense": s.sense = Int(value)
                case "lanes": s.lanes = Set(words)
                case "adc": s.adc = value
                case "view_ms":
                    if words.count >= 1 { s.viewCenterMs = Double(words[0]) }
                    if words.count >= 2 { s.viewSpanMs = Double(words[1]) }
                default: break
                }
                continue
            }
            if line.isEmpty || line.hasPrefix("#") { continue }
            s.commands.append(line)
        }
        return s
    }

    static func scan(_ dir: String) -> [Scenario] {
        let names = ((try? FileManager.default.contentsOfDirectory(atPath: dir)) ?? []).filter { $0.hasSuffix(".scn") }.sorted()
        return names.compactMap { load((dir as NSString).appendingPathComponent($0)) }
    }

    static func adcFieldID(_ key: String) -> Int32? {
        switch key {
        case "i_err": return AdcFieldChoice.all[0].id
        case "i_est": return AdcFieldChoice.all[1].id
        case "i_true": return AdcFieldChoice.all[2].id
        case "e_true": return AdcFieldChoice.all[3].id
        case "code": return AdcFieldChoice.all[4].id
        case "v": return AdcFieldChoice.all[5].id
        case "u": return AdcFieldChoice.all[6].id
        default: return nil
        }
    }
}
