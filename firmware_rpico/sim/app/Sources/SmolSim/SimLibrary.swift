import CSimAPI
import Foundation

/// One simulator instance: a private copy of libsmol_sim_api.dylib, loaded with dlopen.
/// The simulator is one global C state, thus each new instance loads a new copy of the library (new static data).
final class SimLibrary {
    private var handle: UnsafeMutableRawPointer?
    private let copyURL: URL
    let api: UnsafePointer<sim_api_t>
    private var destroyed = false

    private static var counter = 0

    enum LoadError: LocalizedError {
        case notFound(String)
        case dlopen(String)
        case symbol
        case version(Int32)
        case create(Int32)

        var errorDescription: String? {
            switch self {
            case .notFound(let p): return "The simulator library is not found: \(p)"
            case .dlopen(let m): return "dlopen failed: \(m)"
            case .symbol: return "The library has no sim_api_get"
            case .version(let v): return "API version \(v), the app needs \(SIM_API_VERSION)"
            case .create(let r): return "sim_api create failed (\(r))"
            }
        }
    }

    init(libraryPath: String, config: sim_api_config_t) throws {
        guard FileManager.default.fileExists(atPath: libraryPath) else { throw LoadError.notFound(libraryPath) }
        SimLibrary.counter += 1
        let dir = FileManager.default.temporaryDirectory.appendingPathComponent("SmolSim-\(getpid())", isDirectory: true)
        try? FileManager.default.createDirectory(at: dir, withIntermediateDirectories: true)
        copyURL = dir.appendingPathComponent("libsmol_sim_api_\(SimLibrary.counter).dylib")
        try? FileManager.default.removeItem(at: copyURL)
        try FileManager.default.copyItem(at: URL(fileURLWithPath: libraryPath), to: copyURL)
        guard let h = dlopen(copyURL.path, RTLD_NOW | RTLD_LOCAL) else {
            throw LoadError.dlopen(String(cString: dlerror()))
        }
        handle = h
        guard let sym = dlsym(h, "sim_api_get") else { throw LoadError.symbol }
        typealias GetFn = @convention(c) () -> UnsafePointer<sim_api_t>
        let get = unsafeBitCast(sym, to: GetFn.self)
        api = get()
        if api.pointee.version != SIM_API_VERSION { throw LoadError.version(api.pointee.version) }
        var cfg = config
        let r = api.pointee.create!(&cfg)
        if r != 0 { throw LoadError.create(r) }
    }

    deinit {
        destroy()
    }

    func destroy() {
        if destroyed { return }
        destroyed = true
        api.pointee.destroy!()
        if let h = handle { dlclose(h) }
        handle = nil
        try? FileManager.default.removeItem(at: copyURL)
    }

    // configuration
    @discardableResult func loadParams(_ path: String) -> Int32 { path.withCString { api.pointee.load_params!($0) } }
    @discardableResult func setParam(_ name: String, _ value: String) -> Int32 {
        name.withCString { n in value.withCString { v in api.pointee.set_param!(n, v) } }
    }
    @discardableResult func loadAmpTable(_ path: String) -> Int32 { path.withCString { api.pointee.load_amp_table!($0) } }
    func setLogLevel(_ level: Int32) { api.pointee.set_log_level!(level) }
    func paramsText() -> String {
        var buf = [CChar](repeating: 0, count: 16384)
        let n = api.pointee.params_text!(&buf, Int32(buf.count))
        return n > 0 ? String(cString: buf) : ""
    }
    func start() -> Int32 { api.pointee.start!() }

    // control
    /// Queue commands. run: also start the run (else the first command stops at its first event).
    @discardableResult func command(_ text: String, run: Bool) -> Int32 { text.withCString { api.pointee.command!($0, run ? 1 : 0) } }
    func abortCommand() { api.pointee.abort_command!() }
    func setMode(_ mode: sim_api_mode_t, _ arg: Double = 0) { api.pointee.set_mode!(Int32(mode.rawValue), arg) }
    func setFine(_ mode: sim_api_fine_t, _ t0: Double, _ t1: Double) { api.pointee.set_fine!(Int32(mode.rawValue), t0, t1) }

    /// Run body with the API lock (the simulator thread waits at its next event).
    func withLock<T>(_ body: () -> T) -> T {
        api.pointee.lock!()
        defer { api.pointee.unlock!() }
        return body()
    }

    // with the lock
    func status() -> sim_api_status_t {
        var st = sim_api_status_t()
        api.pointee.status!(&st)
        return st
    }

    func logLines(from: UInt64, max: Int) -> [sim_api_log_line_t] {
        var out = [sim_api_log_line_t](repeating: sim_api_log_line_t(), count: max)
        let n = api.pointee.log_lines!(from, Int32(max), &out)
        return Array(out.prefix(Int(n)))
    }

    func events(_ n: Int) -> [sim_api_event_t] {
        var out = [sim_api_event_t](repeating: sim_api_event_t(), count: n)
        let k = api.pointee.events!(Int32(n), &out)
        return Array(out.prefix(Int(k)))
    }

    func plant() -> sim_api_plant_t {
        var p = sim_api_plant_t()
        api.pointee.plant!(&p)
        return p
    }

    func streamRange(_ stream: Int32) -> (count: UInt64, t0: Double, t1: Double) {
        var a = 0.0, b = 0.0
        let n = api.pointee.stream_range!(stream, &a, &b)
        return (n, a, b)
    }

    func readAt(_ stream: Int32, _ t: Double) -> (t: Double, fields: [Float])? {
        let nf = Int(api.pointee.stream_fields!(stream))
        var f = [Float](repeating: 0, count: max(nf, 1))
        var tr = 0.0
        if api.pointee.read_at!(stream, t, &tr, &f) != 0 { return nil }
        return (tr, f)
    }

    func nextAfter(_ stream: Int32, _ t: Double) -> Double? {
        var tr = 0.0
        return api.pointee.next_after!(stream, t, &tr) == 0 ? tr : nil
    }
}

/// The result of one plot query
enum QueryResult {
    case none
    case points(t: [Double], v: [Float])
    case columns(min: [Float], max: [Float])
}

/// Query buffers, reused for each draw (with the lock)
final class QueryBuffers {
    var t = [Double]()
    var v = [Float]()
    var mn = [Float]()
    var mx = [Float]()

    func query(_ lib: SimLibrary, stream: Int32, field: Int32, t0: Double, t1: Double, ncol: Int, maxPts: Int) -> QueryResult {
        if t.count < maxPts { t = [Double](repeating: 0, count: maxPts); v = [Float](repeating: 0, count: maxPts) }
        if mn.count < ncol { mn = [Float](repeating: 0, count: ncol); mx = [Float](repeating: 0, count: ncol) }
        let r = lib.api.pointee.query!(stream, field, t0, t1, Int32(ncol), Int32(maxPts), &t, &v, &mn, &mx)
        if r > 0 { return .points(t: Array(t.prefix(Int(r))), v: Array(v.prefix(Int(r)))) }
        if r < 0 { return .columns(min: Array(mn.prefix(ncol)), max: Array(mx.prefix(ncol))) }
        return .none
    }

    /// the amplifier error curve of a phase (computed from the commanded edges), always columns
    func ampCurve(_ lib: SimLibrary, phase: Int, t0: Double, t1: Double, ncol: Int) -> QueryResult {
        if mn.count < ncol { mn = [Float](repeating: 0, count: ncol); mx = [Float](repeating: 0, count: ncol) }
        let r = lib.api.pointee.amp_curve!(Int32(phase), t0, t1, Int32(ncol), &mn, &mx)
        return r == 0 ? .columns(min: Array(mn.prefix(ncol)), max: Array(mx.prefix(ncol))) : .none
    }

    /// the ±1 sd band of a current sense sample around the amplifier error of a phase, always columns
    func ampBand(_ lib: SimLibrary, phase: Int, t0: Double, t1: Double, ncol: Int) -> QueryResult {
        if mn.count < ncol { mn = [Float](repeating: 0, count: ncol); mx = [Float](repeating: 0, count: ncol) }
        let r = lib.api.pointee.amp_band!(Int32(phase), t0, t1, Int32(ncol), &mn, &mx)
        return r == 0 ? .columns(min: Array(mn.prefix(ncol)), max: Array(mx.prefix(ncol))) : .none
    }
}

extension String {
    /// A C char array (a tuple in Swift) to a String
    init<T>(cTuple: T) {
        var copy = cTuple
        self = withUnsafeBytes(of: &copy) { raw in
            let p = raw.bindMemory(to: CChar.self)
            let n = p.firstIndex(of: 0) ?? p.count
            return String(decoding: raw.prefix(n), as: UTF8.self)
        }
    }
}
