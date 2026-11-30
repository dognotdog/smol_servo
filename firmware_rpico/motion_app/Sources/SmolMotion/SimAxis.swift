import CMotion
import Foundation

/// One simulated board: a private copy of libsmol_sim_api.dylib (the simulator is one global C state per library copy).
/// The same loader as the SmolSim app (sim/app/Sources/SmolSim/SimLibrary.swift).
final class SimAxis {
    private var handle: UnsafeMutableRawPointer?
    private let copyURL: URL
    private let api: UnsafePointer<sim_api_t>
    private var destroyed = false
    private static var counter = 0
    private static let lock = NSLock()

    struct LoadError: LocalizedError {
        let errorDescription: String?
        init(_ s: String) { errorDescription = s }
    }

    init(libraryPath: String) throws {
        guard FileManager.default.fileExists(atPath: libraryPath) else { throw LoadError("The simulator library is not found: \(libraryPath) (build firmware_rpico/sim)") }
        SimAxis.lock.lock()
        SimAxis.counter += 1
        let n = SimAxis.counter
        SimAxis.lock.unlock()
        let dir = FileManager.default.temporaryDirectory.appendingPathComponent("SmolMotion-\(getpid())", isDirectory: true)
        try? FileManager.default.createDirectory(at: dir, withIntermediateDirectories: true)
        copyURL = dir.appendingPathComponent("libsmol_sim_api_\(n).dylib")
        try? FileManager.default.removeItem(at: copyURL)
        try FileManager.default.copyItem(at: URL(fileURLWithPath: libraryPath), to: copyURL)
        guard let h = dlopen(copyURL.path, RTLD_NOW | RTLD_LOCAL) else { throw LoadError("dlopen failed: \(String(cString: dlerror()))") }
        handle = h
        guard let sym = dlsym(h, "sim_api_get") else { throw LoadError("The library has no sim_api_get") }
        typealias GetFn = @convention(c) () -> UnsafePointer<sim_api_t>
        api = unsafeBitCast(sym, to: GetFn.self)()
        if api.pointee.version != SIM_API_VERSION { throw LoadError("Simulator API version \(api.pointee.version), the app needs \(SIM_API_VERSION)") }
        var cfg = sim_api_config_t(fine_log2: 12, period_log2: 12, adc_log2: 12)
        let r = api.pointee.create!(&cfg)
        if r != 0 { throw LoadError("sim_api create failed (\(r))") }
    }

    deinit { destroy() }

    func destroy() {
        if destroyed { return }
        destroyed = true
        api.pointee.destroy!()
        if let h = handle { dlclose(h) }
        handle = nil
        try? FileManager.default.removeItem(at: copyURL)
    }

    func loadParams(_ path: String) -> Int32 { path.withCString { api.pointee.load_params!($0) } }
    func setParam(_ name: String, _ value: String) -> Int32 { name.withCString { n in value.withCString { v in api.pointee.set_param!(n, v) } } }
    func start() -> Int32 { api.pointee.start!() }

    private func withLock<T>(_ body: () -> T) -> T {
        api.pointee.lock!()
        defer { api.pointee.unlock!() }
        return body()
    }

    private var nextSeq: UInt64 = 0

    /// queue commands and run them. Returns the log sequence number before the commands.
    @discardableResult func submit(_ text: String) -> UInt64 {
        let seq = withLock { () -> UInt64 in
            var st = sim_api_status_t()
            api.pointee.status!(&st)
            return st.log_seq
        }
        _ = text.withCString { api.pointee.command!($0, 1) }
        return seq
    }

    /// wait until the command queue is empty. Returns the halt reason if the simulator stopped.
    func waitIdle(timeout: Double = 600) -> String? {
        let end = Date().addingTimeInterval(timeout)
        while Date() < end {
            let st = withLock { () -> sim_api_status_t in
                var st = sim_api_status_t()
                api.pointee.status!(&st)
                return st
            }
            if st.halted != 0 { return "simulator halted: " + String(cTuple: st.halt_reason) }
            if st.busy == 0 && st.queued == 0 { return nil }
            usleep(500)
        }
        return "timeout"
    }

    /// the log lines from seq on
    func lines(from seq: UInt64) -> [String] {
        var out: [String] = []
        var s = seq
        var buf = [sim_api_log_line_t](repeating: sim_api_log_line_t(), count: 256)
        while true {
            let n = withLock { Int(api.pointee.log_lines!(s, Int32(buf.count), &buf)) }
            if n <= 0 { break }
            for i in 0..<n { out.append(String(cTuple: buf[i].text)) }
            s = buf[n - 1].seq + 1
            if n < buf.count { break }
        }
        return out
    }

    /// run commands and return their log lines
    func run(_ text: String) -> (lines: [String], halt: String?) {
        let seq = submit(text)
        let h = waitIdle()
        return (lines(from: seq), h)
    }
}

extension String {
    /// a C char array (a tuple in Swift) to a String
    init<T>(cTuple: T) {
        var copy = cTuple
        self = withUnsafeBytes(of: &copy) { raw in
            let p = raw.bindMemory(to: CChar.self)
            let n = p.firstIndex(of: 0) ?? p.count
            return String(decoding: raw.prefix(n), as: UTF8.self)
        }
    }
}
