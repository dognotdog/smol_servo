import Foundation

/// A USB serial port. A smol-servo board is a USB device with the product name of the Pico SDK USB console ("Pico", Raspberry Pi VID 0x2E8A).
/// The debug probe ("Debugprobe on Pico ...") is not a board.
struct SerialPort: Identifiable, Equatable {
    let path: String
    let serial: String
    let product: String
    var id: String { serial }

    var isSmolBoard: Bool {
        let p = product.lowercased()
        if p.contains("debugprobe") || p.contains("cmsis") { return false }
        return p == "pico" || p.contains("smol")
    }

    /// the port name without "/dev/cu."
    var shortPath: String { path.hasPrefix("/dev/cu.") ? String(path.dropFirst(8)) : path }
}

enum BoardDetect {
    /// all USB serial ports (one per USB serial number: the first callout device of a device)
    static func ports() -> [SerialPort] {
        var seen = Set<String>()
        return BoardRunner.listPorts()
            .map { SerialPort(path: $0.path, serial: $0.serial, product: $0.name) }
            .filter { seen.insert($0.serial).inserted }
            .sorted { $0.serial < $1.serial }
    }
}
