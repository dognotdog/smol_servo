// swift-tools-version: 6.2
// SmolSim: macOS app for the host simulator (notes/simulator-design.md section 9). Build: ./build_app.sh
import PackageDescription

let package = Package(
    name: "SmolSim",
    platforms: [.macOS(.v26)],
    targets: [
        .target(name: "CSimAPI", path: "Sources/CSimAPI"),
        .executableTarget(
            name: "SmolSim",
            dependencies: ["CSimAPI"],
            path: "Sources/SmolSim",
            swiftSettings: [.swiftLanguageMode(.v5)]
        ),
    ]
)
